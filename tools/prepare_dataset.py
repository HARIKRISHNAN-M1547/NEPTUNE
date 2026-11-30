#!/usr/bin/env python3
"""
prepare_dataset.py - merge crack datasets into ONE clean, one-class YOLO dataset.

    python tools/prepare_dataset.py \
        --src damseg=data/raw/DamSegment \
        --src bangla=data/raw/BanglaCrack-10 \
        --src tank=data/raw/my_tank_images --test-only tank \
        --out data/crack --underwater 0.5

WHAT IT DOES
  1. Finds every image + YOLO label file in each source (any folder layout:
     train/images + train/labels, images + labels, or label next to the image).
  2. Turns all classes into a single class `crack`:
       - class names are read from the source's data.yaml;
         names containing "crack" -> crack, "no crack" -> background (kept as
         a negative image), anything else (spalling, ...) -> ignored.
       - If a source has no data.yaml, all classes count as crack, or give the
         ids yourself:  --src name=path@0,2   (ids 0 and 2 are cracks)
       - Polygon (segmentation) labels are converted to boxes.
  3. Splits into train / val / test WITHOUT LEAKAGE: images that belong together
     stay in the same split. "Together" = same source file name once Roboflow
     augmentation suffixes (_jpg.rf.<hash>) are removed, byte-identical images,
     or the same --group-regex match. (Random splitting would put near-copies of
     the same wall on both sides and give a falsely good score.)
  4. --test-only sources (for example your own underwater tank photos) never
     enter training. They are written to images/test_<name>/ and get their own
     data_<name>.yaml, so you can measure how the model does on the real
     conditions it was NOT trained on.
  5. --neg NAME=PATH adds crack-free images (no labels needed) as negative examples.
     A detector trained almost only on cracked images raises false alarms on clean
     wall, joints and texture; negatives teach it what "no crack" looks like.
     Check a few of them by eye: a hidden crack there would teach the wrong thing.
  6. --underwater F adds underwater-looking copies (blue-green cast, haze,
     blur, noise, uneven light) of a fraction F of the TRAINING images.
     Needs: pip install opencv-python

Download datasets in YOLO format (or YOLO segmentation). Check each dataset's
licence and cite it in your report.
"""

import argparse
import ast
import hashlib
import random
import re
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
ROBOFLOW_SUFFIX = re.compile(r"\.rf\.[0-9a-f]+$", re.I)
FORMAT_SUFFIX = re.compile(r"_(jpg|jpeg|png)$", re.I)
NON_LABEL_TXT = {"classes.txt", "obj.names", "labels.txt", "notes.txt", "license.txt"}
MIN_BOX = 0.003          # boxes thinner than 0.3 % of the image are dropped


# ----------------------------------------------------------------- class names
def parse_yolo_names(text: str) -> dict:
    """Read the `names:` entry of a data.yaml without needing PyYAML."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        if re.match(r"^names\s*:", line):
            rest = line.split(":", 1)[1].strip()
            if rest.startswith("["):
                try:
                    return {k: str(v) for k, v in enumerate(ast.literal_eval(rest))}
                except (ValueError, SyntaxError):
                    return {}
            names = {}
            j = i + 1
            while j < len(lines) and (lines[j].startswith((" ", "\t", "-")) or not lines[j].strip()):
                m = re.match(r"^\s*(\d+)\s*:\s*(.+?)\s*$", lines[j])
                if m:
                    names[int(m.group(1))] = m.group(2).strip("'\"")
                else:
                    m = re.match(r"^\s*-\s*(.+?)\s*$", lines[j])
                    if m:
                        names[len(names)] = m.group(1).strip("'\"")
                j += 1
            return names
    return {}


def find_names(src: Path) -> dict:
    for y in sorted(src.rglob("*.y*ml")):
        if y.name.lower() in ("data.yaml", "data.yml", "dataset.yaml"):
            names = parse_yolo_names(y.read_text(errors="ignore"))
            if names:
                return names
    for c in sorted(src.rglob("*")):
        if c.name.lower() in ("classes.txt", "obj.names"):
            lines = [ln.strip() for ln in c.read_text(errors="ignore").splitlines() if ln.strip()]
            if lines:
                return {i: n for i, n in enumerate(lines)}
    return {}


def build_label_index(root: Path) -> dict:
    """stem -> label .txt, wherever it is (labels/yolo/x.txt, labels/x.txt, next to the image...)."""
    idx = {}
    for p in root.rglob("*.txt"):
        low = p.name.lower()
        if low in NON_LABEL_TXT or low.startswith("readme"):
            continue
        old = idx.get(p.stem)
        if old is None or ("yolo" in str(p).lower() and "yolo" not in str(old).lower()):
            idx[p.stem] = p
    return idx


def yolo_boxes(path: Path):
    """[(cls, xc, yc, w, h)] from a YOLO txt (boxes or polygons)."""
    out = []
    for raw in path.read_text(errors="ignore").splitlines():
        t = raw.split()
        if len(t) < 5:
            continue
        try:
            cls, v = int(float(t[0])), [float(x) for x in t[1:]]
        except ValueError:
            continue
        if len(v) == 4:
            out.append((cls, *v))
        elif len(v) >= 6 and len(v) % 2 == 0:
            xs, ys = v[0::2], v[1::2]
            out.append((cls, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2,
                        max(xs) - min(xs), max(ys) - min(ys)))
    return out


def voc_objects(x: Path):
    """(width, height, [(name, x1, y1, x2, y2)]) from a Pascal VOC xml."""
    root = ET.parse(x).getroot()
    size = root.find("size")
    W = float(size.findtext("width") or 0) if size is not None else 0.0
    H = float(size.findtext("height") or 0) if size is not None else 0.0
    objs = []
    for o in root.iter("object"):
        bb = o.find("bndbox")
        if bb is None:
            continue
        try:
            x1, y1, x2, y2 = [float(bb.findtext(k) or 0) for k in ("xmin", "ymin", "xmax", "ymax")]
        except ValueError:
            continue
        objs.append(((o.findtext("name") or "").strip(), x1, y1, x2, y2))
    return W, H, objs


def infer_names_from_voc(root: Path, idx: dict):
    """YOLO files only hold numbers. Pair every YOLO box with the Pascal VOC box at the
    same place (or, failing that, in the same order) to learn what each class id means.
    Returns ({id: name}, {id: share of votes}, diagnostics dict)."""
    votes, diag = {}, dict(xml=0, paired=0, matched=0)
    for x in root.rglob("*.xml"):
        diag["xml"] += 1
        stem = re.sub(r"\.(jpe?g|png|bmp|webp)$", "", x.stem, flags=re.I)
        yolo = idx.get(stem) or idx.get(x.stem)
        if yolo is None:
            continue
        diag["paired"] += 1
        try:
            W, H, objs = voc_objects(x)
        except (ET.ParseError, ValueError):
            continue
        ybox = yolo_boxes(yolo)
        pairs = []
        if W > 0 and H > 0:
            for cls, xc, yc, w, h in ybox:
                best, bd = None, 0.03
                for name, x1, y1, x2, y2 in objs:
                    d = max(abs((x1 + x2) / 2 / W - xc), abs((y1 + y2) / 2 / H - yc),
                            abs((x2 - x1) / W - w), abs((y2 - y1) / H - h))
                    if d < bd:
                        best, bd = name, d
                if best is not None:
                    pairs.append((cls, best))
        if not pairs and ybox and len(ybox) == len(objs):          # same order fallback
            pairs = [(c[0], o[0]) for c, o in zip(ybox, objs)]
        if pairs:
            diag["matched"] += 1
        for cls, name in pairs:
            votes.setdefault(cls, {}).setdefault(name, 0)
            votes[cls][name] += 1
    best = {i: max(v, key=v.get) for i, v in votes.items()}
    share = {i: v[best[i]] / sum(v.values()) for i, v in votes.items()}
    return best, share, diag


def classify(name: str) -> str:
    n = re.sub(r"[_\-]+", " ", name.lower()).strip()
    if re.search(r"\b(no|non|without)\s*crack", n) or n in ("background", "none", "negative"):
        return "background"
    if "crack" in n:
        return "crack"
    return "other"


# ----------------------------------------------------------------- reading
def label_path_for(img: Path, idx=None):
    parts = list(img.parts)
    for k in range(len(parts) - 2, -1, -1):          # last "images" folder
        if parts[k].lower() == "images":
            cand = Path(*parts[:k], "labels", *parts[k + 1:]).with_suffix(".txt")
            if cand.exists():
                return cand
            break
    same = img.with_suffix(".txt")
    if same.exists():
        return same
    sib = img.parent.parent / "labels" / (img.stem + ".txt")
    if sib.exists():
        return sib
    return idx.get(img.stem) if idx else None


def parse_label(path: Path, crack_ids, bg_ids, other_ids, stats):
    """Return (list of (xc, yc, w, h) crack boxes, has_other)."""
    boxes, has_other = [], False
    for raw in path.read_text(errors="ignore").splitlines():
        t = raw.split()
        if not t:
            continue
        try:
            cls = int(float(t[0]))
            v = [float(x) for x in t[1:]]
        except ValueError:
            stats["bad_lines"] += 1
            continue
        if len(v) == 4:
            xc, yc, w, h = v
        elif len(v) >= 6 and len(v) % 2 == 0:               # polygon -> box
            xs, ys = v[0::2], v[1::2]
            x1, x2, y1, y2 = min(xs), max(xs), min(ys), max(ys)
            xc, yc, w, h = (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1
        else:
            stats["bad_lines"] += 1
            continue
        if cls in crack_ids:
            x1, y1 = max(0.0, xc - w / 2), max(0.0, yc - h / 2)
            x2, y2 = min(1.0, xc + w / 2), min(1.0, yc + h / 2)
            w, h = x2 - x1, y2 - y1
            if w < MIN_BOX or h < MIN_BOX:
                stats["tiny_boxes"] += 1
                continue
            boxes.append(((x1 + x2) / 2, (y1 + y2) / 2, w, h))
        elif cls in bg_ids:
            pass
        else:
            has_other = True
    return boxes, has_other


def group_key(img: Path, src: str, regex, strip_digits: bool) -> str:
    stem = ROBOFLOW_SUFFIX.sub("", img.stem)
    stem = FORMAT_SUFFIX.sub("", stem)
    if regex:
        m = regex.search(stem)
        if m:
            stem = m.group(1) if m.groups() else m.group(0)
    elif strip_digits:
        s2 = re.sub(r"[-_ ]?\d+$", "", stem)
        stem = s2 if len(s2) >= 3 else stem
    return f"{src}::{stem}"


def md5(path: Path) -> str:
    h = hashlib.md5()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# ----------------------------------------------------------------- underwater look
def underwater_copy(img, rng):
    import numpy as np
    import cv2
    f = img.astype(np.float32)
    # colour cast: water absorbs red first (OpenCV order is B, G, R)
    f[:, :, 2] *= rng.uniform(0.35, 0.75)
    f[:, :, 1] *= rng.uniform(0.80, 0.98)
    f[:, :, 0] *= rng.uniform(0.90, 1.10)
    # haze / backscatter: blend towards a murky turquoise
    a = rng.uniform(0.12, 0.45)
    haze = np.array([rng.uniform(90, 140), rng.uniform(100, 140), rng.uniform(40, 90)], np.float32)
    f = f * (1 - a) + haze * a
    # uneven light: bright centre, dark corners
    h, w = f.shape[:2]
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    cx, cy = rng.uniform(0.35, 0.65) * w, rng.uniform(0.35, 0.65) * h
    d = np.sqrt(((xx - cx) / w) ** 2 + ((yy - cy) / h) ** 2)
    f *= (1.15 - rng.uniform(0.3, 0.8) * d)[:, :, None]
    out = np.clip(f, 0, 255).astype(np.uint8)
    sigma = rng.uniform(0.0, 2.2)
    if sigma > 0.3:
        out = cv2.GaussianBlur(out, (0, 0), sigma)
    noise = np.random.default_rng(rng.randrange(1 << 30)).normal(0, rng.uniform(2, 9), out.shape)
    return np.clip(out.astype(np.float32) + noise, 0, 255).astype(np.uint8)


# ----------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", action="append", required=True, metavar="NAME=PATH[@IDS]",
                    help="a source dataset; repeat for several")
    ap.add_argument("--out", required=True, help="output folder")
    ap.add_argument("--neg", action="append", default=[], metavar="NAME=PATH",
                    help="folder of CRACK-FREE images (no labels needed); used as negative examples")
    ap.add_argument("--test-only", default="", help="comma list of source names kept out of training")
    ap.add_argument("--ratios", default="70,20,10", help="train,val,test percent (default 70,20,10)")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--group-regex", default="", help="regex; group 1 = scene id (overrides the default)")
    ap.add_argument("--group-strip-digits", action="store_true",
                    help="treat wall_01, wall_02 ... as one scene (use if names are numbered per wall)")
    ap.add_argument("--include-other-as-negative", action="store_true",
                    help="keep images that only contain non-crack defects as negatives")
    ap.add_argument("--max-negative-ratio", type=float, default=0.25,
                    help="negatives are limited to this fraction of the positives (default 0.25)")
    ap.add_argument("--skip-dirs", default="mask,visual,vis,preview,overlay",
                    help="ignore folders whose name contains one of these words")
    ap.add_argument("--underwater", type=float, default=0.0, metavar="F",
                    help="fraction (0-1) of training images that also get an underwater-looking copy")
    ap.add_argument("--dry-run", action="store_true", help="only print the statistics")
    a = ap.parse_args()

    rng = random.Random(a.seed)
    test_only = {s.strip() for s in a.test_only.split(",") if s.strip()}
    skip_words = [w.strip().lower() for w in a.skip_dirs.split(",") if w.strip()]
    regex = re.compile(a.group_regex) if a.group_regex else None
    try:
        r_train, r_val, r_test = [float(x) for x in a.ratios.split(",")]
    except ValueError:
        sys.exit("--ratios must look like 70,20,10")
    if a.underwater and not 0 < a.underwater <= 1:
        sys.exit("--underwater must be between 0 and 1")
    if a.underwater:
        try:
            import cv2, numpy  # noqa: F401
        except ImportError:
            sys.exit("--underwater needs OpenCV:  pip install opencv-python")

    # ---- read sources
    samples = []                     # dicts: src, img, boxes, group
    stats_all = {}
    md5_group = {}
    for spec in a.src:
        if "=" not in spec:
            sys.exit(f"--src must be NAME=PATH, got: {spec}")
        name, path = spec.split("=", 1)
        explicit = None
        if "@" in path:
            path, ids = path.rsplit("@", 1)
            explicit = {int(x) for x in ids.split(",") if x.strip()}
        root = Path(path)
        if not root.is_dir():
            sys.exit(f"{name}: folder not found: {root}")
        idx = build_label_index(root)
        names = find_names(root)
        inferred, shares = False, {}
        if explicit is None and not names:
            names, shares, diag = infer_names_from_voc(root, idx)
            inferred = bool(names)
            if not names and diag["xml"]:
                print(f"{name}: could not work out the class names from the Pascal VOC files.")
                print(f"    xml files: {diag['xml']}   paired with a YOLO txt of the same name: {diag['paired']}"
                      f"   pairs where boxes could be matched: {diag['matched']}")
                print(f"    YOLO label files found: {len(idx)}")
                ex_x = [p.name for p in sorted(root.rglob('*.xml'))[:3]]
                ex_t = [p.name for p in list(idx.values())[:3]]
                print(f"    example xml names: {ex_x}\n    example label names: {ex_t}")
                sys.exit(f"Tell me what you see above, or set the crack class id yourself: --src {name}=PATH@ID")
        if explicit is not None:
            crack_ids, bg_ids, other_ids = explicit, set(), set()
        elif names:
            kinds = {i: classify(n) for i, n in names.items()}
            crack_ids = {i for i, k in kinds.items() if k == "crack"}
            bg_ids = {i for i, k in kinds.items() if k == "background"}
            other_ids = {i for i, k in kinds.items() if k == "other"}
            if not crack_ids:
                sys.exit(f"{name}: no class name contains 'crack' ({names}). Use --src {name}=PATH@ID,ID")
        else:
            crack_ids, bg_ids, other_ids = None, set(), set()   # None = every class is a crack
        # show the class mapping so you can check it
        if explicit is not None:
            print(f"{name}: class ids {sorted(explicit)} are cracks (given by you)")
        elif names:
            print(f"{name}: class mapping" + (" (inferred from the Pascal VOC files - please check)" if inferred else ""))
            for i, n in sorted(names.items()):
                extra = f"   [{shares[i]:.0%} of votes]" if inferred and i in shares else ""
                print(f"    id {i} = {n!r:22} -> {classify(n)}{extra}")
            if inferred and any(v < 0.9 for v in shares.values()):
                print("    WARNING: the YOLO and VOC files do not always agree - set the ids yourself: --src name=PATH@ID")
        else:
            print(f"{name}: WARNING - no class names found, treating EVERY class as crack. "
                  f"If the set also has other defects use --src {name}=PATH@ID,ID")
        st = dict(images=0, no_label=0, positive=0, negative=0, only_other=0,
                  bad_lines=0, tiny_boxes=0, boxes=0, dup_images=0, unreadable=0)
        stats_all[name] = st
        images = sorted(p for p in root.rglob("*")
                        if p.suffix.lower() in IMG_EXT
                        and not any(w in part.lower() for part in p.relative_to(root).parts[:-1] for w in skip_words))
        print(f"{name}: reading {len(images)} images ...", flush=True)
        for n_done, img in enumerate(images, 1):
            if n_done % 100 == 0:
                print(f"    {n_done}/{len(images)}", flush=True)
            st["images"] += 1
            lab = label_path_for(img, idx)
            if lab is None:
                st["no_label"] += 1
                continue
            ids = crack_ids
            if ids is None:                                    # every class is a crack
                ids = set(range(1000))
            boxes, has_other = parse_label(lab, ids, bg_ids, other_ids, st)
            if boxes:
                st["positive"] += 1
                st["boxes"] += len(boxes)
            elif has_other and not a.include_other_as_negative and name not in test_only:
                st["only_other"] += 1
                continue
            else:
                st["negative"] += 1
            digest = md5(img)
            g = group_key(img, name, regex, a.group_strip_digits)
            if digest in md5_group:
                g = md5_group[digest]
                st["dup_images"] += 1
            else:
                md5_group[digest] = g
            samples.append(dict(src=name, img=img, boxes=boxes, group=g))

    # ---- crack-free images from --neg folders (no labels needed)
    neg_report = {}
    for spec in a.neg:
        if "=" not in spec:
            sys.exit(f"--neg must be NAME=PATH, got: {spec}")
        name, path = spec.split("=", 1)
        root = Path(path)
        if not root.is_dir():
            sys.exit(f"{name}: folder not found: {root}")
        images = sorted(p for p in root.rglob("*")
                        if p.suffix.lower() in IMG_EXT
                        and not any(w in part.lower() for part in p.relative_to(root).parts[:-1] for w in skip_words))
        print(f"{name}: reading {len(images)} crack-free images ...", flush=True)
        used = dups = 0
        for img in images:
            digest = md5(img)
            if digest in md5_group:          # same picture already used (maybe WITH cracks): skip it
                dups += 1
                continue
            g = group_key(img, name, regex, a.group_strip_digits)
            md5_group[digest] = g
            samples.append(dict(src=name, img=img, boxes=[], group=g))
            used += 1
        neg_report[name] = (used, dups)

    # ---- limit negatives (training pool only)
    pool = [s for s in samples if s["src"] not in test_only]
    pos = [s for s in pool if s["boxes"]]
    neg = [s for s in pool if not s["boxes"]]
    keep_neg = int(a.max_negative_ratio * len(pos))
    if len(neg) > keep_neg:
        rng.shuffle(neg)
        dropped = len(neg) - keep_neg
        neg = neg[:keep_neg]
        print(f"note: dropped {dropped} negative images (limit = {a.max_negative_ratio:.0%} of positives)")
    pool = pos + neg
    if not pool:
        sys.exit("No usable images found. Check the paths and that labels exist.")

    # ---- leak-safe split by group
    groups = {}
    for s in pool:
        groups.setdefault(s["group"], []).append(s)
    names_sorted = sorted(groups)
    rng.shuffle(names_sorted)
    total = len(pool)
    tsum = r_train + r_val + r_test
    target = {"train": total * r_train / tsum, "val": total * r_val / tsum, "test": total * r_test / tsum}
    count = {"train": 0, "val": 0, "test": 0}
    split_of = {}
    for g in sorted(names_sorted, key=lambda k: -len(groups[k])):   # big groups first
        split = max(count, key=lambda k: target[k] - count[k])
        split_of[g] = split
        count[split] += len(groups[g])
    for s in pool:
        s["split"] = split_of[s["group"]]
    for s in samples:
        if s["src"] in test_only:
            s["split"] = f"test_{s['src']}"
    final = [s for s in samples if "split" in s]

    # ---- leakage check
    seen = {}
    for s in final:
        if s["split"].startswith("test_"):
            continue
        seen.setdefault(s["group"], set()).add(s["split"])
    leaks = [g for g, sp in seen.items() if len(sp) > 1]
    assert not leaks, f"BUG: groups in several splits: {leaks[:3]}"

    # ---- report
    print("\nSOURCES")
    hdr = f"{'source':14}{'images':>8}{'no label':>10}{'positive':>10}{'negative':>10}{'only other':>12}{'boxes':>8}{'dups':>6}{'bad':>5}{'tiny':>6}"
    print(hdr)
    for n, st in stats_all.items():
        print(f"{n:14}{st['images']:>8}{st['no_label']:>10}{st['positive']:>10}{st['negative']:>10}"
              f"{st['only_other']:>12}{st['boxes']:>8}{st['dup_images']:>6}{st['bad_lines']:>5}{st['tiny_boxes']:>6}")
    if neg_report:
        print("\nCRACK-FREE (negative) SOURCES - these must really contain no cracks")
        for n, (used, dups) in neg_report.items():
            print(f"  {n:14} {used:6} images used  {dups:4} skipped (identical to an image already used)")
        print("  (only up to --max-negative-ratio of the positives are kept; see the note above)")
    print("\nSPLITS (no scene appears in two splits)")
    for sp in sorted({s["split"] for s in final}):
        items = [s for s in final if s["split"] == sp]
        nb = sum(len(s["boxes"]) for s in items)
        print(f"  {sp:18} {len(items):6} images  {nb:6} boxes  {sum(1 for s in items if not s['boxes']):4} negatives")
    if a.dry_run:
        print("\n(dry run - nothing written)")
        return

    # ---- write
    out = Path(a.out)
    used = set()
    written = {"train": [], "val": [], "test": []}
    for s in final:
        sp = s["split"]
        (out / "images" / sp).mkdir(parents=True, exist_ok=True)
        (out / "labels" / sp).mkdir(parents=True, exist_ok=True)
        base = f"{s['src']}__{s['img'].stem}"
        k, nm = 1, base
        while (sp, nm) in used:
            k += 1
            nm = f"{base}_{k}"
        used.add((sp, nm))
        shutil.copy2(s["img"], out / "images" / sp / (nm + s["img"].suffix.lower()))
        lines = [f"0 {x:.6f} {y:.6f} {w:.6f} {h:.6f}" for x, y, w, h in s["boxes"]]
        (out / "labels" / sp / (nm + ".txt")).write_text("\n".join(lines) + ("\n" if lines else ""))
        if sp in written:
            written[sp].append((nm, s))

    n_uw = 0
    if a.underwater:
        import cv2
        for nm, s in written["train"]:
            if rng.random() > a.underwater:
                continue
            im = cv2.imread(str(s["img"]))
            if im is None:
                continue
            new = f"uw_{nm}"
            cv2.imwrite(str(out / "images" / "train" / (new + ".jpg")), underwater_copy(im, rng),
                        [cv2.IMWRITE_JPEG_QUALITY, 92])
            shutil.copy2(out / "labels" / "train" / (nm + ".txt"), out / "labels" / "train" / (new + ".txt"))
            n_uw += 1
        print(f"\nunderwater-style copies added to train: {n_uw}")

    yaml_main = "train: images/train\nval: images/val\ntest: images/test\nnames:\n  0: crack\n"
    (out / "data.yaml").write_text(yaml_main)
    for n in sorted(test_only):
        (out / f"data_{n}.yaml").write_text(
            f"train: images/train\nval: images/test_{n}\ntest: images/test_{n}\nnames:\n  0: crack\n")
    print(f"\nWritten to {out.resolve()}\n  data.yaml" + "".join(f"\n  data_{n}.yaml" for n in sorted(test_only)))
    print("Zip the folder and upload it to Google Drive for Colab training.")


if __name__ == "__main__":
    main()
