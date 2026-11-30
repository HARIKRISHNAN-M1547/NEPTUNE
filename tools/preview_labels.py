#!/usr/bin/env python3
"""
preview_labels.py - draw the YOLO boxes of a dataset, one colour per class id, on a
few sample images, so YOU can see which class id is the crack.

    python tools/preview_labels.py --src "data/raw/DamSegment/Damage Detection" --n 12

Writes preview.png (open it) and prints, for every class id, how many boxes it has
and how big they are. Cracks are usually many thin, long boxes; spalling (concrete
that broke away) is fewer, blob-shaped boxes.

Colours:  id 0 = RED   id 1 = GREEN   id 2 = BLUE   id 3 = YELLOW   others = WHITE

Needs OpenCV:  pip install opencv-python
Works with the same folder layouts as prepare_dataset.py (it reuses its functions).
"""

import argparse
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from prepare_dataset import IMG_EXT, build_label_index, label_path_for, yolo_boxes  # noqa: E402

COLOURS = {0: (0, 0, 255), 1: (0, 200, 0), 2: (255, 80, 0), 3: (0, 220, 255)}   # BGR
NAMES = {0: "RED", 1: "GREEN", 2: "BLUE", 3: "YELLOW"}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", required=True, help="dataset folder")
    ap.add_argument("--n", type=int, default=12, help="number of sample images")
    ap.add_argument("--out", default="preview.png")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--width", type=int, default=520, help="width of each tile in pixels")
    a = ap.parse_args()
    try:
        import cv2
        import numpy as np
    except ImportError:
        sys.exit("OpenCV is missing. Install it with:  pip install opencv-python")

    root = Path(a.src)
    if not root.is_dir():
        sys.exit(f"folder not found: {root}")
    idx = build_label_index(root)
    images = sorted(p for p in root.rglob("*") if p.suffix.lower() in IMG_EXT
                    and not any(w in part.lower() for part in p.relative_to(root).parts[:-1]
                                for w in ("mask", "visual", "preview", "overlay")))
    samples = []
    stats = {}                                  # id -> [boxes, images, sum_w, sum_h]
    for img in images:
        lab = label_path_for(img, idx)
        if lab is None:
            continue
        boxes = yolo_boxes(lab)
        for cls, xc, yc, w, h in boxes:
            s = stats.setdefault(cls, [0, set(), 0.0, 0.0])
            s[0] += 1
            s[1].add(str(img))
            s[2] += w
            s[3] += h
        if boxes:
            samples.append((img, boxes))
    if not samples:
        sys.exit("no images with labels found - check the folder")

    print(f"{len(images)} images, {len(samples)} with at least one box\n")
    print(f"{'id':>3} {'colour':>8} {'boxes':>8} {'images':>8} {'mean width':>11} {'mean height':>12}")
    for cls in sorted(stats):
        n, imgs, sw, sh = stats[cls]
        print(f"{cls:>3} {NAMES.get(cls, 'WHITE'):>8} {n:>8} {len(imgs):>8} {sw / n:>11.3f} {sh / n:>12.3f}")
    print("(width and height are fractions of the image)")

    # make sure every class id shows up in the picture
    rng = random.Random(a.seed)
    rng.shuffle(samples)
    chosen = []
    for cls in sorted(stats):
        for item in samples:
            if any(b[0] == cls for b in item[1]) and item not in chosen:
                chosen.append(item)
                break
    for item in samples:
        if len(chosen) >= a.n:
            break
        if item not in chosen:
            chosen.append(item)
    chosen = chosen[:max(a.n, len(chosen))]

    tiles = []
    for img_path, boxes in chosen:
        im = cv2.imread(str(img_path))
        if im is None:
            continue
        h0, w0 = im.shape[:2]
        scale = a.width / w0
        im = cv2.resize(im, (a.width, int(h0 * scale)))
        h, w = im.shape[:2]
        for cls, xc, yc, bw, bh in boxes:
            x1, y1 = int((xc - bw / 2) * w), int((yc - bh / 2) * h)
            x2, y2 = int((xc + bw / 2) * w), int((yc + bh / 2) * h)
            cv2.rectangle(im, (x1, y1), (x2, y2), COLOURS.get(cls, (255, 255, 255)), 2)
        cv2.putText(im, img_path.name[:40], (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        tiles.append(im)

    th = max(t.shape[0] for t in tiles)
    cols = 3
    rows = []
    for i in range(0, len(tiles), cols):
        row = tiles[i:i + cols]
        row = [cv2.copyMakeBorder(t, 0, th - t.shape[0], 0, 0, cv2.BORDER_CONSTANT) for t in row]
        while len(row) < cols:
            row.append(np.zeros_like(row[0]))
        rows.append(np.hstack(row))
    sheet = np.vstack(rows)
    cv2.imwrite(a.out, sheet)
    print(f"\nSaved {a.out} ({len(tiles)} images). Open it and look at which colour marks the thin dark cracks.")


if __name__ == "__main__":
    main()
