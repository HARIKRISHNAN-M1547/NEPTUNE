#!/usr/bin/env python3
"""
test_model.py - try the trained crack detector on a webcam, a video, a picture or a
folder of pictures, and see the boxes live.

    pip install ultralytics opencv-python

    python tools/test_model.py --weights models/best.pt --source 0                  # webcam
    python tools/test_model.py --weights models/best.pt --source my_photos          # a folder
    python tools/test_model.py --weights models/best.pt --source clip.mp4 --conf 0.2
    python tools/test_model.py --weights models/best.pt --source my_photos --save out_boxes

Keys in the window:  q = quit.   For pictures / folders any other key = next picture.

At the end it prints how many frames had at least one box and the average speed,
so you can compare thresholds (--conf) and image sizes (--imgsz).
Use it with crack-free photos too: every box there is a false alarm.
"""

import argparse
import sys
from pathlib import Path

IMG_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True, help="path to best.pt")
    ap.add_argument("--source", required=True, help="0 = webcam, or a video / picture / folder")
    ap.add_argument("--conf", type=float, default=0.25, help="confidence threshold (default 0.25)")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--save", default="", help="folder to save the pictures with boxes")
    ap.add_argument("--no-show", action="store_true", help="do not open a window (just count and save)")
    a = ap.parse_args()

    try:
        import cv2
        from ultralytics import YOLO
    except ImportError as e:
        sys.exit(f"Missing library: {e}.  Install with:  pip install ultralytics opencv-python")
    if not Path(a.weights).exists():
        sys.exit(f"weights not found: {a.weights}")

    source = int(a.source) if a.source.isdigit() else a.source
    still_images = (not isinstance(source, int)) and (Path(source).is_dir() or Path(source).suffix.lower() in IMG_EXT)
    out_dir = Path(a.save) if a.save else None
    if out_dir:
        out_dir.mkdir(parents=True, exist_ok=True)

    model = YOLO(a.weights)
    n = with_boxes = 0
    total_boxes = 0
    ms = []
    try:
        for r in model.predict(source=source, conf=a.conf, imgsz=a.imgsz, stream=True, verbose=False):
            n += 1
            k = len(r.boxes)
            total_boxes += k
            with_boxes += k > 0
            sp = r.speed
            ms.append(sp.get("preprocess", 0) + sp.get("inference", 0) + sp.get("postprocess", 0))
            frame = r.plot()
            if out_dir:
                cv2.imwrite(str(out_dir / f"{n:05d}.jpg"), frame)
            if not a.no_show:
                label = f"{k} crack box(es)   conf >= {a.conf}   [q] quit"
                cv2.putText(frame, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(frame, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1, cv2.LINE_AA)
                cv2.imshow("NEPTUNE crack detector", frame)
                key = cv2.waitKey(0 if still_images else 1) & 0xFF
                if key == ord("q"):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if not a.no_show:
            cv2.destroyAllWindows()

    if n == 0:
        sys.exit("No frames were read - check --source")
    mean_ms = sum(ms) / len(ms)
    print(f"\n{n} frames/pictures, {with_boxes} with at least one box ({with_boxes / n:.0%}), "
          f"{total_boxes} boxes in total")
    print(f"average {mean_ms:.1f} ms per frame  (= {1000 / mean_ms:.1f} frames per second on this computer)")
    print("(the Raspberry Pi 5 will be much slower: measure there too)")


if __name__ == "__main__":
    main()
