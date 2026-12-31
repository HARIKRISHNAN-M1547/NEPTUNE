#!/usr/bin/env python3
"""Runs best.pt on the simulator video and sends crack boxes to gazebo_rov_server.py.
Run on Windows with the GUI's virtual environment. Stop with Ctrl+C."""
import io
import json
import socket
import struct
import threading
import time
from pathlib import Path

from PIL import Image
from ultralytics import YOLO

MIN_CONF = 0.25
model = YOLO(str(Path(__file__).with_name("best.pt")))
latest = [None]                                  # newest JPEG only, so no lag builds up


def read_video():
    stream = socket.create_connection(("127.0.0.1", 5761)).makefile("rb")
    while True:
        header = stream.read(12)
        if len(header) < 12 or header[:4] != b"NEPV":
            latest[0] = b""                      # video link closed
            return
        latest[0] = stream.read(struct.unpack(">4sII", header)[2])


out = socket.create_connection(("127.0.0.1", 5762))
threading.Thread(target=read_video, daemon=True).start()
print("Detector running")
shown = None
while True:
    jpg = latest[0]
    if jpg == b"":
        raise SystemExit("Video closed. Check the bridge, then start me again.")
    if jpg is None or jpg is shown:
        time.sleep(0.05)
        continue
    shown = jpg
    result = model.predict(Image.open(io.BytesIO(jpg)), conf=MIN_CONF, verbose=False)[0]
    boxes = [{"cls": result.names[int(b.cls)], "conf": float(b.conf),
              "box": b.xyxyn[0].tolist()} for b in result.boxes]
    out.sendall((json.dumps(boxes) + "\n").encode())
    print(f"cracks: {len(boxes)}  " + " ".join(f"{b['conf']:.2f}" for b in boxes), end="   \r")
