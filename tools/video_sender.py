#!/usr/bin/env python3
"""
video_sender.py - streams camera frames to the NEPTUNE GUI (video link).

Needs OpenCV:   pip install opencv-python

    python video_sender.py                    # built-in moving test pattern
    python video_sender.py --source 0         # laptop webcam (stands in for the Pi camera)
    python video_sender.py --source clip.mp4  # a video file (loops)
    python video_sender.py --source rtsp://...  # any stream OpenCV can open

Later the Raspberry Pi runs the same protocol with the real camera (and YOLO).

PROTOCOL (see INTERFACE.md section 9)
  TCP server on port 5761. Each frame = b"NEPV" + seq (uint32) + length (uint32)
  (big endian) followed by `length` bytes of JPEG.

  Only the NEWEST frame is ever sent. If the GUI is slow, frames are skipped
  rather than queued, so the picture never falls behind.

FAULTS (comma separated) - to check that the GUI survives:
    corrupt     damages the JPEG data of every 20th frame
    garbage     inserts random bytes between frames (GUI must re-sync)
    truncate    sends half a frame and drops the connection every 40th frame
    stall       stops sending for 5 s out of every 20 s (link stays open)
    slowfps     about 2 frames per second
    disconnect  closes the connection every 15 s
"""

import argparse
import asyncio
import math
import os
import random
import struct
import threading
import time

MAGIC = b"NEPV"
HEADER = struct.Struct(">4sII")
FAULTS = {"corrupt", "garbage", "truncate", "stall", "slowfps", "disconnect"}


class Camera(threading.Thread):
    """Grabs frames, encodes them as JPEG, keeps only the newest."""

    def __init__(self, source, width, height, fps, quality):
        super().__init__(daemon=True)
        try:
            import cv2
            import numpy as np
        except ImportError:
            raise SystemExit("OpenCV is missing. Install it with:  pip install opencv-python")
        self.cv2, self.np = cv2, np
        self.w, self.h, self.fps, self.q = width, height, fps, quality
        self.cap = None
        self.is_file = False
        if source != "test":
            src = int(source) if source.isdigit() else source
            self.cap = cv2.VideoCapture(src)
            if not self.cap.isOpened():
                raise SystemExit(f"Cannot open video source: {source}")
            self.is_file = (not source.isdigit()
                            and not source.startswith(("rtsp://", "http://", "https://")))
        self.latest = None        # (seq, jpeg bytes)
        self.seq = 0
        self._halt = False

    def test_frame(self, n):
        cv2, np = self.cv2, self.np
        w, h = self.w, self.h
        t = n / max(self.fps, 1)
        frame = np.zeros((h, w, 3), np.uint8)
        grad = np.linspace(30, 95, w, dtype=np.uint8)
        frame[:, :, 0] = grad
        frame[:, :, 1] = grad // 2
        frame[:, :, 2] = 25
        pts = [(int(w * 0.15 + i * w * 0.70 / 12),
                int(h * 0.55 + 22 * math.sin(i * 1.7) + ((i * 37) % 11 - 5)))
               for i in range(13)]
        cv2.polylines(frame, [np.array(pts, np.int32)], False, (25, 25, 25), 3)
        cx = int(w / 2 + w / 3 * math.sin(t))
        cv2.circle(frame, (cx, int(h * 0.25)), 22, (200, 230, 230), -1)
        cv2.putText(frame, f"TEST PATTERN  frame {n}  {time.strftime('%H:%M:%S')}",
                    (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)
        return frame

    def run(self):
        cv2 = self.cv2
        period = 1.0 / self.fps
        nxt = time.monotonic()
        n = 0
        while not self._halt:
            if self.cap is None:
                frame = self.test_frame(n)
            else:
                ok, frame = self.cap.read()
                if not ok:
                    if self.is_file:
                        self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    else:
                        time.sleep(0.2)
                    continue
                if frame.shape[1] != self.w or frame.shape[0] != self.h:
                    frame = cv2.resize(frame, (self.w, self.h))
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.q])
            if ok:
                n += 1
                self.seq += 1
                self.latest = (self.seq, jpg.tobytes())
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                nxt = time.monotonic()


class Sender:
    def __init__(self, cam, faults):
        self.cam = cam
        self.faults = set(faults)

    async def handle(self, reader, writer):
        peer = writer.get_extra_info("peername")
        print(f"video client connected: {peer}")
        t_conn = time.monotonic()
        last = 0
        sent = 0
        try:
            while True:
                await asyncio.sleep(0.005)
                latest = self.cam.latest
                if latest is None or latest[0] == last:
                    continue
                seq, jpeg = latest
                last = seq
                age = time.monotonic() - t_conn
                if "disconnect" in self.faults and age > 15:
                    print("fault: closing video connection")
                    break
                if "stall" in self.faults and (age % 20) > 15:
                    continue
                if "slowfps" in self.faults:
                    await asyncio.sleep(0.5)
                sent += 1
                payload = jpeg
                if "corrupt" in self.faults and sent % 20 == 0 and len(jpeg) > 800:
                    b = bytearray(jpeg)
                    for _ in range(300):
                        b[random.randrange(600, len(b))] ^= 0xFF
                    payload = bytes(b)
                if "garbage" in self.faults and sent % 15 == 0:
                    writer.write(os.urandom(random.randint(5, 300)))
                if "truncate" in self.faults and sent % 40 == 0:
                    print("fault: truncated frame")
                    writer.write(HEADER.pack(MAGIC, seq, len(payload)) + payload[:len(payload) // 2])
                    await writer.drain()
                    break
                writer.write(HEADER.pack(MAGIC, seq, len(payload)) + payload)
                await writer.drain()
        except (ConnectionError, asyncio.CancelledError):
            pass
        finally:
            writer.close()
            print(f"video client disconnected: {peer}")


async def main():
    ap = argparse.ArgumentParser(description="NEPTUNE video sender")
    ap.add_argument("--source", default="test",
                    help="'test', a webcam number (0), a video file or a stream URL")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5761)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--quality", type=int, default=70, help="JPEG quality 1-100")
    ap.add_argument("--fault", default="", help=",".join(sorted(FAULTS)))
    a = ap.parse_args()
    faults = [f.strip() for f in a.fault.split(",") if f.strip()]
    bad = set(faults) - FAULTS
    if bad:
        raise SystemExit(f"unknown fault(s): {', '.join(sorted(bad))}")

    cam = Camera(a.source, a.width, a.height, a.fps, a.quality)
    cam.start()
    srv = Sender(cam, faults)
    server = await asyncio.start_server(srv.handle, a.host, a.port)
    print(f"Video sender: source={a.source}  {a.width}x{a.height} @ {a.fps} fps  "
          f"listening on {a.host}:{a.port}" + (f"  faults: {', '.join(faults)}" if faults else ""))
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nstopped")
