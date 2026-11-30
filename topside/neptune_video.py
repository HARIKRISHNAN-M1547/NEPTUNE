"""
neptune_video.py - receives camera frames from the ROV.

The sender is tools/video_sender.py today and the Raspberry Pi program later.
Protocol (TCP, port 5761 by default) - see INTERFACE.md section 9:

    frame = 12-byte header + JPEG bytes
    header = b"NEPV" + seq (uint32, big endian) + length (uint32, big endian)

Design rules:
  - Runs in its own thread, so a slow or broken video link can never freeze the
    GUI or delay the control messages (those use a different connection).
  - Only the NEWEST frame is kept. If the GUI is busy, older frames are dropped
    instead of piling up, so the picture never falls behind.
  - Bad data never crashes anything: wrong magic bytes make the receiver search
    for the next frame start, impossible lengths and undecodable JPEGs are
    counted and skipped.
  - Reconnects by itself every 2 s.
"""

import socket
import struct
import threading
import time

from PyQt6.QtCore import QThread, pyqtSignal
from PyQt6.QtGui import QImage

MAGIC = b"NEPV"
HEADER = struct.Struct(">4sII")
MAX_FRAME = 4_000_000          # bytes; larger "frames" are treated as garbage
NO_DATA_TIMEOUT_S = 8.0        # silent for this long -> reconnect


class VideoLink(QThread):
    frame_available = pyqtSignal()                 # a new frame is waiting: call take_frame()
    state_changed = pyqtSignal(bool)               # connected / disconnected
    stats = pyqtSignal(float, float, int, int)     # fps, kbit/s, dropped, bad
    message = pyqtSignal(str)                      # problems worth showing to the operator

    def __init__(self, host: str, port: int, parent=None):
        super().__init__(parent)
        self.host, self.port = host, port
        self._running = True
        self._lock = threading.Lock()
        self._latest = None
        self._notified = False

    # ---- called from the GUI thread -------------------------------------
    def take_frame(self):
        """Return the newest frame (QImage) or None, and allow the next signal."""
        with self._lock:
            img, self._latest, self._notified = self._latest, None, False
        return img

    def stop(self):
        self._running = False
        self.wait(3000)

    # ---- thread ---------------------------------------------------------
    def _pause(self, seconds: float):
        for _ in range(int(seconds * 10)):
            if not self._running:
                return
            self.msleep(100)

    def run(self):
        last_msg = ""
        while self._running:
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2)
            except OSError as e:
                msg = f"Video: cannot connect to {self.host}:{self.port} ({e.__class__.__name__})"
                if msg != last_msg:
                    last_msg = msg
                    self.message.emit(msg)
                self._pause(2)
                continue
            last_msg = ""
            sock.settimeout(1.0)
            self.state_changed.emit(True)
            try:
                self._read_loop(sock)
            except OSError as e:
                msg = f"Video: {e}"
                if msg != last_msg:
                    last_msg = msg
                    self.message.emit(msg)
            finally:
                try:
                    sock.close()
                except OSError:
                    pass
                self.state_changed.emit(False)
            self._pause(2)

    def _publish(self, img: QImage):
        with self._lock:
            self._latest = img
            first = not self._notified
            self._notified = True
        if first:
            self.frame_available.emit()

    def _read_loop(self, sock):
        buf = bytearray()
        last_data = time.monotonic()
        t0 = time.monotonic()
        last_seq = None
        frames = nbytes = 0
        dropped = bad = 0

        while self._running:
            try:
                data = sock.recv(65536)
            except socket.timeout:
                data = None
            now = time.monotonic()

            if data is None:
                if now - last_data > NO_DATA_TIMEOUT_S:
                    raise OSError(f"no data for {NO_DATA_TIMEOUT_S:.0f} s")
            elif data == b"":
                raise OSError("connection closed by sender")
            else:
                last_data = now
                nbytes += len(data)
                buf += data
                while True:
                    if len(buf) < HEADER.size:
                        break
                    if bytes(buf[:4]) != MAGIC:           # lost sync: find the next frame
                        bad += 1
                        i = buf.find(MAGIC, 1)
                        if i < 0:
                            del buf[:-3]                  # keep a possible partial magic
                            break
                        del buf[:i]
                        continue
                    _, seq, length = HEADER.unpack_from(buf)
                    if length == 0 or length > MAX_FRAME:
                        bad += 1
                        del buf[:4]
                        continue
                    if len(buf) < HEADER.size + length:
                        break                              # wait for the rest of the frame
                    payload = bytes(buf[HEADER.size:HEADER.size + length])
                    del buf[:HEADER.size + length]
                    img = QImage()
                    if not img.loadFromData(payload, "JPEG") or img.isNull():
                        bad += 1
                        continue
                    if last_seq is not None and seq > last_seq + 1:
                        dropped += seq - last_seq - 1
                    last_seq = seq
                    frames += 1
                    self._publish(img)

            if now - t0 >= 1.0:
                dt = now - t0
                self.stats.emit(frames / dt, nbytes * 8 / 1000 / dt, dropped, bad)
                frames = nbytes = 0
                t0 = now
