"""
imu_wit.py - reader for the WIT-Motion JY901S IMU (WIT standard serial protocol).

!! The frame layout and scale factors below are written from the WIT protocol as I know it.
!! CHECK THEM against the JY901S datasheet / WitMotion manual before trusting the numbers.

Frame: 11 bytes   0x55, type, d0 d1 d2 d3 d4 d5 d6 d7, checksum
  checksum = (sum of the first 10 bytes) & 0xFF
  type 0x51 acceleration  ax ay az   int16 little endian, g   = raw / 32768 * 16 ; then temperature raw / 100 degC
  type 0x52 angular rate  gx gy gz   int16, deg/s             = raw / 32768 * 2000
  type 0x53 angle         roll pitch yaw  int16, deg          = raw / 32768 * 180
Default baud rate is 9600 (some units ship at 115200) - set with --imu-baud.
The sensor axes must be mapped to the vehicle axes (x forward, y right, z down) to match how
the module is mounted; that mapping is NOT done here (apply it where the IMU data is used).
"""
import struct
import threading
import time

FRAME = 11
HEADER = 0x55


class WitParser:
    """Feed bytes; get back dict updates. Resynchronises after garbage."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data: bytes):
        self.buf += data
        updates = []
        while True:
            i = self.buf.find(bytes([HEADER]))
            if i < 0:
                self.buf.clear()
                break
            if i > 0:
                del self.buf[:i]
                self.bad += 1
            if len(self.buf) < FRAME:
                break
            frame = bytes(self.buf[:FRAME])
            if (sum(frame[:10]) & 0xFF) != frame[10]:
                del self.buf[:1]                       # false header: look for the next 0x55
                self.bad += 1
                continue
            del self.buf[:FRAME]
            u = self._decode(frame)
            if u:
                updates.append(u)
        return updates

    @staticmethod
    def _decode(f):
        kind = f[1]
        a, b, c, d = struct.unpack("<hhhh", f[2:10])
        if kind == 0x51:
            return {"ax": a / 32768 * 16, "ay": b / 32768 * 16, "az": c / 32768 * 16}
        if kind == 0x52:
            return {"gx": a / 32768 * 2000, "gy": b / 32768 * 2000, "gz": c / 32768 * 2000}
        if kind == 0x53:
            return {"roll": a / 32768 * 180, "pitch": b / 32768 * 180, "yaw": c / 32768 * 180}
        return None


def make_frame(kind: int, a: int, b: int, c: int, d: int = 0) -> bytes:
    """Builds a frame (used by tests and by a fake IMU)."""
    body = bytes([HEADER, kind]) + struct.pack("<hhhh", a, b, c, d)
    return body + bytes([sum(body) & 0xFF])


class ImuReader(threading.Thread):
    """Reads the IMU port in a thread; get() returns the newest values (or None if stale)."""

    def __init__(self, port, baud=9600, max_age=1.0):
        super().__init__(daemon=True)
        self.port, self.baud, self.max_age = port, baud, max_age
        self.parser = WitParser()
        self._lock = threading.Lock()
        self._values, self._t = {}, 0.0
        self.running = True
        self.last_error = ""

    def get(self):
        with self._lock:
            if time.monotonic() - self._t > self.max_age or not self._values:
                return None
            return dict(self._values)

    def run(self):
        import serial
        while self.running:
            try:
                ser = serial.serial_for_url(self.port, baudrate=self.baud, timeout=0.2)
            except (serial.SerialException, OSError) as e:
                self.last_error = str(e)
                time.sleep(2)
                continue
            try:
                while self.running:
                    data = ser.read(128)
                    if data:
                        for u in self.parser.feed(data):
                            with self._lock:
                                self._values.update(u)
                                self._t = time.monotonic()
            except (serial.SerialException, OSError) as e:
                self.last_error = str(e)
            finally:
                ser.close()
            time.sleep(1)

    def stop(self):
        self.running = False
