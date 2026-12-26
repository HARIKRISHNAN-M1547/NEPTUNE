"""
esp32_link.py - the Raspberry Pi's serial link to the ESP32-S3 (protocol: common/esp32_protocol.py).

  - runs in its own thread, sends the newest command 20 times per second (even when idle),
  - parses TEL / EVT / BOOT / PONG, ignores damaged lines (counted in bad_lines),
  - reconnects by itself when the port disappears (USB unplugged, ESP32 reset),
  - port can be a real port ("/dev/ttyACM0", "COM5") or a pyserial URL such as
    "socket://127.0.0.1:5770" (used with tools/fake_esp32.py, works on Windows too).
"""
import sys
import threading
import time
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))
import esp32_protocol as P  # noqa: E402

try:
    import serial
except ImportError:
    serial = None


class Esp32Link(threading.Thread):
    CMD_HZ = 20
    TEL_TIMEOUT_S = 1.0

    def __init__(self, port: str, baud: int = 115200):
        super().__init__(daemon=True)
        if serial is None:
            raise SystemExit("pyserial is missing:  pip install pyserial")
        self.port, self.baud = port, baud
        self._lock = threading.Lock()
        self._cmd = ([0] * P.N_THRUSTERS, 90, False)
        self._tel = None
        self._events = deque(maxlen=100)
        self.running = True
        self.send_enabled = True            # tests set this False to simulate a silent Pi
        self.connected = False
        self.last_tel_t = 0.0
        self.tel_count = 0
        self.bad_lines = 0
        self.cmd_seq = 0
        self.boot_info = None
        self.last_error = ""

    # ---- API used by the bridge ------------------------------------------
    def set_command(self, permille, servo=90, arm=False):
        with self._lock:
            self._cmd = (list(permille), int(servo), bool(arm))

    def get_telemetry(self):
        with self._lock:
            return dict(self._tel) if self._tel else None

    def esp_ok(self) -> bool:
        return self.connected and (time.monotonic() - self.last_tel_t) < self.TEL_TIMEOUT_S

    def pop_events(self):
        with self._lock:
            ev = list(self._events)
            self._events.clear()
        return ev

    def stop(self):
        self.running = False
        self.join(timeout=3)

    # ---- thread -------------------------------------------------------------
    def _event(self, level, text):
        with self._lock:
            self._events.append((level, text))

    def _handle_line(self, raw: bytes):
        try:
            f = P.decode(raw)
            kind = f[0]
            if kind == "TEL":
                t = P.parse_tel(f)
                with self._lock:
                    self._tel = t
                self.last_tel_t = time.monotonic()
                self.tel_count += 1
            elif kind == "BOOT" and len(f) == 3:
                self.boot_info = {"firmware": f[1], "protocol": f[2]}
                self._event("info", f"ESP32 booted: firmware {f[1]}, protocol {f[2]}")
                if f[2] != P.PROTOCOL_VERSION:
                    self._event("alert", f"ESP32 protocol {f[2]} differs from the Pi's {P.PROTOCOL_VERSION}")
            elif kind == "EVT" and len(f) == 3:
                level = "alert" if f[1].upper().startswith(("ERR", "FAULT")) else "warn"
                self._event(level, f"ESP32 {f[1]}: {f[2]}")
            elif kind == "PONG":
                pass
            else:
                self.bad_lines += 1
        except P.ProtocolError:
            self.bad_lines += 1

    def _session(self, ser):
        period = 1.0 / self.CMD_HZ
        next_send = time.monotonic()
        buf = bytearray()
        while self.running:
            now = time.monotonic()
            if now >= next_send:
                next_send += period
                if next_send < now:
                    next_send = now + period
                if self.send_enabled:
                    with self._lock:
                        permille, servo, arm = self._cmd
                    self.cmd_seq = (self.cmd_seq + 1) & 0xFFFF
                    ser.write(P.build_cmd(self.cmd_seq, arm, permille, servo))
            data = ser.read(256)
            if data:
                buf += data
                while True:
                    i = buf.find(b"\n")
                    if i < 0:
                        break
                    line = bytes(buf[:i + 1])
                    del buf[:i + 1]
                    self._handle_line(line)
                if len(buf) > 400:                        # no newline for a long time: garbage
                    buf.clear()
                    self.bad_lines += 1

    def run(self):
        while self.running:
            try:
                ser = serial.serial_for_url(self.port, baudrate=self.baud, timeout=0.01, write_timeout=0.5)
            except (serial.SerialException, OSError, ValueError) as e:
                msg = f"cannot open {self.port}: {e}"
                if msg != self.last_error:
                    self.last_error = msg
                    self._event("alert", "ESP32 link: " + msg[:120])
                self.connected = False
                for _ in range(20):
                    if not self.running:
                        return
                    time.sleep(0.1)
                continue
            self.connected = True
            if self.last_error:
                self._event("info", f"ESP32 link: {self.port} opened")
            self.last_error = ""
            try:
                self._session(ser)
            except (serial.SerialException, OSError) as e:
                msg = f"lost {self.port}: {e}"
                if msg != self.last_error:
                    self.last_error = msg
                    self._event("alert", "ESP32 link: " + msg[:120])
            finally:
                self.connected = False
                try:
                    if self.running is False and ser.is_open:       # leaving: leave the thrusters at zero
                        for _ in range(3):
                            ser.write(P.build_cmd(self.cmd_seq, False, [0] * P.N_THRUSTERS, 90))
                    ser.close()
                except (serial.SerialException, OSError):
                    pass
            for _ in range(10):
                if not self.running:
                    return
                time.sleep(0.1)
