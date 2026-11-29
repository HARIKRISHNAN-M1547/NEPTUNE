"""
neptune_link.py - TCP link between the NEPTUNE GUI and the ROV
(or fake_rov_server.py while the hardware does not exist yet).

Protocol: newline-delimited JSON over one TCP connection. See INTERFACE.md.

  GUI -> ROV : {"type":"ctrl", "seq":N, "t":ms, "cmd":"FORWARD", "power":45, "servo":90}
               sent 10 times per second, and immediately when something changes.
               The ROV stops on its own if these stop arriving (failsafe).
  ROV -> GUI : hello, telemetry, detections, event messages.

Everything received is validated here. Garbage, wrong types, NaN/inf and
impossible values are dropped, so a bad packet can never crash the GUI.
"""

import json
import math
import re
import time

from PyQt6.QtCore import QObject, QTimer, pyqtSignal
from PyQt6.QtNetwork import QAbstractSocket, QTcpSocket

# --------------------------------------------------------------------------
# Validation
# --------------------------------------------------------------------------
# (min, max) plausible values. Anything outside is dropped.
TELEMETRY_SPEC = {
    "imu": {
        "roll": (-180, 180), "pitch": (-180, 180), "yaw": (-720, 720),
        "ax": (-20, 20), "ay": (-20, 20), "az": (-20, 20),
        "gx": (-2500, 2500), "gy": (-2500, 2500), "gz": (-2500, 2500),
    },
    "depth": {"depth_m": (-2, 60), "pressure_kpa": (-50, 1000), "volts": (0, 6)},
    "range": {"left_m": (0, 10), "right_m": (0, 10)},
    "water": {"ph": (0, 14), "tds_ppm": (0, 5000),
              "turbidity_ntu": (0, 5000), "temp_c": (-5, 80)},
    "battery": {"v": (0, 60)},
    "slam": {"x": (-1e4, 1e4), "y": (-1e4, 1e4), "z": (-1e4, 1e4)},
}
RAW_RANGE = (-32768, 65535)          # ADS1115 raw counts
RAW_KEYS = ("ph", "tds", "turb")
THRUSTER_KEY = re.compile(r"^t([1-9]|1[0-2])$")
SLAM_STATES = {"INIT", "TRACKING", "LOST", "OFF"}
EVENT_LEVELS = {"info", "warn", "alert", "cmd", "det"}


def _num(v, lo, hi):
    """Return float(v) if v is a finite number inside [lo, hi], else None."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    f = float(v)
    if math.isnan(f) or math.isinf(f) or f < lo or f > hi:
        return None
    return f


def sanitize_telemetry(data):
    """Return (clean_packet, number_of_rejected_values)."""
    clean, rejected = {}, 0
    if not isinstance(data, dict):
        return clean, 1

    for group, spec in TELEMETRY_SPEC.items():
        g = data.get(group)
        if g is None:
            continue
        if not isinstance(g, dict):
            rejected += 1
            continue
        out = {}
        for key, (lo, hi) in spec.items():
            if key in g:
                f = _num(g[key], lo, hi)
                if f is None:
                    rejected += 1
                else:
                    out[key] = f
        if group == "water" and isinstance(g.get("raw"), dict):
            raw = {}
            for k in RAW_KEYS:
                if k in g["raw"]:
                    f = _num(g["raw"][k], *RAW_RANGE)
                    if f is None:
                        rejected += 1
                    else:
                        raw[k] = int(f)
            if raw:
                out["raw"] = raw
        if group == "slam" and "state" in g:
            if isinstance(g["state"], str) and g["state"] in SLAM_STATES:
                out["state"] = g["state"]
            else:
                rejected += 1
        if out:
            clean[group] = out

    thr = data.get("thrusters")
    if isinstance(thr, dict):
        out = {}
        for k, v in thr.items():
            if isinstance(k, str) and THRUSTER_KEY.match(k):
                f = _num(v, -100, 100)
                if f is None:
                    rejected += 1
                else:
                    out[k] = f
        if out:
            clean["thrusters"] = out
    elif thr is not None:
        rejected += 1

    status = data.get("status")
    if isinstance(status, dict) and isinstance(status.get("failsafe"), bool):
        clean["status"] = {"failsafe": status["failsafe"]}

    return clean, rejected


def sanitize_detections(dets):
    """Return a clean list of {"cls","conf","box"} dicts (max 50)."""
    out = []
    if not isinstance(dets, list):
        return out
    for d in dets[:50]:
        if not isinstance(d, dict):
            continue
        cls = d.get("cls")
        conf = _num(d.get("conf"), 0, 1)
        box = d.get("box")
        if not isinstance(cls, str) or conf is None:
            continue
        if not isinstance(box, (list, tuple)) or len(box) != 4:
            continue
        b = [_num(v, -0.1, 1.1) for v in box]
        if None in b or b[2] <= b[0] or b[3] <= b[1]:
            continue
        out.append({"cls": cls[:32], "conf": conf, "box": tuple(b)})
    return out


# --------------------------------------------------------------------------
# The link
# --------------------------------------------------------------------------
class RovLink(QObject):
    telemetry = pyqtSignal(dict)       # cleaned telemetry packet
    detections = pyqtSignal(list)      # cleaned detections
    rov_event = pyqtSignal(str, str)   # level, text  (NOT named 'event': clashes with QObject.event)
    state_changed = pyqtSignal(bool)   # TCP connected / disconnected
    rtt = pyqtSignal(float)            # round-trip time, ms

    CTRL_PERIOD_MS = 100
    RECONNECT_MS = 2000
    MAX_BUFFER = 1_000_000

    def __init__(self, host: str, port: int, setpoint_provider, parent=None):
        """setpoint_provider() must return {"cmd": str, "power": int, "servo": int}."""
        super().__init__(parent)
        self.host, self.port = host, port
        self._provider = setpoint_provider
        self._want = False
        self._seq = 0
        self._buf = bytearray()
        self._last_echo_seq = None
        self._last_err = ""
        self._last_err_t = 0.0
        self._bad = 0
        self._rejected = 0
        self._last_report = time.monotonic()

        self._sock = QTcpSocket(self)
        self._sock.connected.connect(self._on_connected)
        self._sock.disconnected.connect(self._on_disconnected)
        self._sock.readyRead.connect(self._on_ready)
        self._sock.errorOccurred.connect(self._on_error)

        self._ctrl_timer = QTimer(self)
        self._ctrl_timer.timeout.connect(self.send_now)
        self._reconnect = QTimer(self)
        self._reconnect.setSingleShot(True)
        self._reconnect.timeout.connect(self._try_connect)

    # ---- public -----------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._sock.state() == QAbstractSocket.SocketState.ConnectedState

    def start(self):
        self._want = True
        self._ctrl_timer.start(self.CTRL_PERIOD_MS)
        self._try_connect()

    def stop(self):
        """Send a final STOP, then close. Call when the GUI exits."""
        self._want = False
        self._reconnect.stop()
        self._ctrl_timer.stop()
        if self.connected:
            self._write({"type": "ctrl", "seq": self._next_seq(), "t": self._now_ms(),
                         "cmd": "STOP", "power": 0, "servo": 90})
            self._sock.flush()
            self._sock.waitForBytesWritten(200)
            self._sock.disconnectFromHost()
        else:
            self._sock.abort()

    def send_now(self):
        """Send the current setpoint (called every 100 ms and on any change)."""
        if not self.connected:
            return
        try:
            sp = self._provider()
            cmd = str(sp.get("cmd", "STOP"))
            power = max(0, min(100, int(sp.get("power", 0))))
            servo = max(0, min(180, int(sp.get("servo", 90))))
        except Exception:
            cmd, power, servo = "STOP", 0, 90
        self._write({"type": "ctrl", "seq": self._next_seq(), "t": self._now_ms(),
                     "cmd": cmd, "power": power, "servo": servo})

    # ---- helpers ----------------------------------------------------------
    @staticmethod
    def _now_ms() -> int:
        return int(time.monotonic() * 1000)

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def _write(self, obj: dict):
        self._sock.write((json.dumps(obj) + "\n").encode("utf-8"))

    def _try_connect(self):
        if self._want and self._sock.state() == QAbstractSocket.SocketState.UnconnectedState:
            self._sock.connectToHost(self.host, self.port)

    def _schedule_reconnect(self):
        if self._want and not self._reconnect.isActive():
            self._reconnect.start(self.RECONNECT_MS)

    # ---- socket events ----------------------------------------------------
    def _on_connected(self):
        self._sock.setSocketOption(QAbstractSocket.SocketOption.LowDelayOption, 1)
        self._buf.clear()
        self._last_echo_seq = None
        self.state_changed.emit(True)
        self.send_now()

    def _on_disconnected(self):
        self._buf.clear()
        self.state_changed.emit(False)
        self._schedule_reconnect()

    def _on_error(self, _err):
        msg = self._sock.errorString()
        now = time.monotonic()
        if msg != self._last_err or now - self._last_err_t > 30:
            self._last_err, self._last_err_t = msg, now
            self.rov_event.emit("warn", f"ROV link: {msg}")
        self._schedule_reconnect()

    def _on_ready(self):
        self._buf += self._sock.readAll().data()
        if len(self._buf) > self.MAX_BUFFER and b"\n" not in self._buf:
            self._buf.clear()
            self._bad += 1
        while True:
            i = self._buf.find(b"\n")
            if i < 0:
                break
            line = bytes(self._buf[:i])
            del self._buf[:i + 1]
            if line.strip():
                self._handle_line(line)
        self._maybe_report()

    # ---- message handling -------------------------------------------------
    def _handle_line(self, line: bytes):
        try:
            msg = json.loads(line.decode("utf-8"))
            if not isinstance(msg, dict):
                raise ValueError("not an object")
            kind = msg.get("type")
            if kind == "telemetry":
                clean, rej = sanitize_telemetry(msg.get("data"))
                self._rejected += rej
                if clean:
                    self.telemetry.emit(clean)
                self._handle_echo(msg.get("echo"))
            elif kind == "detections":
                self.detections.emit(sanitize_detections(msg.get("dets")))
            elif kind == "event":
                level = msg.get("level")
                level = level if level in EVENT_LEVELS else "info"
                self.rov_event.emit(level, str(msg.get("text", ""))[:200])
            elif kind == "hello":
                name = str(msg.get("name", "ROV"))[:40]
                self.rov_event.emit("info", f"Connected to {name} (protocol v{msg.get('v', '?')})")
            else:
                self._bad += 1
        except Exception:
            self._bad += 1

    def _handle_echo(self, echo):
        if not isinstance(echo, dict):
            return
        seq, t = echo.get("seq"), _num(echo.get("t"), 0, 1e12)
        if t is None or seq == self._last_echo_seq:
            return
        self._last_echo_seq = seq
        ms = self._now_ms() - t
        if 0 <= ms < 10000:
            self.rtt.emit(float(ms))

    def _maybe_report(self):
        now = time.monotonic()
        if (self._bad or self._rejected) and now - self._last_report > 10:
            self.rov_event.emit("warn", f"Ignored {self._bad} malformed message(s) and "
                                    f"{self._rejected} invalid value(s) from ROV")
            self._bad = self._rejected = 0
            self._last_report = now
