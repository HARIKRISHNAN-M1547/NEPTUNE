"""
End-to-end test, no hardware:  fake "GUI" (raw TCP)  ->  pi/rov_bridge.py  ->  tools/fake_esp32.py
Checks what the ESP32 receives for each command, the failsafe, the power cap, ESP32 loss and
recovery, garbage on the serial line, and running without an ESP32.

Run from the repository root:   python tests/test_bridge_loopback.py      (needs pyserial)
"""
import json
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "common"))
from thruster_mixer import Mixer  # noqa: E402

PY = sys.executable


class Proc:
    def __init__(self, args):
        self.p = subprocess.Popen([PY] + args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.lines, self.out = [], []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for ln in self.p.stdout:
            ln = ln.rstrip()
            self.lines.append(ln)
            if ln.startswith("OUT "):
                self.out.append(json.loads(ln[4:]))

    def last(self):
        return self.out[-1] if self.out else None

    def close(self):
        if self.p.poll() is None:
            self.p.terminate()
        try:
            self.p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.p.kill()


def fake_esp32(port, faults=""):
    return Proc([str(ROOT / "tools" / "fake_esp32.py"), "--port", str(port)] + (["--fault", faults] if faults else []))


def bridge(port, esp_port=None, extra=()):
    args = [str(ROOT / "pi" / "rov_bridge.py"), "--host", "127.0.0.1", "--port", str(port)]
    if esp_port:
        args += ["--esp32-port", f"socket://127.0.0.1:{esp_port}"]
    return Proc(args + list(extra))


class Gui:
    """Stands in for the GUI: sends ctrl 10x per second, collects telemetry and events."""

    def __init__(self, port):
        for _ in range(60):
            try:
                self.s = socket.create_connection(("127.0.0.1", port), timeout=1)
                break
            except OSError:
                time.sleep(0.1)
        else:
            raise RuntimeError("bridge did not start")
        self.cmd, self.power, self.servo = "STOP", 0, 90
        self.sending = True
        self.seq = 0
        self.hello = None
        self.tel = None
        self.events = []
        self.running = True
        self.lock = threading.Lock()
        threading.Thread(target=self._tx, daemon=True).start()
        threading.Thread(target=self._rx, daemon=True).start()

    def _tx(self):
        while self.running:
            if self.sending:
                self.seq += 1
                msg = {"type": "ctrl", "seq": self.seq, "t": int(time.monotonic() * 1000),
                       "cmd": self.cmd, "power": self.power, "servo": self.servo}
                try:
                    self.s.sendall((json.dumps(msg) + "\n").encode())
                except OSError:
                    return
            time.sleep(0.1)

    def _rx(self):
        buf = b""
        while self.running:
            try:
                d = self.s.recv(4096)
            except (socket.timeout, OSError):
                continue
            if not d:
                return
            buf += d
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    m = json.loads(line)
                except ValueError:
                    continue
                with self.lock:
                    if m["type"] == "hello":
                        self.hello = m
                    elif m["type"] == "telemetry":
                        self.tel = m
                    elif m["type"] == "event":
                        self.events.append((m["level"], m["text"]))

    def say(self, cmd, power=0):
        self.cmd, self.power = cmd, power

    def has_event(self, word):
        with self.lock:
            return any(word.lower() in t.lower() for _, t in self.events)

    def close(self):
        self.running = False
        try:
            self.s.close()
        except OSError:
            pass


def wait_for(cond, timeout=5.0):
    t = time.monotonic()
    while time.monotonic() - t < timeout:
        try:
            if cond():
                return True
        except (TypeError, KeyError, IndexError):
            pass
        time.sleep(0.05)
    return False


def close_all(*things):
    for t in things:
        t.close()


# ---------------------------------------------------------------------------
def test_commands_reach_the_thrusters_through_the_mixer():
    esp, br = fake_esp32(5781), bridge(5780, 5781)
    gui = Gui(5780)
    try:
        assert wait_for(lambda: gui.tel and "depth" in gui.tel["data"]), "no depth in telemetry"
        assert gui.hello["name"] == "neptune-pi-bridge"
        mixer = Mixer()
        for cmd in ["FORWARD", "SWAY_RIGHT", "RIGHT", "LEFT", "ROLL_RIGHT", "PITCH_UP", "ASCEND", "DESCEND"]:
            gui.say(cmd, 60)
            want = [round(v * 10) for v in (mixer.outputs(cmd, 60)[f"t{i}"] for i in range(1, 9))]
            ok = wait_for(lambda: esp.last() and esp.last()["armed"] and
                          all(abs(a - b) <= 1 for a, b in zip(esp.last()["t"], want)), 4.0)
            assert ok, f"{cmd}: ESP32 got {esp.last()}, expected {want}"
            tel = gui.tel["data"]["thrusters"]
            assert wait_for(lambda: all(abs(gui.tel["data"]["thrusters"][f"t{i + 1}"] - want[i] / 10) < 0.2 for i in range(8))), cmd
        gui.say("STOP", 0)
        assert wait_for(lambda: esp.last()["t"] == [0] * 8)
        d = gui.tel["data"]
        assert {"depth", "water", "thrusters", "status"} <= set(d)
        assert abs(d["depth"]["depth_m"] - 2.5) < 0.3, d["depth"]
        assert 0 < d["water"]["ph"] < 14 and d["water"]["raw"]["ph"] > 0 and d["water"]["temp_c"] > 20
        assert d["status"]["failsafe"] is False
        assert gui.tel["echo"]["seq"] <= gui.seq and gui.tel["echo"]["seq"] > 0
        assert gui.has_event("UNCALIBRATED")
    finally:
        close_all(gui, br, esp)


def test_failsafe_stops_everything_and_recovers():
    esp, br = fake_esp32(5783), bridge(5782, 5783)
    gui = Gui(5782)
    try:
        gui.say("FORWARD", 50)
        assert wait_for(lambda: esp.last() and esp.last()["t"][:4] == [500] * 4)
        gui.sending = False                                            # the GUI freezes / the cable breaks
        assert wait_for(lambda: esp.last()["t"] == [0] * 8 and not esp.last()["armed"], 3.0), esp.last()
        assert wait_for(lambda: gui.has_event("FAILSAFE"), 2.0)
        assert wait_for(lambda: gui.tel["data"]["status"]["failsafe"] is True, 2.0)
        gui.sending = True                                             # back
        assert wait_for(lambda: esp.last()["t"][:4] == [500] * 4 and esp.last()["armed"], 3.0)
        assert wait_for(lambda: gui.has_event("restored"), 2.0)
        assert gui.tel["data"]["status"]["failsafe"] is False
    finally:
        close_all(gui, br, esp)


def test_unknown_command_means_stop():
    esp, br = fake_esp32(5785), bridge(5784, 5785)
    gui = Gui(5784)
    try:
        gui.say("FORWARD", 50)
        assert wait_for(lambda: esp.last() and esp.last()["t"][0] == 500)
        gui.say("DO_A_BARREL_ROLL", 100)
        assert wait_for(lambda: esp.last()["t"] == [0] * 8, 3.0)
        assert wait_for(lambda: gui.has_event("Unknown command"), 2.0)
    finally:
        close_all(gui, br, esp)


def test_max_output_caps_every_thruster():
    esp, br = fake_esp32(5787), bridge(5786, 5787, ["--max-output", "20"])
    gui = Gui(5786)
    try:
        gui.say("FORWARD", 100)
        assert wait_for(lambda: esp.last() and esp.last()["t"][:4] == [200] * 4), esp.last()
        gui.say("ASCEND", 100)
        assert wait_for(lambda: esp.last()["t"][4:] == [200] * 4), esp.last()
        assert max(abs(v) for o in esp.out for v in o["t"]) <= 200
    finally:
        close_all(gui, br, esp)


def test_esp32_loss_is_reported_and_recovery_works():
    esp, br = fake_esp32(5789), bridge(5788, 5789)
    gui = Gui(5788)
    try:
        assert wait_for(lambda: gui.tel and "depth" in gui.tel["data"])
        time.sleep(1.5)                                                # let the bridge see it healthy first
        esp.close()                                                    # the ESP32 dies
        assert wait_for(lambda: gui.has_event("not answering"), 6.0)
        assert wait_for(lambda: "depth" not in gui.tel["data"] and "water" not in gui.tel["data"], 3.0)
        assert "thrusters" in gui.tel["data"]                          # the bridge itself keeps running
        esp = fake_esp32(5789)                                         # and comes back
        assert wait_for(lambda: "depth" in gui.tel["data"], 10.0)
        assert gui.has_event("connected and answering")
        gui.say("FORWARD", 40)
        assert wait_for(lambda: esp.last() and esp.last()["t"][:4] == [400] * 4, 4.0)
    finally:
        close_all(gui, br, esp)


def test_garbage_on_the_serial_line_is_survived():
    esp, br = fake_esp32(5791, "garbage"), bridge(5790, 5791)
    gui = Gui(5790)
    try:
        gui.say("SWAY_RIGHT", 50)
        want = [round(v * 10) for v in (Mixer().outputs("SWAY_RIGHT", 50)[f"t{i}"] for i in range(1, 9))]
        assert wait_for(lambda: esp.last() and all(abs(a - b) <= 1 for a, b in zip(esp.last()["t"], want)), 5.0)
        time.sleep(3)
        assert "depth" in gui.tel["data"] and esp.last()["armed"]
    finally:
        close_all(gui, br, esp)


def test_ads_fault_hides_analog_values_but_keeps_temperature():
    esp, br = fake_esp32(5793, "adsfault"), bridge(5792, 5793)
    gui = Gui(5792)
    try:
        assert wait_for(lambda: gui.tel and "depth" in gui.tel["data"])           # healthy for the first 8 s
        assert wait_for(lambda: gui.has_event("ADS1115"), 14.0)
        assert wait_for(lambda: "depth" not in gui.tel["data"], 3.0)
        assert "temp_c" in gui.tel["data"].get("water", {}) and "ph" not in gui.tel["data"]["water"]
    finally:
        close_all(gui, br, esp)


def test_bridge_without_esp32_runs_and_warns():
    br = bridge(5794)
    gui = Gui(5794)
    try:
        assert wait_for(lambda: gui.tel and "thrusters" in gui.tel["data"])
        assert "depth" not in gui.tel["data"]
        assert gui.has_event("WITHOUT an ESP32")
    finally:
        close_all(gui, br)


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    failed = 0
    for t in tests:
        t0 = time.monotonic()
        try:
            t()
            print(f"ok   {t.__name__}  ({time.monotonic() - t0:.1f} s)")
        except AssertionError as e:
            failed += 1
            print(f"FAIL {t.__name__}: {e}")
    print(f"\n{len(tests) - failed} of {len(tests)} tests passed")
    sys.exit(1 if failed else 0)
