"""
Loopback test: pi/esp32_link.py  <->  tools/fake_esp32.py  over a socket:// "serial port".
Run from the repo root:   python tests/test_esp32_link.py      (needs: pip install pyserial)
"""
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "pi"))
sys.path.insert(0, str(ROOT / "common"))
from esp32_link import Esp32Link  # noqa: E402


class Fake:
    """Runs tools/fake_esp32.py and collects its OUT lines."""

    def __init__(self, port, faults=""):
        cmd = [sys.executable, str(ROOT / "tools" / "fake_esp32.py"), "--port", str(port)]
        if faults:
            cmd += ["--fault", faults]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.out = []
        self.lines = []
        threading.Thread(target=self._read, daemon=True).start()
        time.sleep(0.8)

    def _read(self):
        for line in self.proc.stdout:
            self.lines.append(line.strip())
            if line.startswith("OUT "):
                self.out.append(json.loads(line[4:]))

    def last(self):
        return self.out[-1] if self.out else None

    def close(self):
        self.proc.terminate()
        self.proc.wait()


def wait_for(cond, timeout=4.0):
    t = time.monotonic()
    while time.monotonic() - t < timeout:
        if cond():
            return True
        time.sleep(0.05)
    return False


def test_commands_telemetry_and_failsafe():
    fake = Fake(5771)
    link = Esp32Link("socket://127.0.0.1:5771")
    link.start()
    try:
        assert wait_for(lambda: link.esp_ok()), "no telemetry from the ESP32"
        assert link.boot_info and link.boot_info["protocol"] == "1"
        tel = link.get_telemetry()
        assert len(tel["adc"]) == 4 and tel["temp_c"] is not None

        link.set_command([500, 500, 500, 500, 0, 0, 0, 0], 120, arm=False)         # disarmed: must stay zero
        time.sleep(0.5)
        assert fake.last() is None or all(v == 0 for v in fake.last()["t"])

        link.set_command([500, 500, 500, 500, 0, 0, 0, 0], 120, arm=True)
        assert wait_for(lambda: fake.last() and fake.last()["t"][:4] == [500] * 4), fake.last()
        assert fake.last()["servo"] == 120 and fake.last()["armed"]

        link.send_enabled = False                                                   # the Pi goes silent
        assert wait_for(lambda: fake.last() and fake.last()["watchdog"] and fake.last()["t"] == [0] * 8, 2.0), fake.last()
        link.send_enabled = True                                                    # and comes back
        assert wait_for(lambda: fake.last() and not fake.last()["watchdog"] and fake.last()["t"][0] == 500)

        link.set_command([0] * 8, 90, arm=False)                                    # disarm: instant zero
        assert wait_for(lambda: fake.last()["t"] == [0] * 8)
    finally:
        link.stop()
        fake.close()


def test_garbage_does_not_break_the_link():
    fake = Fake(5772, "garbage")
    link = Esp32Link("socket://127.0.0.1:5772")
    link.start()
    try:
        assert wait_for(lambda: link.esp_ok())
        time.sleep(3.0)
        assert link.bad_lines > 0 and link.esp_ok() and link.tel_count > 15
        link.set_command([0, 0, 0, 0, 300, 300, 300, 300], 90, arm=True)
        assert wait_for(lambda: fake.last() and fake.last()["t"][4:] == [300] * 4)
    finally:
        link.stop()
        fake.close()


def test_silent_esp32_is_detected_and_recovers():
    fake = Fake(5773, "silent")
    link = Esp32Link("socket://127.0.0.1:5773")
    link.start()
    try:
        assert wait_for(lambda: link.esp_ok())
        assert wait_for(lambda: not link.esp_ok(), 20.0), "silence was not noticed"      # silent from age 15 s
        assert wait_for(lambda: link.esp_ok(), 8.0), "did not recover"
    finally:
        link.stop()
        fake.close()


def test_missing_port_is_reported_and_link_connects_when_it_appears():
    link = Esp32Link("socket://127.0.0.1:5774")
    link.start()
    try:
        assert wait_for(lambda: any("cannot open" in t for _, t in link.pop_events()), 3.0)
        assert not link.esp_ok()
        fake = Fake(5774)
        try:
            assert wait_for(lambda: link.esp_ok(), 8.0), "did not connect once the port appeared"
        finally:
            fake.close()
    finally:
        link.stop()


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t0 = time.monotonic()
        t()
        print(f"ok   {t.__name__}  ({time.monotonic() - t0:.1f} s)")
    print(f"\n{len(tests)} tests passed")
