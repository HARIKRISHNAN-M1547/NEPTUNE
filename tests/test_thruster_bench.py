"""
Tests for pi/thruster_bench.py against the fake ESP32 (nothing real is spun).
Run from the repository root:   python tests/test_thruster_bench.py
"""
import json
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PY = sys.executable
BENCH = str(ROOT / "pi" / "thruster_bench.py")


def run_bench(port, extra, stdin_text=""):
    return subprocess.run([PY, BENCH, "--port", f"socket://127.0.0.1:{port}"] + extra,
                          input=stdin_text, capture_output=True, text=True, timeout=40)


def start_fake(port):
    p = subprocess.Popen([PY, str(ROOT / "tools" / "fake_esp32.py"), "--port", str(port)],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    out = []
    threading.Thread(target=lambda: [out.append(json.loads(l[4:])) for l in p.stdout if l.startswith("OUT ")], daemon=True).start()
    time.sleep(0.8)
    return p, out


def test_refuses_without_confirmation_and_over_the_limit():
    r = run_bench(5795, ["--thruster", "3", "--percent", "15", "--seconds", "1"], stdin_text="\n")
    assert r.returncode != 0 and "Not confirmed" in (r.stdout + r.stderr)
    r = run_bench(5795, ["--thruster", "3", "--percent", "40", "--confirm", "PROPELLERS REMOVED"])
    assert r.returncode != 0 and "30 %" in (r.stdout + r.stderr)
    r = run_bench(5795, ["--thruster", "9", "--percent", "10", "--confirm", "PROPELLERS REMOVED"])
    assert r.returncode != 0 and "1..8" in (r.stdout + r.stderr)
    r = run_bench(5795, ["--thruster", "3", "--percent", "10", "--confirm", "yes"])       # wrong phrase
    assert r.returncode != 0 and "Not confirmed" in (r.stdout + r.stderr)


def test_spins_only_the_chosen_thruster_then_stops():
    fake, out = start_fake(5796)
    try:
        r = run_bench(5796, ["--thruster", "3", "--percent", "20", "--seconds", "2", "--confirm", "PROPELLERS REMOVED"])
        assert r.returncode == 0, r.stdout + r.stderr
        peak = max(out, key=lambda o: abs(o["t"][2]))["t"]
        assert peak[2] == 200 and all(v == 0 for i, v in enumerate(peak) if i != 2), peak       # only t3, 20 %
        assert max(abs(v) for o in out for i, v in enumerate(o["t"]) if i != 2) == 0
        assert out[-1]["t"] == [0] * 8 and not out[-1]["armed"]                                   # ends at zero, disarmed
        r = run_bench(5796, ["--thruster", "6", "--percent", "-15", "--seconds", "1", "--confirm", "PROPELLERS REMOVED"])
        assert r.returncode == 0 and min(o["t"][5] for o in out) == -150                          # reverse works
    finally:
        fake.terminate(); fake.wait()


def test_no_esp32_gives_a_clear_message_and_spins_nothing():
    r = run_bench(5797, ["--thruster", "1", "--percent", "10", "--confirm", "PROPELLERS REMOVED"])
    assert r.returncode != 0 and "does not answer" in (r.stdout + r.stderr)


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for t in tests:
        t0 = time.monotonic(); t(); print(f"ok   {t.__name__}  ({time.monotonic() - t0:.1f} s)")
    print(f"\n{len(tests)} tests passed")
