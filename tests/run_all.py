"""
Runs every test of the project and prints one summary.   From the repository root:
    python tests/run_all.py
Needs: pyserial (pip install pyserial). The C++ checks are skipped if g++ is not installed.
"""
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PY = sys.executable
results = []


def run(name, cmd, cwd=ROOT, timeout=400):
    t = time.monotonic()
    try:
        r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=timeout)
        ok = r.returncode == 0
        tail = (r.stdout.strip().splitlines() or [""])[-1] if ok else (r.stdout + r.stderr).strip()[-600:]
    except subprocess.TimeoutExpired:
        ok, tail = False, "timed out"
    results.append((name, ok, time.monotonic() - t, tail))
    print(f"{'ok  ' if ok else 'FAIL'} {name:34} {time.monotonic() - t:5.1f} s   {tail if ok else ''}", flush=True)
    if not ok:
        print(tail)


run("depth hold", [PY, "tests/test_depth_hold.py"])
run("thruster mixer", [PY, "tests/test_thruster_mixer.py"])
run("serial protocol (Python)", [PY, "tests/test_esp32_protocol.py"])
run("calibration", [PY, "tests/test_calibration.py"])
run("IMU parser", [PY, "tests/test_imu_wit.py"])
run("ESP32 link + fake ESP32", [PY, "tests/test_esp32_link.py"])
run("thruster bench tool", [PY, "tests/test_thruster_bench.py"])
run("bridge end-to-end", [PY, "tests/test_bridge_loopback.py"])
gpp = shutil.which("g++")
if gpp:
    t = ROOT / "firmware" / "test"
    inc = ["-std=c++17", "-Wall", "-Wextra", "-I" + str(ROOT / "firmware" / "neptune_esp32")]
    run("firmware C++ build", [gpp] + inc + [str(t / "test_protocol.cpp"), "-o", str(t / "test_protocol")])
    run("firmware C++ tests", [str(t / "test_protocol")])
    run("C++ parity build", [gpp] + inc + [str(t / "parity.cpp"), "-o", str(t / "parity")])
    run("Python vs C++ parity", [PY, "tests/parity_python_vs_cpp.py"])
else:
    print("skip  C++ checks (g++ not found)")
bad = [r for r in results if not r[1]]
print(f"\n{len(results) - len(bad)} of {len(results)} checks passed")
sys.exit(1 if bad else 0)
