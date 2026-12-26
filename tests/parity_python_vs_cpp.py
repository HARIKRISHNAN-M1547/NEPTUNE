"""
Compares common/esp32_protocol.py with firmware/neptune_esp32/protocol.h on thousands of
random good and damaged frames. Needs g++.   Run from the repo root:
    g++ -std=c++17 -I firmware/neptune_esp32 firmware/test/parity.cpp -o firmware/test/parity
    python tests/parity_python_vs_cpp.py
"""
import random
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "common"))
import esp32_protocol as P  # noqa: E402

exe = ROOT / "firmware" / "test" / "parity"
if sys.platform == "win32" and not exe.exists():
    exe = exe.with_suffix(".exe")
proc = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)


def ask(line):
    proc.stdin.write(line + "\n")
    proc.stdin.flush()
    return proc.stdout.readline().rstrip("\n")


rnd = random.Random(2026)
mismatch = n_ok = n_rej = 0
JUNK = ["", " ", ",", ",5", "x", "+", "-", "_", "0x1", "1e3", "--1", " 7", "9 ", "1_0", "\t"]
for i in range(6000):
    kind = rnd.random()
    permille = [rnd.randint(-1000, 1000) for _ in range(8)]
    raw = P.build_cmd(rnd.randint(0, 65535), rnd.random() < .5, permille, rnd.randint(0, 180)).decode().strip()
    if kind < .35:
        line = raw
    elif kind < .5:
        pos = rnd.randrange(1, len(raw) - 3)
        line = raw[:pos] + rnd.choice("0123456789,XZ*$ +-_") + raw[pos + 1:]
    elif kind < .6:
        line = raw[:rnd.randrange(1, len(raw) - 1)]
    elif kind < .8:                                           # right checksum, sloppy content
        fields = raw[1:-3].split(",")
        j = rnd.randrange(1, len(fields))
        fields[j] = fields[j] + rnd.choice(JUNK) if rnd.random() < .5 else rnd.choice(JUNK) + fields[j]
        payload = ",".join(fields)
        line = f"${payload}*{P.checksum(payload):02X}"
    elif kind < .9:                                           # right checksum, wrong number of fields
        fields = raw[1:-3].split(",")
        fields = fields[:-rnd.randint(1, 3)] if rnd.random() < .5 else fields + [str(rnd.randint(0, 99))] * rnd.randint(1, 2)
        payload = ",".join(fields)
        line = f"${payload}*{P.checksum(payload):02X}"
    else:                                                     # right checksum, values maybe out of range
        payload = ",".join(["CMD", str(rnd.randint(-5, 70000)), str(rnd.randint(-1, 2))]
                           + [str(rnd.randint(-1100, 1100)) for _ in range(8)] + [str(rnd.randint(-5, 200))])
        line = f"${payload}*{P.checksum(payload):02X}"
    if rnd.random() < .05:
        line = rnd.choice([" ", "\t"]) + line                  # stray space before the frame
    try:
        c = P.parse_cmd(P.decode(line))
        py = ("OK", c["seq"], c["arm"], *c["permille"], c["servo"])
    except P.ProtocolError:
        py = ("REJECT",)
    resp = ask("P " + line).split()
    cc = (resp[0], *map(int, resp[1:])) if resp and resp[0] == "OK" else ("REJECT",)
    if py != cc:
        mismatch += 1
        if mismatch <= 5:
            print("MISMATCH", repr(line), py, cc)
    n_ok += py[0] == "OK"
    n_rej += py[0] == "REJECT"
print(f"CMD parsing: {n_ok} accepted, {n_rej} rejected - mismatches between Python and C++: {mismatch}")

bad = 0
for i in range(3000):
    seq, ms = rnd.randint(0, 65535), rnd.randint(0, 4294967295)
    adc = [rnd.randint(-32768, 32767) for _ in range(4)]
    temp, flags, bads = rnd.randint(-32768, 32767), rnd.randint(0, 31), rnd.randint(0, 65535)
    want = P.build_tel(seq, ms, adc, temp, flags, bads).decode().rstrip("\n")
    got = ask(f"T {seq} {ms} {adc[0]} {adc[1]} {adc[2]} {adc[3]} {temp} {flags} {bads}")
    bad += want != got
print(f"TEL frames: {3000 - bad} of 3000 byte-identical")
proc.stdin.close()
proc.wait()
sys.exit(1 if (mismatch or bad) else 0)
