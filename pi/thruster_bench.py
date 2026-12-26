#!/usr/bin/env python3
"""
thruster_bench.py - spin ONE thruster at low power to check wiring and direction.

    !!! PROPELLERS MUST BE REMOVED. !!!   A bilge-pump motor with a propeller can hurt you.

    python pi/thruster_bench.py --port /dev/ttyACM0 --thruster 3 --percent 15 --seconds 3
    python pi/thruster_bench.py --port socket://127.0.0.1:5770 --thruster 3 --percent 15 --seconds 2   (fake ESP32)

  --thruster 1..8     t1 H-FL, t2 H-FR, t3 H-RL, t4 H-RR, t5 V-FL, t6 V-FR, t7 V-RL, t8 V-RR
  --percent 1..30     hard limit of 30 % for bench tests; negative reverses (e.g. -15)
  --seconds 1..10     how long to hold

It ramps up over 0.5 s, holds, ramps down, then disarms. Ctrl+C or any problem -> zero + disarm.
Checks for each thruster: does the RIGHT motor spin? In the direction a POSITIVE command should
give (water pushed backwards for a thruster that pushes the vehicle forward)? If it spins the
wrong way, set "sign": -1 for it in common/thrusters.json (the mixer then flips it everywhere).
"""
import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "common"))
sys.path.insert(0, str(HERE))
import esp32_protocol as P  # noqa: E402
from esp32_link import Esp32Link  # noqa: E402

CONFIRM = "PROPELLERS REMOVED"
NAMES = ["H-FL", "H-FR", "H-RL", "H-RR", "V-FL", "V-FR", "V-RL", "V-RR"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--thruster", type=int, required=True)
    ap.add_argument("--percent", type=float, default=10.0)
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--confirm", default="", help=f'type "{CONFIRM}" here to skip the question (scripts only)')
    a = ap.parse_args()

    if not 1 <= a.thruster <= 8:
        sys.exit("--thruster must be 1..8")
    if not 0 < abs(a.percent) <= 30:
        sys.exit("--percent must be between 1 and 30 (or -1 and -30): bench tests are limited to 30 %")
    if not 1 <= a.seconds <= 10:
        sys.exit("--seconds must be between 1 and 10")

    print(f"About to spin thruster t{a.thruster} ({NAMES[a.thruster - 1]}) at {a.percent:+.0f} % for {a.seconds:.0f} s.")
    answer = a.confirm
    if answer != CONFIRM:
        try:
            answer = input(f'The propeller must be REMOVED. Type  {CONFIRM}  to continue: ').strip()
        except EOFError:
            answer = ""
    if answer != CONFIRM:
        sys.exit("Not confirmed - nothing was started.")

    link = Esp32Link(a.port, a.baud)
    link.start()
    zeros = [0] * 8
    try:
        t_end = time.monotonic() + 6
        while not link.esp_ok() and time.monotonic() < t_end:
            time.sleep(0.1)
        if not link.esp_ok():
            for _, text in link.pop_events():
                print("  ", text)
            sys.exit("The ESP32 does not answer. Check the port, cable and that the firmware is running.")
        tel = link.get_telemetry()
        print(f"ESP32 answers. Flags: {P.flags_text(tel['flags'])}.  Starting in ", end="", flush=True)
        for n in (3, 2, 1):
            print(f"{n} ", end="", flush=True)
            time.sleep(1)
        print("GO")

        target = a.percent * 10
        t0 = time.monotonic()
        total = 0.5 + a.seconds + 0.5
        last_print = 0
        while True:
            t = time.monotonic() - t0
            if t >= total:
                break
            level = min(1.0, t / 0.5, max(0.0, (total - t) / 0.5))       # ramp up, hold, ramp down
            vals = list(zeros)
            vals[a.thruster - 1] = target * level
            link.set_command(vals, 90, arm=True)
            tel = link.get_telemetry()
            if tel and tel["flags"] & P.FLAG_WATCHDOG:
                sys.exit("ESP32 watchdog tripped - aborting.")
            if not link.esp_ok():
                sys.exit("Lost the ESP32 - aborting.")
            if t - last_print >= 1.0:
                last_print = t
                print(f"  t = {t:3.1f} s   command {vals[a.thruster - 1] / 10:+5.1f} %   ESP32 flags: {P.flags_text(tel['flags'])}")
            time.sleep(0.05)
        print("Done. Did the right motor spin, and in the right direction?")
    finally:
        link.set_command(zeros, 90, arm=False)
        time.sleep(0.3)
        link.stop()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrupted - thruster set to zero.")
