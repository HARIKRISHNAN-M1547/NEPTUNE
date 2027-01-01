#!/usr/bin/env python3
"""
fake_esp32.py - pretends to be the ESP32-S3 on the other end of the Pi's serial link, so the
Raspberry Pi bridge can be tested on any PC without hardware.

    python tools/fake_esp32.py                       # listens on TCP port 5770
    python pi/rov_bridge.py --esp32-port socket://127.0.0.1:5770

It speaks the real protocol (common/esp32_protocol.py), follows the same safety rules as the
firmware (arm, 500 ms watchdog, dead band, slew limit - mirror of firmware/neptune_esp32/safety.h),
simulates the analog sensors (depth reacts to the vertical thrusters) and prints one line
    OUT {"t":[8 permille],"armed":..,"watchdog":..,"seq":..,"servo":..}
whenever the outputs change, so you can SEE what the thrusters would be doing.

FAULTS (comma separated)
    garbage   inserts junk and damaged frames into the stream
    silent    stops sending telemetry for 5 s out of every 20 s
    adsfault  from 8 s on: ADS1115 fault flag and zero counts
    lossy     ignores 30 % of the commands it receives
    disconnect  closes the connection every 25 s
"""
import argparse
import asyncio
import json
import math
import random
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))
import esp32_protocol as P  # noqa: E402

WATCHDOG_MS = 500
SLEW_PER_S = 3000
DEADBAND = 30
LSB = 187.5e-6


class Model:
    def __init__(self, faults):
        self.faults = set(faults)
        self.t0 = time.monotonic()
        self.target = [0] * 8
        self.out = [0] * 8
        self.armed = False
        self.watchdog = False
        self.seq = 0
        self.servo = 90
        self.last_cmd = None
        self.last_step = time.monotonic()
        self.bad = 0
        self.depth = 2.5
        self.last_printed = None

    def on_cmd(self, c):
        self.last_cmd = time.monotonic()
        self.watchdog = False
        self.seq, self.armed, self.servo = c["seq"], bool(c["arm"]), c["servo"]
        self.target = [0 if abs(v) < DEADBAND else v for v in c["permille"]]

    def step(self):
        now = time.monotonic()
        dt = now - self.last_step
        self.last_step = now
        if self.last_cmd is not None and (now - self.last_cmd) * 1000 > WATCHDOG_MS:
            self.watchdog = True
        if not self.armed or self.watchdog:
            self.target = [0] * 8
            self.out = [0] * 8                       # emergency: no ramp
        else:
            m = max(1, int(SLEW_PER_S * dt))
            self.out = [o + max(-m, min(m, t - o)) for o, t in zip(self.out, self.target)]
        up = sum(self.out[4:8]) / 4000.0             # vertical thrusters, +1 = full up
        self.depth = max(0.0, min(19.5, self.depth - up * 0.15 * dt))

    def adc(self):
        t = time.monotonic() - self.t0
        if "adsfault" in self.faults and t > 8:
            return [0, 0, 0, 0]
        n = lambda: random.randint(-3, 3)  # noqa: E731
        v_press = 0.5 + self.depth * 9.81 / 200.0 * 4.0
        return [int(2.43 / LSB) + n(), int(1.00 / LSB) + n(), int(3.5 / LSB) + n(), int(v_press / LSB) + n()]

    def flags(self):
        f = 0
        f |= P.FLAG_ARMED if self.armed and not self.watchdog else 0
        f |= P.FLAG_WATCHDOG if self.watchdog else 0
        f |= P.FLAG_ADS_FAULT if ("adsfault" in self.faults and time.monotonic() - self.t0 > 8) else 0
        return f

    def temp_c100(self):
        return int(round((28.0 - 0.3 * self.depth) * 100))

    def print_state(self):
        state = (tuple(self.out), self.armed, self.watchdog, self.servo)
        if state != self.last_printed:
            self.last_printed = state
            print("OUT " + json.dumps({"t": self.out, "armed": self.armed, "watchdog": self.watchdog,
                                       "seq": self.seq, "servo": self.servo}), flush=True)


async def handle(reader, writer, model: Model):
    print("pi connected", flush=True)
    await asyncio.sleep(0.3); writer.write(P.build_boot("fake-0.1"))
    t_conn = time.monotonic()

    async def sender():
        n = 0
        while True:
            await asyncio.sleep(0.1)
            n += 1
            age = time.monotonic() - t_conn
            if "disconnect" in model.faults and age > 25:
                print("fault: closing connection", flush=True)
                writer.close()
                return
            if "silent" in model.faults and (age % 20) > 15:
                continue
            ms = int((time.monotonic() - model.t0) * 1000)
            writer.write(P.build_tel(model.seq, ms, model.adc(), model.temp_c100(), model.flags(), model.bad))
            if "garbage" in model.faults and n % 7 == 0:
                junk = random.choice([b"hello world\n", b"\xff\xfe\n", b"$TEL,1,2,3*00\n", b"$CMD,1,2*ZZ\n",
                                      P.build_tel(1, 2, [3, 4, 5, 6], 7, 0, 0)[:-4] + b"\n", b"x" * 300])
                writer.write(junk)
            await writer.drain()

    async def ticker():
        while True:
            await asyncio.sleep(0.01)
            model.step()
            model.print_state()

    tasks = [asyncio.create_task(sender()), asyncio.create_task(ticker())]
    try:
        while True:
            line = await reader.readline()
            if not line:
                break
            try:
                f = P.decode(line)
                if f[0] == "CMD":
                    c = P.parse_cmd(f)
                    if "lossy" in model.faults and random.random() < 0.3:
                        continue
                    model.on_cmd(c)
                elif f[0] == "PING":
                    writer.write(P.build_pong(int(f[1])))
                else:
                    model.bad += 1
            except (P.ProtocolError, ValueError):
                model.bad += 1
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        for t in tasks:
            t.cancel()
        model.target = [0] * 8
        model.out = [0] * 8
        model.armed = False
        model.print_state()
        writer.close()
        print("pi disconnected", flush=True)


async def main():
    ap = argparse.ArgumentParser(description="Fake NEPTUNE ESP32")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5770)
    ap.add_argument("--fault", default="")
    a = ap.parse_args()
    faults = [f.strip() for f in a.fault.split(",") if f.strip()]
    bad = set(faults) - {"garbage", "silent", "adsfault", "lossy", "disconnect"}
    if bad:
        raise SystemExit(f"unknown fault(s): {', '.join(sorted(bad))}")
    model = Model(faults)
    server = await asyncio.start_server(lambda r, w: handle(r, w, model), a.host, a.port, limit=4096)
    print(f"Fake ESP32 listening on {a.host}:{a.port}  (use --esp32-port socket://{a.host}:{a.port})"
          + (f"  faults: {', '.join(faults)}" if faults else ""), flush=True)
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nstopped")
