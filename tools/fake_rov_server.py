#!/usr/bin/env python3
"""
fake_rov_server.py - pretends to be the NEPTUNE ROV so the GUI can be tested
without any hardware. Pure Python 3 (no extra packages), so the same file can
later run on the Raspberry Pi as the starting point of the real bridge.

    python fake_rov_server.py                        # normal
    python fake_rov_server.py --fault garbage,stall  # break things on purpose

FAULTS (comma separated) - use these to check that the GUI survives:
    garbage     sends malformed / impossible messages now and then
    stall       stops sending telemetry for 5 s out of every 20 s (link stays open)
    disconnect  closes the connection every 15 s (GUI must reconnect)
    slow        adds 300 ms delay to telemetry (watch RTT in the header)
    partial     randomly leaves sensor groups out of packets (chips go stale)

BEHAVIOUR
  - Applies the setpoint {cmd, power, servo} from each "ctrl" message.
  - FAILSAFE: if no ctrl message arrives for 1.0 s the thrusters are zeroed
    and telemetry says status.failsafe = true. Real firmware must do the same.
  - Telemetry + detections are sent 5 times per second.
Protocol details: INTERFACE.md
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
try:
    from thruster_mixer import Mixer
except ImportError:
    sys.exit("thruster_mixer.py not found: put the 'common' folder (thruster_mixer.py, thrusters.json) next to 'tools'.")

COMMANDS = {"STOP", "FORWARD", "BACKWARD", "LEFT", "RIGHT", "ASCEND", "DESCEND",
            "PITCH_UP", "PITCH_DOWN", "SWAY_LEFT", "SWAY_RIGHT", "ROLL_LEFT", "ROLL_RIGHT",
            "ACT_EXTEND", "ACT_RETRACT", "ACT_STOP"}
FAILSAFE_S = 1.0
TELEMETRY_HZ = 5
SIM_DT = 0.05

GARBAGE = [
    b"this is not json\n",
    b'{"type":"telemetry","data":"oops"}\n',
    b'{"type":"telemetry"}\n',
    b'{"type":"telemetry","data":{"depth":{"depth_m":"abc","volts":1e999}}}\n',
    b"[1,2,3]\n",
    b'{"type":"telemetry","data":{"water":{"ph":99,"temp_c":NaN}}}\n',
    b'{"type":"mystery","x":1}\n',
    b"\xff\xfe\xfd\n",
]


class FakeRov:
    def __init__(self):
        self.t0 = time.monotonic()
        self.cmd, self.power, self.servo = "STOP", 0, 90
        self.last_ctrl = None
        self.last_seq = None
        self.last_t = None
        self.failsafe = False
        self.depth = 2.5
        self.wall = 1.6
        self.mixer = Mixer()                       # 8 thrusters, 6 directions
        self.thr = {f"t{i}": 0.0 for i in range(1, self.mixer.n + 1)}
        self.subs = set()          # one asyncio.Queue per connected client
        self._warned_cmds = set()

    # ---- events -----------------------------------------------------------
    def emit(self, level, text):
        print(f"[{level}] {text}")
        for q in self.subs:
            q.put_nowait((level, text))

    # ---- incoming ---------------------------------------------------------
    def apply_ctrl(self, msg: dict):
        cmd = msg.get("cmd")
        if cmd not in COMMANDS:
            key = repr(cmd)[:30]
            if key not in self._warned_cmds:
                self._warned_cmds.add(key)
                self.emit("warn", f"Unknown command {key} -> treated as STOP")
            cmd = "STOP"
        try:
            power = max(0, min(100, int(msg.get("power", 0))))
            servo = max(0, min(180, int(msg.get("servo", 90))))
        except (TypeError, ValueError):
            power, servo = 0, 90
            cmd = "STOP"
        if cmd != self.cmd:
            print(f"cmd -> {cmd}  (power {power}%)")
        self.cmd, self.power, self.servo = cmd, power, servo
        seq, t = msg.get("seq"), msg.get("t")
        self.last_seq = seq if isinstance(seq, int) else None
        self.last_t = t if isinstance(t, (int, float)) else None
        self.last_ctrl = time.monotonic()

    # ---- simulation -------------------------------------------------------
    def step(self, dt):
        now = time.monotonic()
        if self.last_ctrl is not None:
            lost = now - self.last_ctrl > FAILSAFE_S
            if lost and not self.failsafe:
                self.failsafe = True
                self.emit("alert", "FAILSAFE: no control messages for 1 s - thrusters stopped")
            elif not lost and self.failsafe:
                self.failsafe = False
                self.emit("info", "Control restored")

        cmd = "STOP" if self.failsafe else self.cmd
        power = 0 if self.failsafe else self.power
        k = max(power, 10) / 100.0

        if cmd == "DESCEND":
            self.depth = min(19.5, self.depth + 0.5 * k * dt)
        elif cmd == "ASCEND":
            self.depth = max(0.0, self.depth - 0.5 * k * dt)
        if cmd == "FORWARD":
            self.wall = max(0.15, self.wall - 0.3 * k * dt)
        elif cmd == "BACKWARD":
            self.wall = min(3.0, self.wall + 0.3 * k * dt)

        target = self.mixer.outputs(cmd, float(power))     # percent per thruster
        for n in self.thr:
            self.thr[n] += (target[n] - self.thr[n]) * 0.4

    def telemetry(self):
        t = time.monotonic() - self.t0
        d = self.depth + 0.05 * math.sin(t)
        return {
            "imu": {"roll": 8 * math.sin(0.7 * t), "pitch": 5 * math.sin(0.5 * t + 1),
                    "yaw": (120 + 6 * t) % 360,
                    "ax": 0.03 * math.sin(t), "ay": 0.02 * math.cos(1.3 * t),
                    "az": 1.0 + 0.02 * math.sin(2 * t),
                    "gx": 3 * math.cos(0.7 * t), "gy": 2 * math.cos(0.5 * t), "gz": 6.0},
            "depth": {"depth_m": d, "pressure_kpa": d * 9.81, "volts": 0.5 + d / 20 * 4},
            "range": {"left_m": self.wall + 0.1 * math.sin(t),
                      "right_m": self.wall + 0.1 * math.cos(t)},
            "water": {"ph": 7.4 + 0.1 * math.sin(0.3 * t),
                      "tds_ppm": 180 + 6 * math.sin(0.25 * t),
                      "turbidity_ntu": 4.0 + 0.8 * math.sin(0.4 * t),
                      "temp_c": 28.0 - d * 0.3,
                      "raw": {"ph": 12000 + random.randint(-40, 40),
                              "tds": 9000 + random.randint(-40, 40),
                              "turb": 7000 + random.randint(-40, 40)}},
            "thrusters": {n: round(v, 1) for n, v in self.thr.items()},
            "battery": {"v": 12.45 - 0.0004 * t},
            "slam": {"state": "TRACKING", "x": 2 * math.sin(0.1 * t),
                     "y": 1.5 * math.cos(0.1 * t), "z": -d},
            "status": {"failsafe": self.failsafe, "uptime_s": round(t, 1)},
        }

    def detections(self):
        phase = (time.monotonic() - self.t0) % 12
        if 3 < phase < 8:
            cx = 0.3 + 0.4 * (phase - 3) / 5
            return [{"cls": "crack", "conf": 0.85 + 0.05 * math.sin(3 * phase),
                     "box": [cx - 0.10, 0.50, cx + 0.10, 0.58]}]
        return []


class Server:
    def __init__(self, faults):
        self.rov = FakeRov()
        self.faults = set(faults)

    async def ticker(self):
        while True:
            await asyncio.sleep(SIM_DT)
            self.rov.step(SIM_DT)

    async def handle(self, reader, writer):
        peer = writer.get_extra_info("peername")
        print(f"client connected: {peer}")
        q = asyncio.Queue()
        self.rov.subs.add(q)
        sender = asyncio.create_task(self.sender(writer, q))
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                if isinstance(msg, dict) and msg.get("type") == "ctrl":
                    self.rov.apply_ctrl(msg)
        except (ConnectionError, asyncio.LimitOverrunError, ValueError):
            pass
        finally:
            sender.cancel()
            self.rov.subs.discard(q)
            writer.close()
            print(f"client disconnected: {peer}")

    async def sender(self, writer, q):
        def send(obj):
            writer.write((json.dumps(obj) + "\n").encode())

        t_conn = time.monotonic()
        n = 0
        try:
            send({"type": "hello", "v": 1, "name": "fake-rov", "telemetry_hz": TELEMETRY_HZ})
            while True:
                await asyncio.sleep(1.0 / TELEMETRY_HZ)
                n += 1
                age = time.monotonic() - t_conn
                if "disconnect" in self.faults and age > 15:
                    print("fault: closing connection")
                    writer.close()
                    return
                while not q.empty():
                    level, text = q.get_nowait()
                    send({"type": "event", "level": level, "text": text})

                stalled = "stall" in self.faults and (age % 20) > 15
                if not stalled:
                    if "slow" in self.faults:
                        await asyncio.sleep(0.3)
                    pkt = self.rov.telemetry()
                    if "partial" in self.faults:
                        for g in list(pkt):
                            if g != "status" and random.random() < 0.4:
                                del pkt[g]
                    echo = None
                    if self.rov.last_seq is not None and self.rov.last_t is not None:
                        echo = {"seq": self.rov.last_seq, "t": self.rov.last_t}
                    send({"type": "telemetry", "data": pkt, "echo": echo})
                    send({"type": "detections", "dets": self.rov.detections()})

                if "garbage" in self.faults and n % 7 == 0:
                    writer.write(random.choice(GARBAGE))
                await writer.drain()
        except (ConnectionError, asyncio.CancelledError):
            return


async def main():
    ap = argparse.ArgumentParser(description="Fake NEPTUNE ROV")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5760)
    ap.add_argument("--fault", default="", help="garbage,stall,disconnect,slow,partial")
    args = ap.parse_args()
    faults = [f.strip() for f in args.fault.split(",") if f.strip()]
    bad = set(faults) - {"garbage", "stall", "disconnect", "slow", "partial"}
    if bad:
        raise SystemExit(f"unknown fault(s): {', '.join(sorted(bad))}")

    srv = Server(faults)
    server = await asyncio.start_server(srv.handle, args.host, args.port, limit=65536)
    asyncio.create_task(srv.ticker())
    print(f"Fake ROV listening on {args.host}:{args.port}"
          + (f"   faults: {', '.join(faults)}" if faults else ""))
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nstopped")
