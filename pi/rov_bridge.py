#!/usr/bin/env python3
"""
rov_bridge.py - the program that runs on the Raspberry Pi and connects everything:

    laptop GUI  <--TCP 5760, JSON lines-->  rov_bridge  <--serial (esp32_protocol)-->  ESP32-S3
                                                 ^--- optional: JY901S IMU on a USB-UART port

It replaces tools/fake_rov_server.py: the GUI talks to it exactly the same way (see
docs/INTERFACE.md), so the GUI does not change.

WHAT IT DOES
  - takes the GUI's command (FORWARD, SWAY_RIGHT, ...) + power, runs the 8-thruster mixer
    (common/thruster_mixer.py) and sends the 8 thruster values to the ESP32 20 times a second
  - FAILSAFE: no control message from the GUI for 1.0 s -> thrusters zero, disarmed, event sent
  - arms the ESP32 only while GUI control messages are arriving
  - DEPTH HOLD: while ASCEND / DESCEND are not pressed, the vertical thrusters keep the current depth
    (pressure sensor). Off on failsafe, at 0 % power, on a sensor fault, or with --no-depth-hold
  - converts the ESP32's raw ADC counts to depth / pH / TDS / turbidity (pi/calibration.json)
  - reads the IMU if --imu-port is given
  - sends telemetry 5 times a second, forwards ESP32 events, reports ESP32 / ADS1115 problems

TRY IT WITHOUT HARDWARE (two terminals, from the repository root)
    python tools/fake_esp32.py
    python pi/rov_bridge.py --esp32-port socket://127.0.0.1:5770
  then run the GUI:  python topside/main.py --no-video

REAL VEHICLE (bench first, propellers REMOVED)
    python pi/rov_bridge.py --esp32-port /dev/ttyACM0 --max-output 30
  --max-output limits every thruster to that percent. Raise it only after the bench tests.
"""
import argparse
import asyncio
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "common"))
sys.path.insert(0, str(HERE))
import esp32_protocol as P  # noqa: E402
from calibration import Calibration  # noqa: E402
from depth_hold import DepthHold  # noqa: E402
from thruster_mixer import COMMAND_WRENCH, Mixer, load_geometry  # noqa: E402

FAILSAFE_S = 1.0
TELEMETRY_HZ = 5
CONTROL_HZ = 20
COMMANDS = set(COMMAND_WRENCH) | {"ACT_EXTEND", "ACT_RETRACT", "ACT_STOP"}


class Bridge:
    def __init__(self, args):
        self.args = args
        geometry = load_geometry(args.thrusters) if args.thrusters else load_geometry()
        self.mixer = Mixer(geometry)
        if self.mixer.n != P.N_THRUSTERS:
            sys.exit(f"the thruster geometry has {self.mixer.n} thrusters, the protocol needs {P.N_THRUSTERS}")
        self.cal = Calibration.from_file(args.calibration)
        self.cap = max(0.0, min(100.0, args.max_output)) / 100.0
        self.hold = DepthHold()
        self.hold_enabled = not args.no_depth_hold
        self._holding = False
        self.link = None
        self.imu = None
        self.t0 = time.monotonic()
        self.cmd, self.power, self.servo = "STOP", 0, 90
        self.last_ctrl = None
        self.last_seq = None
        self.last_t = None
        self.failsafe = False
        self.outputs = [0.0] * P.N_THRUSTERS            # percent, what the ESP32 is told
        self.clients = set()
        self._warned_cmds = set()
        self._esp_ok_prev = None
        self._flags_prev = 0
        self._pending_events = []

    # ------------------------------------------------------------------ events
    def emit(self, level, text):
        print(f"[{level}] {text}", flush=True)
        for q in list(self.clients):
            q.put_nowait((level, text))

    # ------------------------------------------------------------------ GUI control
    def apply_ctrl(self, msg):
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
            cmd, power, servo = "STOP", 0, 90
        if cmd != self.cmd:
            print(f"cmd -> {cmd} (power {power} %)", flush=True)
        self.cmd, self.power, self.servo = cmd, power, servo
        seq, t = msg.get("seq"), msg.get("t")
        self.last_seq = seq if isinstance(seq, int) else None
        self.last_t = t if isinstance(t, (int, float)) else None
        self.last_ctrl = time.monotonic()

    def control_tick(self):
        now = time.monotonic()
        if self.last_ctrl is not None:
            lost = now - self.last_ctrl > FAILSAFE_S
            if lost and not self.failsafe:
                self.failsafe = True
                self.emit("alert", "FAILSAFE: no control messages for 1 s - thrusters stopped")
            elif not lost and self.failsafe:
                self.failsafe = False
                self.emit("info", "Control restored")
        active = self.last_ctrl is not None and not self.failsafe
        cmd = self.cmd if active else "STOP"
        power = self.power if active else 0
        thrust_cmd = "STOP" if cmd.startswith("ACT_") else cmd          # actuator: not supported yet
        out = self.mixer.outputs(thrust_cmd, power)
        values = [out[f"t{i + 1}"] for i in range(P.N_THRUSTERS)]
        extra = self.depth_hold_percent(active, cmd, power, now)
        for i in range(4, P.N_THRUSTERS):                                # t5..t8 are vertical
            values[i] = max(-100.0, min(100.0, values[i] + extra))
        self.outputs = [v * self.cap for v in values] if active else [0.0] * P.N_THRUSTERS
        if self.link:
            self.link.set_command([v * 10 for v in self.outputs], self.servo if active else 90, arm=active)

    def depth_reading(self):
        """Depth in metres, or None if the ESP32 / pressure sensor cannot be trusted."""
        if not self.link or not self.link.esp_ok():
            return None
        tel = self.link.get_telemetry()
        if not tel or tel["flags"] & (P.FLAG_ADS_FAULT | P.FLAG_PCA_FAULT):
            return None
        d = self.cal.depth(tel["adc"])
        c = self.cal.cfg["pressure"]
        if not c["v_min"] - 0.1 <= d["volts"] <= c["v_max"] + 0.1:       # broken or unplugged wire
            return None
        return d["depth_m"]

    def depth_hold_percent(self, active, cmd, power, now):
        depth = self.depth_reading() if self.hold_enabled else None
        if not active or power <= 0 or cmd in ("ASCEND", "DESCEND") or depth is None:
            self.hold.reset()
            self._holding = False
            return 0.0
        extra = self.hold.update(depth, now)
        if not self._holding:
            self._holding = True
            self.emit("info", f"Depth hold at {self.hold.target:.2f} m")
        return extra

    # ------------------------------------------------------------------ supervision
    def supervise(self):
        if self.link:
            for level, text in self.link.pop_events():
                self.emit(level, text)
            ok = self.link.esp_ok()
            starting = self._esp_ok_prev is None and not ok and time.monotonic() - self.t0 < 3.0
            if ok != self._esp_ok_prev and not starting:         # no false alarm while the ESP32 is still booting
                if self._esp_ok_prev is not None or not ok:
                    self.emit("info" if ok else "alert",
                              "ESP32 connected and answering" if ok else "ESP32 not answering - sensors and thrusters unavailable")
                self._esp_ok_prev = ok
            tel = self.link.get_telemetry() if ok else None
            if tel:
                changed = tel["flags"] ^ self._flags_prev
                for bit, level, text in [(P.FLAG_WATCHDOG, "warn", "ESP32 watchdog tripped (it stopped the thrusters)"),
                                         (P.FLAG_ADS_FAULT, "alert", "ESP32: ADS1115 fault - analog sensors unavailable"),
                                         (P.FLAG_TEMP_FAULT, "warn", "ESP32: DS18B20 temperature probe fault"),
                                         (P.FLAG_PCA_FAULT, "alert", "ESP32: PCA9685 fault - thrusters unavailable")]:
                    if changed & bit:
                        self.emit(level if tel["flags"] & bit else "info",
                                  text if tel["flags"] & bit else text.split(":")[0].split(" (")[0] + " cleared")
                self._flags_prev = tel["flags"]

    def on_client_connected(self):
        if not self.link:
            self.emit("warn", "Bridge runs WITHOUT an ESP32 port: no sensors, thrusters are not driven")
        names = {"pressure": "depth zero/scale", "ph": "pH", "tds": "TDS", "turbidity": "turbidity"}
        un = [names[k] for k in self.cal.uncalibrated()]
        if un and self.link:
            self.emit("warn", "UNCALIBRATED (placeholder values): " + ", ".join(un))

    # ------------------------------------------------------------------ telemetry
    def build_telemetry(self):
        data = {}
        if self.imu:
            g = self.imu.get()
            if g:
                data["imu"] = g
        tel = self.link.get_telemetry() if self.link and self.link.esp_ok() else None
        if tel:
            if not tel["flags"] & P.FLAG_ADS_FAULT:
                data.update(self.cal.convert(tel["adc"], None if tel["flags"] & P.FLAG_TEMP_FAULT else tel["temp_c"]))
            elif tel["temp_c"] is not None and not tel["flags"] & P.FLAG_TEMP_FAULT:
                data["water"] = {"temp_c": tel["temp_c"]}
        data["thrusters"] = {f"t{i + 1}": round(v, 1) for i, v in enumerate(self.outputs)}
        data["status"] = {"failsafe": self.failsafe, "uptime_s": round(time.monotonic() - self.t0, 1)}
        return data

    async def zero_depth(self):
        """--zero-depth-at-start: average the pressure reading in air and use it as zero."""
        samples = []
        t_end = time.monotonic() + 8
        while len(samples) < 20 and time.monotonic() < t_end:
            await asyncio.sleep(0.1)
            tel = self.link.get_telemetry() if self.link and self.link.esp_ok() else None
            if tel and not tel["flags"] & P.FLAG_ADS_FAULT:
                samples.append(self.cal.pressure_volts(tel["adc"]))
        if len(samples) >= 10:
            self.cal.set_pressure_zero(sum(samples) / len(samples))
            self.emit("info", f"Depth zero set from {len(samples)} readings: {self.cal.cfg['pressure']['zero_volts']:.3f} V")
        else:
            self.emit("warn", "Could not set the depth zero (no ESP32 readings)")

    # ------------------------------------------------------------------ TCP to the GUI
    async def handle_client(self, reader, writer):
        peer = writer.get_extra_info("peername")
        print(f"GUI connected: {peer}", flush=True)
        q = asyncio.Queue()
        self.clients.add(q)

        def send(obj):
            writer.write((json.dumps(obj) + "\n").encode())

        async def sender():
            try:
                send({"type": "hello", "v": 1, "name": "neptune-pi-bridge", "telemetry_hz": TELEMETRY_HZ})
                self.on_client_connected()
                while True:
                    await asyncio.sleep(1.0 / TELEMETRY_HZ)
                    while not q.empty():
                        level, text = q.get_nowait()
                        send({"type": "event", "level": level, "text": text})
                    echo = None
                    if self.last_seq is not None and self.last_t is not None:
                        echo = {"seq": self.last_seq, "t": self.last_t}
                    send({"type": "telemetry", "data": self.build_telemetry(), "echo": echo})
                    await writer.drain()
            except (ConnectionError, asyncio.CancelledError):
                return

        task = asyncio.create_task(sender())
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
                    self.apply_ctrl(msg)
        except (ConnectionError, asyncio.LimitOverrunError, ValueError):
            pass
        finally:
            task.cancel()
            self.clients.discard(q)
            writer.close()
            print(f"GUI disconnected: {peer}", flush=True)

    async def loops(self):
        last_sup = 0.0
        while True:
            await asyncio.sleep(1.0 / CONTROL_HZ)
            self.control_tick()
            if time.monotonic() - last_sup > 0.2:
                last_sup = time.monotonic()
                self.supervise()


async def main():
    ap = argparse.ArgumentParser(description="NEPTUNE Raspberry Pi bridge", formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5760, help="TCP port for the GUI")
    ap.add_argument("--esp32-port", default="", help="/dev/ttyACM0, COM5 or socket://127.0.0.1:5770 (fake ESP32)")
    ap.add_argument("--esp32-baud", type=int, default=115200)
    ap.add_argument("--imu-port", default="", help="JY901S serial port (optional)")
    ap.add_argument("--imu-baud", type=int, default=9600)
    ap.add_argument("--calibration", default="", help="path to calibration.json (default: pi/calibration.json)")
    ap.add_argument("--thrusters", default="", help="path to thrusters.json (default: common/thrusters.json)")
    ap.add_argument("--max-output", type=float, default=100.0, help="limit for every thruster in percent (use 20-30 for first tests)")
    ap.add_argument("--no-depth-hold", action="store_true", help="switch depth hold off")
    ap.add_argument("--zero-depth-at-start", action="store_true", help="vehicle is in AIR now: use the pressure reading as depth 0")
    args = ap.parse_args()

    bridge = Bridge(args)
    if args.esp32_port:
        from esp32_link import Esp32Link
        bridge.link = Esp32Link(args.esp32_port, args.esp32_baud)
        bridge.link.start()
    if args.imu_port:
        from imu_wit import ImuReader
        bridge.imu = ImuReader(args.imu_port, args.imu_baud)
        bridge.imu.start()

    server = await asyncio.start_server(bridge.handle_client, args.host, args.port, limit=65536)
    print(f"Bridge listening on {args.host}:{args.port} | ESP32: {args.esp32_port or 'none'} | IMU: {args.imu_port or 'none'} "
          f"| max output {args.max_output:.0f} %", flush=True)
    tasks = [asyncio.create_task(bridge.loops())]
    if args.zero_depth_at_start:
        tasks.append(asyncio.create_task(bridge.zero_depth()))
    try:
        async with server:
            await server.serve_forever()
    finally:
        for t in tasks:
            t.cancel()
        if bridge.link:
            bridge.link.set_command([0] * P.N_THRUSTERS, 90, arm=False)
            time.sleep(0.15)
            bridge.link.stop()
        if bridge.imu:
            bridge.imu.stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nstopped")
