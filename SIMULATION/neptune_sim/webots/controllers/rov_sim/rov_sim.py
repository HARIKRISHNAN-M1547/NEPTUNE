import json, socket, sys, time
from pathlib import Path
from controller import Robot

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "common"))
try:
    from thruster_mixer import Mixer
except ImportError:
    Mixer = None

HOST, PORT = "127.0.0.1", 5760
robot = Robot()
timestep = int(robot.getBasicTimeStep())
mixer = Mixer() if Mixer else None

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind((HOST, PORT))
srv.listen(1)
srv.setblocking(False)

conn, buf = None, ""
setpoint = {"cmd": "STOP", "power": 0, "servo": 90}
last_rx = 0.0
t0 = time.monotonic()

while robot.step(timestep) != -1:
    now = time.monotonic()
    if conn is None:
        try:
            conn, _ = srv.accept()
            conn.setblocking(False)
            buf = ""
        except BlockingIOError:
            pass
    else:
        try:
            chunk = conn.recv(4096)
            if not chunk:
                conn.close(); conn = None
            else:
                buf += chunk.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    if line.strip():
                        setpoint = json.loads(line)
                        last_rx = now
        except BlockingIOError:
            pass
        except OSError:
            conn.close(); conn = None

    if now - last_rx > 2.0:
        setpoint = {"cmd": "STOP", "power": 0, "servo": 90}

    thr = mixer.outputs(setpoint.get("cmd", "STOP"), float(setpoint.get("power", 0))) if mixer else {}
    if conn is not None:
        pkt = {
            "imu": {"roll": 0.0, "pitch": 0.0, "yaw": (10.0 * (now - t0)) % 360,
                    "ax": 0.0, "ay": 0.0, "az": 1.0, "gx": 0.0, "gy": 0.0, "gz": 0.0},
            "depth": {"depth_m": 1.5, "pressure_kpa": 14.7, "volts": 0.8},
            "thrusters": thr,
            "battery": {"v": 12.4},
        }
        try:
            conn.sendall((json.dumps(pkt) + "\n").encode("utf-8"))
        except OSError:
            conn.close(); conn = None