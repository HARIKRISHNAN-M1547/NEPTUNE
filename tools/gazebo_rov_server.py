#!/usr/bin/env python3
"""Connects the NEPTUNE GUI to the Gazebo model.
Keep this next to fake_rov_server.py (it reuses its network code and failsafe).
Run inside Ubuntu (WSL), with Gazebo already playing neptune_pool.sdf.
Control and telemetry on port 5760, camera video on port 5761,
crack boxes from crack_detector.py on port 5762."""
import asyncio
import importlib
import io
import json
import math
import struct
import sys
import time

from fake_rov_server import FakeRov, Server

MAX_THRUST_N = 5.0                               # thrust at 100 % power
JOINTS = ["h_fl", "h_fr", "h_rl", "h_rr",        # t1..t4, same order as thrusters.json
          "v_fl", "v_fr", "v_rl", "v_rr"]        # t5..t8
POSE_TOPIC = "/world/test/dynamic_pose/info"
CAMERA_TOPIC = "/neptune/camera"
POOL_X, POOL_Y = 3.9, 2.4                        # inner wall faces in neptune_pool.sdf

try:
    from PIL import Image as PILImage
except ImportError:
    sys.exit("Pillow is missing. Run:  sudo apt install python3-pil")


def wall_distance(x, y, angle):
    """Distance from (x, y) to the pool wall in the given direction (Gazebo frame)."""
    hits = []
    for pos, step, limit in ((x, math.cos(angle), POOL_X), (y, math.sin(angle), POOL_Y)):
        if abs(step) > 1e-6:
            hits.append((math.copysign(limit, step) - pos) / step)
    return max(0.0, min(hits))


def water_model(x, y, z):
    """Made-up demo readings that depend on position; not real water physics."""
    d = max(0.0, -z)
    near_floor = max(0.0, 1.0 - (z + 4.0) / 1.5)             # 0 up high, 1 on the floor
    near_crack = max(0.0, 1.0 - math.dist((x, y, z), (3.9, 0.0, -1.0)) / 2.5)
    t = time.monotonic()                                     # small sensor ripple
    return {"temp_c": 28.0 - 0.8 * d + 0.05 * math.sin(0.5 * t),
            "turbidity_ntu": 4.0 + 20.0 * near_floor ** 2 + 0.2 * math.sin(1.3 * t),
            "tds_ppm": 180.0 + 8.0 * d + 1.0 * math.sin(0.7 * t),
            "ph": 7.3 + 0.6 * near_crack + 0.02 * math.sin(0.9 * t)}


def load_gz():
    """Python module names differ between Gazebo releases."""
    for t, m in (("", ""), ("14", "11"), ("13", "10"), ("12", "9")):
        try:
            Node = importlib.import_module(f"gz.transport{t}").Node
            Double = importlib.import_module(f"gz.msgs{m}.double_pb2").Double
            Pose_V = importlib.import_module(f"gz.msgs{m}.pose_v_pb2").Pose_V
            Image = importlib.import_module(f"gz.msgs{m}.image_pb2").Image
            return Node, Double, Pose_V, Image
        except ImportError:
            continue
    sys.exit("Gazebo Python modules not found. Run:  gz sim --versions  and send me the result.")


Node, Double, Pose_V, Image = load_gz()


class GazeboRov(FakeRov):
    def __init__(self):
        super().__init__()
        self.node = Node()
        self.pubs = [self.node.advertise(f"/model/neptune/joint/{j}_joint/cmd_thrust", Double)
                     for j in JOINTS]
        self.pose = None          # (time, x, y, z, roll, pitch, yaw)
        self.rate = (0.0, 0.0, 0.0)
        if not self.node.subscribe(Pose_V, POSE_TOPIC, self.on_pose):
            sys.exit("could not subscribe to the Gazebo pose topic")
        self.frame = (0, None)    # (sequence number, latest camera message)
        self.node.subscribe(Image, CAMERA_TOPIC, self.on_image)
        self.dets = (0.0, [])     # (time received, boxes from crack_detector.py)

    def on_image(self, msg):
        self.frame = (self.frame[0] + 1, msg)

    def on_pose(self, msg):
        for p in msg.pose:
            if p.name != "neptune":
                continue
            q = p.orientation
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            # Gazebo is x forward, y left, z up. The GUI uses x forward, y right, z down.
            new = (time.monotonic(), p.position.x, -p.position.y, p.position.z,
                   math.degrees(roll), -math.degrees(pitch), -math.degrees(yaw))
            old = self.pose
            if old is None:
                self.pose = new
            elif new[0] - old[0] >= 0.05:
                dt = new[0] - old[0]
                self.rate = tuple(((new[i] - old[i] + 180) % 360 - 180) / dt for i in (4, 5, 6))
                self.pose = new

    def step(self, dt):
        super().step(dt)                         # commands, failsafe, smoothing
        for i, pub in enumerate(self.pubs):
            msg = Double()
            msg.data = self.thr[f"t{i + 1}"] / 100.0 * MAX_THRUST_N
            pub.publish(msg)

    def telemetry(self):
        pkt = super().telemetry()                # water and battery stay made-up
        if self.pose is None or time.monotonic() - self.pose[0] > 1.0:
            for k in ("imu", "depth", "slam", "range"):   # no data from Gazebo: show as stale
                del pkt[k]
            return pkt
        _, x, y, z, roll, pitch, yaw = self.pose
        d = max(0.0, -z)
        r, p = math.radians(roll), math.radians(pitch)
        pkt["imu"] = {"roll": roll, "pitch": pitch, "yaw": yaw % 360,
                      "ax": -math.sin(p), "ay": math.sin(r) * math.cos(p),
                      "az": math.cos(r) * math.cos(p),
                      "gx": self.rate[0], "gy": self.rate[1], "gz": self.rate[2]}
        pkt["depth"] = {"depth_m": d, "pressure_kpa": d * 9.81, "volts": 0.5 + d / 20 * 4}
        pkt["battery"]["v"] += 4.0   # 4S pack
        pkt["water"].update(water_model(x, y, z))
        pkt["slam"] = {"state": "TRACKING", "x": x, "y": y, "z": -d}
        gy, heading = -y, math.radians(-yaw)     # back to Gazebo's frame
        pkt["range"] = {"left_m": wall_distance(x, gy, heading + math.pi / 2),
                        "right_m": wall_distance(x, gy, heading - math.pi / 2)}
        return pkt

    def detections(self):
        t, boxes = self.dets
        return boxes if time.monotonic() - t < 2.0 else []   # drop old boxes


async def send_video(rov, writer):
    last = 0
    try:
        while True:
            await asyncio.sleep(0.05)
            seq, msg = rov.frame
            if seq == last:
                continue
            last = seq
            out = io.BytesIO()
            PILImage.frombytes("RGB", (msg.width, msg.height), msg.data).save(out, "JPEG", quality=75)
            jpg = out.getvalue()
            writer.write(struct.pack(">4sII", b"NEPV", seq % 2**32, len(jpg)) + jpg)
            await writer.drain()
    except ConnectionError:
        pass
    finally:
        writer.close()


async def receive_detections(rov, reader, writer):
    try:
        while line := await reader.readline():
            try:
                rov.dets = (time.monotonic(), json.loads(line))
            except ValueError:
                pass
    except ConnectionError:
        pass
    finally:
        writer.close()


async def main():
    srv = Server([])
    srv.rov = GazeboRov()
    server = await asyncio.start_server(srv.handle, "0.0.0.0", 5760, limit=65536)
    video = await asyncio.start_server(lambda r, w: send_video(srv.rov, w), "0.0.0.0", 5761)
    boxes = await asyncio.start_server(lambda r, w: receive_detections(srv.rov, r, w), "0.0.0.0", 5762)
    ticker = asyncio.create_task(srv.ticker())
    print("Gazebo ROV listening on port 5760. In the GUI connect to 127.0.0.1")
    async with server, video, boxes:
        await server.serve_forever()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nstopped")
