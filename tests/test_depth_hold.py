"""Depth hold against a simple water-tank model. Run: python tests/test_depth_hold.py"""
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))
from depth_hold import DepthHold  # noqa: E402

for buoyancy_n in (1.5, -1.5):                       # slightly floating / slightly sinking
    random.seed(1)
    hold, depth, speed, dt = DepthHold(), 1.0, 0.0, 0.05
    for step in range(1200):                         # 60 s
        up = hold.update(depth + random.uniform(-0.02, 0.02), step * dt)
        force_up = 4 * up / 100 * 5.0 + buoyancy_n   # 5 N per thruster assumed
        speed += (-force_up - 12 * speed - 35 * speed * abs(speed)) / 8 * dt
        depth += speed * dt
    assert abs(depth - hold.target) < 0.08, (buoyancy_n, depth, hold.target)

h = DepthHold()
h.update(1.0, 0.0)
assert h.update(1.5, 0.05) > 0                       # too deep -> push up
h.update(0.5, 5.0)                                   # stale gap -> starts afresh
assert h.target == 0.5
print("depth hold OK")
