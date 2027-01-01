#!/usr/bin/env python3
"""Adds the electronics and probes to neptune_pool.sdf as coloured parts (visual only).
Run once in the folder that holds neptune_pool.sdf. Positions are estimates."""
import re
import sys

FILE = "neptune_pool.sdf"
# name, x (forward), y (left), z (up), shape, size in metres, colour
PARTS = [
    ("battery_4S4P",     -0.08,  0.000,  0.000, "box", "0.075 0.075 0.065", "0 0.2 0.9"),
    ("raspberry_pi_5",    0.04,  0.000,  0.015, "box", "0.085 0.056 0.018", "0 0.6 0.1"),
    ("motor_drivers",     0.04,  0.000, -0.020, "box", "0.100 0.060 0.015", "0.8 0.05 0.05"),
    ("xiao_esp32s3",      0.115, 0.022,  0.015, "box", "0.021 0.018 0.008", "0.6 0 0.8"),
    ("ads1115_pca9685",   0.125, -0.022, 0.015, "box", "0.030 0.025 0.008", "0 0.8 0.8"),
    ("imu_jy901s",        0.165, 0.000,  0.000, "box", "0.018 0.018 0.008", "1 1 1"),
    ("camera_imx219",     0.230, 0.000,  0.000, "box", "0.010 0.028 0.028", "0.02 0.02 0.02"),
    ("probe_ph",         -0.215, 0.060, -0.085, "cyl", "0.008 0.070", "0.9 0.9 0.9"),
    ("probe_tds",        -0.215, 0.020, -0.085, "cyl", "0.006 0.060", "0.1 0.1 0.1"),
    ("probe_turbidity",  -0.215, -0.025, -0.080, "box", "0.030 0.030 0.040", "0.2 0.9 0.2"),
    ("probe_temperature", -0.215, -0.065, -0.085, "cyl", "0.004 0.060", "0.7 0.7 0.75"),
    ("pressure_sensor",  -0.170, 0.000, -0.080, "cyl", "0.012 0.035", "0.8 0.6 0.1"),
]


def visual(name, x, y, z, shape, size, colour):
    if shape == "box":
        geometry = f"<box><size>{size}</size></box>"
    else:
        radius, length = size.split()
        geometry = f"<cylinder><radius>{radius}</radius><length>{length}</length></cylinder>"
    return (f'        <visual name="{name}"><pose>{x} {y} {z} 0 0 0</pose>'
            f"<geometry>{geometry}</geometry><material><ambient>{colour} 1</ambient>"
            f"<diffuse>{colour} 1</diffuse></material></visual>\n")


text = open(FILE).read()
if 'name="raspberry_pi_5"' in text:
    sys.exit("Components are already added. Nothing changed.")
body = re.search(r'<visual name="look">\s*(?=<geometry><mesh><uri>body\.stl)', text)
if not body:
    sys.exit("Could not find the rover body in the file. Nothing changed.")
parts = "".join(visual(*p) for p in PARTS)
text = (text[:body.start()] + parts + "        " + body.group() + "<transparency>0.6</transparency>"
        + text[body.end():])
open(FILE, "w").write(text)
print(f"Added {len(PARTS)} components.")
