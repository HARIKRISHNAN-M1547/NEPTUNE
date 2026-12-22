#!/usr/bin/env python3
"""
thruster_mixer.py - turns "what the operator wants" into 8 thruster values.

The ROV (rough CAD, Dec 2026) has 8 thrusters:
    t1..t4  HORIZONTAL, at the four corners, angled 45 degrees  (H-FL, H-FR, H-RL, H-RR)
    t5..t8  VERTICAL, in the main plate                         (V-FL, V-FR, V-RL, V-RR)
which together can push and turn in all 6 directions:
    surge (forward/back), sway (left/right), heave (up/down),
    roll, pitch, yaw.

BODY FRAME   x = forward (towards the camera dome),  y = right,  z = down
    positive roll  = right side goes down      positive pitch = nose up
    positive yaw   = nose turns right

HOW IT WORKS
  Every thruster i has a position r_i and a direction d_i (the direction the vehicle is
  pushed when the thruster gets a POSITIVE command). Its effect on the six axes is the
  column  [ d_i ; r_i x d_i ].  Stacking the 8 columns gives the 6x8 matrix B.
  To get a wanted push/turn w we solve  B t = w  with the minimum-effort solution
  t = B^T (B B^T)^-1 w.  Then everything is scaled so no thruster exceeds +-100 %.

THE GEOMETRY BELOW IS A GUESS FROM THE ROUGH CAD PICTURES. Put the real numbers in
thrusters.json (same folder). Check them with:   python thruster_mixer.py --report
Then verify on the bench, propellers OFF: command one thruster at a time and check
which one turns and in which direction; fix "sign" for any that run backwards.

Pure Python (no numpy) so it runs on the ESP32 helper tools, the Pi and the laptop.

    python common/thruster_mixer.py --report            # matrix, abilities, all commands
    python common/thruster_mixer.py --c-header mix.h    # matrix as a C array for the ESP32
"""

import json
import math
import sys
from pathlib import Path

AXES = ("surge", "sway", "heave", "roll", "pitch", "yaw")
S = math.sqrt(0.5)

# Default geometry (metres, rough, from the CAD top view; replace with real values)
DEFAULT_GEOMETRY = [
    # horizontal thrusters: corners, axis 45 degrees to the body axes (X pattern)
    {"name": "H-FL", "pos": [0.19, -0.29, 0.0], "dir": [S, -S, 0.0], "sign": 1},
    {"name": "H-FR", "pos": [0.19, 0.29, 0.0], "dir": [S, S, 0.0], "sign": 1},
    {"name": "H-RL", "pos": [-0.19, -0.29, 0.0], "dir": [S, S, 0.0], "sign": 1},
    {"name": "H-RR", "pos": [-0.19, 0.29, 0.0], "dir": [S, -S, 0.0], "sign": 1},
    # vertical thrusters: positive command pushes the vehicle UP (z is down, so -1)
    {"name": "V-FL", "pos": [0.09, -0.13, 0.0], "dir": [0.0, 0.0, -1.0], "sign": 1},
    {"name": "V-FR", "pos": [0.09, 0.13, 0.0], "dir": [0.0, 0.0, -1.0], "sign": 1},
    {"name": "V-RL", "pos": [-0.09, -0.13, 0.0], "dir": [0.0, 0.0, -1.0], "sign": 1},
    {"name": "V-RR", "pos": [-0.09, 0.13, 0.0], "dir": [0.0, 0.0, -1.0], "sign": 1},
]

# Wanted push/turn for each GUI command: (surge, sway, heave, roll, pitch, yaw)
COMMAND_WRENCH = {
    "STOP": (0, 0, 0, 0, 0, 0),
    "FORWARD": (1, 0, 0, 0, 0, 0), "BACKWARD": (-1, 0, 0, 0, 0, 0),
    "SWAY_RIGHT": (0, 1, 0, 0, 0, 0), "SWAY_LEFT": (0, -1, 0, 0, 0, 0),
    "DESCEND": (0, 0, 1, 0, 0, 0), "ASCEND": (0, 0, -1, 0, 0, 0),
    "ROLL_RIGHT": (0, 0, 0, 1, 0, 0), "ROLL_LEFT": (0, 0, 0, -1, 0, 0),
    "PITCH_UP": (0, 0, 0, 0, 1, 0), "PITCH_DOWN": (0, 0, 0, 0, -1, 0),
    "RIGHT": (0, 0, 0, 0, 0, 1), "LEFT": (0, 0, 0, 0, 0, -1),
}


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _invert(M):
    """Gauss-Jordan inverse of a small square matrix. Returns (inverse, smallest pivot)."""
    n = len(M)
    A = [list(map(float, row)) + [1.0 if i == j else 0.0 for j in range(n)] for i, row in enumerate(M)]
    smallest = float("inf")
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(A[r][c]))
        smallest = min(smallest, abs(A[p][c]))
        if abs(A[p][c]) < 1e-12:
            raise ZeroDivisionError("thruster layout cannot control all 6 directions")
        A[c], A[p] = A[p], A[c]
        piv = A[c][c]
        A[c] = [v / piv for v in A[c]]
        for r in range(n):
            if r != c:
                f = A[r][c]
                if f:
                    A[r] = [a - f * b for a, b in zip(A[r], A[c])]
    return [row[n:] for row in A], smallest


class Mixer:
    def __init__(self, geometry=None):
        if geometry is None:
            geometry = load_geometry()
        self.geometry = geometry
        self.n = len(geometry)
        self.names = [g["name"] for g in geometry]
        self.signs = [int(g.get("sign", 1)) for g in geometry]
        # B: 6 x n
        cols = []
        for g in geometry:
            d = g["dir"]
            norm = math.sqrt(sum(v * v for v in d))
            d = [v / norm for v in d]
            cols.append(list(d) + list(_cross(g["pos"], d)))
        self.B = [[cols[j][i] for j in range(self.n)] for i in range(6)]
        BBt = [[sum(self.B[i][k] * self.B[j][k] for k in range(self.n)) for j in range(6)] for i in range(6)]
        inv, self.min_pivot = _invert(BBt)
        # A: n x 6   (t = A w)
        self.A = [[sum(self.B[i][k] * inv[i][j] for i in range(6)) for j in range(6)] for k in range(self.n)]

    # -- core ---------------------------------------------------------------
    def mix(self, wrench):
        """wrench = (surge, sway, heave, roll, pitch, yaw) -> n values, each within -1..1."""
        t = [sum(self.A[k][j] * wrench[j] for j in range(6)) for k in range(self.n)]
        big = max(abs(v) for v in t)
        if big > 1.0:
            t = [v / big for v in t]
        return [s * v for s, v in zip(self.signs, t)]

    def outputs(self, command: str, power_percent: float):
        """GUI command + power (0-100) -> {"t1": %, ..., "tN": %} (percent, -100..100)."""
        w = COMMAND_WRENCH.get(command, COMMAND_WRENCH["STOP"])
        if not any(w):
            return {f"t{i + 1}": 0.0 for i in range(self.n)}
        t = self.mix(w)
        big = max(abs(v) for v in t)
        t = [v / big for v in t]                 # the strongest thruster = full power
        p = max(0.0, min(100.0, power_percent))
        return {f"t{i + 1}": v * p for i, v in enumerate(t)}

    # -- checks -------------------------------------------------------------
    def abilities(self):
        """For each axis: the largest push (N) or turn (N*m) when every thruster gives 1 N."""
        out = {}
        for j, name in enumerate(AXES):
            e = [1.0 if i == j else 0.0 for i in range(6)]
            t = [sum(self.A[k][i] * e[i] for i in range(6)) for k in range(self.n)]
            out[name] = 1.0 / max(abs(v) for v in t)
        return out

    def check_reproduces(self):
        """Every command must give exactly the wanted push/turn (up to scale)."""
        worst = 0.0
        for cmd, w in COMMAND_WRENCH.items():
            if not any(w):
                continue
            t = [self.signs[k] * v for k, v in enumerate(self.mix(w))]
            got = [sum(self.B[i][k] * t[k] for k in range(self.n)) for i in range(6)]
            scale = sum(g * x for g, x in zip(got, w)) / sum(x * x for x in w)
            worst = max(worst, max(abs(g - scale * x) for g, x in zip(got, w)))
        return worst

    def to_c_header(self, path):
        lines = ["// generated by thruster_mixer.py - do not edit by hand",
                 f"#define MIX_THRUSTERS {self.n}",
                 "// order of the columns: surge, sway, heave, roll, pitch, yaw",
                 f"static const float MIX_MATRIX[MIX_THRUSTERS][6] = {{"]
        for k, row in enumerate(self.A):
            lines.append("  {" + ", ".join(f"{v: .6f}f" for v in row) + f"}},  // t{k + 1} {self.names[k]}")
        lines.append("};")
        lines.append("static const int MIX_SIGN[MIX_THRUSTERS] = {" + ", ".join(str(s) for s in self.signs) + "};")
        Path(path).write_text("\n".join(lines) + "\n")


def load_geometry(path=None):
    p = Path(path) if path else Path(__file__).resolve().parent / "thrusters.json"
    if p.exists():
        data = json.loads(p.read_text())
        return data["thrusters"] if isinstance(data, dict) else data
    return DEFAULT_GEOMETRY


def report(m: Mixer):
    print(f"{m.n} thrusters, smallest pivot {m.min_pivot:.4g} (0 would mean some direction is not controllable)\n")
    print("thruster  name   position (x,y,z) m        push direction            sign")
    for i, g in enumerate(m.geometry):
        print(f"  t{i + 1}     {g['name']:5}  {tuple(g['pos'])!s:24} {tuple(round(v, 3) for v in g['dir'])!s:26} {m.signs[i]:+d}")
    print("\nABILITY (every thruster giving 1 N):")
    ab = m.abilities()
    for ax in AXES:
        unit = "N" if ax in ("surge", "sway", "heave") else "N*m"
        print(f"  {ax:6} {ab[ax]:6.2f} {unit}")
    print(f"\nreproduction error of all commands: {m.check_reproduces():.2e}  (must be ~0)")
    print("\nOUTPUT FOR EACH COMMAND AT 100 % POWER (percent per thruster)")
    print("command      " + " ".join(f"{n:>6}" for n in m.names))
    for cmd in COMMAND_WRENCH:
        o = m.outputs(cmd, 100)
        print(f"{cmd:12} " + " ".join(f"{o[f't{i + 1}']:6.0f}" for i in range(m.n)))


if __name__ == "__main__":
    mixer = Mixer()
    if "--c-header" in sys.argv:
        mixer.to_c_header(sys.argv[sys.argv.index("--c-header") + 1])
        print("written")
    else:
        report(mixer)
