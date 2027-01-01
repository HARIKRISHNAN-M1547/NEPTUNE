#!/usr/bin/env python3
"""Builds neptune_dam.sdf from neptune_pool.sdf. Run inside the neptune_gz folder."""
import math, random, re
from pathlib import Path
from PIL import Image, ImageDraw, ImageFilter

random.seed(7)
S = 150                                            # texture pixels per metre
W, H = 10 * S, int(4.8 * S)                        # face: y -5..5, z -4..0.8
px = lambda y, z: ((5 - y) * S, (0.8 - z) * S)

# ---- concrete texture ------------------------------------------------------
img = Image.new("RGB", (W, H), (142, 140, 132))
for size, amp in ((6, 14), (40, 16), (150, 18)):    # grain and blotches
    n = Image.effect_noise((W // size + 1, H // size + 1), 60).resize((W, H))
    img = Image.blend(img, Image.merge("RGB", (n, n, n)), amp / 100)
d = ImageDraw.Draw(img, "RGBA")
for _ in range(90):                                # water streaks
    x, top = random.uniform(0, W), random.uniform(0, H * .6)
    d.line([(x, top), (x + random.uniform(-8, 8), top + random.uniform(60, 350))],
           fill=(60, 55, 40, random.randint(12, 35)), width=random.randint(3, 16))
for z in (0.0,):                                   # waterline and algae
    d.rectangle([0, px(0, z)[1] - 10, W, px(0, z)[1] + 14], fill=(70, 75, 50, 80))
for i in range(80):
    d.rectangle([0, H - 80 + i, W, H - 79 + i], fill=(55, 75, 40, i * 2))
for z in (-3.2, -2.4, -1.6, -0.8, 0.0):            # construction lift lines (faint)
    d.line([px(5, z - .02), px(-5, z - .02)], fill=(90, 88, 80, 70), width=2)
for y in (-2.6, 2.6):                              # block joints (faint)
    d.line([px(y, .8), px(y, -4)], fill=(80, 78, 72, 110), width=4)
for z in (-0.5, -2.0, -3.5):                       # form-tie holes
    for k in range(-9, 10, 2):
        x, y = px(k / 2, z)
        d.ellipse([x - 4, y - 4, x + 4, y + 4], fill=(85, 82, 76, 140))


def crack(y, z, angle, length, width):
    """Wandering, tapering crack with small side branches."""
    pts = [px(y - math.cos(angle) * length / 2, z - math.sin(angle) * length / 2)]
    steps = int(length / .04)
    a = angle
    for i in range(steps):
        a = angle + random.uniform(-.8, .8)
        y0, y1 = pts[-1]
        p = (y0 - math.cos(a) * .04 * S, y1 - math.sin(a) * .04 * S)
        w = max(1, round(width * (1 - abs(2 * i / steps - 1) * .7)))
        d.line([pts[-1], p], fill=(28, 26, 24, 255), width=w)
        pts.append(p)
        if width > 3 and random.random() < .07:
            q = p
            b = a + random.choice((-1, 1)) * random.uniform(.6, 1.1)
            for _ in range(random.randint(3, 7)):
                r = (q[0] - math.cos(b) * 5 + random.uniform(-3, 3), q[1] - math.sin(b) * 5 + random.uniform(-3, 3))
                d.line([q, r], fill=(38, 35, 32, 230), width=2)
                q = r


crack(0.0, -1.0, 0.45, 1.3, 9)                     # crack 1: straight ahead at 1 m
crack(1.8, -2.6, 1.5, 1.1, 7)                      # crack 2: left, deep, vertical
crack(-1.7, -2.0, -0.1, 1.0, 6)                    # crack 3: right, horizontal
img.filter(ImageFilter.SMOOTH).save("dam_face.png")


# ---- meshes -----------------------------------------------------------------
def save(name, faces):
    """Write an OBJ with normals. Each face is written for both sides so it is lit either way."""
    v, t, vn, f, n = [], [], [], [], 1
    for k, face in enumerate(faces):
        uv = [(0, 0), (1, 0), (1, 1), (0, 1)][:len(face)]
        o = face[0]
        a = [face[1][i] - o[i] for i in range(3)]
        b = [face[2][i] - o[i] for i in range(3)]
        c = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
        size = math.sqrt(sum(x * x for x in c)) or 1.0
        for side, pts in ((1, list(zip(face, uv))), (-1, list(zip(face, uv))[::-1])):
            vn.append("vn %.4f %.4f %.4f" % tuple(side * x / size for x in c))
            for p, q in pts:
                v.append("v %.3f %.3f %.3f" % p)
                t.append("vt %.4f %.4f" % q)
            f.append("f " + " ".join(f"{i}/{i}/{len(vn)}" for i in range(n, n + len(face))))
            n += len(face)
    Path(name).write_text("\n".join(v + t + vn + f) + "\n")


def box(x0, x1, y0, y1, z0, z1):
    p = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    return [[p[i] for i in q] for q in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
                                        (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))]


def rock(cx, cy, cz, r):
    ring = lambda h, s, k: [(cx + r * s * random.uniform(.7, 1.3) * math.cos(a * math.pi / 3 + k),
                             cy + r * s * random.uniform(.7, 1.3) * math.sin(a * math.pi / 3 + k),
                             cz + r * h * random.uniform(.8, 1.2)) for a in range(6)]
    a, b, top = ring(0, 1, 0), ring(.55, .75, .4), (cx, cy, cz + r)
    out = []
    for i in range(6):
        j = (i + 1) % 6
        out += [[a[i], a[j], b[i]], [a[j], b[j], b[i]], [b[i], b[j], top]]
    return out


save("dam_face.obj", [[(3.9, 5, -4), (3.9, -5, -4), (3.9, -5, .8), (3.9, 5, .8)]])
body = box(3.9, 4.9, -5, 5, .8, 1.0)                                       # crest deck
body += [[(4.9, -5, .8), (7.2, -5, -4), (7.2, 5, -4), (4.9, 5, .8)]]       # downstream slope
for y in (-5, 5):
    body.append([(3.9, y, -4), (7.2, y, -4), (4.9, y, .8), (3.9, y, .8)])
for y in (-3.4, 3.4):                                                      # buttress piers
    body += box(3.5, 3.9, y - .3, y + .3, -4, 1.0) + box(3.4, 4.9, y - .4, y + .4, 1.0, 1.2)
body += box(3.0, 3.9, -4.9, -4.1, -4, 1.9) + box(2.9, 4.0, -5.0, -4.0, 1.9, 2.1)  # intake tower
save("dam_body.obj", body)
metal = []
for i in range(21):                                                        # crest railing
    y = -5 + i * .5
    metal += box(3.95, 4.0, y - .025, y + .025, 1.0, 1.55)
metal += box(3.95, 4.0, -5, 5, 1.5, 1.57)
for y in (-1.5, 1.5):                                                      # gate hoists
    metal += box(4.3, 4.8, y - .35, y + .35, 1.0, 1.45)
save("dam_metal.obj", metal)
rocks = []
for _ in range(45):                                                        # banks
    y = random.choice((-1, 1)) * random.uniform(5.2, 6.8)
    rocks += rock(random.uniform(-3, 5.5), y, -4.1, random.uniform(.8, 2.0))
for _ in range(35):                                                        # stones on the bed
    rocks += rock(random.uniform(-3, 3.4), random.uniform(-4.5, 4.5), -4.05, random.uniform(.08, .3))
save("dam_rocks.obj", rocks)
N = 16
g = [[(-5 + i * 12.5 / N, -7 + j * 14 / N, -4 + random.uniform(-.08, .06)) for j in range(N + 1)] for i in range(N + 1)]
save("dam_bed.obj", [[g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1]] for i in range(N) for j in range(N)])


# ---- world ------------------------------------------------------------------
def vis(name, colour, texture=""):
    pbr = f"<pbr><metal><albedo_map>{texture}</albedo_map><metalness>0</metalness><roughness>0.9</roughness></metal></pbr>" if texture else ""
    return (f'<visual name="{name}"><cast_shadows>false</cast_shadows><geometry><mesh><uri>{name}.obj</uri></mesh></geometry>'
            f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse><specular>0.05 0.05 0.05 1</specular>{pbr}</material></visual>\n")


def col(name, x, y, z, sx, sy, sz):
    return f'<collision name="{name}"><pose>{x} {y} {z} 0 0 0</pose><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>\n'


dam = ('<model name="dam"><static>true</static><link name="l">\n'
       + vis("dam_face", "1 1 1", "dam_face.png") + vis("dam_body", "0.5 0.49 0.45")
       + vis("dam_metal", "0.25 0.2 0.15") + vis("dam_rocks", "0.28 0.25 0.2") + vis("dam_bed", "0.3 0.26 0.17")
       + col("wall", 4.4, 0, -1.6, 1, 10, 4.8) + col("bed", 0, 0, -4.15, 14, 14, .2)
       + col("bank_l", 0, 5.4, -2, 10, .4, 4) + col("bank_r", 0, -5.4, -2, 10, .4, 4)
       + col("back", -4.2, 0, -2, .4, 11, 4) + "</link></model>\n")
w = Path("neptune_pool.sdf").read_text()
w, count = re.subn(r'<model name="pool">.*?</model>\s*', lambda m: dam, w, count=1, flags=re.S)
assert count == 1, "pool model not found in neptune_pool.sdf"
w = re.sub(r"<background>[^<]*</background>", "<background>0.08 0.24 0.25 1</background><shadows>false</shadows>", w)
w = re.sub(r"<width>\d+</width><height>\d+</height>", "<width>480</width><height>270</height>", w)
w = re.sub(r"(<topic>/neptune/camera</topic>\s*<update_rate>)\d+", r"\g<1>5", w)
Path("neptune_dam.sdf").write_text(w)

bat = Path("../../start_neptune.bat")
if bat.exists():
    Path("../../start_dam.bat").write_text(bat.read_text().replace("neptune_pool.sdf", "neptune_dam.sdf"))
print("Done: neptune_dam.sdf created" + (" and start_dam.bat" if bat.exists() else ""))
