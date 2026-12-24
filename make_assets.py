"""Generate lightweight procedural PNG textures and OBJ meshes for Gazebo."""
import math
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

ASSETS = Path(__file__).resolve().with_name("assets")


def _rng(seed):
    return np.random.default_rng(seed)


def _save(arr, name):
    Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8)).save(
        ASSETS / name, optimize=True
    )


def make_floor_oak():
    w, h = 512, 512
    rng = _rng(1)
    y = np.arange(h)[:, None]
    x = np.arange(w)[None, :]
    planks = 8
    ph = h // planks
    img = np.zeros((h, w, 3), dtype=np.float32)
    base_colors = [
        (194, 152, 108), (181, 139, 97), (202, 162, 118), (174, 132, 91),
        (189, 148, 105), (198, 157, 114), (178, 137, 96), (191, 150, 106),
    ]
    for p in range(planks):
        y0, y1 = p * ph, (p + 1) * ph
        shift = (p * 173) % w
        col = np.array(base_colors[p], dtype=np.float32)
        yy = np.linspace(0, 1, ph)[:, None]
        xx = ((x + shift) % w) / float(w)
        grain = (
            6.5 * np.sin((yy * 28 + 0.35 * np.sin(xx * math.tau * 2)) * math.pi)
            + 3.0 * np.sin(yy * 73 + xx * 12)
            + rng.normal(0, 2.0, (ph, w))
        )
        band = col[None, None, :] + grain[:, :, None] * np.array([1.0, 0.85, 0.65])
        # Horizontal seam
        band[0:2, :, :] *= 0.62
        band[-1:, :, :] *= 0.78
        # Vertical staggered end-joint
        jx = (w - shift) % w
        band[:, max(0, jx - 1):min(w, jx + 1), :] *= 0.62
        # Slight brightness variation left/right of joint
        band[:, :jx, :] *= 1.03
        band[:, jx:, :] *= 0.97
        img[y0:y1, :, :] = band
    _save(img, "floor_oak.png")


def make_wall_plaster():
    w, h = 256, 256
    rng = _rng(2)
    base = np.full((h, w, 3), (235, 230, 221), dtype=np.float32)
    noise = rng.normal(0, 3.0, (h, w, 1))
    # Subtle soft vertical illumination gradient
    grad = np.linspace(4.0, -5.0, h)[:, None, None]
    _save(base + noise + grad, "wall_plaster.png")


def make_wood(name, base_rgb, seed, grain_strength=8.0):
    w, h = 256, 256
    rng = _rng(seed)
    y = np.linspace(0, 1, h)[:, None]
    x = np.linspace(0, 1, w)[None, :]
    wave = (
        np.sin((y * 24 + 0.25 * np.sin(x * math.tau)) * math.pi)
        + 0.4 * np.sin(y * 62 + x * 6)
        + rng.normal(0, 0.18, (h, w))
    )
    arr = np.array(base_rgb, dtype=np.float32)[None, None, :] + (
        wave[:, :, None] * grain_strength * np.array([1.0, 0.82, 0.6])
    )
    _save(arr, name)


def make_fabric(name, base_rgb, seed, amp=7.0):
    w, h = 256, 256
    rng = _rng(seed)
    y = np.arange(h)[:, None]
    x = np.arange(w)[None, :]
    weave = (((x // 2 + y // 2) % 2) * 2 - 1) * amp * 0.5
    fine = np.sin(x * 1.1) * np.sin(y * 1.1) * amp * 0.35
    noise = rng.normal(0, 2.5, (h, w))
    arr = np.array(base_rgb, dtype=np.float32)[None, None, :] + (
        (weave + fine + noise)[:, :, None]
    )
    _save(arr, name)


def make_rug_woven():
    w, h = 512, 512
    rng = _rng(9)
    img = Image.new("RGB", (w, h), (78, 96, 118))
    d = ImageDraw.Draw(img)
    # Outer cream border and inner geometric stripes
    d.rectangle([16, 16, w - 16, h - 16], outline=(224, 217, 204), width=14)
    d.rectangle([42, 42, w - 42, h - 42], outline=(168, 178, 188), width=4)
    for k in range(70, h - 60, 64):
        d.line([(48, k), (w - 48, k)], fill=(208, 201, 188), width=6)
        for j in range(64, w - 60, 64):
            pts = [(j, k - 20), (j + 20, k), (j, k + 20), (j - 20, k)]
            d.polygon(pts, outline=(225, 220, 210), width=3)
    arr = np.array(img, dtype=np.float32)
    y = np.arange(h)[:, None]
    x = np.arange(w)[None, :]
    weave = (((x % 4 < 2) ^ (y % 4 < 2)).astype(np.float32) - 0.5) * 10.0
    arr += weave[:, :, None] + rng.normal(0, 3.0, (h, w, 1))
    _save(arr, "rug_woven.png")


def make_monitor_screen():
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (26, 32, 44))
    d = ImageDraw.Draw(img)
    # Outer bezel shadow
    d.rectangle([0, 0, w - 1, h - 1], outline=(15, 18, 24), width=6)
    # Top bar
    d.rectangle([6, 6, w - 6, 26], fill=(38, 46, 62))
    for i, c in enumerate(((239, 83, 80), (255, 193, 7), (76, 175, 80))):
        d.ellipse([14 + i * 16, 11, 24 + i * 16, 21], fill=c)
    # Left sidebar
    d.rectangle([6, 26, 110, h - 24], fill=(32, 40, 54))
    for i in range(6):
        d.rectangle([16, 40 + i * 24, 96 - (i % 3) * 14, 50 + i * 24],
                    fill=(72, 118, 178) if i == 1 else (75, 86, 108))
    # Main editor + dashboard card
    d.rectangle([124, 38, 340, h - 34], fill=(244, 247, 252))
    d.rectangle([136, 50, 290, 62], fill=(56, 112, 198))
    for i in range(7):
        lw = 180 - (i * 29) % 70
        d.rectangle([136, 78 + i * 18, 136 + lw, 86 + i * 18], fill=(120, 132, 152))
    # Right chart card
    d.rectangle([354, 38, w - 18, h - 34], fill=(38, 48, 66))
    bars = [60, 95, 78, 125, 110, 145]
    colors = [(86, 168, 245), (102, 204, 153), (255, 193, 94),
              (86, 168, 245), (239, 108, 108), (102, 204, 153)]
    for i, (bh, bc) in enumerate(zip(bars, colors)):
        bx = 368 + i * 22
        d.rectangle([bx, h - 46 - bh, bx + 15, h - 46], fill=bc)
    # Bottom taskbar
    d.rectangle([6, h - 24, w - 6, h - 6], fill=(20, 24, 34))
    for i in range(5):
        d.rectangle([200 + i * 24, h - 20, 214 + i * 24, h - 10],
                    fill=(96, 165, 250) if i == 2 else (140, 150, 170))
    _save(np.array(img), "monitor_screen.png")


def make_laptop_screen():
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (242, 245, 250))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, w - 1, h - 1], outline=(24, 28, 36), width=8)
    # Browser bar
    d.rectangle([8, 8, w - 8, 34], fill=(224, 230, 240))
    d.rounded_rectangle([90, 13, w - 40, 29], radius=6, fill=(255, 255, 255))
    # Hero banner
    d.rectangle([24, 48, w - 24, 128], fill=(45, 108, 196))
    d.rectangle([48, 68, 260, 86], fill=(255, 255, 255))
    d.rectangle([48, 96, 200, 108], fill=(195, 220, 252))
    # Three content cards
    for i in range(3):
        cx = 24 + i * 160
        d.rectangle([cx, 144, cx + 144, 234], fill=(255, 255, 255),
                    outline=(210, 216, 226), width=2)
        d.rectangle([cx + 12, 156, cx + 132, 182],
                    fill=((92, 184, 132), (240, 158, 72), (112, 152, 224))[i])
        d.rectangle([cx + 12, 194, cx + 120, 204], fill=(95, 106, 124))
        d.rectangle([cx + 12, 212, cx + 96, 220], fill=(150, 158, 172))
    _save(np.array(img), "laptop_screen.png")


def make_keyboard_top():
    w, h = 512, 192
    img = Image.new("RGB", (w, h), (36, 40, 46))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([4, 4, w - 4, h - 4], radius=10, fill=(44, 48, 56),
                        outline=(24, 26, 30), width=3)
    rows = [
        (16, 24, 14, (80, 86, 98)),
        (48, 26, 14, (226, 228, 232)),
        (80, 26, 13, (226, 228, 232)),
        (112, 26, 12, (226, 228, 232)),
    ]
    for y0, kh, count, col in rows:
        x_start, usable = 18, w - 36
        gap = 4
        kw = (usable - gap * (count - 1)) / count
        for i in range(count):
            x0 = x_start + i * (kw + gap)
            kc = col
            if y0 == 16 and i == 0:
                kc = (212, 76, 68)
            elif y0 == 80 and i == count - 1:
                kc = (66, 133, 244)
            elif i == 0 or i == count - 1:
                kc = (165, 172, 184) if y0 > 16 else col
            d.rounded_rectangle([x0, y0, x0 + kw, y0 + kh], radius=3, fill=kc,
                                outline=(26, 28, 34), width=1)
    # Bottom row with wide spacebar
    y0, kh = 144, 28
    segments = [
        (18, 56, (165, 172, 184)),
        (78, 114, (165, 172, 184)),
        (118, 154, (165, 172, 184)),
        (158, 336, (230, 232, 236)),
        (340, 378, (165, 172, 184)),
        (382, 420, (165, 172, 184)),
        (424, 494, (112, 120, 134)),
    ]
    for x0, x1, kc in segments:
        d.rounded_rectangle([x0, y0, x1, y0 + kh], radius=3, fill=kc,
                            outline=(26, 28, 34), width=1)
    _save(np.array(img), "keyboard_top.png")


def make_book_cover(name, bg, stripe, accent):
    w, h = 256, 256
    img = Image.new("RGB", (w, h), bg)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, 24, h], fill=tuple(max(0, c - 30) for c in bg))
    d.rectangle([28, 22, w - 20, h - 22], outline=accent, width=3)
    d.rectangle([42, 46, w - 34, 96], fill=stripe)
    d.rectangle([58, 60, w - 50, 72], fill=(248, 244, 235))
    d.rectangle([76, 80, w - 68, 86], fill=(228, 222, 210))
    d.ellipse([96, 118, 166, 188], fill=accent)
    d.rectangle([66, 206, w - 58, 216], fill=(240, 234, 222))
    _save(np.array(img), name)


def make_bottle_label():
    w, h = 256, 256
    img = Image.new("RGB", (w, h), (48, 138, 206))
    d = ImageDraw.Draw(img)
    # Glossy plastic highlights
    for x in (40, 118, 198):
        d.rectangle([x, 0, x + 14, h], fill=(112, 186, 232))
    # Crisp white & deep-navy mineral-water label band
    d.rectangle([0, 96, w, 178], fill=(238, 244, 250))
    d.rectangle([0, 96, w, 112], fill=(16, 56, 132))
    d.rectangle([0, 164, w, 178], fill=(16, 56, 132))
    for i in range(4):
        d.ellipse([36 + i * 52, 124, 68 + i * 52, 154], fill=(28, 116, 204))
    d.rectangle([78, 132, 178, 146], fill=(16, 56, 132))
    _save(np.array(img), "bottle_label.png")


def make_soccer_ball():
    w, h = 512, 256
    img = Image.new("RGB", (w, h), (242, 242, 240))
    d = ImageDraw.Draw(img)
    # Classic dark patches across equirectangular UV
    centers = [
        (64, 128), (192, 128), (320, 128), (448, 128),
        (128, 56), (256, 56), (384, 56),
        (128, 200), (256, 200), (384, 200),
    ]
    for cx, cy in centers:
        pts = [(cx + 28 * math.cos(a), cy + 26 * math.sin(a))
               for a in [math.tau * i / 5 - math.pi / 2 for i in range(5)]]
        d.polygon(pts, fill=(30, 32, 36))
    # Seam grid lines
    for a, b in [(0, 4), (1, 4), (1, 5), (2, 5), (2, 6), (3, 6),
                 (0, 7), (1, 7), (1, 8), (2, 8), (2, 9), (3, 9)]:
        d.line([centers[a], centers[b]], fill=(70, 72, 78), width=3)
    _save(np.array(img), "soccer_ball.png")


def make_window_sky():
    w, h = 512, 256
    arr = np.zeros((h, w, 3), dtype=np.float32)
    y = np.linspace(0, 1, h)[:, None]
    # Bright sky gradient
    arr[:, :, 0] = 128 + 82 * y
    arr[:, :, 1] = 186 + 50 * y
    arr[:, :, 2] = 240 + 10 * y
    img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    # Soft clouds
    for cx, cy, rx, ry in ((110, 68, 56, 22), (145, 62, 42, 20),
                           (340, 82, 64, 24), (382, 76, 40, 18)):
        d.ellipse([cx - rx, cy - ry, cx + rx, cy + ry], fill=(248, 251, 255))
    # Distant cityscape + greenery
    for bx, bw, bh, c in ((20, 48, 70, (162, 178, 198)),
                          (80, 62, 92, (148, 166, 188)),
                          (290, 56, 86, (154, 172, 194)),
                          (370, 74, 68, (166, 182, 200))):
        d.rectangle([bx, h - 42 - bh, bx + bw, h - 38], fill=c)
    for tx, tr in ((55, 38), (180, 44), (240, 36), (430, 48), (485, 34)):
        d.ellipse([tx - tr, h - 68, tx + tr, h + 12], fill=(78, 134, 72))
    d.rectangle([0, h - 28, w, h], fill=(64, 118, 58))
    # White window frame & mullions
    d.rectangle([0, 0, w - 1, h - 1], outline=(244, 244, 242), width=14)
    d.line([(w // 2, 0), (w // 2, h)], fill=(244, 244, 242), width=10)
    d.line([(0, h // 2), (w, h // 2)], fill=(244, 244, 242), width=8)
    _save(np.array(img), "window_sky.png")


def make_door_wood():
    w, h = 256, 512
    make_wood("door_wood.png", (152, 108, 68), seed=15, grain_strength=9.0)
    img = Image.open(ASSETS / "door_wood.png")
    d = ImageDraw.Draw(img)
    # Recessed panels
    for y0, y1 in ((36, 224), (264, 468)):
        d.rectangle([34, y0, w - 34, y1], outline=(98, 68, 42), width=6)
        d.rectangle([42, y0 + 8, w - 42, y1 - 8], outline=(182, 138, 92), width=3)
    # Outer trim border
    d.rectangle([0, 0, w - 1, h - 1], outline=(88, 62, 38), width=6)
    _save(np.array(img), "door_wood.png")


def make_art_abstract():
    w, h = 256, 256
    img = Image.new("RGB", (w, h), (244, 236, 222))
    d = ImageDraw.Draw(img)
    # Sun + layered hills
    d.ellipse([116, 44, 198, 126], fill=(214, 108, 72))
    d.pieslice([-60, 120, 260, 320], 180, 360, fill=(96, 132, 114))
    d.pieslice([40, 150, 340, 340], 180, 360, fill=(58, 86, 98))
    d.rectangle([0, 0, w - 1, h - 1], outline=(232, 224, 208), width=12)
    _save(np.array(img), "art_abstract.png")


def make_backpack_fabric():
    make_fabric("backpack_fabric.png", (62, 84, 112), seed=21, amp=8.0)
    img = Image.open(ASSETS / "backpack_fabric.png")
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([38, 112, 218, 232], radius=18,
                        outline=(42, 58, 78), width=6)
    d.line([(48, 140), (208, 140)], fill=(195, 198, 204), width=5)
    d.rectangle([120, 134, 136, 148], fill=(215, 180, 92))
    d.rectangle([104, 72, 152, 86], fill=(168, 126, 78))
    _save(np.array(img), "backpack_fabric.png")


def make_leaf_and_pot():
    make_fabric("leaf_green.png", (52, 128, 58), seed=31, amp=5.0)
    img = Image.open(ASSETS / "leaf_green.png")
    d = ImageDraw.Draw(img)
    d.line([(128, 0), (128, 256)], fill=(82, 162, 74), width=5)
    for y in range(28, 240, 34):
        d.line([(128, y), (24, y - 24)], fill=(72, 148, 66), width=3)
        d.line([(128, y), (232, y - 24)], fill=(72, 148, 66), width=3)
    _save(np.array(img), "leaf_green.png")
    make_fabric("pot_terracotta.png", (176, 102, 72), seed=32, amp=6.0)


def _write_obj(path, verts, uvs, faces):
    # Compute smooth per-vertex normals so Gazebo Ogre2 shades PBR textures accurately.
    nx = [0.0] * len(verts)
    ny = [0.0] * len(verts)
    nz = [0.0] * len(verts)
    for f in faces:
        a, b, c = f[0][0] - 1, f[1][0] - 1, f[2][0] - 1
        ux, uy, uz = verts[b][0] - verts[a][0], verts[b][1] - verts[a][1], verts[b][2] - verts[a][2]
        vx, vy, vz = verts[c][0] - verts[a][0], verts[c][1] - verts[a][1], verts[c][2] - verts[a][2]
        fx = uy * vz - uz * vy
        fy = uz * vx - ux * vz
        fz = ux * vy - uy * vx
        for idx in (a, b, c):
            nx[idx] += fx
            ny[idx] += fy
            nz[idx] += fz
    lines = ["# Procedural lightweight mesh with normals"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in verts)
    lines.extend(f"vt {u:.5f} {v:.5f}" for u, v in uvs)
    for x, y, z in zip(nx, ny, nz):
        mag = math.sqrt(x * x + y * y + z * z)
        if mag > 1e-8:
            lines.append(f"vn {x/mag:.5f} {y/mag:.5f} {z/mag:.5f}")
        else:
            lines.append("vn 0.0 0.0 1.0")
    for f in faces:
        lines.append("f " + " ".join(f"{vi}/{ti}/{vi}" for vi, ti in f))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _lathe(name, profile, segs=20, double_sided=False):
    verts, uvs, faces = [], [], []
    n_rings = len(profile)
    for ri, (r, z) in enumerate(profile):
        v = ri / max(1, n_rings - 1)
        for si in range(segs + 1):
            u = si / segs
            a = u * math.tau
            verts.append((r * math.cos(a), r * math.sin(a), z))
            uvs.append((u, v))
    stride = segs + 1
    for ri in range(n_rings - 1):
        for si in range(segs):
            i0 = ri * stride + si + 1
            i1 = i0 + 1
            i2 = (ri + 1) * stride + si + 2
            i3 = (ri + 1) * stride + si + 1
            faces.append([(i0, i0), (i1, i1), (i2, i2)])
            faces.append([(i0, i0), (i2, i2), (i3, i3)])
            if double_sided:
                faces.append([(i0, i0), (i2, i2), (i1, i1)])
                faces.append([(i0, i0), (i3, i3), (i2, i2)])
    # For double-sided meshes, duplicate vertices for back faces with flipped normals
    # instead of mixing opposite windings on shared vertices (which cancels normals).
    if double_sided:
        base_n = len(verts)
        verts_out = list(verts) + list(verts)
        uvs_out = list(uvs) + list(uvs)
        faces_out = []
        for f in faces:
            if f[0][0] == f[1][0]:
                continue
            faces_out.append(f)
        for f in faces:
            faces_out.append([
                (f[0][0] + base_n, f[0][1] + base_n),
                (f[2][0] + base_n, f[2][1] + base_n),
                (f[1][0] + base_n, f[1][1] + base_n),
            ])
        _write_obj(ASSETS / name, verts_out, uvs_out, faces_out)
    else:
        _write_obj(ASSETS / name, verts, uvs, faces)


def make_meshes():
    # Curved umbrella canopy (dome)
    profile = []
    for k in range(7):
        t = k / 6.0
        r = 0.008 + 0.36 * math.sin(t * math.pi * 0.5)
        z = 1.24 - 0.24 * (1 - math.cos(t * math.pi * 0.5))
        profile.append((r, z))
    _lathe("umbrella_canopy.obj", profile, segs=16, double_sided=True)

    # Tapered drum lamp shade (double-sided open shell)
    _lathe("lamp_shade.obj", [(0.18, 0.0), (0.14, 0.28)], segs=20, double_sided=True)
    _lathe("desk_lamp_shade.obj", [(0.11, 0.0), (0.06, 0.14)], segs=18, double_sided=True)

    # Sculpted water bottle silhouette (base -> waist -> shoulder -> neck)
    bottle_prof = [
        (0.002, 0.0), (0.044, 0.0), (0.048, 0.02), (0.048, 0.11),
        (0.042, 0.15), (0.047, 0.18), (0.042, 0.21), (0.020, 0.245),
        (0.020, 0.275),
    ]
    _lathe("bottle_body.obj", bottle_prof, segs=18)

    # Tapered ceramic planter pot with lip
    pot_prof = [
        (0.005, 0.0), (0.115, 0.0), (0.155, 0.23), (0.168, 0.245),
        (0.168, 0.275), (0.145, 0.275), (0.140, 0.22),
    ]
    _lathe("vase_pot.obj", pot_prof, segs=18, double_sided=True)

    # Realistic fanned leaf cluster for potted plant
    verts, uvs, faces = [], [], []
    leaf_configs = [
        # (azimuth, length, width, start_z, tilt_up, droop)
        (0.0, 0.34, 0.13, 0.24, 0.55, 0.24),
        (0.9, 0.32, 0.12, 0.25, 0.42, 0.22),
        (1.8, 0.36, 0.13, 0.24, 0.50, 0.26),
        (2.7, 0.31, 0.12, 0.26, 0.46, 0.22),
        (3.6, 0.35, 0.13, 0.25, 0.58, 0.24),
        (4.5, 0.30, 0.12, 0.26, 0.44, 0.20),
        (5.4, 0.33, 0.12, 0.24, 0.52, 0.22),
        # Upper inner leaves
        (0.45, 0.26, 0.11, 0.28, 0.92, 0.15),
        (2.05, 0.27, 0.11, 0.28, 0.96, 0.16),
        (3.75, 0.25, 0.10, 0.28, 0.88, 0.14),
        (5.15, 0.26, 0.11, 0.28, 0.94, 0.15),
    ]
    for az, length, width, z0, tilt, droop in leaf_configs:
        ca, sa = math.cos(az), math.sin(az)
        px, py = -sa, ca
        base_idx = len(verts) + 1
        rows = [(0.0, 0.08), (0.28, 0.72), (0.58, 1.0), (0.82, 0.65), (1.0, 0.05)]
        for t, wf in rows:
            dist = length * t
            z = z0 + dist * math.sin(tilt) - droop * (t ** 2)
            r_xy = dist * math.cos(tilt)
            cx, cy = r_xy * ca, r_xy * sa
            hw = (width / 2.0) * wf
            # Left, center (slight crease), right
            verts.append((cx - px * hw, cy - py * hw, z))
            verts.append((cx, cy, z + 0.014 * wf))
            verts.append((cx + px * hw, cy + py * hw, z))
            uvs.append((0.0, t))
            uvs.append((0.5, t))
            uvs.append((1.0, t))
        for r in range(len(rows) - 1):
            a0 = base_idx + r * 3
            b0 = base_idx + (r + 1) * 3
            for c in range(2):
                i0, i1, i2, i3 = a0 + c, a0 + c + 1, b0 + c + 1, b0 + c
                faces.append([(i0, i0), (i1, i1), (i2, i2)])
                faces.append([(i0, i0), (i2, i2), (i3, i3)])
    # Duplicate leaf geometry with flipped winding for proper double-sided normals
    n_v = len(verts)
    verts_ds = list(verts) + list(verts)
    uvs_ds = list(uvs) + list(uvs)
    faces_ds = list(faces) + [
        [(f[0][0] + n_v, f[0][1] + n_v),
         (f[2][0] + n_v, f[2][1] + n_v),
         (f[1][0] + n_v, f[1][1] + n_v)]
        for f in faces
    ]
    _write_obj(ASSETS / "plant_leaves.obj", verts_ds, uvs_ds, faces_ds)


def ensure_assets():
    ASSETS.mkdir(parents=True, exist_ok=True)
    make_floor_oak()
    make_wall_plaster()
    make_wood("wood_walnut.png", (118, 78, 48), seed=3, grain_strength=8.5)
    make_wood("wood_light.png", (184, 142, 98), seed=4, grain_strength=7.0)
    make_fabric("fabric_sofa.png", (72, 86, 108), seed=5, amp=7.0)
    make_fabric("fabric_chair.png", (52, 62, 74), seed=6, amp=6.0)
    make_fabric("fabric_cushion.png", (196, 128, 76), seed=7, amp=6.5)
    make_rug_woven()
    make_monitor_screen()
    make_laptop_screen()
    make_keyboard_top()
    make_book_cover("book_red.png", (166, 44, 40), (112, 26, 24), (228, 192, 118))
    make_book_cover("book_blue.png", (38, 76, 142), (24, 52, 104), (218, 214, 196))
    make_book_cover("book_green.png", (44, 108, 72), (28, 76, 50), (228, 212, 168))
    make_bottle_label()
    make_soccer_ball()
    make_window_sky()
    make_door_wood()
    make_art_abstract()
    make_backpack_fabric()
    make_leaf_and_pot()
    make_meshes()


if __name__ == "__main__":
    ensure_assets()
    total = sum(p.stat().st_size for p in ASSETS.iterdir() if p.is_file())
    print(f"Generated {len(list(ASSETS.iterdir()))} assets in {ASSETS} ({total/1024:.1f} KB)")
