"""Comparison renders (Mitsuba 3, metal_ad_rgb) and the plate map, written to renders/.

    python views.py                 # everything
    python views.py seat light      # some of: seat, section, homing, light, plate

The scene follows case/a/render.py (seat camera, key/fill/rim panels, black PLA caps, copper voice key) with
the off-white and charcoal case colours of the status-light renders, a trackball in the case colour and a
white studio floor.  Caps are the printed STLs turned back into the use frame (checks.use_frame).
"""

from __future__ import annotations

import json
import math
import pickle
import sys

import numpy as np
from PIL import Image, ImageDraw

import caps
import catalog
import checks
import common
import light
from common import P
import render as R                     # case/a/render.py
from omnis_a import assembly, geom, parts, shell
from omnis_a.section_views import font as jp_font

OUT = common.RENDER_DIR
FAMILIES = ("now", "A", "B", "C")
LABEL = {"now": "現行（A-5.7.7）", "A": "案A フラット極薄", "B": "案B 浅いシリンドリカル", "C": "案C 行別チルト"}
COLOURS = {
    "section": dict(case=[0.80, 0.78, 0.72], ball=[0.8, 0.8, 0.8], foot=[0.5, 0.5, 0.5], caps=[0.30, 0.30, 0.31]),
    "offwhite": dict(case=[0.765, 0.731, 0.661], ball=[0.80, 0.77, 0.71], foot=[0.62, 0.60, 0.56]),
    "charcoal": dict(case=[0.060, 0.061, 0.065], ball=[0.055, 0.056, 0.060], foot=[0.012, 0.012, 0.012]),
}
CAP_RGB = [0.026, 0.026, 0.028]


def materials(colour: str) -> dict:
    c = COLOURS[colour]
    m = {k: dict(v) for k, v in R.MATERIALS.items()}
    m["case"] = {"type": "principled", "base_color": {"type": "rgb", "value": c["case"]}, "roughness": 0.62,
                 "specular": 0.35}
    m["foot"] = {"type": "diffuse", "reflectance": {"type": "rgb", "value": c["foot"]}}
    m["ball"] = {"type": "principled", "base_color": {"type": "rgb", "value": c["ball"]}, "roughness": 0.32,
                 "specular": 0.5}
    m["caps"] = {"type": "principled", "base_color": {"type": "rgb", "value": c.get("caps", CAP_RGB)}, "roughness": 0.58,
                 "specular": 0.45}
    m["studio"] = {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.86, 0.86, 0.86]}}
    m["film"] = {"type": "principledthin", "base_color": {"type": "rgb", "value": [0.072] * 3},
                 "diff_trans": 5.0 / 3.0, "eta": 1.00001, "roughness": 0.95}
    return m


# ---- geometry ---------------------------------------------------------------------------------------

def halves() -> dict:
    path = common.scratch("views") / "halves.pkl"
    if path.exists():
        data = pickle.loads(path.read_bytes())
    else:
        data = {}
        for side in assembly.SIDES:
            h = R.populated(P, side, look=True)
            data[side] = {n: (np.asarray(m.to_mesh().vert_properties)[:, :3].copy(), np.asarray(m.to_mesh().tri_verts).copy())
                          for n, m in h.items() if n != "caps"}
        path.write_bytes(pickle.dumps(data))
    from manifold3d import Manifold, Mesh
    return {s: {n: Manifold(Mesh(vert_properties=v.astype(np.float32), tri_verts=t.astype(np.uint32)))
                for n, (v, t) in g.items()} for s, g in data.items()}


def pair_matrix(side: str, cfg=R.SEAT) -> np.ndarray:
    return light.pair_frame(side)


def move(m, mat):
    return m.transform(np.asarray(mat)[:3, :])


def key_world(side: str, key) -> np.ndarray:
    lay = assembly.layout(P, side)
    rot, origin = shell.frame(P, lay)
    deck = np.eye(4)
    deck[:3, :3], deck[:3, 3] = rot, origin
    k = np.eye(4)
    k[:3, :3] = geom.rot_z(key.rot)
    k[:3, 3] = (key.u, key.v, -key.sink)
    return deck @ k


def display_caps(fam: str, manifest: dict) -> dict:
    """Caps for whole-keyboard views.  Family B has no plain home-row cap on the plate (b5 carries the dot
    for comparison), so the plain one is built from the same parameters."""
    shapes = checks.family_caps(fam, manifest)
    if fam == "B":
        plain = caps.build(caps.family("B", "R2", **catalog.DISH))
        shapes = dict(shapes, R2=plain, T1=plain)
    return shapes


def keyboard(fam: str, manifest: dict, base: dict, extra=None) -> list:
    shapes = display_caps(fam, manifest)
    items = []
    for side in assembly.SIDES:
        lay = assembly.layout(P, side)
        pm = pair_matrix(side)
        groups = dict(base[side])
        if extra:
            groups = extra(side, groups)
        capm = None
        for k in lay.keys:
            if k.kind == "voice":
                continue
            m = move(shapes[checks.role(k)], key_world(side, k))
            capm = m if capm is None else capm + m
        groups["caps"] = capm
        for g, m in groups.items():
            items.append((f"{side}_{g}", R.GROUP_MATERIAL.get(g, g if g in ("film", "led") else "switch"), move(m, pm)))
    return items


# ---- shooting -----------------------------------------------------------------------------------------

def shoot(items, origin, target, size, spp, colour, fov=20.0, ortho=None, lights=None, up=(0, 0, 1),
          emitters=(), led_only=False, exposure=1.0, floor_z=0.0, studio=True):
    mi = R._mi()
    T = mi.ScalarTransform4f
    to_world = T().look_at(origin=list(origin), target=list(target), up=list(up))
    film = {"type": "hdrfilm", "width": size[0], "height": size[1], "rfilter": {"type": "gaussian"}}
    if ortho is None:
        sensor = {"type": "perspective", "fov": fov, "fov_axis": "x", "to_world": to_world, "film": film,
                  "sampler": {"type": "independent"}}
    else:
        sensor = {"type": "orthographic", "to_world": to_world @ T().scale([ortho / 2, ortho / 2, 1.0]),
                  "film": film, "sampler": {"type": "independent"}}
    scene = {"type": "scene", "sensor": sensor,
             "integrator": {"type": "ptracer" if led_only else "path", "max_depth": 8}}
    for name, bsdf in materials(colour).items():
        scene[f"mat_{name}"] = bsdf
    if studio:
        scene["floor"] = {"type": "rectangle", "to_world": T().translate([0, 0, floor_z]).scale([4000.0, 4000.0, 1.0]),
                          "bsdf": {"type": "ref", "id": "mat_studio"}}
    if not led_only:
        scene.update(lights if lights is not None else R._lights(mi, 1.0))
    for name, material, m in items:
        if m is None or m.is_empty():
            continue
        scene[name] = R._shape(name, material, m, False)
    for k, e in emitters:
        scene[k] = e
    loaded = mi.load_dict(scene)
    acc, done, seed = None, 0, 0
    while done < spp:
        n = min(64, spp - done)
        img = np.array(mi.render(loaded, spp=n, seed=seed))
        acc = img * n if acc is None else acc + img * n
        done += n
        seed += 1
    return acc / spp


def to_image(linear, exposure=1.0) -> Image.Image:
    return R._tonemap(linear, exposure)


def label(img: Image.Image, text: str, sub: str = "", size=34) -> Image.Image:
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, img.width, 58 + (34 if sub else 0)], fill=(255, 255, 255))
    d.text((22, 12), text, font=jp_font(size), fill=(30, 30, 30))
    if sub:
        d.text((22, 56), sub, font=jp_font(24), fill=(80, 80, 80))
    return img


def grid(images, cols, gap=8, bg=(255, 255, 255)) -> Image.Image:
    w, h = images[0].size
    rows = math.ceil(len(images) / cols)
    out = Image.new("RGB", (cols * w + (cols - 1) * gap, rows * h + (rows - 1) * gap), bg)
    for i, im in enumerate(images):
        out.paste(im, ((i % cols) * (w + gap), (i // cols) * (h + gap)))
    return out


def stack(images, gap=10) -> Image.Image:
    w = max(im.width for im in images)
    out = Image.new("RGB", (w, sum(im.height for im in images) + gap * (len(images) - 1)), (255, 255, 255))
    y = 0
    for im in images:
        out.paste(im, (0, y))
        y += im.height + gap
    return out


def save(img: Image.Image, name: str) -> None:
    OUT.mkdir(exist_ok=True)
    path = OUT / name
    if name.endswith(".jpg"):
        img.save(path, quality=92, subsampling=0, optimize=True)
    else:
        img.save(path, optimize=True)
    print("wrote", path, img.size, flush=True)


# ---- 1. seat view ---------------------------------------------------------------------------------------

def seat(manifest, spp=768):
    base = halves()
    cfg = dict(R.SEAT)
    size = (1200, 720)
    for colour in ("offwhite", "charcoal"):
        panels = []
        for fam in FAMILIES:
            items = keyboard(fam, manifest, base)
            lin = shoot(items, R._orbit(cfg), cfg["target"], size, spp, colour, fov=cfg["fov"])
            img = to_image(lin, 1.05 if colour == "offwhite" else 1.25)
            h = checks_heights(fam)
            panels.append(label(img, LABEL[fam], h))
        save(grid(panels, 2), f"seat_compare_{colour}.jpg")


def checks_heights(fam):
    res = json.loads((common.RESULT_DIR / "checks.json").read_text())["heights"][fam]
    if fam == "now":
        return f"天面 {res['R2']['top_max']:.1f} mm、ケース上面から {res['R2']['above_bezel_max']:.1f} mm"
    r = {k: res[k] for k in ("R1", "R2", "R3")}
    tops = "／".join(f"{r[k]['top_max']:.2f}" for k in ("R1", "R2", "R3"))
    return f"天面の最高点 上・中・下段 {tops} mm（現行 12.0）"


# ---- 2. section ----------------------------------------------------------------------------------------

def column_slice(m, u0):
    """Section of a key-plane Manifold by the plane u = u0, as polygons in (v, w)."""
    perm = np.array([[0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [1.0, 0.0, 0.0, 0.0]])
    cs = m.transform(perm).slice(u0)
    return [np.asarray(p) for p in cs.to_polygons()]


def section(manifest, spp=96):
    side = "left"
    lay = assembly.layout(P, side)
    col = [lay.key(f"c3r{r}") for r in (0, 1, 2)]
    u0 = col[0].u
    plate = checks.plate_local(side) ^ geom.box(u0 - 30, u0 + 30, -20, 60, -6, 20)
    up, low = parts.switch(P)
    hous = up - parts.stem(P).translate((0, 0, -3.0))
    fams = FAMILIES
    res = json.loads((common.RESULT_DIR / "checks.json").read_text())
    fin = json.loads((common.RESULT_DIR / "finger.json").read_text())
    width_mm, v_lo, v_hi = 66.0, -13.5, 45.0
    w_lo, w_hi = -3.8, 14.6
    scale = 26.0
    W, H = int((v_hi - v_lo) * scale), int((w_hi - w_lo) * scale)
    panels = []
    now_shapes = checks.family_caps("now", manifest)
    for fam in fams:
        shapes = checks.family_caps(fam, manifest)
        keyset = [(k, shapes[checks.role(k)]) for k in col]
        cut = geom.box(u0 - 40, u0, -40, 80, -10, 30)
        items = [("plate", "case", plate ^ cut)]
        for k, cap in keyset:
            items.append((f"cap_{k.name}", "caps", parts.place_on_key(P, k, cap) ^ cut))
            items.append((f"sw_{k.name}", "switch", (parts.place_on_key(P, k, hous) + parts.place_on_key(P, k, low)) ^ cut))
            items.append((f"stem_{k.name}", "switch", parts.place_on_key(P, k, parts.stem(P)) ^ cut))
        # camera on +u looking at -u, v to the right, w up (orthographic)
        centre = np.array([u0, (v_lo + v_hi) / 2, (w_lo + w_hi) / 2])
        lights = {"key": {"type": "directional", "direction": [-0.6, 0.3, -0.75],
                          "irradiance": {"type": "rgb", "value": [3.2] * 3}},
                  "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [0.55] * 3}}}
        lin = shoot(items, centre + np.array([200.0, 0, 0]), centre, (W, H), spp, "section", ortho=v_hi - v_lo,
                    lights=lights, studio=False)
        img = to_image(lin, 1.0).transpose(Image.FLIP_LEFT_RIGHT)
        d = ImageDraw.Draw(img)

        def px(v, w):
            return ((v - v_lo) * scale, (w_hi - w) * scale)

        # bezel level and current-cap outline (dashed), pressed outline (3.2 mm, thin)
        d.line([px(v_lo, P.top), px(v_hi, P.top)], fill=(150, 150, 150), width=1)
        for k, cap in keyset:
            for poly in column_slice(parts.place_on_key(P, k, now_shapes[checks.role(k)]), u0):
                pts = [px(v, w) for v, w in poly] + [px(*poly[0])]
                for a, b in zip(pts[::2], pts[1::2]):
                    d.line([a, b], fill=(200, 60, 40), width=2)
            for poly in column_slice(parts.place_on_key(P, k, cap, P.sw_travel), u0):
                d.line([px(v, w) for v, w in poly] + [px(*poly[0])], fill=(40, 110, 200), width=2)
        fz = jp_font(22)
        hrow = res["heights"][fam]
        for k, name in zip(col, ("R3", "R2", "R1")):
            h = hrow[name if name in hrow else "R2"]
            x, y = px(k.v, h["top_max"] + 0.6)
            tilt = ""
            if fam == "C" and name in ("R1", "R3"):
                tilt = f"　{catalog.ROW1_TILT if name == 'R1' else catalog.ROW3_TILT:+.1f}°"
            text = f"{h['top_max']:.2f} mm{tilt}".replace("-", "−")
            if fam != "now":
                text += f"（現行比 −{h['cut_vs_now_max']:.2f}）"
            box = d.textbbox((x, y), text, font=fz, anchor="mb")
            d.rectangle([box[0] - 6, box[1] - 4, box[2] + 6, box[3] + 4], fill=(255, 255, 255))
            d.text((x, y), text, font=fz, fill=(20, 20, 20), anchor="mb")
        fit = res["fit"][fam]
        sub = (f"3.2 mm 押下で天井裏 {fit['ceiling_32']:.2f} mm、公差端（3.6 mm＋ハウジング +0.10）で {fit['ceiling_end_tall']:.2f} mm"
               f"／隣キー最小すき間 {fit['min_pair_gap']:.2f} mm")
        panel = Image.new("RGB", (W, H + 96), (255, 255, 255))
        panel.paste(img, (0, 96))
        label(panel, LABEL[fam] + "　人差し指の列（手前から下段・中段・上段）", sub, size=30)
        panels.append(panel)
    leg = Image.new("RGB", (W, 90), (255, 255, 255))
    d = ImageDraw.Draw(leg)
    d.line([(30, 30), (90, 30)], fill=(200, 60, 40), width=3)
    d.text((100, 30), "現行キャップの断面（破線）", font=jp_font(22), fill=(40, 40, 40), anchor="lm")
    d.line([(440, 30), (500, 30)], fill=(40, 110, 200), width=3)
    d.text((510, 30), "3.2 mm 押したときの断面", font=jp_font(22), fill=(40, 40, 40), anchor="lm")
    d.line([(820, 30), (880, 30)], fill=(150, 150, 150), width=2)
    d.text((890, 30), "ケース上面（w = 4.5 mm）", font=jp_font(22), fill=(40, 40, 40), anchor="lm")
    d.text((30, 54), "断面が見やすいよう、キャップは灰色で描いた（実物は黒の PLA）。", font=jp_font(20), fill=(90, 90, 90), anchor="lt")
    save(stack(panels + [leg]), "section_compare.png")


# ---- 3. homing and dish close-ups -------------------------------------------------------------------------

def homing(manifest, spp=256):
    codes = [("now", "現行（A-5.7.7）keycap_1u"), ("A5", "案A 中段（天面下向き）"), ("b1", "案B 皿 0.5 mm（正立）"),
             ("C1", "案C 上段 +5.5°（天面下向き）"),
             ("A2", "案A くぼみ（天面下向き）"), ("A8", "案A 横バー（正立）"), ("A9", "案A 丸ドット（正立）"),
             ("b2", "案B 横バー（シリンドリカル皿）"), ("b5", "案B 丸ドット（同）"),
             ("C2", "案C くぼみ（天面下向き）"), ("C8", "案C 横バー（正立）"), ("C9", "案C 丸ドット（正立）")]
    panels = []
    size = (720, 540)
    for code, text in codes:
        cap = checks.current_cap("keycap_1u") if code == "now" else checks.use_frame(code, manifest)
        target = np.array([0.0, -0.5, 7.4 if code != "now" else 9.0])
        origin = target + np.array([0.0, -60.0, 44.0])
        lights = {"key": {"type": "directional", "direction": [0.85, 0.15, -0.5],
                          "irradiance": {"type": "rgb", "value": [5.5] * 3}},
                  "fill": {"type": "directional", "direction": [-0.3, 0.8, -0.5],
                           "irradiance": {"type": "rgb", "value": [0.9] * 3}},
                  "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [0.32] * 3}}}
        lin = shoot([("cap", "caps", cap)], origin, target, size, spp, "offwhite", fov=24.0, lights=lights,
                    floor_z=4.6)
        img = to_image(lin, 2.3)
        if code == "now":
            sub = "天面 12.0 mm（今回の比較の基準）"
        else:
            spec = manifest["caps"][code]["spec"]
            sub = f"{code}　天面 {spec['top_centre']:.2f} mm（中心）"
            if spec["homing"]:
                sub += f"、ホーミング中心 v = {spec['homing_v']:+.1f} mm".replace("-", "−")
        panels.append(label(img, text, sub, size=28))
    save(grid(panels, 4), "homing_dish_closeup.jpg")


# ---- 4. status light ---------------------------------------------------------------------------------------

def led_extra(side, groups, sign):
    lay, key = light.key_of(side)
    kw = key_world(side, key)
    cy = sign * light.OFFSET
    w, h = light.WINDOW
    hole = geom.box(-w / 2, w / 2, cy - h / 2, cy + h / 2, -P.sw_below - 0.2, P.sw_top + 0.5)
    hole = move(hole, kw)
    groups = dict(groups)
    groups["switch_upper"] = groups["switch_upper"] - hole
    groups["switch_lower"] = groups["switch_lower"] - hole
    film = geom.box(-w / 2, w / 2, cy - h / 2, cy + h / 2, P.sw_top - 0.15, P.sw_top - 0.05)
    groups["film"] = move(film, kw)
    return groups


def led_emitter(side, sign, pm, radiance):
    mi = R._mi()
    lay, key = light.key_of(side)
    kw = pm @ key_world(side, key)
    L, W, _H = light.LED
    m = kw @ np.array([[L / 2, 0, 0, 0], [0, W / 2, 0, sign * light.OFFSET], [0, 0, 1, light.PCB_TOP + light.LED[2]],
                       [0, 0, 0, 1]])
    return {"type": "rectangle", "to_world": mi.ScalarTransform4f(m),
            "emitter": {"type": "area", "radiance": {"type": "rgb", "value": radiance}}}


WARM = [1.0, 0.66, 0.34]
WARM_Y = 0.2126 * WARM[0] + 0.7152 * WARM[1] + 0.0722 * WARM[2]
ROOM_SCALE = 0.1           # about 30 lx on the desk (scale 1 is about 300 lx)
LED_MCD = 33.0             # standard duty 75 % (PCB DESIGN.md 9.5)


def lux_per_unit() -> float:
    """Desk illuminance (lx) per unit of render._lights at scale 1, from the previous status-light job:
    the panels are integrated over the desk and scaled so that scale 1 is 300 lx."""
    mi = R._mi()
    lights = R._lights(mi, 1)
    power = np.pi * lights["sky"]["radiance"]["value"][1]
    for n in ("key", "fill", "rim"):
        m = np.array(lights[n]["to_world"].matrix)
        ax, ay, az, c = m[:3].T
        x, y = np.meshgrid(*[np.linspace(-.999, .999, 600)] * 2)
        q = c + x[..., None] * ax + y[..., None] * ay
        dist = np.linalg.norm(q, axis=-1)
        power += lights[n]["emitter"]["radiance"]["value"][1] * np.mean(
            q[:, :, 2] * np.maximum(0, (-q @ az)) / dist ** 4) * 4 * np.linalg.norm(ax) * np.linalg.norm(ay)
    return 300.0 / power


def led_view(manifest, fam, colour, side, sign, base, spp_room=256, spp_led=1024, gain=1.0):
    pm = pair_matrix(side)
    items = keyboard(fam, manifest, base, extra=lambda s, g: led_extra(s, g, sign) if s == side else g)
    lay, key = light.key_of(side)
    tgt = (pm @ key_world(side, key) @ np.array([0.0, sign * 5.5, 5.0, 1.0]))[:3]
    eye = np.array(R._orbit(R.SEAT))
    dist = np.linalg.norm(tgt - eye)
    fov = math.degrees(2 * math.atan(32.0 / (2 * dist)))
    size = (900, 600)
    room = shoot(items, eye, tgt, size, spp_room, colour, fov=fov,
                 lights=R._lights(R._mi(), ROOM_SCALE))
    lum = LED_MCD * 1e-3 / (light.LED[0] * light.LED[1] * 1e-6) / lux_per_unit()
    em = led_emitter(side, sign, pm, [v / WARM_Y * lum * gain for v in WARM])
    glow = shoot(items, eye, tgt, size, spp_led, colour, fov=fov, emitters=[("led", em)], led_only=True)
    return room + glow


LIGHT_EXPOSURE = {"offwhite": 2.5, "charcoal": 4.0}


def lights_view(manifest):
    base = halves()
    for colour in ("offwhite", "charcoal"):
        panels = []
        for fam in FAMILIES:
            lin = led_view(manifest, fam, colour, "right", -1, base)
            r = json.loads((common.RESULT_DIR / "checks.json").read_text())["light"][fam]["enter"]
            sub = f"抜ける光 {r['escaped'] * 100:.2f}%（手前側 {r['side_share'] * 100:.0f}%、帯幅 {r['band_width']:.1f} mm）"
            if fam != "now":
                sub += f"　現行比 {r['vs_now']:.2f}"
            panels.append(label(to_image(lin, LIGHT_EXPOSURE[colour]), LABEL[fam] + "　右 Enter", sub, 28))
        save(grid(panels, 2), f"light_enter_{colour}.jpg")
    # left Space: 349 deg (front, like Enter) and the current 169 deg (rear) with family C and the current cap
    panels = []
    for fam in ("now", "C"):
        for name, sign in (("349°", -1), ("169°", +1)):
            lin = led_view(manifest, fam, "charcoal", "left", sign, base)
            key = "space349" if sign < 0 else "space169"
            r = json.loads((common.RESULT_DIR / "checks.json").read_text())["light"][fam][key]
            sub = f"抜ける光 {r['escaped'] * 100:.2f}%（LED 側 {r['side_share'] * 100:.0f}%）"
            panels.append(label(to_image(lin, LIGHT_EXPOSURE["charcoal"]), f"{LABEL[fam]}　左 Space {name}", sub, 28))
    save(grid(panels, 2), "light_space_349_169_charcoal.jpg")


# ---- 5. plate map -------------------------------------------------------------------------------------

FAM_RGB = {"A": (214, 120, 60), "B": (60, 130, 200), "C": (90, 160, 90)}


def plate_map(manifest):
    s = 7.0
    margin = 70
    W = int(180 * s) + 2 * margin
    H = int(180 * s) + 2 * margin + 356
    img = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(img)

    def px(x, y):
        return (margin + x * s, margin + (180 - y) * s)

    d.rectangle([px(0, 180), px(180, 0)], outline=(60, 60, 60), width=3, fill=(236, 236, 232))
    for gx in range(0, 181, 20):
        d.line([px(gx, 0), px(gx, 180)], fill=(222, 222, 218), width=1)
        d.line([px(0, gx), px(180, gx)], fill=(222, 222, 218), width=1)
        d.text(px(gx, -2), f"{gx}", font=jp_font(16), fill=(120, 120, 120), anchor="mt")
        d.text((margin - 8, px(0, gx)[1]), f"{gx}", font=jp_font(16), fill=(120, 120, 120), anchor="rm")
    for code, rec in manifest["caps"].items():
        m = checks.load(common.STL_DIR / rec["file"])
        cs = m.slice(0.05)
        x0, y0, _z0, x1, y1, _z1 = m.bounding_box()
        cx, cy = rec["x"] - (x0 + x1) / 2, rec["y"] - (y0 + y1) / 2
        fam = rec["spec"]["family"]
        col = FAM_RGB[fam]
        for poly in cs.to_polygons():
            d.polygon([px(x + cx, y + cy) for x, y in poly], fill=tuple(int(c * 0.35 + 255 * 0.65) for c in col),
                      outline=col)
        sp = rec["spec"]
        ox, oy = px(rec["x"], rec["y"])
        def boxed(xy, text, size, ink):
            b = d.textbbox(xy, text, font=jp_font(size), anchor="mm")
            d.rectangle([b[0] - 3, b[1] - 2, b[2] + 3, b[3] + 2], fill=(255, 255, 255))
            d.text(xy, text, font=jp_font(size), fill=ink, anchor="mm")

        boxed((ox, oy - 26), code, 30, (20, 20, 20))
        row = {"R1": "上段", "R2": "中段", "R3": "下段", "T": "1.25u"}[sp["row"]]
        orient = "下向き" if sp["orient"] == "down" else "正立"
        hom = {None: "", "bar": "・横バー", "dot": "・ドット", "dimple": "・くぼみ"}[sp["homing"]]
        tilt = f" {sp['tilt']:+.1f}°".replace("-", "−") if sp["tilt"] else ""
        boxed((ox, oy + 6), f"{row}{tilt}{hom}", 17, (30, 30, 30))
        lh = rec["settings"]["layer_height"]
        lh = "0.20/0.08" if sp["dish"] else lh
        boxed((ox, oy + 28), f"{orient} {lh}", 15, (70, 70, 70))
    d.text((margin, 18), "A1 mini 比較プレート（180 × 180 mm、上から見た図、数値は mm）", font=jp_font(30), fill=(20, 20, 20))
    d.text(px(90, -6), "↓ プリンターの正面", font=jp_font(18), fill=(90, 90, 90), anchor="mt")
    y = margin + int(180 * s) + 96
    lines = [
        ("A", "案A フラット極薄＋大 R：A1〜A7 は天面下向き（天面がテクスチャ PEI に接する）。",
              "A8・A9 は横バー・丸ドットを付けるため正立＋アイロニング。"),
        ("B", "案B 浅いシリンドリカル皿 0.5 mm：b1〜b7 はすべて正立。", "皿を含む上の 1.4 mm を 0.08 mm、その下を 0.20 mm で積層。"),
        ("C", "案C 行別チルト：上段 +5.5°・中段 0°・下段 −5.5°。C1〜C7 は天面下向き。",
              "C8・C9 は横バー・丸ドットを付けるため正立＋アイロニング。"),
    ]
    for fam, first, second in lines:
        d.rectangle([margin, y - 10, margin + 26, y + 16], fill=FAM_RGB[fam])
        d.text((margin + 40, y + 3), first, font=jp_font(20), fill=(30, 30, 30), anchor="lm")
        d.text((margin + 40, y + 31), second, font=jp_font(20), fill=(30, 30, 30), anchor="lm")
        y += 66
    d.text((margin, y + 4), "各帯の上の行＝人差し指の列、下の行＝中指の列（左から上段・中段・下段）。4 列目＝親指 1.25u、5 列目＝差し替え用。",
           font=jp_font(20), fill=(30, 30, 30))
    d.text((margin, y + 36), "識別刻印：天井の裏（スイッチ側）に番号を 0.2 mm 彫った。前後に裏返すと正しい向きで読める。",
           font=jp_font(20), fill=(30, 30, 30))
    save(img, "plate_map.png")


def main(which):
    manifest = json.loads((common.STL_DIR / "manifest.json").read_text())
    if not which or "plate" in which:
        plate_map(manifest)
    if not which or "section" in which:
        section(manifest)
    if not which or "homing" in which:
        homing(manifest)
    if not which or "seat" in which:
        seat(manifest)
    if not which or "light" in which:
        lights_view(manifest)


if __name__ == "__main__":
    main(sys.argv[1:])
