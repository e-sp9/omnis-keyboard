"""Status light under the 1.25u keys (right Enter, left Space) with each cap.

Primary data (read only):
    omnis-keyboard-pcb PR #13 (worktree warm-light-pcb, head 63d374ce): D23 = XINGLIGHT XL-1608WWC-06,
    1.6 x 0.8 x 0.6 mm on F.Cu.  Right Enter SK17 (76, 125.5) 11 deg, D23 (76.94, 130.34) 11 deg.
    Left Space SK17 (204, 125.5) 169 deg, D23 (204.94, 120.66) 169 deg.  KiCad X = 140 -/+ u, Y = 100 - v.
    In key coordinates that is (0, -4.93) for Enter (front hem) and (0, +4.93) for Space at 169 deg (rear hem);
    Space turned to 349 deg (the mirror of Enter) puts it at (0, -4.93).  Choc V2 LED window 5.50 x 2.95 mm.
    Main board top at w = -2.20 (params A-5.7.0), so the chip top is at w = -1.60.
Previous render conditions (scratch warmlight job): the window is cut through the lower housing and the
upper housing top above it diffuses the light (about 6 % transmitted, Lambertian).

Here the light leaves the upper housing from the patch above the window (Lambertian), bounces at most three
times on black PLA (cap, plate) and the housing (reflectance RHO), and is counted when it leaves the key.
Reported per cap: escaped share of the emitted light, share leaving on the LED side, and the width of the
lit hem band (10-90 % of the escaped light along that side), measured where the rays cross the case top
(w = 4.5).  The glare check casts rays from seated eye positions to the chip and reports any that reach it.
"""

from __future__ import annotations

import math

import numpy as np
import trimesh

import caps
import checks
import common
from common import P
from omnis_a import assembly, geom, parts, shell

N_RAYS = 400_000
RHO = {"cap": 0.05, "plate": 0.05, "housing": 0.06, "pcb": 0.08, "neighbour": 0.05, "led": 0.2}
BOUNCES = 3
OFFSET = 4.93
WINDOW = (5.50, 2.95)
LED = (1.6, 0.8, 0.6)
PCB_TOP = -2.20
CASES = (("enter", "right", -1), ("space349", "left", -1), ("space169", "left", +1))


def _mi():
    import mitsuba as mi
    if mi.variant() is None:
        mi.set_variant("metal_ad_rgb")
    return mi


def key_of(side: str):
    lay = assembly.layout(P, side)
    return lay, lay.key("enter" if side == "right" else "space")


def to_local(key, m):
    """Key-plane geometry into the key's own frame (stem axis at the origin, cap axes along x, y)."""
    return geom.move(m.translate((-key.u, -key.v, key.sink)), geom.rot_z(-key.rot), np.zeros(3))


def scene_parts(cap, side: str, sign: int, neighbours: dict) -> dict:
    lay, key = key_of(side)
    plate = checks.plate_local(side)
    plate = to_local(key, plate ^ geom.box(key.u - 30, key.u + 30, key.v - 30, key.v + 30, -6, 20))
    upper, lower = parts.switch(P)
    upper = upper - parts.stem(P).translate((0.0, 0.0, -3.0))
    cy = sign * OFFSET
    window = geom.box(-WINDOW[0] / 2, WINDOW[0] / 2, cy - WINDOW[1] / 2, cy + WINDOW[1] / 2, -P.sw_below - 0.1, 0.01)
    lower = lower - window
    pcb = geom.box(-30, 30, -30, 30, PCB_TOP - 1.6, PCB_TOP) - geom.box(-2.6, 2.6, -2.6, 2.6, -10, 10)
    led = geom.box(-LED[0] / 2, LED[0] / 2, cy - LED[1] / 2, cy + LED[1] / 2, PCB_TOP, PCB_TOP + LED[2])
    out = {"cap": cap, "plate": plate, "housing": upper + lower, "pcb": pcb, "led": led}
    nb = None
    for k in lay.keys:
        if k is key or k.kind == "voice" or math.hypot(k.u - key.u, k.v - key.v) > 32:
            continue
        shape = neighbours["T1"] if k.kind == "thumb" else neighbours["R2"]
        m = to_local(key, parts.place_on_key(P, k, shape))
        nb = m if nb is None else nb + m
    if nb is not None:
        out["neighbour"] = nb
    return out


def build_scene(items: dict):
    mi = _mi()
    d = {"type": "scene"}
    for name, m in items.items():
        me = m.to_mesh()
        tm = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)
        path = common.scratch("light") / f"{name}.ply"
        tm.export(path)
        d[name] = {"type": "ply", "filename": str(path), "face_normals": True, "id": name}
    scene = mi.load_dict(d)
    import drjit as dr
    ids = {int(dr.reinterpret_array(mi.UInt, mi.ShapePtr(s))[0]): s.id() for s in scene.shapes()}
    return scene, ids


def trace(scene, ids, o, d):
    mi = _mi()
    import drjit as dr
    ray = mi.Ray3f(mi.Point3f(o.T.astype(np.float32)), mi.Vector3f(d.T.astype(np.float32)))
    si = scene.ray_intersect(ray)
    valid = np.array(si.is_valid())
    p = np.array(si.p).T
    n = np.array(si.n).T
    sid = np.array(dr.reinterpret_array(mi.UInt, si.shape))
    names = np.array([ids.get(int(s), "") for s in sid])
    names[~valid] = ""
    return valid, p, n, names


def cosine(rng, normals):
    z = np.sqrt(rng.random(len(normals)))
    phi = rng.random(len(normals)) * 2 * np.pi
    r = np.sqrt(1 - z * z)
    a = np.where(np.abs(normals[:, 0:1]) < 0.9, np.array([[1.0, 0, 0]]), np.array([[0, 1.0, 0]]))
    x = np.cross(normals, a)
    x /= np.linalg.norm(x, axis=1, keepdims=True)
    y = np.cross(normals, x)
    return x * (r * np.cos(phi))[:, None] + y * (r * np.sin(phi))[:, None] + normals * z[:, None]


def emitter(rng, n: int, sign: int):
    """Points and normals on the housing surface above the LED window."""
    w, h = WINDOW
    xs = rng.uniform(-w / 2, w / 2, n)
    ys = sign * rng.uniform(OFFSET - h / 2, OFFSET + h / 2, n)
    a = np.abs(ys)
    half = P.sw_crown / 2
    slope = (P.sw_top - P.sw_shoulder) / ((P.sw_body - P.sw_crown) / 2)
    z = np.where(a <= half, P.sw_top, P.sw_top - (a - half) * slope)
    nrm = np.tile([0.0, 0.0, 1.0], (n, 1))
    chamfer = a > half
    k = 1 / math.sqrt(1 + slope * slope)
    nrm[chamfer] = np.column_stack([np.zeros(chamfer.sum()), sign * slope * k * np.ones(chamfer.sum()),
                                    k * np.ones(chamfer.sum())])
    pts = np.column_stack([xs, ys, z]) + nrm * 0.01
    return pts, nrm


def run_case(cap, width: float, side: str, sign: int, neighbours: dict, seed: int = 7) -> dict:
    items = scene_parts(cap, side, sign, neighbours)
    scene, ids = build_scene(items)
    rng = np.random.default_rng(seed)
    o, nrm = emitter(rng, N_RAYS, sign)
    d = cosine(rng, nrm)
    w = np.ones(N_RAYS)
    alive = np.ones(N_RAYS, bool)
    escaped_w = np.zeros(N_RAYS)
    exit_pt = np.full((N_RAYS, 2), np.nan)
    first = {}
    for bounce in range(BOUNCES + 1):
        idx = np.nonzero(alive)[0]
        if len(idx) == 0:
            break
        valid, p, n, names = trace(scene, ids, o[idx], d[idx])
        out = ~valid
        if bounce == 0:
            first = {k: int((names == k).sum()) for k in set(names) if k} | {"escaped": int(out.sum())}
        esc = idx[out]
        escaped_w[esc] = w[esc]
        # where the escaping ray crosses the case top
        oo, dd = o[esc], d[esc]
        t = np.where(dd[:, 2] > 1e-6, (P.top + 0.01 - oo[:, 2]) / np.maximum(dd[:, 2], 1e-6), 0.0)
        t = np.where(oo[:, 2] < P.top + 0.01, t, 0.0)
        exit_pt[esc] = (oo + dd * t[:, None])[:, :2]
        alive[esc] = False
        hit = idx[valid]
        if bounce == BOUNCES:
            alive[hit] = False
            break
        nn = n[valid]
        flip = (nn * d[hit]).sum(1) > 0
        nn[flip] *= -1
        rho = np.array([RHO.get(k, 0.05) for k in names[valid]])
        w[hit] *= rho
        o[hit] = p[valid] + nn * 1e-3
        d[hit] = cosine(rng, nn)
    total = escaped_w.sum() / N_RAYS
    ok = escaped_w > 0
    pts, ww = exit_pt[ok], escaped_w[ok]
    half_w, half_d = width / 2, caps.CAP_D / 2
    if sign < 0:
        on_side = pts[:, 1] < -half_d + 0.3
    else:
        on_side = pts[:, 1] > half_d - 0.3
    share = ww[on_side].sum() / ww.sum() if ww.sum() else 0.0
    band = None
    if on_side.any():
        xs, wx = pts[on_side, 0], ww[on_side]
        order = np.argsort(xs)
        c = np.cumsum(wx[order]) / wx.sum()
        band = (float(xs[order][np.searchsorted(c, 0.1)]), float(xs[order][np.searchsorted(c, 0.9)]))
    return dict(escaped=float(total), side_share=float(share), band=band,
                band_width=None if band is None else band[1] - band[0], first_hits=first,
                direct_escape=first.get("escaped", 0) / N_RAYS)


# ---- glare ---------------------------------------------------------------------------------------------

def eye_positions():
    """Seated eye positions in the pair frame: render.SEAT and a spread around it."""
    import render
    cfg = render.SEAT
    out = []
    for elev in (30.0, 38.0, 46.0, 54.0, 62.0):
        for dx in (-150.0, -75.0, 0.0, 75.0, 150.0):
            for dist in (400.0, 490.0, 600.0):
                o = np.array(render._orbit(dict(cfg, elevation=elev, distance=dist)))
                out.append(o + np.array([dx, 0.0, 0.0]))
    return np.array(out)


def pair_frame(side: str):
    """4x4 matrix from the half's desk frame to the render pair frame (render.pair)."""
    import render
    cfg = render.SEAT
    lay = assembly.layout(P, side)
    foot = geom.polygons(shell.foot_main(P, lay))[0]
    front = foot[foot[:, 1] < foot[:, 1].min() + 6.0]
    pivot = front[front[:, 0].argmax()]
    m = np.eye(4)
    m[:3, 3] = (-pivot[0], -pivot[1], 0.0)
    r = np.eye(4)
    r[:3, :3] = geom.rot_z(-cfg["yaw"])
    t = np.eye(4)
    t[:3, 3] = (-cfg["gap"] / 2.0, pivot[1], 0.0)
    out = t @ r @ m
    if side == "right":
        out = np.diag([-1.0, 1.0, 1.0, 1.0]) @ out
    return out


def key_frame(side: str):
    lay, key = key_of(side)
    rot, origin = shell.frame(P, lay)
    deck = np.eye(4)
    deck[:3, :3] = rot
    deck[:3, 3] = origin
    k = np.eye(4)
    k[:3, :3] = geom.rot_z(key.rot)
    k[:3, 3] = (key.u, key.v, -key.sink)
    return pair_frame(side) @ deck @ k


def glare(cap, side: str, sign: int, neighbours: dict) -> dict:
    items = scene_parts(cap, side, sign, neighbours)
    scene, ids = build_scene(items)
    inv = np.linalg.inv(key_frame(side))
    eyes = (inv @ np.c_[eye_positions(), np.ones(len(eye_positions()))].T).T[:, :3]
    gx, gy = np.meshgrid(np.linspace(-LED[0] / 2 + 0.05, LED[0] / 2 - 0.05, 9),
                         np.linspace(-LED[1] / 2 + 0.05, LED[1] / 2 - 0.05, 5))
    chip = np.column_stack([gx.ravel(), sign * OFFSET + gy.ravel(), np.full(gx.size, PCB_TOP + LED[2] + 1e-3)])
    seen = 0
    total = 0
    for e in eyes:
        d = chip - e
        d /= np.linalg.norm(d, axis=1, keepdims=True)
        o = np.tile(e, (len(chip), 1))
        valid, p, n, names = trace(scene, ids, o, d)
        reach = valid & (names == "led")
        seen += int(reach.sum())
        total += len(chip)
    return dict(eye_positions=len(eyes), rays=total, rays_reaching_chip=seen)


def run(manifest: dict) -> dict:
    fams = {"now": None, "A": "A7", "B": "b7", "C": "C7"}
    out = {}
    for fam, code in fams.items():
        shapes = checks.family_caps(fam, manifest)
        cap = shapes["T"]
        width = caps.CAP_W_125
        out[fam] = {}
        for name, side, sign in CASES:
            r = run_case(cap, width, side, sign, shapes)
            r["glare"] = glare(cap, side, sign, shapes)
            out[fam][name] = r
            print("light", fam, name, {k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()
                                       if k not in ("first_hits",)}, flush=True)
    for fam in ("A", "B", "C"):
        for name, _s, _g in CASES:
            out[fam][name]["vs_now"] = out[fam][name]["escaped"] / out["now"][name]["escaped"]
    return out


# ---- housing exposure from the seat ------------------------------------------------------------------------

def exposure(manifest: dict) -> dict:
    """Projected area (mm^2, measured on the key plane) of switch housing that a seated eye sees around the
    home, upper and lower keys of the left index column and the left Space, per family."""
    out = {}
    import render
    eye_pair = np.array(render._orbit(render.SEAT))
    for fam in ("now", "A", "B", "C"):
        shapes = checks.family_caps(fam, manifest)
        out[fam] = {}
        for name in ("c3r2", "c3r1", "c3r0", "space"):
            side = "left"
            lay = assembly.layout(P, side)
            key = lay.key(name)
            plate = checks.plate_local(side)
            local = lambda m: to_local(key, m)
            items = {}
            caps_all = None
            for k in lay.keys:
                if k.kind == "voice" or math.hypot(k.u - key.u, k.v - key.v) > 30:
                    continue
                m = local(parts.place_on_key(P, k, shapes[checks.role(k)]))
                caps_all = m if caps_all is None else caps_all + m
            upper, lower = parts.switch(P)
            hous = upper - parts.stem(P).translate((0.0, 0.0, -3.0))
            items["caps"] = caps_all
            items["plate"] = local(plate ^ geom.box(key.u - 30, key.u + 30, key.v - 30, key.v + 30, -6, 20))
            items["housing"] = hous
            scene, ids = build_scene(items)
            rot, origin = shell.frame(P, lay)
            deck = np.eye(4)
            deck[:3, :3], deck[:3, 3] = rot, origin
            k4 = np.eye(4)
            k4[:3, :3] = geom.rot_z(key.rot)
            k4[:3, 3] = (key.u, key.v, -key.sink)
            inv = np.linalg.inv(pair_frame(side) @ deck @ k4)
            eye = (inv @ np.r_[eye_pair, 1.0])[:3]
            g = np.linspace(-10, 10, 201)
            gx, gy = np.meshgrid(g, g)
            target = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, 1.0)])
            d = target - eye
            d /= np.linalg.norm(d, axis=1, keepdims=True)
            valid, p, n, names = trace(scene, ids, np.tile(eye, (len(target), 1)), d)
            cell = (g[1] - g[0]) ** 2
            out[fam][name] = dict(housing_mm2=float((names == "housing").sum() * cell),
                                  eye_key_frame=[float(x) for x in eye])
        print("exposure", fam, {k: round(v["housing_mm2"], 2) for k, v in out[fam].items()}, flush=True)
    return out
