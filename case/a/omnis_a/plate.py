"""プレート。キー面の座標で作る。印刷する向きも同じ（下面を造形面に置く）。

版A-4では右手のトラックボールを base の内側壁へ移したため、右手プレートは文字キー15個と
自然な親指位置のキー2個（Enter 1.5u + 外側 1u）だけのすっきりした構成になる。
"""

from __future__ import annotations

import numpy as np
from manifold3d import Manifold

from . import geom, layout as lay_mod, parts, shell
from .geom import EPS
from .layout import CRADLE, Key, Layout
from .params import Params

MIN_WALL = 0.75


def blank(p: Params, lay: Layout) -> Manifold:
    region = shell.seat_solid(p, lay) + shell.plug_solid(p, lay)
    return shell.exterior_solid(p, lay) ^ region


# ---- キーのくぼみとスイッチ穴 -----------------------------------------------------

def well_cut(p: Params, lay: Layout) -> Manifold:
    rects = list(lay_mod.well_rects(p, lay))
    cut = geom.union_all([geom.prism(geom.rect(*r), p.well_step, p.top + 5.0) for r in rects])
    size_f = p.sw_flange + 2 * p.flange_gap
    cut += geom.union_all([geom.prism(k.square(size_f), 0.0, p.well_step + 0.05) for k in lay.keys if k.kind != "voice"])
    c = p.well_chamfer
    for key in lay.keys:
        if key.kind == "voice":
            cut += geom.prism(key.square(size_f), -key.sink, p.top + 5.0)
            rects.append((key.u, key.v, size_f, size_f, key.rot))
    if c > 0:
        for u, v, w, d, rot in rects:
            cut += geom.loft(geom.rect(u, v, w, d, rot), p.top - c,
                             geom.rect(u, v, w + 2 * c, d + 2 * c, rot), p.top + EPS)
    return cut


def switch_hole(p: Params, key: Key) -> Manifold:
    return geom.prism(key.square(p.hole), p.bottom - 1.0, -key.sink + EPS)


def open_sides(p: Params, key: Key, plug: Manifold) -> tuple[int, ...]:
    z_ledge = -key.sink - parts.ledge(p, key)
    if z_ledge - p.bottom < 0.05:
        return ()
    h = p.hole / 2.0
    out = []
    for i in range(4):
        probe = geom.box(h, h + p.clip_d + MIN_WALL, -p.clip_w / 2.0, p.clip_w / 2.0, p.bottom, z_ledge)
        probe = geom.move(probe, geom.rot_z(90.0 * i + key.rot), np.array([key.u, key.v, 0.0]))
        if (probe - plug).volume() > 1e-6:
            out.append(i)
    return tuple(out)


def clip_reliefs(p: Params, key: Key, plug: Manifold) -> Manifold | None:
    z_ledge = -key.sink - parts.ledge(p, key)
    return parts.clip_relief(p, key, p.bottom - 1.0, z_ledge, open_sides(p, key, plug))


# ---- ホイールのまわり（左手）-------------------------------------------------------

def wheel_axle_span(p: Params, lay: Layout) -> tuple[float, float]:
    u0, u1, _v0, _v1 = lay.wheel
    return u0 - CRADLE, u1 + CRADLE


def wheel_window(p: Params, lay: Layout, shrink: float = 0.0) -> Manifold:
    u0, u1, v0, v1 = lay.wheel
    u0, u1 = u0 + shrink, u1 - shrink
    w_flat = lay_mod.wheel_flat_w(p)
    low, high = p.bottom - 1.0, p.top + 5.0
    pts = []
    for v in (v0, v1):
        pts += [(u0, v, low), (u0, v, high), (u1, v, high), (u1, v, w_flat),
                (u1 - max(0.0, w_flat - low), v, low)]
    return Manifold.hull_points(np.asarray(pts, dtype=float))


def wheel_pocket(p: Params, lay: Layout) -> Manifold:
    u0, u1, v0, v1 = lay.wheel
    r = min(p.pocket_r, (v1 - v0) / 2.0 - 0.1)
    core = geom.rect((u0 + u1) / 2.0, (v0 + v1) / 2.0, u1 - u0 - 2 * r, v1 - v0 - 2 * r)
    cut = wheel_window(p, lay) ^ geom.prism(geom.grow(core, r, round_=True), p.bottom - 2.0, p.top + 6.0)
    if p.pocket_ring > 0:
        cut += geom.loft(geom.grow(core, r, round_=True), p.top - p.pocket_ring_depth,
                         geom.grow(core, r + p.pocket_ring, round_=True), p.top + EPS)
    return cut


def wheel_axle_cut(p: Params, lay: Layout) -> Manifold:
    _u0, _u1, v0, v1 = lay.wheel
    vc = (v0 + v1) / 2.0
    w_axis = lay_mod.wheel_axis_w(p)
    slot_w = p.axle_d + 0.20
    a0, a1 = wheel_axle_span(p, lay)
    w_roof = min(w_axis + slot_w / 2.0, p.top - 0.8)
    return geom.box(a0, a1, vc - slot_w / 2.0, vc + slot_w / 2.0, p.bottom - 1.0, w_roof)


def wheel_pads(p: Params, lay: Layout) -> Manifold:
    _u0, _u1, v0, v1 = lay.wheel
    vc = (v0 + v1) / 2.0
    u_lo, u_hi = wheel_axle_span(p, lay)
    top = lay_mod.wheel_axis_w(p) - (p.axle_d / 2.0 + 0.3)
    strip = geom.box(u_lo, u_hi, vc - p.wheel_pad_r, vc + p.wheel_pad_r, p.bottom, top)
    return (strip ^ wheel_window(p, lay, shrink=-0.3)) - wheel_window(p, lay, shrink=p.wheel_pad)


def lip(p: Params, lay: Layout) -> Manifold:
    u0, u1, v0, v1 = lay.lip
    foot = geom.section([(u0, v0), (u1, v0), (u1, v1), (u0, v1)])
    crown = geom.grow(foot, -min(0.6, (u1 - u0) / 2.0 - 0.3))
    return geom.loft(foot, p.top - 0.5, crown, p.top + p.lip_h)


# ---- 全体 ----------------------------------------------------------------------

def plate(p: Params, lay: Layout) -> Manifold:
    through = well_cut(p, lay)
    plug = shell.plug_solid(p, lay)
    for key in lay.keys:
        through += switch_hole(p, key)
        relief = clip_reliefs(p, key, plug)
        if relief is not None:
            through += relief
    if lay.wheel is not None:
        through += wheel_pocket(p, lay) + wheel_axle_cut(p, lay)

    m = blank(p, lay)
    m -= through
    if lay.wheel is not None:
        m += wheel_pads(p, lay)
        if lay.lip is not None:
            m += lip(p, lay)
        m -= wheel_axle_cut(p, lay)
    return m


def printable(p: Params, lay: Layout) -> Manifold:
    m = plate(p, lay).translate((0.0, 0.0, p.plate_t))
    if lay.side == "right":
        m = m.mirror((1.0, 0.0, 0.0))
    return m
