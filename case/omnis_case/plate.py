"""プレート。キー面の座標で作る。キーを載せる面を上にして一体で造形する。

左右とも文字キー15個と親指キー3個。内側から主親指キー（1.25u）、第2・第3親指キー（各1u）。
"""

from __future__ import annotations

import math

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom, layout as lay_mod, parts, shell
from .geom import EPS
from .layout import CRADLE, Key, Layout
from .params import Params

MIN_WALL = 0.75
THIN_WALL = 0.9   # 幅広キーのくぼみと隣のくぼみの間に残す壁の最小の幅（0.42 mm の線 2 本が入る）
JOIN_REACH = 0.5  # 壁の先を抜く三角形を、くぼみの中へ入れる量
JOIN_TIP = 0.3    # 三角形の先を、2 辺の延長の交点より手前へ出す量


def blank(p: Params, lay: Layout) -> Manifold:
    region = shell.seat_solid(p, lay) + shell.plug_solid(p, lay)
    return shell.exterior_solid(p, lay) ^ region


# ---- キーのくぼみとスイッチ穴 -----------------------------------------------------

def _edges(corners: np.ndarray) -> list[tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """長方形の 4 辺。(始点, 終点, 外向きの法線)。corners は反時計回り。"""
    out = []
    for i in range(4):
        a, b = corners[i], corners[(i + 1) % 4]
        t = (b - a) / np.linalg.norm(b - a)
        out.append((a, b, np.array([t[1], -t[0]])))
    return out


def _segment_gap(a0, a1, b0, b1) -> float:
    def point(q, s0, s1):
        t = np.clip(np.dot(q - s0, s1 - s0) / np.dot(s1 - s0, s1 - s0), 0.0, 1.0)
        return np.linalg.norm(q - (s0 + t * (s1 - s0)))
    return min(point(a0, b0, b1), point(a1, b0, b1), point(b0, a0, a1), point(b1, a0, a1))


def well_joins(p: Params, lay: Layout) -> CrossSection | None:
    """幅広キーのくぼみと隣のくぼみの間で、壁が THIN_WALL より細くなる先を抜く範囲。

    主親指キーと第2親指キーは向きが違うので、向かい合う 2 辺の間の壁はくさび形で、
    手前の端ほど細い（REV.0 で 0.25 mm）。幅広キーのくぼみを広げると、先はさらに細く、とがる。
    2 辺の延長が交わる点の少し手前から、壁の幅が THIN_WALL になる所までを三角形で抜き、壁の端を
    幅 THIN_WALL の平らな面で終わらせる。三角形の奥の 2 点はくぼみの中へ JOIN_REACH だけ入れ、
    くぼみの縁と辺を重ねない（重ねると STL に書いたあと閉じた形でなくなる）。
    """
    keys = [k for k in lay.keys if k.kind != "voice"]
    rects = dict(zip((k.name for k in keys), lay_mod.well_rects(p, lay), strict=True))
    out = None
    for k in keys:
        if k.cap_w <= p.cap + 1e-9:
            continue
        for o in keys:
            if o is k:
                continue
            for a0, a1, na in _edges(geom.rect_corners(*rects[k.name])):
                for b0, b1, nb in _edges(geom.rect_corners(*rects[o.name])):
                    if np.dot(na, nb) > -0.9 or _segment_gap(a0, a1, b0, b1) >= THIN_WALL:
                        continue
                    ua, ub = (a1 - a0) / np.linalg.norm(a1 - a0), (b1 - b0) / np.linalg.norm(b1 - b0)
                    # 2 辺の延長が交わる点 x
                    m = np.column_stack((ua, -ub))
                    if abs(np.linalg.det(m)) < 1e-9:
                        raise ValueError(f"{k.name} と {o.name} のくぼみの辺が平行で、壁の先を決められない")
                    ta, _tb = np.linalg.solve(m, b0 - a0)
                    x = a0 + ta * ua
                    # 交点から、2 辺の中点の向きへ。壁はこの向きに太くなる
                    da = geom.unit((a0 + a1) / 2.0 - x)
                    db = geom.unit((b0 + b1) / 2.0 - x)
                    half = math.acos(np.clip(np.dot(da, db), -1.0, 1.0)) / 2.0
                    reach = THIN_WALL / (2.0 * math.sin(half))      # 交点から、壁の幅が THIN_WALL になる所まで
                    qa = x + reach * da - JOIN_REACH * na
                    qb = x + reach * db - JOIN_REACH * nb
                    tip = x - JOIN_TIP * geom.unit(da + db)
                    tri = geom.section([tuple(tip), tuple(qa), tuple(qb)])
                    if tri.area() < 1e-6:
                        tri = geom.section([tuple(tip), tuple(qb), tuple(qa)])
                    # 交点が両方のくぼみより手前にある。縁に V 字の溝を残さないよう、
                    # 第2親指キーの手前の辺から 0.30 mm 内側で切り止める。
                    u, v, width, depth, angle = rects[o.name]
                    span = width + 2 * (THIN_WALL + JOIN_REACH + 1.0)
                    tri = tri ^ geom.rect(u, v, span, depth - 0.60, angle)
                    out = tri if out is None else out + tri
    return out


def reflector(p: Params, key: Key) -> Manifold:
    """Blind, splayed light shelf under the front lip of the SK17 cap."""
    lip = -key.cap_d / 2 - p.wide_well_gap
    sections = []
    for z, reach, width in ((p.top - 1.75, 0, p.light_length - 3),
                            (p.top, p.light_reach, p.light_length)):
        sections.extend((x, y, z) for x in (-width / 2, width / 2)
                        for y in (lip - reach, lip + .5))
    pocket = Manifold.hull_points(np.array(sections))
    return geom.move(pocket, geom.rot_z(key.rot), np.array([key.u, key.v, 0.]))


def well_cut(p: Params, lay: Layout) -> Manifold:
    rects = list(lay_mod.well_rects(p, lay))
    cut = geom.union_all([geom.prism(geom.rect(*r), p.well_step, p.top + 5.0) for r in rects])
    cut += reflector(p, lay.thumbs[0])
    joins = well_joins(p, lay)
    if joins is not None:
        cut += geom.prism(joins, p.well_step, p.top + 5.0)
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

def uncut(p: Params, lay: Layout) -> Manifold:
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
    from . import fasteners
    return fasteners.plate_back(p, m, lay.key("c4r1"))


# The stagger leaves just 1.2 mm between some opposing latch reliefs.
# Keep the complete grid and cut only the wider webs around its perimeter.
# (u, v, pad width, pad depth) in the unmirrored deck frame.
PADS = (
    (8.6, -26.5, 12.8, 8.8),  # Stop at v=-30.9, ahead of the RF keep-out at -32.5.
    (50.2, -13.8, 27.6, 2.4),
    (5.2, 33.6, 6.8, 6.4),
    (23.4, 37.6, 2.2, 5.6),
)
PAD_GAP = .40


def pockets() -> CrossSection:
    return geom.union_all(geom.grow(geom.rect(u, v, w, d), PAD_GAP, round_=True)
                          for u, v, w, d in PADS)


def plate(p: Params, lay: Layout) -> Manifold:
    return uncut(p, lay) - geom.prism(pockets(), -p.seat_t - EPS, -p.clip_t)


def printable(p: Params, lay: Layout) -> Manifold:
    m = plate(p, lay).translate((0., 0., p.seat_t))
    return geom.weld(m.mirror((1,0,0)) if lay.side == "right" else m)
