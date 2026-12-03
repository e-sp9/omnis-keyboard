"""外形、くびれ傾斜台（銀モノリス）、ウエイト内蔵薄型黒ベース（foot）、右手トラックボールのポッド。

版 A-5.3：右手の球を、手前壁と内側壁の角の 45° コーナーファセットへ移した。ファセットは角から張り出す
八角形の筒（ポッド）の端面で、銀モノリスと一体に作る。黒ベースはポッドの下まで多角形に広げる。

版 A-5.0（Plan B）：
- 50° チルトでもぽってり見えないよう、銀モノリスの内側壁下部を 38°、手前壁下部を 30° で
  大胆にくびれさせた（全斜面 45° 以内・サポート不要）。
- 底の黒ベース（foot）は厚さ 5.6 mm の薄型プレートとし、内側（親指側）へスマートに張り出して
  転倒防止の支点を確保。銀モノリス内部の底面側に市販 5 g 貼り付けバランスウエイト用の
  上面開きポケットを 2 列設け、ブリッジゼロ・底面完全フラット（マイクロサクション対応）を実現。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, JoinType, Manifold

from . import geom, layout as lay_mod, parts
from .geom import EPS, Plane
from .layout import Layout, make_layout
from .params import Params

MAINS = ("front", "cheek", "back", "diag", "outer")
SEAT_OVER = 1.2
CABLE_SHOULDER = 2.5
ROUND_STEP = 5.0
TERMINAL_REACH = math.ceil(parts.reach(parts.TERMINALS, parts.TERMINAL_D) * 10.0) / 10.0
LEG_REACH = math.ceil(parts.reach((parts.LEG,), parts.LEG_D) * 10.0) / 10.0
LEG_FLOOR = 0.6


# ---- 姿勢 ----------------------------------------------------------------------

def posture(tilt: float, slope: float) -> np.ndarray:
    a, b = math.radians(tilt), math.radians(slope)
    ev = np.array([0.0, math.cos(b), math.sin(b)])
    y = -math.sin(a) * math.tan(b)
    eu = np.array([math.sqrt(max(1.0 - y * y - math.sin(a) ** 2, 0.0)), y, math.sin(a)])
    return np.stack([eu, ev, np.cross(eu, ev)], axis=1)


def steepest(p: Params) -> float:
    return math.degrees(math.acos(posture(p.tilt, p.slope)[2, 2]))


@lru_cache(maxsize=32)
def base_height(p: Params) -> float:
    up = posture(p.tilt, p.slope)[2]
    steep = math.hypot(up[0], up[1])
    need = p.h_low
    for side in ("left", "right"):
        lay = make_layout(p, side)
        ref = np.array([lay.u_out, lay.v_front, p.top])

        def lift(point, gap: float) -> float:
            return p.floor_top + gap - float(up @ (np.asarray(point, dtype=float) - ref))

        inset = p.wall + p.plug_gap
        for u, v in ((lay.u_out + inset, lay.v_front + inset), (lay.u_in - inset, lay.v_front + inset),
                     (lay.u_in - inset, lay.v_back - inset), (lay.u_out + inset, lay.v_back - p.back_cut_v)):
            need = max(need, lift((u, v, p.bottom), 0.6))
        for key in lay.keys:
            w = -key.sink - p.sw_below
            corner = p.sw_body / 2.0 * (abs(up[0]) + abs(up[1]))
            need = max(need,
                       lift((key.u, key.v, w), p.clear_floor) + corner,
                       lift((key.u, key.v, w - p.sw_post), p.clear_floor) + 2.4 * steep,
                       lift((key.u, key.v, w - p.sw_pin), p.clear_floor) + TERMINAL_REACH * steep,
                       lift((key.u, key.v, w - p.sw_pin), LEG_FLOOR) + LEG_REACH * steep)
        if lay.wheel is not None:
            u0, u1, v0, v1 = lay.wheel
            for u in (u0, u1):
                need = max(need, lift((u, (v0 + v1) / 2.0, lay_mod.wheel_axis_w(p)), 0.6) + p.wheel_d / 2.0)
    return need


def frame(p: Params, lay: Layout) -> tuple[np.ndarray, np.ndarray]:
    rot = posture(p.tilt, p.slope)
    ref = np.array([lay.u_out, lay.v_front, p.top])
    return rot, np.array([0.0, lay.v_front, base_height(p)]) - rot @ ref


def to_world(p: Params, lay: Layout, m: Manifold) -> Manifold:
    rot, trans = frame(p, lay)
    return geom.move(m, rot, trans)


def world_point(p: Params, lay: Layout, uvw) -> np.ndarray:
    rot, trans = frame(p, lay)
    return rot @ np.asarray(uvw, dtype=float) + trans


# ---- 壁（キー面の座標）-----------------------------------------------------------

def _edges(p: Params, lay: Layout) -> list[tuple[str, np.ndarray, np.ndarray]]:
    diag = geom.unit((-p.back_cut_v, p.back_cut_u))
    return [
        ("front", np.array([0.0, lay.v_front]), np.array([0.0, -1.0])),
        ("cheek", np.array([lay.u_in, 0.0]), np.array([1.0, 0.0])),
        ("back", np.array([0.0, lay.v_back]), np.array([0.0, 1.0])),
        ("diag", np.array([lay.u_out + p.back_cut_u, lay.v_back]), diag),
        ("outer", np.array([lay.u_out, 0.0]), np.array([-1.0, 0.0])),
    ]


def _upright_slope(m2: np.ndarray, rot: np.ndarray, lean: float = 0.0) -> float:
    along = rot @ np.array([-m2[1], m2[0], 0.0])
    flat = geom.unit(np.cross(along, [0.0, 0.0, 1.0]))
    if flat @ (rot @ np.array([m2[0], m2[1], 0.0])) < 0:
        flat = -flat
    rise = geom.unit(np.cross(along, flat))
    if rise[2] < 0:
        rise = -rise
    tip = math.asin(min(1.0, math.sin(math.radians(lean)) / rise[2]))
    n = rot.T @ (math.cos(tip) * flat + math.sin(tip) * rise)
    return float(n[2] / math.hypot(n[0], n[1]))


def _plug_slope(p: Params, name: str) -> float:
    return -math.tan(math.radians(p.plug_kappa)) if name == "cheek" else 0.0


def _slope(p: Params, name: str, m2: np.ndarray, rot: np.ndarray, plug: bool) -> float:
    if plug:
        return _plug_slope(p, name)
    lean = p.cheek_lean if name == "cheek" else (p.outer_lean if name == "outer" else 0.0)
    return max(_upright_slope(m2, rot, lean), _plug_slope(p, name))


@lru_cache(maxsize=32)
def _nominal(p: Params, lay: Layout) -> tuple[dict, tuple]:
    rot = posture(p.tilt_nominal, p.slope_nominal)
    mains = {}
    for name, point, m2 in _edges(p, lay):
        s = _slope(p, name, m2, rot, plug=False)
        mains[name] = Plane.through((m2[0], m2[1], s), (point[0], point[1], p.top))
    corners = []
    for i, a in enumerate(MAINS):
        b = MAINS[(i + 1) % len(MAINS)]
        if float(mains[a].n @ mains[b].n) < math.cos(math.radians(30.0)):
            corners.append((a, b, geom.chamfer(mains[a], mains[b], p.chamfer_corner)))
    return mains, tuple(corners)


def _trace(pl: Plane, w: float) -> tuple[np.ndarray, float]:
    k = math.hypot(pl.n[0], pl.n[1])
    return np.array([pl.n[0], pl.n[1]]) / k, (pl.d - pl.n[2] * w) / k


def walls(p: Params, lay: Layout, tilt: float | None = None, slope: float | None = None,
          plug: bool = False) -> list[tuple[str, Plane]]:
    rot = posture(p.tilt if tilt is None else tilt, p.slope if slope is None else slope)
    mains0, corners0 = _nominal(p, lay)
    w_seam = p.top - p.seam
    mains = {}
    for name in MAINS:
        m2, dist = _trace(mains0[name], w_seam)
        s = _slope(p, name, m2, rot, plug)
        mains[name] = Plane.through((m2[0], m2[1], s), (m2[0] * dist, m2[1] * dist, w_seam))
    out = [(name, mains[name]) for name in MAINS]
    for a, b, pl0 in corners0:
        m2, dist = _trace(pl0, w_seam)
        edge = np.cross(mains[a].n, mains[b].n)
        n = np.cross(np.array([-m2[1], m2[0], 0.0]), edge)
        if n[0] * m2[0] + n[1] * m2[1] < 0:
            n = -n
        out.append((f"{a}-{b}", Plane.through(n, (m2[0] * dist, m2[1] * dist, w_seam))))
    return out


# ---- プレートの外形（キー面の座標）-------------------------------------------------

@dataclass(frozen=True)
class Exterior:
    top: Plane
    walls: tuple
    bands: tuple
    softs: tuple
    rounds: tuple

    @property
    def all(self) -> tuple:
        return (self.top,) + tuple(pl for _n, pl in self.walls) + self.bands + self.softs + self.rounds


def corner_fans(p: Params, lay: Layout) -> list[tuple[str, float, tuple]]:
    if p.corner_blend <= 0.0:
        return []
    mains0, corners0 = _nominal(p, lay)
    chamfered = {(a, b) for a, b, _pl in corners0}
    out = []
    for i, a in enumerate(MAINS):
        b = MAINS[(i + 1) % len(MAINS)]
        na, nb = mains0[a].n, mains0[b].n
        turn = math.acos(float(np.clip(na @ nb, -1.0, 1.0)))
        if turn < math.radians(1.0):
            continue
        half = turn / 2.0
        radius = (p.chamfer_corner * math.sin(half) * math.cos(half) / (1.0 - math.cos(half))
                  if (a, b) in chamfered else p.corner_blend)
        edge = geom.unit(np.cross(na, nb))
        centre = np.linalg.solve(np.array([na, nb, edge]), [mains0[a].d - radius, mains0[b].d - radius, 0.0])
        steps = max(2, math.ceil(math.degrees(turn) / ROUND_STEP - 1e-9))
        fan = []
        for k in range(1, steps):
            phi = turn * k / steps
            if (a, b) in chamfered and abs(phi - half) < 1e-9:
                continue
            n = (math.sin(turn - phi) * na + math.sin(phi) * nb) / math.sin(turn)
            fan.append(Plane(n, float(n @ centre) + radius))
        out.append((f"{a}-{b}", radius, tuple(fan)))
    return out


def exterior(p: Params, lay: Layout) -> Exterior:
    top = Plane((0.0, 0.0, 1.0), p.top)
    ws = tuple(walls(p, lay, p.tilt_nominal, p.slope_nominal))
    bands = tuple(geom.chamfer(top, pl, p.chamfer_top) for _n, pl in ws)
    softs = []
    if p.chamfer_soft > 0.0:
        for (_n, pl), band in zip(ws, bands):
            softs += [geom.chamfer(top, band, p.chamfer_soft), geom.chamfer(band, pl, p.chamfer_soft)]
    rounds = []
    for _name, _radius, fan in corner_fans(p, lay):
        for pl in fan:
            band = geom.chamfer(top, pl, p.chamfer_top)
            rounds.append(band)
            if p.chamfer_soft > 0.0:
                rounds.append(geom.chamfer(top, band, p.chamfer_soft))
    return Exterior(top, ws, bands, tuple(softs), tuple(rounds))


def exterior_solid(p: Params, lay: Layout) -> Manifold:
    return geom.convex(exterior(p, lay).all)


def seam_outline(p: Params, lay: Layout) -> CrossSection:
    return exterior_solid(p, lay).slice(p.top - p.seam).simplify(geom.TINY)


def seat_levels(p: Params) -> tuple[float, float]:
    w_seam = p.top - p.seam
    return w_seam, w_seam - (p.wall - p.seat_land)


def seat_solid(p: Params, lay: Layout) -> Manifold:
    outline = seam_outline(p, lay)
    w_seam, w_low = seat_levels(p)
    above = geom.box(-geom.BIG, geom.BIG, -geom.BIG, geom.BIG, w_seam, w_seam + 60.0)
    cone = geom.loft(geom.grow(outline, -(p.wall + SEAT_OVER)), w_low - SEAT_OVER,
                     geom.grow(outline, -p.seat_land), w_seam + EPS)
    return above + cone


def plug_solid(p: Params, lay: Layout, shrink: float = 0.0) -> Manifold:
    inset = p.wall + p.plug_gap + shrink
    _w_seam, w_low = seat_levels(p)
    corner_r = 1.0
    outline = geom.grow(geom.grow(seam_outline(p, lay), -(inset + corner_r)), corner_r, round_=True)
    straight = geom.prism(outline, p.bottom, w_low + EPS)
    leaning = [pl.shifted(-inset) for _n, pl in walls(p, lay, plug=True) if abs(pl.n[2]) > 1e-9]
    return straight ^ geom.convex(leaning) if leaning else straight


# ---- 机の座標での外形（くびれ面を含む）-------------------------------------------

def _reach(wall: Plane, z: float) -> tuple[np.ndarray, float]:
    flat = geom.unit((wall.n[0], wall.n[1], 0.0))
    return flat, (wall.d - wall.n[2] * z) / float(wall.n @ flat)


def _riser(wall: Plane, z1: float, inset: float) -> Plane:
    flat, reach = _reach(wall, z1)
    return Plane(flat, reach - inset)


def _world_sides(p: Params, lay: Layout) -> list[tuple[str, Plane]]:
    rot, trans = frame(p, lay)
    return [(name, pl.moved(rot, trans)) for name, pl in walls(p, lay)]


def _undercut_planes(p: Params, lay: Layout) -> list[tuple[str, Plane]]:
    """Plan B のくびれ面（内側壁下部 38°・手前壁下部 30°）。どちらも 45° 以内でサポート不要。"""
    sides = dict(_world_sides(p, lay))
    out: list[tuple[str, Plane]] = []
    if p.cheek_under_deg > 0.0 and p.cheek_under_z > p.foot_h + 1.0:
        cheek = sides["cheek"]
        flat, reach = _reach(cheek, p.cheek_under_z)
        a = math.radians(p.cheek_under_deg)
        n = math.cos(a) * flat + np.array([0.0, 0.0, -math.sin(a)])
        out.append(("cheek_under", Plane.through(n, reach * flat + np.array([0.0, 0.0, p.cheek_under_z]))))
    if p.front_under_deg > 0.0 and p.front_under_z > p.foot_h + 1.0:
        front = sides["front"]
        flat, reach = _reach(front, p.front_under_z)
        a = math.radians(p.front_under_deg)
        n = math.cos(a) * flat + np.array([0.0, 0.0, -math.sin(a)])
        out.append(("front_under", Plane.through(n, reach * flat + np.array([0.0, 0.0, p.front_under_z]))))
    return out


def wall_leans(p: Params, lay: Layout) -> dict[str, float]:
    rot, trans = frame(p, lay)
    return {name: math.degrees(math.asin(float(pl.moved(rot, trans).n[2])))
            for name, pl in walls(p, lay) if name in MAINS}


def body(p: Params, lay: Layout) -> Manifold:
    """銀モノリス本体（z = foot_h から上、くびれ面込み）。"""
    planes = ([pl for _n, pl in _world_sides(p, lay)]
              + [pl for _n, pl in _undercut_planes(p, lay)]
              + [_lid(p, lay), Plane((0.0, 0.0, -1.0), -p.foot_h)])
    return geom.convex(planes)


# ---- 右手・手前内側の角のコーナーファセット（トラックボールのポッド）--------------------
#
# 版 A-5.3：球を手前壁と内側壁の角へ移した。角の法線（2 枚の壁の外向きの法線を足した向き。
# 手前内側へ 45°、上向き約 21°）に垂直な平らな面（コーナーファセット）に窓を開け、カップを面一に
# 嵌める。窓は幅 59 mm あり、角を削った面には収まらないので、角から張り出す八角形の筒（ポッド）を
# 銀モノリスと一体に作り、その端面をファセットにする。筒はファセットの法線に沿って奥へ伸び、
# 傾斜台に埋まる。筒の下は 41° の 2 枚の斜面（窓の八角形の下の角と同じ向き）で黒ベースへ下りる。
# 筒の上は水平な天井（橋 10 mm 以内）と 44° の切妻で、外面の上端は傾斜台の上面の稜線より低い。
# 筒の上の奥は、プレートとの合わせ目の pod_under_seam 下でキー面と平行に切り、プレートの縁へ細く
# 尖って寄らないようにする。筒の奥は傾斜台に埋まった所で切る（pod_depth）。

def facet_normal(p: Params, lay: Layout) -> np.ndarray:
    """コーナーファセットの外向きの法線（机の座標、右手は反転する前）。"""
    sides = dict(_world_sides(p, lay))
    return geom.unit(sides["front"].n + sides["cheek"].n)


def ball_centre(p: Params) -> np.ndarray:
    """球の中心（机の座標、右手は反転する前）。"""
    return np.array([p.ball_x, p.ball_y, p.ball_z], dtype=float)


def ball_cup_frame(p: Params, lay: Layout) -> tuple[np.ndarray, np.ndarray]:
    """カップの座標の向きと原点。

    カップの座標は、x と y がファセットの面内（y は面内でいちばん上がる向き）、z がファセットの
    外面から奥へ向かう向き。原点はファセットの外面の上で、球の中心の真正面。
    """
    bz = facet_normal(p, lay)
    by = geom.unit(np.array([0.0, 0.0, 1.0]) - float(bz[2]) * bz)
    bx = geom.unit(np.cross(by, bz))
    rot_cup = np.stack([-bx, by, -bz], axis=1)
    return rot_cup, ball_centre(p) + parts.ball_cup_centre_z(p) * bz


def ball_cup_down(p: Params, lay: Layout) -> np.ndarray:
    """組んだ姿勢での重力の向き（カップの座標）。"""
    rot_cup, _origin = ball_cup_frame(p, lay)
    return rot_cup.T @ np.array([0.0, 0.0, -1.0])


def ball_cup(p: Params, lay: Layout) -> Manifold:
    """右手のトラックボールカップ（カップの座標＝印刷する向き）。支持突起は組んだ姿勢の重力に合わせる。"""
    return parts.ball_cup(p, ball_cup_down(p, lay))


def keel_angle(p: Params, lay: Layout) -> float:
    """ポッドの下の斜面の、ファセット面内での向き（-y から測った角度、度）。

    実オーバーハングが ball_keel になるように決める。面内で φ 傾いた斜面の外向きの法線は
    下向きに by_z·cos φ だけ傾くので、sin(ball_keel) = by_z·cos φ。
    """
    rot_cup, _origin = ball_cup_frame(p, lay)
    by_z = float(rot_cup[2, 1])
    return math.degrees(math.acos(min(1.0, math.sin(math.radians(p.ball_keel)) / by_z)))


def pod_top(p: Params, lay: Layout) -> float:
    """ポッドの外面の上端の高さ（机の座標）。窓の屋根の上に、通路のすき間と壁の厚みだけ載る。"""
    rot_cup, origin = ball_cup_frame(p, lay)
    return float(origin[2] + rot_cup[2, 1] * parts.ball_window_top(p) + p.ball_chan_gap + p.wall)


def _far_sides(p: Params, lay: Layout) -> list[tuple[str, Plane]]:
    """ポッドを傾斜台の奥・外側に突き抜けさせないための、傾斜台の向こう側の壁。"""
    skip = ("front", "cheek", "front-cheek")
    return [(name, pl) for name, pl in _world_sides(p, lay) if name not in skip]


def _lid(p: Params, lay: Layout) -> Plane:
    """銀モノリスの上のふた（プレートとの合わせ目の 1 mm 上。そこから上は座ぐりで抜く）。"""
    rot, trans = frame(p, lay)
    return Plane((0.0, 0.0, 1.0), p.top - p.seam + 1.0).moved(rot, trans)


@lru_cache(maxsize=32)
def pod_depth(p: Params, lay: Layout) -> float:
    """ポッドを奥で切る深さ（カップの座標の z）。

    ポッドの筒はファセットの法線に沿って奥へ伸び、傾斜台の中に埋まる。傾斜台の外へ出ている所の
    いちばん奥より 3 mm 奥で切る（切り口は傾斜台の中に隠れ、外からは見えない）。
    """
    rot_cup, origin = ball_cup_frame(p, lay)
    out = geom.convex(_pod_planes(p, lay, 0.0, clip=False)) - body(p, lay)
    deepest = 0.0
    for piece in out.decompose():
        if piece.volume() < 1.0:                       # 同じ面どうしが重なる所にできる厚み 0 の切れ端
            continue
        v = np.asarray(piece.to_mesh().vert_properties)[:, :3]
        deepest = max(deepest, float(((v - origin) @ rot_cup[:, 2]).max()))
    return deepest + 3.0


def _pod_planes(p: Params, lay: Layout, inset: float, clip: bool = True) -> list[Plane]:
    """ポッドの外形（inset = 0）か、壁の厚みだけ内へ引いた空洞（inset = p.wall）の面。"""
    rot_cup, origin = ball_cup_frame(p, lay)

    def cup(a, b: float) -> Plane:                     # カップの座標で a·(x, y, z) <= b
        a = geom.unit(a)
        n = rot_cup @ a
        return Plane(n, b + float(n @ origin))

    hw = p.ball_win_hw
    rim = p.ball_chan_gap + p.wall                     # カップの外形から、ポッドの外面まで
    gn, gd = parts.ball_window_gable(p)
    phi = math.radians(keel_angle(p, lay))
    keel = parts.ball_cup_keel(p, phi)
    side = hw + p.ball_flange + rim
    out = [
        cup((0.0, 0.0, -1.0), -inset),                                   # ファセット
        cup((1.0, 0.0, 0.0), side - inset),                              # 左右
        cup((-1.0, 0.0, 0.0), side - inset),
        cup((gn[0], gn[1], 0.0), gd + rim - inset),                      # 切妻
        cup((-gn[0], gn[1], 0.0), gd + rim - inset),
        cup((math.sin(phi), -math.cos(phi), 0.0), keel + rim - inset),   # 下の斜面
        cup((-math.sin(phi), -math.cos(phi), 0.0), keel + rim - inset),
        Plane((0.0, 0.0, 1.0), pod_top(p, lay) - inset),                 # 水平な上端
        Plane((0.0, 0.0, -1.0), -(p.foot_h if inset <= 0.0 else p.foot_h - 2.0)),
    ]
    for name, pl in _far_sides(p, lay):
        out.append(pl.shifted(-(inset + (_wall_extra(name) if inset > 0.0 else 0.0))))
    out.append(_lid(p, lay).shifted(-inset))
    # 上の奥はキー面と平行に、合わせ目の pod_under_seam 下で切る（プレートの縁へ細く尖って寄らない）
    rot, trans = frame(p, lay)
    out.append(Plane((0.0, 0.0, 1.0), p.top - p.seam - p.pod_under_seam - inset).moved(rot, trans))
    if clip:
        out.append(cup((0.0, 0.0, 1.0), pod_depth(p, lay)))                  # 奥の切り口（傾斜台の中）
    return out


def pod(p: Params, lay: Layout) -> Manifold:
    """角から張り出すポッドの外形（中身の詰まった形）。"""
    return geom.convex(_pod_planes(p, lay, 0.0))


def pod_cavity(p: Params, lay: Layout) -> Manifold:
    """ポッドの空洞。下は黒ベースへ開いていて、カップはここを通ってファセットの窓へ差し込む。"""
    return geom.convex(_pod_planes(p, lay, p.wall))


def ball_window(p: Params, lay: Layout) -> Manifold:
    rot_cup, origin = ball_cup_frame(p, lay)
    cut = (geom.prism(parts.ball_arch_section(p, delta=0.0), -6.0, p.wall + 6.0)
           + parts.ball_snap_detents(p, expand=0.10))
    return geom.move(cut, rot_cup, origin)


# ---- 薄型ウエイト内蔵黒ベース（foot）----------------------------------------------

def _wall_extra(name: str) -> float:
    if "-" in name or "under" in name:
        return 0.12
    return 0.06 if name == "diag" else 0.0


def _tent_cavity(p: Params, lay: Layout) -> Manifold:
    all_walls = _world_sides(p, lay) + _undercut_planes(p, lay)
    inner = [pl.shifted(-(p.wall + _wall_extra(name))) for name, pl in all_walls]
    inner.append(Plane((0.0, 0.0, -1.0), -(p.foot_h - 2.0)))
    return geom.convex(inner)


def cavity(p: Params, lay: Layout) -> Manifold:
    """銀モノリス内部の空洞。全外壁（くびれ面含む）から p.wall 内側に抜く。右手はポッドの空洞もつなぐ。"""
    m = _tent_cavity(p, lay)
    if lay.has_side_ball:
        m += pod_cavity(p, lay)
    return m


def base_cavity_outline(p: Params, lay: Layout) -> CrossSection:
    """銀モノリス底面（z = foot_h）での空洞開口輪郭（黒ベースの位置決めリブ基準）。"""
    return cavity(p, lay).slice(p.foot_h + 0.05).simplify(geom.TINY)


FOOT_CORNER = 2.2   # 黒ベースの角の C 面


def _foot_main(p: Params, lay: Layout) -> CrossSection:
    """傾斜台の下の黒ベースの輪郭（凸）。

    外側・手前・奥は銀ケースの最大幅より foot_inset 引っ込め、内側（親指側）は
    foot_wing_x まで薄くスマートに張り出して 50° チルトの転倒防止支点とする。
    """
    sides = dict(_world_sides(p, lay))
    # 外・手前・奥・斜め奥は壁下端（foot_h）から foot_inset 引っ込む（手前はくびれ前で測る）
    planes = []
    for name, pl in sides.items():
        if name == "cheek":
            # 内側は転倒防止ウイング（foot_wing_x）まで広げる
            _, reach_cheek = _reach(pl, p.foot_h)
            wing = max(p.foot_wing_x, reach_cheek - p.foot_inset)
            planes.append(Plane((1.0, 0.0, 0.0), wing))
        elif "-" in name and "cheek" in name:
            # 内側角の面取りはウイング角へ移す（後で角落とし）
            continue
        else:
            planes.append(_riser(pl, p.foot_h, p.foot_inset))
    # 内側ウイングの手前・奥角も C 面で揃える
    front_r = _riser(sides["front"], p.foot_h, p.foot_inset)
    back_r = _riser(sides["back"], p.foot_h, p.foot_inset)
    wing_pl = next(pl for pl in planes if abs(pl.n[0] - 1.0) < 1e-6)
    planes += [geom.chamfer(front_r, wing_pl, FOOT_CORNER), geom.chamfer(wing_pl, back_r, FOOT_CORNER)]
    slab = geom.convex(planes + [Plane((0.0, 0.0, 1.0), p.foot_h), Plane((0.0, 0.0, -1.0), 0.0)])
    return slab.slice(0.1).simplify(geom.TINY)


def _foot_corner_wing(p: Params, lay: Layout) -> CrossSection:
    """右手のポッドの下へ広げる黒ベースの輪郭（凸）。

    ポッドを真上から見た影から、ほかの辺と同じ foot_inset だけ引っ込め、角を C 面で落とす。
    """
    shadow = pod(p, lay).project().simplify(geom.TINY)
    inner = geom.grow(shadow, -(p.foot_inset + FOOT_CORNER))
    wing = inner.offset(FOOT_CORNER, JoinType.Square).simplify(geom.TINY)
    # ポッドは傾斜台の中を奥まで続くので、影は傾斜台の下の黒ベースと外側・奥の縁が重なる。
    # 重なった縁は STL にすると閉じなくなるので、傾斜台の下の黒ベースのまん中を通り、ポッドの軸に
    # 直角な線より手前内側だけを使う（切った縁は傾斜台の下の黒ベースの内側に隠れる）。
    main = geom.polygons(_foot_main(p, lay))[0]
    mid = (main.min(axis=0) + main.max(axis=0)) / 2.0
    n_f = facet_normal(p, lay)
    ahead = geom.unit(np.array([n_f[0], n_f[1]]))
    side = np.array([-ahead[1], ahead[0]])
    far = geom.BIG
    keep = geom.section([mid - far * side, mid - far * side + far * ahead,           # 反時計回り
                         mid + far * side + far * ahead, mid + far * side])
    return (wing ^ keep).simplify(geom.TINY)


def foot_pieces(p: Params, lay: Layout) -> list[CrossSection]:
    """黒ベースの輪郭を、凸な輪郭に分けたもの（上の縁の C 面を、それぞれに付ける）。"""
    out = [_foot_main(p, lay)]
    if lay.has_side_ball:
        out.append(_foot_corner_wing(p, lay))
    return out


def foot_outline(p: Params, lay: Layout) -> CrossSection:
    """薄型黒ベースプレートの接地輪郭（z = 0）。右手は角のポッドの下まで多角形に広げる。"""
    return geom.union_all(foot_pieces(p, lay)).simplify(geom.TINY)


def weight_bays(p: Params, lay: Layout) -> list[tuple[float, float, float, float]]:
    """市販 5 g 貼り付けウエイト（幅 19 mm × 厚 3.8 mm）用の 2 列ポケット (x0, x1, y0, y1)。

    銀モノリスの底面空洞の完全に内側に配置するため、外からは見えず、上面開き（ブリッジ 0）で
    印刷でき、底面は完全フラット（マイクロサクション対応）に保たれる。
    """
    open_cs = geom.grow(base_cavity_outline(p, lay), -(p.foot_lip_gap + p.foot_lip_w + 1.2))
    pts = geom.polygons(open_cs)[0]
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    # 2 列を空洞の x 範囲へ並べる（重心を外側寄りにして 50° 転倒防止モーメントを高める）
    bay_w = min(p.weight_bay_w, (hi[0] - lo[0] - 2.4) / 2.0)
    x_right = min(hi[0] - 0.8, 72.0)
    x_left = x_right - bay_w - 2.0 - bay_w
    yc = (lo[1] + hi[1]) / 2.0 - 2.0
    blocked = None
    if lay.has_side_ball:
        blocked = geom.grow(geom.union_all(lock_footprints(p, lay)), 1.2)
    bays = []
    for x0 in (x_left, x_right - bay_w):
        x1 = x0 + bay_w
        # その列で空洞内に収まる y 範囲を求める（右手は背面ロック支柱の足もとを避ける）
        strip = open_cs ^ geom.rect((x0 + x1) / 2.0, yc, bay_w - 0.1, 200.0)
        if blocked is not None:
            strip -= blocked
        if strip.area() < 20.0:
            continue
        spts = max(geom.polygons(strip), key=lambda poly: np.ptp(poly[:, 1]))
        y_lo, y_hi = float(spts[:, 1].min()) + 0.8, float(spts[:, 1].max()) - 0.8
        length = min(p.weight_bay_l, y_hi - y_lo)
        ym = (y_lo + y_hi) / 2.0
        bays.append((x0, x1, ym - length / 2.0, ym + length / 2.0))
    return bays


def weight_centroid(p: Params, lay: Layout) -> np.ndarray:
    """ウエイト収納ポケットに収めたバランスウエイトの重心（机座標）。"""
    bays = weight_bays(p, lay)
    if not bays:
        c = np.mean(geom.polygons(foot_outline(p, lay))[0], axis=0)
        return np.array([float(c[0]), float(c[1]), p.foot_h / 2.0])
    xs = [(b[0] + b[1]) / 2.0 for b in bays]
    ys = [(b[2] + b[3]) / 2.0 for b in bays]
    # 2〜3段積み想定で底面から約 4.5 mm の超低重心
    return np.array([float(np.mean(xs)), float(np.mean(ys)), (p.foot_h - p.weight_bay_d) + 3.5])


def _cavity_safe(p: Params, lay: Layout, inset: float) -> Manifold:
    """銀モノリス内部の空洞からさらに inset 内側へ引いた安全領域（黒ベースの嵌合リブ・支柱用）。"""
    all_walls = _world_sides(p, lay) + _undercut_planes(p, lay)
    inner = [pl.shifted(-(p.wall + _wall_extra(name) + inset)) for name, pl in all_walls]
    inner.append(Plane((0.0, 0.0, -1.0), -(p.foot_h - 1.0)))
    m = geom.convex(inner)
    if lay.has_side_ball:
        m += geom.convex(_pod_planes(p, lay, p.wall + inset))
    return m


def _cavity_pieces(p: Params, lay: Layout) -> list[Manifold]:
    """空洞を凸な形に分けたもの（傾斜台の空洞と、右手はポッドの空洞）。"""
    out = [_tent_cavity(p, lay)]
    if lay.has_side_ball:
        out.append(pod_cavity(p, lay))
    return out


def _foot_lip(p: Params, lay: Layout) -> Manifold:
    """黒ベース上面から立ち上がり、銀モノリス底面の空洞開口に面取り嵌合する位置決めリブ。

    右手の開口はポッドのぶん凹んだ形になる。上の縁の C 面は、開口を凸な形に分けて、それぞれに付ける。
    """
    z0, z1 = p.foot_h - 0.2, p.foot_h + p.foot_lip_h
    cham = min(0.40, p.foot_lip_h * 0.35)
    body_lip = opening = None
    for cav in _cavity_pieces(p, lay):
        open_cs = (cav.slice(p.foot_h + 0.05).simplify(geom.TINY) ^ cav.slice(z1)).simplify(geom.TINY)
        outer = geom.grow(open_cs, -p.foot_lip_gap)
        piece = (geom.prism(outer, z0, z1 - cham + EPS)
                 + geom.loft(outer, z1 - cham, geom.grow(outer, -cham), z1))
        body_lip = piece if body_lip is None else body_lip + piece
        opening = open_cs if opening is None else opening + open_cs
    inner = geom.grow(opening, -(p.foot_lip_gap + p.foot_lip_w))
    return body_lip - geom.prism(inner, z0 - 0.2, z1 + 0.5)


LOCK_GAP = 0.18          # 背面ロック支柱の上面と、カップの背面の輪のすき間（押し込んだときのガタ）
LOCK_ARC = (16.0, 40.0)  # 支柱が受ける背面の輪の範囲（真下から左右へ測った角度、度）
LOCK_REACH = 7.0         # 支柱の足もとを、背面の輪の真下からファセット側へ広げる長さ（mm）


def lock_plane(p: Params, lay: Layout) -> Plane:
    """背面ロック支柱の上面（カップの背面の輪から LOCK_GAP だけ奥。外向きの法線はファセットの法線）。"""
    _rot_cup, origin = ball_cup_frame(p, lay)
    n_f = facet_normal(p, lay)
    return Plane(n_f, float(origin @ n_f) - (parts.ball_cup_back_z(p) + LOCK_GAP))


def lock_footprints(p: Params, lay: Layout) -> list[CrossSection]:
    """背面ロック支柱の足もと（机の上から見た輪郭）。カップの背面の輪の下の左右 2 か所。"""
    rot_cup, origin = ball_cup_frame(p, lay)
    n_f = facet_normal(p, lay)
    ahead = geom.unit(np.array([n_f[0], n_f[1], 0.0]))[:2]
    r_in, r_out = parts.ball_cup_ring(p)
    z_ring = parts.ball_cup_back_z(p) + LOCK_GAP
    out = []
    for sx in (-1.0, 1.0):
        pts = []
        for a in np.radians(np.linspace(LOCK_ARC[0], LOCK_ARC[1], 7)):
            for r in (r_in + 1.0, r_out + 0.6):     # 内側は弦が球へ寄らないよう 1 mm 外から
                w = origin + rot_cup @ np.array([sx * r * math.sin(a), -r * math.cos(a), z_ring])
                pts += [w[:2], w[:2] + LOCK_REACH * ahead]
        out.append(CrossSection.hull_points(np.asarray(pts, dtype=float)))
    return out


def _ball_lock_pillars(p: Params, lay: Layout) -> Manifold:
    """右黒ベースに一体成形する 2 本の背面ロック支柱（オーバーハング 0°）。

    カップの背面の輪（ボウルの後ろの端の平らな輪）の下の左右 2 か所から、黒ベースの上面を立ち上がる。
    上面はファセットと平行な斜面で、背面の輪から LOCK_GAP だけ奥にある。親指で球を強く押し込んでも
    カップは LOCK_GAP しか奥へ逃げない。上面は上を向いているので、銀ケースをカップごと真上へ
    持ち上げれば、支柱に触れずに外せる。
    """
    cav_lift = geom.prism(geom.grow(base_cavity_outline(p, lay), -(p.foot_lip_gap + 0.30)), p.foot_h - 0.5, 60.0)
    safe = _cavity_safe(p, lay, 0.30) ^ cav_lift
    top = geom.convex([lock_plane(p, lay)])
    out = None
    for cs in lock_footprints(p, lay):
        pil = geom.prism(cs, p.foot_h - 0.5, 60.0) ^ top ^ safe
        out = pil if out is None else out + pil
    return out


def pad_centres(p: Params, lay: Layout) -> list[np.ndarray]:
    reach = geom.grow(foot_outline(p, lay), -(p.pad_d / 2.0 + p.pad_edge))
    pts = geom.polygons(reach)[0]
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    out = []
    for corner in ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])):
        d = np.linalg.norm(pts - np.asarray(corner), axis=1)
        out.append(pts[int(d.argmin())])
    return out


def pad_marks(p: Params, lay: Layout) -> Manifold:
    keep = geom.grow(foot_outline(p, lay), -p.pad_edge)
    r0 = p.pad_d / 2.0 + 0.2
    marks = None
    for c in pad_centres(p, lay):
        ring = CrossSection.circle(r0 + p.pad_mark_w, 64) - CrossSection.circle(r0, 64)
        ring = ring.translate((float(c[0]), float(c[1]))) ^ keep
        marks = ring if marks is None else marks + ring
    return geom.prism(marks, -1.0, p.pad_mark_depth)


def foot(p: Params, lay: Layout) -> Manifold:
    """薄型ウエイト内蔵黒ベース（印刷向きも同じ。底面完全フラット、上面にウエイト溝＋位置決めリブ＋右ボールロック支柱）。"""
    b = p.foot_bevel
    slab = None
    for outline in foot_pieces(p, lay):
        piece = geom.prism(outline, 0.0, p.foot_h - b)
        if b > 0.0:
            piece += geom.loft(outline, p.foot_h - b, geom.grow(outline, -b), p.foot_h)
        slab = piece if slab is None else slab + piece
    m = slab + _foot_lip(p, lay)
    if lay.has_side_ball:
        m += _ball_lock_pillars(p, lay)
    # 上面開きウエイトポケット（底板 p.foot_h - p.weight_bay_d = 1.4 mm 残し、ブリッジゼロ）
    z_floor = p.foot_h - p.weight_bay_d
    for x0, x1, y0, y1 in weight_bays(p, lay):
        m -= geom.box(x0, x1, y0, y1, z_floor, p.foot_h + p.foot_lip_h + 1.0)
    m -= pad_marks(p, lay)
    return m


def cable_window(p: Params, lay: Layout) -> Manifold:
    xc = world_point(p, lay, (lay.u_in - 18.0, lay.v_back, p.top))[0]
    half, c = p.cable_w / 2.0, CABLE_SHOULDER
    z0 = p.floor_top + p.cable_sill
    z1 = z0 + p.cable_h
    y_back = body(p, lay).bounding_box()[4]
    pts = []
    for y in (y_back - 16.0, y_back + 2.0):
        pts += [(xc - half, y, z0), (xc + half, y, z0),
                (xc + half, y, z1 - c), (xc + half - c, y, z1),
                (xc - half + c, y, z1), (xc - half, y, z1 - c)]
    return Manifold.hull_points(np.asarray(pts, dtype=float))


def monolith(p: Params, lay: Layout) -> Manifold:
    """銀モノリスの外形（中身の詰まった形）。右手は角のポッドを足す。"""
    m = body(p, lay)
    if lay.has_side_ball:
        m += pod(p, lay)
    return m


def base(p: Params, lay: Layout) -> Manifold:
    """銀モノリス傾斜台（z = foot_h から立ち上がる。下半分 38° くびれ付き、サポート不要）。"""
    m = monolith(p, lay)
    m -= cavity(p, lay)
    m -= to_world(p, lay, seat_solid(p, lay))
    m -= cable_window(p, lay)
    if lay.has_side_ball:
        m -= ball_window(p, lay)
    return m


def base_printable(p: Params, lay: Layout) -> Manifold:
    m = base(p, lay).translate((0.0, 0.0, -p.foot_h))
    if lay.side == "right":
        m = m.mirror((1.0, 0.0, 0.0))
    return m


def foot_printable(p: Params, lay: Layout) -> Manifold:
    m = foot(p, lay)
    if lay.side == "right":
        m = m.mirror((1.0, 0.0, 0.0))
    return m
