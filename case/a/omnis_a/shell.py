"""外形、くびれ傾斜台（銀モノリス）、ウエイト内蔵薄型黒ベース（foot）、右手トラックボールのコーナーファセット。

版 A-5.11.0-35deg：八角枠の下の辺から机へ下りる面（pavilion）を、銀モノリスと黒ベースで同じ平面にする。
面の傾きは、ゴム足のくぼみに残す縁から求める。黒ベースの外面は foot_planes がすべて決める。奥と外側も
合わせ目の上と同じ傾きのまま下ろし、机に近い所だけを内へ折る。

版 A-5.3.1-35deg（案 1）：ファセットの向きを facet_yaw・facet_elev（+x から手前へ 35°、上へ 15°）で決め、
球を奥へ寄せた。凸包はファセットの外面で切る（傾斜台の手前内側の下の角がファセットより外へ出るため）。
凸包は 3 点の組から面を求めて作る（QuickHull が枠の角を落とすことがあるため）。黒ベースは、ファセットの側を
銀モノリスの影の端で切る。

版 A-5.3：右手の球を、手前壁と内側壁の角の 45° コーナーファセットへ移した。右手の銀モノリスは、傾斜台・
ファセットの八角形の枠・枠から黒ベースへ下りるスカートの凸包（凹みのない凸多面体）にする。黒ベースは、
元の輪郭と凸包の影の凸包に広げ、角を C 面で落とす。

版 A-5.0（Plan B）：
- 50° チルトでもぽってり見えないよう、銀モノリスの内側壁下部を 38°、手前壁下部を 30° で
  大胆にくびれさせた（全斜面 45° 以内・サポート不要）。
- 底の黒ベース（foot）は厚さ 5.6 mm の薄型プレートとし、内側（親指側）へスマートに張り出して
  転倒防止の支点を確保。銀モノリス内部の底面側に市販 5 g 貼り付けバランスウエイト用の
  上面開きポケットを設け、底面はゴム足を貼る部分を掘り下げる。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom, layout as lay_mod, parts
from .geom import EPS, Plane
from .layout import Layout, make_layout
from .params import Params

MAINS = ("front", "cheek", "back", "diag", "outer")
SEAT_OVER = 1.2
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
        # Preserve the original common deck height, including the former voice-key envelope.
        envelope = (*lay.keys, lay_mod._voice_key(p, lay.alphas)) if side == "left" else lay.keys
        for key in envelope:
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


def crest(p: Params) -> tuple[Plane, Plane]:
    """Carry the two diagonal breaks across the deck seam into the shell."""
    return (Plane.through((1, -1, .20), (p.crest_front, 0, 0)),
            Plane.through((1, 1, -.15), (p.crest_rear, 0, 0)))


def shoulders(p: Params, lay: Layout) -> tuple[Plane, ...]:
    """Fan out from the ridge, clearing the cup frame and the rear weight stack."""
    return (*(pl.moved(*frame(p, lay)) for pl in crest(p)),
            Plane.through((1, .90, .38), (p.shoulder, 0, 0)),
            Plane.through((1, .52, .315), (p.flank, 0, 0)))


def exterior(p: Params, lay: Layout) -> Exterior:
    top = Plane((0.0, 0.0, 1.0), p.top)
    ws = tuple(walls(p, lay, p.tilt_nominal, p.slope_nominal))
    ws += tuple(("crest", pl) for pl in crest(p))
    widths = {"cheek": p.crest_bevel, "crest": .55}
    bands = tuple(geom.chamfer(top, pl, widths.get(name, p.chamfer_top)) for name, pl in ws)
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


def seat_cone(p: Params, lay: Layout) -> Manifold:
    """プレートの座ぐりのうち、合わせ目から下の斜面の部分。"""
    outline = seam_outline(p, lay)
    w_seam, w_low = seat_levels(p)
    return geom.loft(geom.grow(outline, -(p.wall + SEAT_OVER)), w_low - SEAT_OVER,
                     geom.grow(outline, -p.seat_land), w_seam + EPS)


def seat_solid(p: Params, lay: Layout) -> Manifold:
    w_seam, _w_low = seat_levels(p)
    above = geom.box(-geom.BIG, geom.BIG, -geom.BIG, geom.BIG, w_seam, w_seam + 60.0)
    return above + seat_cone(p, lay)


def plug_solid(p: Params, lay: Layout, shrink: float = 0.0) -> Manifold:
    inset = p.wall + p.plug_gap + shrink
    _w_seam, w_low = seat_levels(p)
    corner_r = 1.0
    outline = geom.grow(geom.grow(seam_outline(p, lay), -(inset + corner_r)), corner_r, round_=True)
    straight = geom.prism(outline, p.bottom, w_low + EPS)
    leaning = [pl.shifted(-inset) for _n, pl in walls(p, lay, plug=True) if abs(pl.n[2]) > 1e-9]
    leaning.extend(pl.shifted(-inset) for pl in crest(p))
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


# ---- 右手・手前内側の角のコーナーファセット（凸多面体の銀モノリス）--------------------
#
# 球を手前壁と内側壁の角の平らな面（コーナーファセット）に嵌める。ファセットの外向きの法線は、机の +x から
# 手前へ facet_yaw、水平から上へ facet_elev の向き（A-5.3 は 2 枚の壁の法線を足した向きだった）。窓は角を
# 削った面には収まらないので、合わせ目で切った傾斜台、ファセットの八角形の枠、枠から黒ベースへ 37° で
# 下りるスカートの凸包を、ファセットの外面で切って、右手の銀モノリスにする（凹みのない凸多面体）。中は
# 凸包の外面を壁の厚みだけ内へ寄せて抜き、上は通路の切妻と水平な天井で抑える。

def _lid(p: Params, lay: Layout) -> Plane:
    """銀モノリスの上のふた（プレートとの合わせ目の 1 mm 上。そこから上は座ぐりで抜く）。"""
    rot, trans = frame(p, lay)
    return Plane((0.0, 0.0, 1.0), p.top - p.seam + 1.0).moved(rot, trans)


FACET_POSTURE = (50.0, 0.0)    # 右手のコーナーファセットを決めた姿勢（左右、前後、度）


def require_facet_posture(p: Params) -> None:
    """右手のコーナーファセット（銀モノリスの凸包、窓、カップ、黒ベース）は、FACET_POSTURE の姿勢専用。

    球の位置は机の座標で決めてあり、窓・カップ・支柱・通路の寸法もこの姿勢で確かめてある。ほかの姿勢では
    形が閉じなかったり、カップと合わなかったりするので、作る前に止める。姿勢と、プレートの端面を決めた
    基準の姿勢（tilt_nominal、slope_nominal）の 4 つとも、数であることと、この固定の値であることを確かめる
    （基準の姿勢を一緒に変えても通らない）。ファセットの向きも require_facet_angles で確かめる。
    """
    tilt, slope = FACET_POSTURE
    values = {"tilt": (p.tilt, tilt), "slope": (p.slope, slope),
              "tilt_nominal": (p.tilt_nominal, tilt), "slope_nominal": (p.slope_nominal, slope)}
    for name, (value, want) in values.items():
        if not math.isfinite(value) or abs(value - want) > 1e-9:
            raise ValueError(f"右手のコーナーファセットは、左右 {tilt:g}°、前後 {slope:g}° の姿勢専用です"
                             f"（{name} が {value:g}。{want:g} のはず）")
    require_facet_angles(p)


def require_facet_angles(p: Params) -> None:
    """ファセットの向き（facet_yaw、facet_elev）が、形を作れる値かを確かめる。

    facet_yaw は数であること。facet_elev は 0° より大きく 90° より小さいこと。0° では窓の屋根の上の平らな
    屋根の位置が決まらず（法線の上向きの成分で割る）、90° ではファセットが水平になってカップの座標が
    決まらないので、STL を書く前に止める。
    """
    if not math.isfinite(p.facet_yaw):
        raise ValueError(f"右手のコーナーファセットの向き facet_yaw が数ではありません（{p.facet_yaw:g}）")
    if not (math.isfinite(p.facet_elev) and 0.0 < p.facet_elev < 90.0):
        raise ValueError("右手のコーナーファセットの仰角 facet_elev は 0° より大きく 90° より小さい数にしてください"
                         f"（{p.facet_elev:g}）")


def facet_normal(p: Params, lay: Layout) -> np.ndarray:
    """コーナーファセットの外向きの法線（机の座標、右手は反転する前）。

    机の +x から手前（-y）へ facet_yaw、水平から上へ facet_elev の向き。カップの座標と、カップの支持突起の
    重力の向きはこの法線から決まるので、窓とカップを共通にする案どうしで、同じ式で求める。
    """
    require_facet_posture(p)
    y, e = math.radians(p.facet_yaw), math.radians(p.facet_elev)
    return geom.unit(np.array([math.cos(e) * math.cos(y), -math.cos(e) * math.sin(y), math.sin(e)]))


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


def facet_plane(p: Params, lay: Layout) -> Plane:
    """ファセットの外面（外向きの法線は facet_normal）。右手の銀モノリスは、この面より外へ出ない。"""
    n_f = facet_normal(p, lay)
    _rot_cup, origin = ball_cup_frame(p, lay)
    return Plane(n_f, float(n_f @ origin))


def ball_cup_down(p: Params, lay: Layout) -> np.ndarray:
    """組んだ姿勢での重力の向き（カップの座標）。"""
    rot_cup, _origin = ball_cup_frame(p, lay)
    return rot_cup.T @ np.array([0.0, 0.0, -1.0])


def _cup_plane(rot_cup: np.ndarray, origin: np.ndarray, a, b: float) -> Plane:
    """カップの座標の半空間 a·(x, y, z) <= b を、机の座標の面にする。"""
    a = geom.unit(a)
    n = rot_cup @ a
    return Plane(n, b + float(n @ origin))


def channel_ceiling(p: Params, lay: Layout) -> float:
    """カップを差し込む通路の水平な天井の高さ（机の座標）。窓の屋根の外の縁と同じ高さ。"""
    rot_cup, origin = ball_cup_frame(p, lay)
    return float(origin[2] + rot_cup[2, 1] * parts.ball_window_top(p))


def _frame_limits(p: Params, lay: Layout, inset: float) -> list[tuple[tuple, float]]:
    """ファセットの枠の外形（inset = 0）か、通路の内形（inset = p.wall）の、カップの座標の面内の半平面。

    窓の左右と下はカップのフランジ、屋根側は窓の輪郭までカップがあるので、その外に通路のすき間と
    壁の厚みを足す。屋根の上は、通路の水平な天井の上に壁の厚みを載せた高さ。
    """
    rot_cup, _origin = ball_cup_frame(p, lay)
    by_z = float(rot_cup[2, 1])
    rim = p.ball_chan_gap + p.wall - inset
    side = p.ball_win_hw + p.ball_flange + rim
    gn, gd = parts.ball_window_gable(p)
    h = math.sqrt(0.5)
    keel = parts.ball_cup_keel(p, math.pi / 4.0)
    top = parts.ball_window_top(p) + (p.wall - inset) / by_z
    return [((1.0, 0.0), side), ((-1.0, 0.0), side), ((gn[0], gn[1]), gd + rim), ((-gn[0], gn[1]), gd + rim),
            ((0.0, 1.0), top), ((0.0, -1.0), side), ((h, -h), keel + rim), ((-h, -h), keel + rim)]


def facet_frame(p: Params, lay: Layout) -> np.ndarray:
    """ファセットの枠の外形の頂点（机の座標）。窓と同じ向きの八角形。"""
    rot_cup, origin = ball_cup_frame(p, lay)
    planes = [Plane((a[0], a[1], 0.0), b) for a, b in _frame_limits(p, lay, 0.0)]
    poly = geom.polygons(geom.convex(planes + [Plane((0, 0, 1), 1.0), Plane((0, 0, -1), 1.0)]).slice(0.0))[0]
    return np.array([origin + rot_cup @ np.array([x, y, 0.0]) for x, y in poly])


def _skirt(p: Params, lay: Layout, frame: np.ndarray) -> np.ndarray:
    """枠の頂点を、facet_skirt の実オーバーハングで奥へ寄せながら黒ベースの高さまで下ろした点。"""
    n_f = facet_normal(p, lay)
    inward = -geom.unit(np.array([n_f[0], n_f[1], 0.0]))
    t = math.tan(math.radians(p.facet_skirt))
    out = []
    for q in frame:
        drop = q[2] - p.foot_h
        out.append(q + inward * t * drop - np.array([0.0, 0.0, drop]))
    return np.array(out)


def _roof_points(p: Params, lay: Layout, frame: np.ndarray) -> np.ndarray:
    """枠の上の縁を、同じ高さのまま奥へ寄せた点。

    窓の屋根の裏から奥へ続く通路の水平な天井（橋）の上に、壁の厚みを保つ平らな屋根を作る。
    奥へ寄せる長さは、通路の切妻の頂点が天井の高さまで下がる所まで（とその 2 mm 先）。ただし、プレートとの
    合わせ目の面より上へは出さない（出ると、合わせ目で切った凸包に、合わせ目の稜を通る細い面が残る）。
    """
    rot_cup, origin = ball_cup_frame(p, lay)
    n_f = facet_normal(p, lay)
    gn, gd = parts.ball_window_gable(p)
    apex = origin[2] + rot_cup[2, 1] * (gd + p.ball_chan_gap) * math.hypot(p.ball_win_slope, 1.0)
    reach = (apex - channel_ceiling(p, lay)) / float(n_f[2]) * math.hypot(n_f[0], n_f[1]) + 2.0
    inward = -geom.unit(np.array([n_f[0], n_f[1], 0.0]))
    seam = _seam_plane(p, lay)
    rise = float(seam.n @ inward)
    out = []
    for q in frame[frame[:, 2] > frame[:, 2].max() - 1e-6]:
        t = reach
        if rise > 1e-9:
            t = min(t, max(0.0, -seam.value(q) / rise))
        out.append(q + inward * t)
    return np.array(out)


def _seam_plane(p: Params, lay: Layout) -> Plane:
    rot, trans = frame(p, lay)
    return Plane((0.0, 0.0, 1.0), p.top - p.seam).moved(rot, trans)


def _tent_to_seam(p: Params, lay: Layout) -> Manifold:
    """傾斜台の外形を、プレートとの合わせ目で切ったもの。"""
    planes = ([pl for _n, pl in _world_sides(p, lay)] + [pl for _n, pl in _undercut_planes(p, lay)]
              + [_seam_plane(p, lay), Plane((0.0, 0.0, -1.0), -p.foot_h)])
    return geom.convex(planes)


def skirt_plane(p: Params, lay: Layout) -> Plane:
    """枠の下の縁から黒ベースへ、facet_skirt の実オーバーハングで奥へ寄りながら下りる面。"""
    f = facet_frame(p, lay)
    low = f[f[:, 2] < f[:, 2].min() + 1e-6]
    n_f = facet_normal(p, lay)
    ahead = geom.unit(np.array([n_f[0], n_f[1], 0.0]))
    a = math.radians(p.facet_skirt)
    n = math.cos(a) * ahead + np.array([0.0, 0.0, -math.sin(a)])
    return Plane(n, float((low @ n).max()))


def _raw_hull(p: Params, lay: Layout) -> Manifold:
    """凸包を、合わせ目の面、黒ベースの上面の高さ、スカートの面、ファセットの外面で切ったもの。

    球を奥へ寄せると、傾斜台の手前内側の下の角がファセットの外面より外へ出る。ファセットの外面で切って、
    ファセットを 1 枚の平らな面にする（カップのベゼルの前に銀ケースが被らない）。
    """
    tent = np.asarray(_tent_to_seam(p, lay).to_mesh().vert_properties)[:, :3]
    f = facet_frame(p, lay)
    pts = np.vstack([tent, f, _skirt(p, lay, f), _roof_points(p, lay, f)])
    return geom.convex(geom.support_planes(pts) + [_seam_plane(p, lay), Plane((0.0, 0.0, -1.0), -p.foot_h),
                                                   skirt_plane(p, lay), facet_plane(p, lay)])


def _tucked(flat: np.ndarray, reach: float, z: float, deg: float) -> Plane:
    """水平な向き flat へ、高さ z で reach まで出て、下へ行くほど鉛直から deg だけ奥へ入る面。"""
    a = math.radians(deg)
    return Plane.through((*(math.cos(a) * flat), -math.sin(a)), (*(reach * flat), z))


PAD_RIM_Z = 0.9    # くぼみのまわりに残す縁を測る高さ（pad_checks と同じ。くぼみの天井より上の断面）


def pavilion(p: Params, lay: Layout) -> tuple[Plane, ...]:
    """八角枠の下の辺から机へ下りる 3 面。

    どの面も、上は枠の辺（1 枚目だけは、辺からファセットの面を bezel_apron だけ下へ延ばした稜）を通り、
    下はゴム足のくぼみに pad_pocket_edge の縁を残す所まで奥へ寄せる。黒ベースは foot_planes で同じ平面を
    机まで延ばすので、合わせ目に段も棚も出ない。
    """
    f = facet_frame(p, lay)
    ahead = geom.unit(facet_normal(p, lay)[:2])
    side = np.array([-ahead[1], ahead[0]])                     # ファセットに沿って内側の奥へ
    low = f[f[:, 2] < f[:, 2].min() + 1e-6]
    q1 = low[int((low[:, :2] @ side).argmax())]                 # 下の辺の、内側の端
    q0 = f[int((f[:, :2] @ side - 1e-3 * f[:, 2]).argmax())]    # 内側の縦の辺の、下の端
    pads = np.array(p.pad_sites)
    keep = p.pad_pocket_d / 2.0 + p.pad_pocket_edge + p.seam_reveal

    def fall(flat: np.ndarray, top: float, z: float, bottom: float) -> Plane:
        return _tucked(flat, top, z, math.degrees(math.atan2(top - bottom, z - PAD_RIM_Z)))

    chin = fall(ahead, float(q1[:2] @ ahead) + p.bezel_apron, float(q1[2]),
                float((pads[1:3] @ ahead).max()) + keep)
    # The plane through the slanted edge q0-q1 that is tangent to the third pocket's rim.
    edge = q0 - q1

    def tangent(yaw: float) -> tuple[float, np.ndarray, float]:
        flat = np.array([math.cos(yaw), math.sin(yaw)])
        run = float(edge[:2] @ flat) / float(edge[2])
        return float(q1[:2] @ flat) - run * (q1[2] - PAD_RIM_Z) - float(pads[2] @ flat) - keep, flat, run

    lo, hi = math.atan2(ahead[1], ahead[0]), 0.0                # 枠の正面から真横までの間で、縁がちょうど残る向き
    if not tangent(lo)[0] > 0.0 > tangent(hi)[0]:
        raise ValueError("八角枠の斜めの辺から、ゴム足の縁を残して机へ下りる面がありません")
    for _ in range(60):
        mid = (lo + hi) / 2.0
        lo, hi = (mid, hi) if tangent(mid)[0] > 0.0 else (lo, mid)
    _gap, flat, run = tangent(lo)
    cheek = _tucked(flat, float(q1[:2] @ flat), float(q1[2]), math.degrees(math.atan(run)))
    along = geom.unit(pads[3] - pads[2])
    flat = np.array([along[1], -along[0]])
    inner = fall(flat, float(q0[:2] @ flat), float(q0[2]), float(pads[2] @ flat) + keep)
    return chin, cheek, inner


@lru_cache(maxsize=32)
def hull_planes(p: Params, lay: Layout) -> tuple[tuple[str, Plane], ...]:
    """右手の銀モノリス（凸包）の外面の平面。

    合わせ目で切った傾斜台の頂点、ファセットの枠の頂点、枠から黒ベースへ下ろしたスカートの頂点、
    窓の屋根の上の平らな屋根の頂点を包む凸包から、向きと位置がほぼ同じ三角形（2° と 0.05 mm 以内）を
    まとめて 1 枚の面にする（細い三角形のまま残すと、STL にしたとき閉じた形にならない）。
    傾斜台の壁と同じ面には、その壁の名前を付ける（空洞を抜くときの壁の足し分をそろえるため）。
    新しくできた面は "hull"、合わせ目と底は "seam" と "bottom"、ファセットの外面は "facet"。
    """
    mesh = _raw_hull(p, lay).to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    tri = np.asarray(mesh.tri_verts)
    a, b, c = v[tri[:, 0]], v[tri[:, 1]], v[tri[:, 2]]
    cross = np.cross(b - a, c - a)
    area = np.linalg.norm(cross, axis=1)
    named = [(name, pl) for name, pl in _world_sides(p, lay) + _undercut_planes(p, lay)]
    named += [("seam", _seam_plane(p, lay)), ("bottom", Plane((0.0, 0.0, -1.0), -p.foot_h)),
              ("facet", facet_plane(p, lay))]
    out: list[tuple[str, Plane]] = []
    for i in np.argsort(-area):
        if area[i] < 1e-6:
            continue
        n = cross[i] / area[i]
        d = float(n @ a[i])
        if float((v @ n).max()) > d + 0.01:            # 細い三角形で向きがずれたもの（凸包の外面にならない）
            continue
        if any(float(pl.n @ n) > 0.9994 and abs(pl.d - float(pl.n @ a[i])) < 0.05 for _nm, pl in out):
            continue
        match = next(((nm, pl) for nm, pl in named if float(pl.n @ n) > 0.99999 and abs(pl.d - d) < 0.02), None)
        out.append(match if match is not None else ("hull", Plane(n, d)))
    # The bezel and thumb sides run in single planes from the octagon to the desk.
    out = [(name, pl) for name, pl in out
           if name == "bottom" or pl.n[2] > -0.02 or pl.n[0] < 0.5 * math.hypot(*pl.n[:2])]
    # Use the same supporting planes for the exterior and its normal-offset
    # cavity. In particular the ridge must not uncover the hollow behind it.
    return tuple(out) + tuple(("hull", pl) for pl in (*pavilion(p, lay), *shoulders(p, lay)))


@lru_cache(maxsize=32)
def corner_hull(p: Params, lay: Layout) -> Manifold:
    """右手の銀モノリスの外形。傾斜台・ファセットの枠・スカートの凸包（凹みのない凸多面体）。

    合わせ目より上と、黒ベースの上面より下には出ない。凸包なので、合わせ目での輪郭は傾斜台
    （プレート）と同じになる。面は hull_planes でまとめたもの。
    """
    return geom.convex([pl for _name, pl in hull_planes(p, lay)])


GENTLE = 45.0      # これより寝た（上を向いた）外面は、内側をそのまま抜くと 45° を超える天井になる
SLAB_GAP = 0.5     # 空洞を凸な形に分けたとき、となりどうしを重ねる幅（mm）
CUP_SLIDE = 25.0   # 通路の奥行き。プレートを外したあとなら、カップをここまで法線に沿って引き、真下へ底の開口を抜ける
CUP_PULL = 3.0     # カップを外すとき、まず窓からファセットの法線に沿って奥へ引く長さ（爪を受け溝から抜くと、約 1.6 mm で窓の縁を過ぎる）
CUP_TILT = 34.0    # そこから下ろす向き。真下から、カップの奥の向き（法線の逆向きを水平にした向き）へ傾ける角度（度）
# check.py が、プレートを付けたままでも通ることを確かめる、引く長さと下ろす向きの範囲。法線はキーの手前の列へ
# 向かうので、長く引くほど、カップは手前の列と Enter のスイッチの下に近づく（4 mm で約 1.1 mm）
CUP_PULL_RANGE = (2.0, 4.0)
CUP_TILT_RANGE = (28.0, 40.0)


def cup_exit_direction(p: Params, lay: Layout, tilt: float) -> np.ndarray:
    """カップを外すときに下ろす向き（机の座標の単位ベクトル）。真下から、カップの奥の向きへ tilt 度傾ける。"""
    n_f = facet_normal(p, lay)
    back = -geom.unit(np.array([n_f[0], n_f[1], 0.0]))
    a = math.radians(tilt)
    return np.array([0.0, 0.0, -math.cos(a)]) + math.sin(a) * back


def _gentle_ceiling(v: np.ndarray, pl: Plane, inset: float, room: Manifold) -> Plane:
    """ゆるい外面 pl の内側に置く、45° の天井。

    外面のどの頂点でも外面から inset 以上離れる位置に置く。方位は 5° 刻みで探し、room（傾斜台の
    空洞の外にある角の空洞）から削る体積がいちばん小さいものを選ぶ。外面と天井の間は
    中まで詰まる。天井の下面は 45° なので、支えなしで印刷できる。
    """
    on = v[np.abs(v @ pl.n - pl.d) < 0.02] - inset * pl.n
    best, best_cut = None, math.inf
    for az in np.radians(np.arange(0.0, 360.0, 5.0)):
        n = geom.unit(np.array([math.cos(az), math.sin(az), .94]))
        ceiling = Plane(n, float((on @ n).min()))
        cut = (room - geom.convex([ceiling])).volume()
        if cut < best_cut:
            best, best_cut = ceiling, cut
    return best


@lru_cache(maxsize=32)
def _corner_pieces(p: Params, lay: Layout, inset: float, *, mock_datum=False) -> tuple[tuple[Plane, ...], ...]:
    """角の空洞（inset = p.wall）を、凸な形に分けたものの面。

    凸包の外面を壁の厚みだけ内へ寄せて抜く。上のほうのゆるい外面（GENTLE より寝た面）の内側は、
    カップの通路（左右はカップのフランジの外まで、奥はカップを引く長さまで）では通路の切妻（44.9°）と
    水平な天井で、そのほかでは 45° の天井で抑え、その上は中まで詰める。傾斜台の壁と同じ面は、傾斜台の空洞より
    0.05 mm 内へ寄せて、2 つの空洞の面が重ならないようにする。
    """
    rot_cup, origin = ball_cup_frame(p, lay)
    v = np.asarray(corner_hull(p, lay).to_mesh().vert_properties)[:, :3]
    steep, soft = [], []
    for name, pl in hull_planes(p, lay):
        if name in ("seam", "bottom"):
            continue
        shift = inset + (0.0 if name in ("hull", "facet") else _wall_extra(name) + 0.05)
        if pl.n[2] > math.sin(math.radians(GENTLE)):
            soft.append((pl, shift))
        else:
            steep.append(pl.shifted(-shift))
    base = steep + [Plane((0.0, 0.0, -1.0), -(p.foot_h - 2.0))]
    room = geom.convex(base + [pl.shifted(-shift) for pl, shift in soft]) - _tent_cavity(p, lay)
    gentle = [(pl.shifted(-shift), _gentle_ceiling(v, pl, shift, room)) for pl, shift in soft]
    extra = inset - p.wall
    channel = []
    for a, b in _frame_limits(p, lay, p.wall):
        if a[1] > 0.0 and abs(a[0]) > 0.0:                     # 切妻
            channel.append(_cup_plane(rot_cup, origin, (a[0], a[1], 0.0), b - extra))
    channel.append(Plane((0.0, 0.0, 1.0), channel_ceiling(p, lay) - extra))
    side = p.ball_win_hw + p.ball_flange + p.ball_chan_gap
    depth = parts.ball_cup_flange_top_z(p) + CUP_SLIDE + 4.0      # 通路の天井が要る深さ
    lane = base + [g for g, _c in gentle] + channel + [
        _cup_plane(rot_cup, origin, (1.0, 0.0, 0.0), side), _cup_plane(rot_cup, origin, (-1.0, 0.0, 0.0), side),
        _cup_plane(rot_cup, origin, (0.0, 0.0, 1.0), depth)]
    flank = base + [c for _g, c in gentle]
    over = []                                                  # 通路の切妻より上（カップは通らない）
    for g in channel[:2]:
        over.append(flank + [Plane(-g.n, -(g.d - SLAB_GAP))])
    pieces = [lane,
              flank + [_cup_plane(rot_cup, origin, (-1.0, 0.0, 0.0), -(side - SLAB_GAP))],
              flank + [_cup_plane(rot_cup, origin, (1.0, 0.0, 0.0), -(side - SLAB_GAP))],
              flank + [_cup_plane(rot_cup, origin, (0.0, 0.0, -1.0), -(depth - SLAB_GAP))]] + over
    if mock_datum:
        return tuple(tuple(planes) for planes in pieces)
    # Above the +Y gable the old ceiling met the cheek in mid-air.
    # Split at the PCB support web. Grow the front half from this web,
    # falling towards it by 0.06 mm/mm (44.95 degrees from vertical).
    # The cup lane, outer shell and the rear half keep their old planes.
    web_y = p.supports(lay.side)[2][1]
    ramp = Plane.through((-1, 0.06, 1), (67, web_y, p.foot_h + 57 - extra))
    front = base + [ramp if face.n[2] > 0.99 else c for face, c in gentle]
    gable = pieces.pop()[-1]
    pieces.append(front + [gable, Plane((0, 1, 0), web_y)])
    pieces.append(flank + [gable, Plane((0, -1, 0), -web_y)])
    return tuple(tuple(planes) for planes in pieces)


def corner_cavity(p: Params, lay: Layout, *, mock_datum=False, roof=True) -> Manifold:
    """角の空洞。下は黒ベースへ開いていて、カップはここを通ってファセットの窓へ差し込む。"""
    cut = geom.union_all(geom.convex(planes) for planes in _corner_pieces(p, lay, p.wall, mock_datum=mock_datum))
    if mock_datum or not roof:
        return cut
    # Limit both Boolean operations to the roof, clear of the lower skirt.
    upper = Plane((0, 0, -1), -(p.foot_h + 55))
    # Grow both shoulders behind the web at atan(0.87) from vertical.
    for sign, y in ((1, 19.10), (-1, 41.78)):
        stop = Plane.through((0, sign, -0.87), (68, y, p.foot_h + 56.5))
        cut -= geom.convex([upper, stop, Plane((0, -1, 0), -18.39)])
    # Keep the PCB and the removable corner module clear of the new slopes.
    notch = Plane.through((1, 0, 0.95), (63.25, 35, p.foot_h + 69.65))
    return cut + geom.convex([upper, notch, Plane((0, -1, 0), -23.5)])


def ball_window(p: Params, lay: Layout) -> Manifold:
    """ファセットの窓。屋根の水平なブリッジの裏は、印刷で橋として渡せるよう、机に水平にする。"""
    rot_cup, origin = ball_cup_frame(p, lay)
    cut = geom.prism(parts.ball_arch_section(p), -6.0, p.wall + 6.0)
    if lay.side == "right":
        cut += parts.ball_snap_detents(p, expand=0.10)
    th, y_top = p.ball_win_top_half, parts.ball_window_top(p)
    roof = geom.box(-th, th, y_top - 1.0, y_top + 6.0, -6.0, p.wall + 6.0)
    cut = geom.move(cut, rot_cup, origin)
    roof = geom.move(roof, rot_cup, origin) ^ geom.convex([Plane((0.0, 0.0, 1.0), channel_ceiling(p, lay))])
    return cut + roof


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


def _shell_limit(p: Params, lay: Layout, inset: float) -> Manifold:
    """右手の銀ケースの外面から、どこでも inset 以上内側にある領域（合わせ目の上と、底の下は開けておく）。"""
    planes = [pl.shifted(-(inset + (0.0 if name in ("hull", "facet") else _wall_extra(name))))
              for name, pl in hull_planes(p, lay) if name not in ("seam", "bottom")]
    return geom.convex(planes + [Plane((0.0, 0.0, -1.0), -(p.foot_h - 2.0))])


def cavity(p: Params, lay: Layout, *, mock_datum=False, roof=True) -> Manifold:
    """銀モノリス内部の空洞。全外壁（くびれ面含む）から p.wall 内側に抜く。

    右手は傾斜台の空洞と角の空洞をつなぎ、凸包の外面から壁の厚みより近い所を除く
    （スカートの面が傾斜台の下の角を切る所でも、壁の厚みが保たれる）。
    """
    m = _tent_cavity(p, lay)
    if lay.has_corner:
        m = (m + corner_cavity(p, lay, mock_datum=mock_datum, roof=roof)) ^ _shell_limit(p, lay, p.wall)
    return m


def base_cavity_outline(p: Params, lay: Layout) -> CrossSection:
    """銀モノリス底面（z = foot_h）での空洞開口輪郭（黒ベースの位置決めリブ基準）。"""
    return cavity(p, lay, roof=False).slice(p.foot_h + 0.05).simplify(geom.TINY)


@lru_cache(maxsize=32)
def foot_planes(p: Params, lay: Layout) -> tuple[Plane, ...]:
    """黒ベースの側面。銀モノリスの下端の辺ごとに、合わせ目をまたいで続く面と、足もとの折り返し。

    どの面も、合わせ目の上と同じ傾きのまま下へ延ばす。下へ行くほど奥へ入る5面は、そのまま机まで続く。
    垂直か、下へ行くほど外へ出る7面のうち6面（奥、外側、内側の奥の角）は、keel_z で折り、そこから机まで
    keel_deg で絞る。残る小指側の手前の角は、下へ行くほど幅が狭まり、keel_z のすぐ上で1点になる。
    その下では手前の面と小指側の面が稜線でつながるので、この角には折り返しの面を作らない。
    どの面も合わせ目で seam_reveal だけ控えるので、嵌合のがたの範囲で黒ベースが動いても、
    銀モノリスの外へ棚が出ない。
    """
    ring = np.concatenate(geom.polygons(corner_hull(p, lay).slice(p.foot_h + geom.TINY)))
    out = []
    for name, pl in hull_planes(p, lay):
        level = math.hypot(*pl.n[:2])
        if name in ("seam", "bottom") or level < 1e-6:
            continue
        flat, reach = _reach(pl, p.foot_h)
        flat = flat[:2]
        on = ring[np.abs(ring @ flat - reach) < 0.03]
        if len(on) < 2 or float(np.ptp(on @ np.array([-flat[1], flat[0]]))) < 0.05:
            continue                                            # 合わせ目まで下りてこない面
        under = math.degrees(math.asin(-float(pl.n[2])))
        wall = _tucked(flat, reach - p.seam_reveal, p.foot_h, under)
        out.append((wall, flat, under < 1.0))
    # Fold only the walls that still have an edge at keel_z. A wall that has run out there
    # gives way to the ridge between its neighbours.
    ring = np.concatenate(geom.polygons(geom.convex(
        [wall for wall, _, _ in out] + [Plane((0.0, 0.0, 1.0), p.foot_h), Plane((0.0, 0.0, -1.0), 0.0)]).slice(p.keel_z)))
    planes = []
    for wall, flat, folds in out:
        planes.append(wall)
        reach = _reach(wall, p.keel_z)[1]
        if folds and np.count_nonzero(np.abs(ring @ flat - reach) < 1e-4) >= 2:
            planes.append(_tucked(flat, reach, p.keel_z, p.keel_deg))
    return tuple(planes)


def foot_slab(p: Params, lay: Layout) -> Manifold:
    """黒ベースの外形（凸多面体）。上面は合わせ目、下面は机の側。

    上下の面と折り目の頂点は z = foot_h、0、keel_z に丸める。溝を foot_h ちょうどまで抜くとき、切断の誤差ぶんの膜が残らない。
    """
    solid = geom.convex((*foot_planes(p, lay), Plane((0.0, 0.0, 1.0), p.foot_h), Plane((0.0, 0.0, -1.0), 0.0)))
    points = np.array(solid.to_mesh64().vert_properties)[:, :3]
    for z in (0.0, p.keel_z, p.foot_h):
        points[np.abs(points[:, 2] - z) < 1e-6, 2] = z
    # Four faces meet at each end of the fold. Merge the copies left by the cuts.
    return geom.point_hull(np.unique(points.round(7), axis=0))


def foot_outline(p: Params, lay: Layout) -> CrossSection:
    """黒ベースの底面の輪郭（z = 0）。"""
    return foot_slab(p, lay).slice(0.0).simplify(geom.TINY)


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
    if lay.has_corner:
        # Individual cells stop a loose stack entering either PCB or a support tower.
        cells = p.cells(lay.side)
        bays = []
        for x, y, turned, _ in cells:
            w,h = (p.weight_pitch,p.weight_w) if turned else (p.weight_w,p.weight_pitch)
            g = p.weight_edge_gap
            bays.append((x - w / 2 - g, x + w / 2 + g, y - h / 2 - g, y + h / 2 + g))
        return bays
    yc = (lo[1] + hi[1]) / 2.0 - 2.0
    bays = []
    for x0 in (x_left, x_right - bay_w):
        x1 = x0 + bay_w
        strip = open_cs ^ geom.rect((x0 + x1) / 2.0, yc, bay_w - 0.1, 200.0)
        if strip.area() < 20.0:
            continue
        spts = max(geom.polygons(strip), key=lambda poly: np.ptp(poly[:, 1]))
        y_lo, y_hi = float(spts[:, 1].min()) + 0.8, float(spts[:, 1].max()) - 0.8
        length = min(p.weight_bay_l, y_hi - y_lo)
        ym = (y_lo + y_hi) / 2.0
        bays.append((x0, x1, ym - length / 2.0, ym + length / 2.0))
    return bays





def _cavity_safe(p: Params, lay: Layout, inset: float) -> Manifold:
    """銀モノリス内部の空洞からさらに inset 内側へ引いた安全領域（黒ベースの嵌合リブ・支柱用）。"""
    all_walls = _world_sides(p, lay) + _undercut_planes(p, lay)
    inner = [pl.shifted(-(p.wall + _wall_extra(name) + inset)) for name, pl in all_walls]
    inner.append(Plane((0.0, 0.0, -1.0), -(p.foot_h - 1.0)))
    m = geom.convex(inner)
    if lay.has_corner:
        m += geom.union_all(geom.convex(planes) for planes in _corner_pieces(p, lay, p.wall + inset))
        m ^= _shell_limit(p, lay, p.wall + inset)
    return m


def _foot_lip(p: Params, lay: Layout) -> Manifold:
    """黒ベース上面から立ち上がり、銀モノリス底面の空洞開口に面取り嵌合する位置決めリブ。

    右手の開口は角の空洞のぶん凹んだ形になり、凸な形を前提にした錐台では C 面を作れない。右手は
    C 面を 0.2 mm（印刷の 1 層）ずつの段で作る。
    """
    z0, z1 = p.foot_h - 0.2, p.foot_h + p.foot_lip_h
    # Keep the old triangulation of the mating lip independent of the roof.
    cav = cavity(p, lay, roof=False)
    open_cs = (cav.slice(p.foot_h + 0.05).simplify(geom.TINY) ^ cav.slice(z1)).simplify(geom.TINY)
    gap = p.right_lip_gap if lay.has_corner else p.foot_lip_gap
    outer = geom.grow(open_cs, -gap)
    inner = geom.grow(open_cs, -(gap + p.foot_lip_w))
    cham = min(0.40, p.foot_lip_h * 0.35)
    if not lay.has_corner:
        body_lip = (geom.prism(outer, z0, z1 - cham + EPS)
                    + geom.loft(outer, z1 - cham, geom.grow(outer, -cham), z1))
    else:
        steps = max(1, round(cham / p.layer))
        body_lip = geom.prism(outer, z0, z1 - cham + EPS)
        for i in range(steps):
            lo = z1 - cham + i * cham / steps
            body_lip += geom.prism(geom.grow(outer, -(i + 1) * cham / steps), lo, lo + cham / steps + EPS)
    return body_lip - geom.prism(inner, z0 - 0.2, z1 + 0.5)


LOCK_GAP = 0.14          # 法線方向、下側の輪と支柱の間
LOCK_ARC = (16.0, 50.0)  # 支柱が受ける背面の輪の範囲（真下から左右へ測った角度、度）。A-5.3.2 で 40° から 50° へ上げた
LOCK_REACH = 7.0         # 支柱の足もとを、背面の輪の真下からファセット側へ広げる長さ（mm）
LOCK_BALL_GAP = 0.8      # 支柱と回る球の面のすき間（mm）。これより近い所は削る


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
    上面はファセットと平行な斜面で、背面の輪から設計すき間 LOCK_GAP だけ奥にある。親指で球を強く
    押し込むと、カップは LOCK_GAP だけ奥へ動いて支柱に当たり、そこで止まる。上面は上を向いているので、
    銀ケースをカップごと真上へ持ち上げれば、支柱に触れずに外せる。

    A-5.3.2 で支柱を背面の輪の 50° まで伸ばしたので、支柱の内側の角が回る球に近づく。球の面から LOCK_BALL_GAP
    より近い所は、球と同じ中心の球面で削る（削った面は上を向くので、印刷の張り出しにならない）。
    """
    cav_lift = geom.prism(geom.grow(base_cavity_outline(p, lay), -(p.foot_lip_gap + 0.30)), p.foot_h - 0.5, 60.0)
    safe = _cavity_safe(p, lay, 0.30) ^ cav_lift
    top = geom.convex([lock_plane(p, lay)])
    relief = Manifold.sphere(p.ball_d / 2.0 + LOCK_BALL_GAP, 192).translate(tuple(ball_centre(p)))
    out = None
    for cs in lock_footprints(p, lay):
        if lay.side == "left":
            cs = geom.grow(cs, p.lower_post_margin, True)
        pil = geom.prism(cs, p.foot_h - 0.5, 60.0) ^ top ^ safe
        if lay.has_side_ball:
            pil -= relief
        out = pil if out is None else out + pil
    return out


def pad_centres(p: Params, lay: Layout) -> list[np.ndarray]:
    """ゴム足のくぼみの中心。手前の斜辺の両端と四隅の近くを支え、奥の中央の1点は背面の左右の下穴の間に置く。

    X=54 の1点は、電池室の床厚1.20 mmと底ネジのざぐりとの壁厚2.50 mm以上を保ち、背面インサートの下穴の
    真下も避ける。
    """
    return [np.array(site) for site in p.pad_sites]


def pad_pockets(p: Params, lay: Layout) -> Manifold:
    hole = CrossSection.circle(p.pad_pocket_d / 2.0, 96)
    return geom.union_all([
        geom.prism(hole.translate(c), -1.0, p.pad_pocket_depth)
        for c in pad_centres(p, lay)
    ])


def foot(p: Params, lay: Layout) -> Manifold:
    """薄型ウエイト内蔵黒ベース（印刷向きも同じ。底面にゴム足用のくぼみ、上面にウエイト溝＋位置決めリブ＋右ボールロック支柱）。"""
    m = foot_slab(p, lay) + _foot_lip(p, lay)
    # 上面開きウエイトポケット（底板 p.foot_h - p.weight_bay_d = 1.4 mm 残し、ブリッジゼロ）
    z_floor = p.foot_h - p.weight_bay_d
    for x0, x1, y0, y1 in weight_bays(p, lay):
        m -= geom.box(x0, x1, y0, y1, z_floor, p.foot_h + p.foot_lip_h + 1.0)
    if lay.has_corner:
        # fixtures が座標変換に shell を使うので、相互 import を避ける。
        from . import fixtures
        from . import battery
        pillars = battery.chamfer_pillars(_ball_lock_pillars(p, lay), lay.side)
        if lay.side == "left":
            safe = _cavity_safe(p, lay, 0.30)
            n = facet_normal(p, lay)
            face = lock_plane(p, lay)
            diagonal = n + np.array([0, 0, 1])
            supports = []
            for pillar in pillars.decompose():
                top = pillar.bounding_box()[5]
                bevel = Plane(diagonal, (face.d + top - p.lead_chamfer) / np.linalg.norm(diagonal))
                supports.append(fixtures.foot_gusset(p, pillar) ^ safe ^ geom.convex([bevel]))
            pillars = geom.union_all(supports)
        roots = geom.prism(pillars.slice(p.foot_h+.02), z_floor-.25, p.foot_h+.05)
        m += (pillars + roots + fixtures.foot_fixtures(p, lay)) - fixtures.cell_clearance(p, lay)
        for bay, cell in zip(weight_bays(p, lay), p.cells(lay.side)):
            x0, x1, y0, y1 = bay
            inner = geom.rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0)
            ring = geom.grow(inner, p.weight_wall) - inner
            m += geom.prism(ring, z_floor - 0.03, z_floor + p.weight_wall_fraction * cell[3] * p.weight_t)
        from . import fasteners, rear
        m = rear.foot(p, lay, fasteners.foot(p, lay, m))
        m = battery.insert(p, lay, m)
        m = geom.weld(m)
    m -= pad_pockets(p, lay)
    return m


def cable_window(p: Params, lay: Layout) -> Manifold:
    from . import fasteners, rear
    return geom.move(rear.usb(p), *fasteners.rear_frame(p, lay))


def monolith(p: Params, lay: Layout) -> Manifold:
    """銀モノリスの外形（中身の詰まった形）。右手は、合わせ目で切った傾斜台を含む凸包。

    合わせ目より上は、どちらの手もプレートの座ぐりで抜くので、右手は凸包だけでよい。
    """
    if lay.has_corner:
        return corner_hull(p, lay)
    return body(p, lay)


def base(p: Params, lay: Layout, *, mock_datum=False) -> Manifold:
    """銀モノリス傾斜台（z = foot_h から立ち上がる。下半分 38° くびれ付き）。"""
    m = monolith(p, lay)
    m -= cavity(p, lay, mock_datum=mock_datum)
    # 右手の凸包は合わせ目で切ってあるので、合わせ目から上を抜く箱は要らない（同じ面どうしの引き算になる）
    seat = seat_solid(p, lay)
    if lay.has_corner:
        seat = seat.translate((0.,0.,-.008))  # Clearance at the shared float32 seam.
    m -= to_world(p, lay, seat)
    if lay.has_corner:
        # 基板とピンの座標は fixtures 側で shell から求める。
        from . import fasteners
        m -= ball_window(p, lay)
        m = fasteners.base(p, lay, m, mock_datum=mock_datum) - fasteners.bezel_notch(p, lay)
        m = geom.weld(m)
        if lay.side == "right" and not mock_datum:
            from .bezel import window_cuts
            window, bevels = window_cuts(p, lay)
            m = geom.weld(m - window - bevels)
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
