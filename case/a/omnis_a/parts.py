"""プレートと傾斜台のほかの部品。キーキャップ、ホイール、ファセットのトラックボールカップ、球、スイッチ。"""

from __future__ import annotations

import math

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom, layout as lay_mod
from .geom import EPS
from .layout import Key, Layout
from .params import Params


# ---- キーキャップ ---------------------------------------------------------------

def _rounded(w: float, d: float, r: float) -> CrossSection:
    r = min(r, w / 2.0 - 0.05, d / 2.0 - 0.05)
    return geom.grow(geom.rect(0.0, 0.0, w - 2 * r, d - 2 * r), r, round_=True)


def _stack(levels) -> Manifold:
    pts = []
    for cs, z in levels:
        for poly in cs.to_polygons():
            pts += [(x, y, z) for x, y in poly]
    return Manifold.hull_points(np.asarray(pts, dtype=float))


def cap_heights(p: Params, key: Key) -> tuple[float, float]:
    if key.kind == "voice":
        need = p.sw_top + p.sw_height_tol + p.travel_max + p.sw_stem_tol + p.cap_margin
        skirt = p.sw_stem + math.ceil((need - p.sw_stem) / p.layer - 1e-9) * p.layer
        return round(skirt, 6), round(skirt + p.voice_cap_h, 6)
    return p.cap_skirt, p.cap_top


CAP_EDGE_1 = 0.40
CAP_EDGE_2 = 0.45
CAP_EDGE_1_IN = 0.38
CAP_EDGE_2_IN = 0.32
VOICE_TAPER = 1.0


def cap_flat(p: Params, key: Key) -> tuple[float, float, float]:
    taper = p.cap_taper if key.kind != "voice" else VOICE_TAPER
    edge = CAP_EDGE_1_IN + CAP_EDGE_2_IN if key.kind != "voice" else 0.55
    half_w, half_d = key.cap_w / 2.0 - (taper + edge), key.cap_d / 2.0 - (taper + edge)
    return half_w, half_d, min(max(0.4, p.cap_round - edge * 0.5), half_w - 0.05, half_d - 0.05)


def keycap(p: Params, key: Key) -> Manifold:
    w, d = key.cap_w, key.cap_d
    z0, z1 = cap_heights(p, key)
    r = p.cap_round
    if key.kind == "voice":
        taper = VOICE_TAPER
        band = min(0.7, (z1 - z0) / 4.0)
        outer = _stack([
            (_rounded(w, d, r), z0),
            (_rounded(w, d, r), z0 + band),
            (_rounded(w - 2 * taper, d - 2 * taper, max(0.6, r - 0.3)), z1 - 0.6),
            (_rounded(w - 2 * (taper + 0.55), d - 2 * (taper + 0.55), max(0.5, r - 0.6)), z1),
        ])
    else:
        taper = p.cap_taper
        band = min(1.0, (z1 - z0) / 4.0)
        e1, e2 = CAP_EDGE_1, CAP_EDGE_2
        i1, i2 = CAP_EDGE_1_IN, CAP_EDGE_2_IN
        outer = _stack([
            (_rounded(w, d, r), z0),
            (_rounded(w, d, r), z0 + band),
            (_rounded(w - 2 * taper, d - 2 * taper, r), z1 - (e1 + e2)),
            (_rounded(w - 2 * (taper + i2), d - 2 * (taper + i2), max(0.5, r - 0.25)), z1 - e1),
            (_rounded(w - 2 * (taper + i1 + i2), d - 2 * (taper + i1 + i2), max(0.4, r - 0.45)), z1),
        ])
    t = p.cap_wall
    r_in = max(0.4, r - t)
    inner = _stack([
        (_rounded(w - 2 * t, d - 2 * t, r_in), z0 - 1.0),
        (_rounded(w - 2 * t, d - 2 * t, r_in), z0 + band),
        (_rounded(w - 2 * (taper + t), d - 2 * (taper + t), r_in), z1 - p.cap_roof),
    ])
    z_post = p.sw_stem - p.stem_depth
    post = Manifold.cylinder(z1 - p.cap_roof + 0.2 - z_post, p.stem_post / 2.0, p.stem_post / 2.0, 48)
    post = post.translate((0.0, 0.0, z_post))
    a, b = p.stem_slot
    slot = geom.box(-a / 2, a / 2, -b / 2, b / 2, z_post - 1.0, p.sw_stem)
    slot += geom.box(-b / 2, b / 2, -a / 2, a / 2, z_post - 1.0, p.sw_stem)
    return (outer - inner) + (post - slot)


def keycap_printable(p: Params, key: Key) -> Manifold:
    _z0, z1 = cap_heights(p, key)
    return geom.move(keycap(p, key), geom.rot_x(180.0), np.array([0.0, 0.0, z1]))


def keycap_look(p: Params, key: Key) -> Manifold:
    return keycap(p, key)


def place_on_key(p: Params, key: Key, m: Manifold, press: float = 0.0) -> Manifold:
    return geom.move(m, geom.rot_z(key.rot), np.array([key.u, key.v, -key.sink - press]))


def switch(p: Params, tall: float = 0.0) -> tuple[Manifold, Manifold]:
    f, b = p.sw_flange, p.sw_body
    upper = geom.prism(geom.rect(0, 0, f, f), 0.0, p.sw_flange_t + tall)
    upper += geom.prism(geom.rect(0, 0, b, b), p.sw_flange_t + tall - EPS, p.sw_shoulder + tall)
    upper += geom.loft(geom.rect(0, 0, b, b), p.sw_shoulder + tall - EPS,
                       geom.rect(0, 0, p.sw_crown, p.sw_crown), p.sw_top + tall)
    lower = geom.prism(geom.rect(0, 0, b, b), -p.sw_below, EPS)
    lower += Manifold.cylinder(p.sw_post + 0.2, 2.4, 2.4, 32).translate((0, 0, -p.sw_below - p.sw_post))
    return upper, lower


TERMINALS = ((0.0, 5.9), (5.0, 3.8))
TERMINAL_D = 1.2
LEG = (-5.0, -5.15)
LEG_D = 1.6
QUARTERS = (0, 1, 2, 3)


def reach(spots, diameter: float) -> float:
    return max(math.hypot(x, y) for x, y in spots) + diameter / 2.0


def legs(p: Params, quarter: int = 0, mirror: bool = False) -> tuple[Manifold, Manifold]:
    flip = -1.0 if mirror else 1.0

    def rods(spots, diameter: float) -> Manifold:
        out = None
        for x, y in spots:
            rod = Manifold.cylinder(p.sw_pin + 0.2, diameter / 2.0, diameter / 2.0, 16)
            rod = rod.translate((flip * x, y, -p.sw_below - p.sw_pin))
            out = rod if out is None else out + rod
        return geom.move(out, geom.rot_z(90.0 * quarter), np.zeros(3))

    return rods(TERMINALS, TERMINAL_D), rods((LEG,), LEG_D)


def latch(p: Params, quarter: int = 0) -> Manifold:
    b = p.sw_body / 2.0
    one = geom.box(b - EPS, b + p.sw_clip_out, -p.sw_clip_w / 2.0, p.sw_clip_w / 2.0, -p.sw_below, -p.sw_clip)
    both = one + geom.move(one, geom.rot_z(180.0), np.zeros(3))
    return geom.move(both, geom.rot_z(90.0 * quarter), np.zeros(3))


def stem(p: Params, press: float = 0.0) -> Manifold:
    return Manifold.cylinder(p.sw_stem + 2.0, 3.25, 3.25, 48).translate((0, 0, -2.0 - press))


# ---- ホイール（左手）-------------------------------------------------------------

def wheel(p: Params, knurl: bool = True) -> Manifold:
    r, half, e = p.wheel_d / 2.0, p.wheel_len / 2.0, p.wheel_end
    bore = (p.axle_d + 0.35) / 2.0
    starts, depth = 22, 0.38
    lead = 2.0 * math.pi * r / starts
    flat = half - e
    steps = max(2, round(2 * flat / (lead / 6.0))) if knurl else 1
    side = [(r, -flat + 2 * flat * i / steps) for i in range(steps + 1)]
    profile = geom.section([(bore, -half), (r - e, -half)] + side + [(r - e, half), (bore, half)])
    body = profile.revolve(starts * 6)
    if not knurl:
        return body

    def warp(v):
        x, y, z = v
        rad = math.hypot(x, y)
        if rad < r - 0.02 or abs(z) > flat - 1e-6:
            return (x, y, z)
        ang = math.atan2(y, x) * starts / (2.0 * math.pi)
        zz = z / lead
        a = abs(((ang + zz) % 1.0) - 0.5) * 2.0
        b = abs(((ang - zz) % 1.0) - 0.5) * 2.0
        fade = min(1.0, (flat - abs(z)) / 0.45)
        k = (rad - depth * (1.0 - min(a, b)) * fade) / rad
        return (x * k, y * k, z)

    return body.warp(warp)


def wheel_in_place(p: Params, lay: Layout, knurl: bool = True) -> Manifold:
    u0, u1, v0, v1 = lay.wheel
    centre = np.array([(u0 + u1) / 2.0, (v0 + v1) / 2.0, lay_mod.wheel_axis_w(p)])
    return geom.move(wheel(p, knurl), geom.rot_y(90.0), centre)


def axle_in_place(p: Params, lay: Layout) -> Manifold:
    u0, u1, v0, v1 = lay.wheel
    a0, a1 = u0 - lay_mod.CRADLE + 0.3, u1 + lay_mod.CRADLE - 0.3
    rod = Manifold.cylinder(a1 - a0, p.axle_d / 2.0, p.axle_d / 2.0, 24)
    return geom.move(rod, geom.rot_y(90.0), np.array([a0, (v0 + v1) / 2.0, lay_mod.wheel_axis_w(p)]))


# ---- ファセットのトラックボールカップ＆球（右手）--------------------------------------
#
# カップの座標は x と y がファセットの面内（y は面内でいちばん上がる向き）、z がファセットの外面から
# 奥へ向かう向き。印刷するときも同じ向き（z = 0 のベゼルの面を造形面に置く）。

def ball_arch_section(p: Params, delta: float = 0.0) -> CrossSection:
    """ファセットの八角形アーチ窓の断面。印刷時の実オーバーハングが 45° 以内・ブリッジ 10 mm 以内でサポート不要。"""
    w = p.ball_win_hw + delta
    y_bot = -(p.ball_win_hw + delta)
    y_knee = p.ball_win_knee
    top_half = p.ball_win_top_half
    slope = p.ball_win_slope
    c = max(3.0, min(0.36 * w, w - top_half - 1.0))
    y_top = y_knee + slope * (w - top_half)
    pts = [
        (-w + c, y_bot),
        (w - c, y_bot),
        (w, y_bot + c),
        (w, y_knee),
        (top_half, y_top),
        (-top_half, y_top),
        (-w, y_knee),
        (-w, y_bot + c),
    ]
    return geom.section(pts)


def ball_window_top(p: Params) -> float:
    """窓の屋根（水平なブリッジ）の高さ（カップの座標の y）。"""
    return p.ball_win_knee + p.ball_win_slope * (p.ball_win_hw - p.ball_win_top_half)


def ball_window_gable(p: Params) -> tuple[np.ndarray, float]:
    """窓の右側の切妻の線。外向きの単位法線 (x, y) と、原点からの距離（左側は x を反転）。"""
    k = math.hypot(p.ball_win_slope, 1.0)
    return (np.array([p.ball_win_slope, 1.0]) / k,
            (p.ball_win_knee + p.ball_win_slope * p.ball_win_hw) / k)


def _roof_section(p: Params) -> CrossSection:
    """窓の屋根（切妻と水平なブリッジ）より下の領域。カップのフランジは屋根側では窓の輪郭で止める。"""
    big = 4.0 * (p.ball_win_hw + 20.0)
    th, y_top, s = p.ball_win_top_half, ball_window_top(p), p.ball_win_slope
    y_far = y_top - s * (big - th)
    return geom.section([(-big, -big), (big, -big), (big, y_far), (th, y_top), (-th, y_top), (-big, y_far)])


def ball_cup_outline(p: Params) -> CrossSection:
    """カップのいちばん外の輪郭（左右と下はフランジ、屋根側は窓の輪郭）。"""
    return ball_arch_section(p, p.ball_flange) ^ _roof_section(p)


def ball_cup_keel(p: Params, phi: float) -> float:
    """面内で -y から φ（ラジアン）傾けた向きに、カップの輪郭がいちばん出る量。ファセットの枠の下の角の位置を決める。"""
    pts = np.concatenate(geom.polygons(ball_cup_outline(p)))
    return float((np.abs(pts[:, 0]) * math.sin(phi) - pts[:, 1] * math.cos(phi)).max())


def ball_cup_centre_z(p: Params) -> float:
    """カップの印刷座標（z = 0 が外面と面一）での球の中心 z。"""
    return p.ball_d / 2.0 - p.ball_prot


def ball_cup_flange_top_z(p: Params) -> float:
    """カップのフランジの奥の面の z（ファセットの外面から測った深さ）。"""
    return ball_cup_centre_z(p) + 0.8


def ball_cup_back_z(p: Params) -> float:
    """カップの背面の輪（ボウルの後ろの端の平らな面）の z。右黒ベースの背面ロック支柱がここを受ける。"""
    return ball_cup_centre_z(p) + 0.5 * (p.ball_d / 2.0 + p.ball_gap)


def ball_cup_ring(p: Params) -> tuple[float, float]:
    """カップの背面の輪の内径と外径の半分（球の中心の軸から）。"""
    r_hole = p.ball_d / 2.0 + p.ball_gap
    dz = 0.5 * r_hole
    r_in = math.sqrt(max(4.0, r_hole * r_hole - dz * dz))
    r_out = max(r_in + 2.4, r_hole + 2.4 - dz * 0.85)
    return r_in, r_out


# 版 A-5.3.2：A-5.3.1 の両端固定の梁（y = −17.5〜−3.5、厚み 0.8 mm、スリット 0.6 mm）は硬く、爪の掛かり 0.22 mm の
# 対称な山は、球の重さでカップが約 2° 内へ傾くと抜けた。梁を下端（y = FLEX_Y[0]）だけでつながる片持ちにし、上端は
# FLEX_TIP_CUT の切れ目で切り離す。爪は、前（造形面の側）がゆるい斜面、奥が急な肩の のこぎり歯。
# 片持ちの梁は根もとから遠いほど大きくたわむので、爪の下の端（SNAP_Y[0]）が掛かりのぶん引っ込むまでに、梁の上端が
# スリットの奥の壁に当たってはいけない。爪を梁の上端寄りに短く置き、梁を薄く、スリットを広くした（梁とスリットの
# 合計 1.9 mm は変えないので、スリットとボウルの空洞の間の壁は同じ）。案 1・案 2 で共通の値。
SNAP_Y = (-9.0, -5.5)      # 爪の頂上のある範囲（カップの座標の y）
FLEX_Y = (-18.0, -5.0)     # 片持ちの梁の範囲。y = FLEX_Y[0] でカップにつながり、y = FLEX_Y[1] の先は自由
FLEX_BEAM = 0.9            # 梁の厚み（机に平行に測る、mm）
FLEX_SLOT = 1.0            # 梁の裏のスリットの幅（mm）。下の端は半径 FLEX_SLOT / 2 の半円で丸める
FLEX_TIP_CUT = 0.8         # 梁の上端を切り離す切れ目の幅（y の向き、mm）
SNAP_Z = (0.04, 0.70, 0.84, 0.98)  # 爪の前の斜面の起点、頂上の平らな所の両端、奥の肩の終点（ベゼルの面から奥へ、mm）


def ball_bezel_section(p: Params) -> CrossSection:
    """カップのベゼル（ファセットの窓に嵌まる所）の断面。

    窓の輪郭を ball_cup_gap だけ内へ寄せ、屋根側はさらに、窓の屋根（水平な橋）から ball_cup_roof_gap の
    所まで下げる。橋の裏は刷ると垂れるので、縦のすき間を広く取る。
    """
    bez = geom.grow(ball_arch_section(p, 0.0), -p.ball_cup_gap)
    y_cut = ball_window_top(p) - p.ball_cup_roof_gap
    big = 4.0 * (p.ball_win_hw + 20.0)
    return bez ^ geom.section([(-big, -big), (big, -big), (big, y_cut), (-big, y_cut)])


def ball_snap_detents(p: Params, expand: float = 0.0) -> Manifold:
    """カップの左右の縦の辺に設ける のこぎり歯の爪（expand > 0 で傾斜台の窓の縁の受け溝）。

    爪はベゼルの縁（x = ±w。くさびの付け根は、ベゼルの側面と同じ平面に面が重ならないよう 0.01 mm 内）から立ち、
    窓の縁より ball_snap だけ外へ出る。前（z0〜zp0、カップを内側から押し込むと
    先に窓の縁に当たる側）は、差し込む向きから約 45° のゆるい斜面で、押し込むと片持ちの梁が内へたわむ。頂上
    （zp0〜zp1）は平らで、奥（zp1〜z1）は約 78° の急な肩になり、カップが内へ引かれたり傾いたりしても窓の縁の受け溝の
    肩に掛かって抜けない。ベゼルの縁より内（x_in〜x_base）の箱は、爪をカップに埋めるための足。受け溝の奥（z1）を
    手前に寄せて、受け溝と傾斜台の壁の内面の間に 0.8 mm（外周の線 2 本）ほどを残す。印刷するときは、前の斜面の
    下向きの面は垂直から約 45°、奥の肩は上を向く。
    """
    w = p.ball_win_hw - p.ball_cup_gap
    y0, y1 = SNAP_Y[0] - expand, SNAP_Y[1] + expand
    depth = p.ball_cup_gap + p.ball_snap + expand
    z0 = max(0.01, SNAP_Z[0] - expand * 0.3)
    zp0 = SNAP_Z[1] - expand * 0.4
    zp1 = SNAP_Z[2] + expand * 0.4
    z1 = SNAP_Z[3] + expand * 0.4
    c = 0.8
    out = None
    for sx in (-1.0, 1.0):
        x_in, x_face, x_out = sx * (w - 0.5), sx * w, sx * (w + depth)
        # くさびの付け根を、ベゼルの側面（x = ±w）から 0.01 mm 内へ、斜面を延ばした所に置く（同じ平面に面を重ねない）
        k = 0.01 / depth
        x_base = sx * (w - 0.01)
        pts = []
        for z, zt in ((z0, zp0), (z1, zp1)):
            for y, yt in ((y0 - c, y0), (y1 + c, y1)):
                pts += [(x_base, y + (y - yt) * k, z + (z - zt) * k), (x_out, yt, zt)]
        wedge = Manifold.hull_points(np.asarray(pts, dtype=float))
        anchor = geom.box(min(x_in, x_base), max(x_in, x_base), y0 - c, y1 + c, z0, z1)
        lug = wedge + anchor
        out = lug if out is None else out + lug
    return out


ENTRY_DEG = 32.0   # カップの背面の挿入口の向き（カップの奥の向きから、面内の上へ傾ける角度、度）
NUB_R = 1.6
# 3 点トライポッド支持突起の位置。重力の向き（カップの座標で、球の中心から見た方位と仰角）からのずれ（度）。
# 1 点は重力の手前下、2 点は重力の奥で左右に開く。重力の向きが 3 点の作る球面三角形の内側に来るので、
# 球は 3 点に安定して載る。どれも、背面の挿入口と背面穴が削らずに残るボウルの壁の中に置く。
NUBS = ((0.0, -12.7), (32.0, 3.3), (-32.0, 3.3))


def nub_directions(down: np.ndarray) -> list[np.ndarray]:
    """球の中心から見た、3 つの支持突起の向き（カップの座標の単位ベクトル）。"""
    down = geom.unit(down)
    az0 = math.atan2(down[1], down[0])
    el0 = math.asin(max(-1.0, min(1.0, down[2])))
    out = []
    for daz, del_ in NUBS:
        az, el = az0 + math.radians(daz), el0 + math.radians(del_)
        out.append(np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)]))
    return out


def ball_cup(p: Params, down=(0.0, -1.0, 0.0), nubs: bool = True) -> Manifold:
    """ファセットの窓へ内側からカチッと嵌め込む、サポート不要のスナップ式トラックボールカップ。

    印刷向き：z = 0（外面ベゼル）を造形面にベタ置き。down は、組んだ姿勢での重力の向き（カップの座標）。
    nubs = False は、支持突起を付けない形（突起がボウルの壁に埋まっているかを確かめるのに使う）。
    - 左右のベゼルの爪（のこぎり歯）が、傾斜台の窓の縁の受け溝に掛かる。爪は厚み FLEX_BEAM の片持ちの梁の上端寄りに
      載り、梁の裏の弾性スリットで内へたわむ。梁は下端だけでカップにつながり、上端は FLEX_TIP_CUT の切れ目で切り離し、
      フランジの奥の面より奥も梁の裏を逃がす（flex_slot_cutters）。
    - 球を押し込むと、カップのボウルの後ろの端の面が、右黒ベース（foot）の背面ロック支柱に
      設計すき間 shell.LOCK_GAP で当たって止まる。
    - フランジは左右と下だけ窓より外へ出す。屋根側は窓の輪郭で止め、ファセットの上端を低く抑える。
    - 前面開口は球径より狭く（ball_prot = 15.0 mm で、STL 実測のいちばん狭い所が約 Ø 49.9 mm、片側のかかり約 2.5〜2.6 mm）脱落を防ぎ、背面 32° 挿入口から
      55 mm 球を干渉ゼロで着脱できる。下後ろボウル壁の 3 点トライポッド突起で滑らかに支持。
    """
    r_hole = p.ball_d / 2.0 + p.ball_gap
    cz = ball_cup_centre_z(p)

    # 1. 外面ベゼル（base の壁厚ぶん面一で入る）＋ フレア ＋ 内側当てフランジ
    flange_d = p.ball_flange
    z_flare = p.wall + 3.0
    z_flange_top = ball_cup_flange_top_z(p)
    bezel_cs = ball_bezel_section(p)
    bezel = geom.prism(bezel_cs, 0.0, p.wall + 0.05)
    flare = geom.loft(bezel_cs, p.wall, ball_arch_section(p, flange_d), z_flare)
    flange = geom.prism(ball_arch_section(p, flange_d), z_flare - 0.05, z_flange_top)

    # 2. 球の後下側を受けるボウル外殻（球径連動パラメトリック・フランジ輪郭内に収め張り出し 0）
    z_back = ball_cup_back_z(p)
    r_cradle = r_hole + 2.4
    _r_back_hole, r_back_out = ball_cup_ring(p)
    bound = p.ball_win_hw + 14.0

    cradle_outer = Manifold.cylinder(max(0.5, cz - z_flare + 0.2), r_cradle, r_cradle, 64).translate((0.0, 0.0, z_flare - 0.1))
    cradle_outer += Manifold.cylinder(z_back - cz, r_cradle, r_back_out, 64).translate((0.0, 0.0, cz))
    cradle_outer ^= geom.prism(ball_arch_section(p, flange_d), z_flare - 0.2, z_back + 2.0)
    cradle_outer -= geom.box(-bound, bound, 2.0, bound, z_flange_top, z_back + 2.0)
    roof = geom.prism(_roof_section(p), -1.0, z_back + 3.0)
    shell_body = bezel + ((flare + flange + cradle_outer) ^ roof) + ball_snap_detents(p, expand=0.0)

    # 3. 爪を載せる片持ちの梁（flex_slot_cutters）
    flex_slots = flex_slot_cutters(p)

    # 4. 球の空洞・前面の細いC面・背面 32° 斜め挿入口（55 mm 球が干渉 0 で出し入れ可能）・背面穴（bowl_cutters）
    cup = shell_body - (bowl_cutters(p) + flex_slots)

    # 5. 3 点トライポッド支持突起（重力の向きを囲む 3 点。すべて下後ろのボウル壁の中に埋める）
    if nubs:
        cup += geom.union_all(ball_cup_nubs(p, down)) ^ shell_body
    return cup


def snap_clear_travel(p: Params) -> float:
    """カップを窓からファセットの法線に沿って奥へ引いたとき、爪の前の端が窓の縁（傾斜台の壁の内面）を過ぎるまでの長さ。"""
    return p.wall - SNAP_Z[0]


def flex_slot_cutters(p: Params) -> Manifold:
    """爪を載せる片持ちの梁を切り出す、左右のスリットと上端の切れ目と、梁の裏の逃げ（カップの座標）。

    外面（ベゼル、フレア、フランジ）から FLEX_BEAM の所に、外面に沿ってフランジの奥の面までスリットを抜き
    （vert_cs。下の端は半径 FLEX_SLOT / 2 の半円で丸め、根もとの角にひずみが集まらないようにする）、梁の上端は
    横の切れ目（tip_cs）で外面まで切り離す。フランジの奥の面より奥は、梁とスリットの幅、梁の範囲の y で、ボウルの
    外殻を背面の輪の奥まで削って逃がす（back_clear）。これがないと、梁の上端の裏がボウルの外殻につながる。
    梁は下端だけでカップにつながる。フレアの所では外へ広がる（垂直から 34°、支えなしで刷れる）ので、梁の厚みは
    どこでも同じ。
    """
    w_bez = p.ball_win_hw - p.ball_cup_gap
    w_fl = p.ball_win_hw + p.ball_flange
    z_flare = p.wall + 3.0
    z_top = ball_cup_flange_top_z(p)
    z_back = ball_cup_back_z(p)
    r = FLEX_SLOT / 2.0
    flex_slots = None
    for sx in (-1.0, 1.0):
        def _sweep(make_cs) -> Manifold:
            # 下の区間は loft で作り、上端をちょうど p.wall に置く（prism では 1.7999999999999998 で止まり、
            # 次の区間との間に厚み 0 の膜が残る）
            return (geom.loft(make_cs(w_bez), -0.5, make_cs(w_bez), p.wall)
                    + geom.loft(make_cs(w_bez), p.wall, make_cs(w_fl), z_flare)
                    + geom.prism(make_cs(w_fl), z_flare, z_top))

        def vert_cs(edge: float) -> CrossSection:
            a, b = sx * (edge - FLEX_BEAM - FLEX_SLOT), sx * (edge - FLEX_BEAM)
            x0, x1 = min(a, b), max(a, b)
            cx, cy = (x0 + x1) / 2.0, FLEX_Y[0] + r
            arc = [(cx + r * math.cos(th), cy + r * math.sin(th))
                   for th in np.linspace(math.pi, 2.0 * math.pi, 17)]
            return geom.section(arc + [(x1, FLEX_Y[1] + FLEX_TIP_CUT), (x0, FLEX_Y[1] + FLEX_TIP_CUT)])

        def tip_cs(edge: float) -> CrossSection:
            a, b = sx * (edge - FLEX_BEAM - FLEX_SLOT), sx * (edge + 1.0)
            x0, x1 = min(a, b), max(a, b)
            return geom.section([(x0, FLEX_Y[1]), (x1, FLEX_Y[1]),
                                 (x1, FLEX_Y[1] + FLEX_TIP_CUT), (x0, FLEX_Y[1] + FLEX_TIP_CUT)])

        # back_clear：スリットの面、切れ目の上の面と同じ平面に載らないよう、0.01 mm ずらす。箱は 2 つの _sweep の後で
        # 作る（Manifold は形を作った順で出力の並びが変わり、案 1 とバイト一致しなくなる）
        a, b = sx * (w_fl - FLEX_BEAM - FLEX_SLOT - 0.01), sx * (w_fl + 1.0)
        slot = _sweep(vert_cs) + _sweep(tip_cs) + geom.box(min(a, b), max(a, b), FLEX_Y[0], FLEX_Y[1] + FLEX_TIP_CUT - 0.01,
                                                            z_top - 0.01, z_back + 2.0)
        flex_slots = slot if flex_slots is None else flex_slots + slot
    return flex_slots


def bowl_cutters(p: Params) -> Manifold:
    """カップのボウルを抜く形（カップの座標）：球の空洞、前面の細い C 面、背面 32° の挿入口、背面の穴。"""
    r_hole = p.ball_d / 2.0 + p.ball_gap
    cz = ball_cup_centre_z(p)
    r_open = math.sqrt(max(0.0, r_hole * r_hole - cz * cz))
    z_back = ball_cup_back_z(p)
    r_back_hole, _r_back_out = ball_cup_ring(p)
    sphere_cut = Manifold.sphere(r_hole, 96).translate((0.0, 0.0, cz))
    front_bevel = Manifold.cylinder(0.62, r_open + 0.55, r_open, 96).translate((0.0, 0.0, -0.02))
    entry_cyl = geom.move(Manifold.cylinder(45.0, r_hole, r_hole, 64), geom.rot_x(-ENTRY_DEG), np.array([0.0, 0.0, cz]))
    back_hole = Manifold.cylinder(z_back + 2.0 - cz, r_back_hole, r_back_hole, 64).translate((0.0, 0.0, cz))
    return sphere_cut + front_bevel + entry_cyl + back_hole


def ball_cup_nubs(p: Params, down=(0.0, -1.0, 0.0)) -> list[Manifold]:
    """3 点トライポッド支持突起の球（カップの座標）。球に 0.02 mm だけ触れる位置に置く。"""
    centre = np.array([0.0, 0.0, ball_cup_centre_z(p)])
    reach = p.ball_d / 2.0 + NUB_R - 0.02
    return [Manifold.sphere(NUB_R, 32).translate(tuple(centre + reach * d))
            for d in nub_directions(np.asarray(down, dtype=float))]


def ball_in_cup(p: Params, segments: int = 128) -> Manifold:
    """カップ印刷座標に収まったトラックボール。"""
    return Manifold.sphere(p.ball_d / 2.0, segments).translate((0.0, 0.0, ball_cup_centre_z(p)))


# ---- スイッチ穴のふち、試し刷り ---------------------------------------------------

def ledge(p: Params, key: Key) -> float:
    return min(p.plate_t - key.sink, p.clip_t)


def clip_relief(p: Params, key: Key, z_low: float, z_ledge: float, open_sides: tuple = (),
                size: float | None = None, reach: float = 5.0) -> Manifold | None:
    if z_ledge - z_low < 0.05:
        return None
    h = (p.hole if size is None else size) / 2.0
    out = None
    for i in range(4):
        depth = p.clip_d + (reach if i in open_sides else 0.0)
        notch = geom.box(h - EPS, h + depth, -p.clip_w / 2.0, p.clip_w / 2.0, z_low, z_ledge)
        notch = geom.move(notch, geom.rot_z(90.0 * i), np.zeros(3))
        out = notch if out is None else out + notch
    return geom.move(out, geom.rot_z(key.rot), np.array([key.u, key.v, 0.0]))


FIT_PITCH = 19.0
FIT_EDGE = 1.0


def fit_grid(p: Params) -> tuple[tuple[float, ...], tuple[float, ...]]:
    return (p.hole - 0.1, p.hole, p.hole + 0.1), (p.clip_t, p.clip_alt)


def fit_centre(i: int, j: int) -> tuple[float, float]:
    return FIT_EDGE + FIT_PITCH * (i + 0.5), FIT_EDGE + FIT_PITCH * (j + 0.5)


def fit_test(p: Params) -> Manifold:
    sizes, ledges = fit_grid(p)
    m = geom.box(0.0, FIT_PITCH * len(sizes) + 2 * FIT_EDGE, 0.0, FIT_PITCH * len(ledges) + 2 * FIT_EDGE,
                 0.0, p.plate_t)
    for j, thick in enumerate(ledges):
        for i, size in enumerate(sizes):
            cx, cy = fit_centre(i, j)
            key = Key(f"t{i}{j}", "alpha", cx, cy)
            m -= geom.prism(key.square(size), -1.0, p.plate_t + 1.0)
            m -= clip_relief(p, key, -1.0, p.plate_t - thick, size=size)
    for i in range(len(sizes)):
        cx, _cy = fit_centre(i, 0)
        for n in range(i + 1):
            m -= geom.box(cx - 3.0 + 2.2 * n, cx - 2.0 + 2.2 * n, -1.0, 0.9, -1.0, p.plate_t + 1.0)
    return m
