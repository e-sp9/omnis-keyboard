"""プレートと傾斜台のほかの部品。キーキャップ、ホイール、コーナーファセットのトラックボールカップ、球、スイッチ。"""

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
    return (outer - inner) + stem_socket(p, z1)


def stem_socket(p: Params, z1: float, post_d: float | None = None, slot: tuple | None = None) -> Manifold:
    """キャップの柱と十字穴（キャップの座標。z1 は天面の高さ）。

    柱は天井の下面（z1 - cap_roof）に 0.2 mm 食い込み、スイッチが載る面から sw_stem - stem_depth の高さまで
    下りる。十字穴は柱の先から stem_depth の深さ。cap_fit_test.stl も、柱の径と十字穴の幅だけを変えてこれを使う。
    """
    post_d = p.stem_post if post_d is None else post_d
    a, b = p.stem_slot if slot is None else slot
    z_post = p.sw_stem - p.stem_depth
    post = Manifold.cylinder(z1 - p.cap_roof + 0.2 - z_post, post_d / 2.0, post_d / 2.0, 48)
    post = post.translate((0.0, 0.0, z_post))
    cut = geom.box(-a / 2, a / 2, -b / 2, b / 2, z_post - 1.0, p.sw_stem)
    cut += geom.box(-b / 2, b / 2, -a / 2, a / 2, z_post - 1.0, p.sw_stem)
    return post - cut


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


# ---- コーナーファセットのトラックボールカップ＆球（右手）----------------------------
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


# 版 A-5.3.2：A-5.3.1 を刷ると、球の重さでカップが内側へ外れた（梁が両端固定で硬く、押し込みきれない。爪の
# 出 0.22 mm と対称の斜面では、球の重心が生む内側への傾きで抜ける）。梁を下端だけでつながる片持ちにし（上端は
# FLEX_TIP_CUT の切り込みで切り離す）、爪は前の斜面をゆるく、奥の肩を急にした、のこぎり歯の形にした。
# 片持ちの梁は根もとから遠いほど大きくたわむので、爪は梁の上端寄りに短く置く。爪の下の端（根もとにいちばん近い所）が
# 爪の出 ball_snap ぶん引っ込むまでに、梁の上端がスリット（FLEX_SLOT）の奥に当たらないようにする。
# スリットとボウルの空洞の間の壁は、窓の半幅を 28.4 mm にし、梁とスリットの合計を 1.9 mm にして 0.85 mm 以上残す。
# 案 1・案 2 で共通の値。
SNAP_Y = (-9.0, -5.5)      # 爪のある範囲（カップの座標の y）。梁の上端寄り
FLEX_Y = (-18.0, -5.0)     # 爪を載せる梁の範囲。下端（y = -18.0）でカップにつながり、上端は切り離す
FLEX_BEAM = 0.9            # 梁の厚み（机に平行に測る、mm）
FLEX_SLOT = 1.0            # 梁の裏のスリットの幅（mm）。下の端は半径 FLEX_SLOT / 2 の半円
FLEX_TIP_CUT = 0.8         # 梁の上端を切り離す切り込みの幅（mm）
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
    """カップの左右の縦の辺に設ける、のこぎり歯の爪（expand > 0 で傾斜台の窓の縁の受け溝）。

    爪はベゼルの縁（x_face）から立つくさびで、窓の縁より ball_snap だけ外へ出る。前（ベゼルの面の側、z0〜zp0）は
    挿入の軸から約 45° のゆるい斜面で、カップを内側から押し込むと、爪を載せた片持ちの梁が内へたわむ。頂上
    （zp0〜zp1）は平らで、奥（zp1〜z1）は急な肩（挿入の軸から約 78°）になり、カップが内側へ抜けるのを止める。
    x_in〜x_face の箱（anchor）は、くさびをベゼルの中へつなぐ。印刷するときは、前の斜面が下を向く（垂直から約 45°）。
    受け溝（expand > 0）は SNAP_Z を手前に寄せてあるので、窓の縁の内面の側に壁が厚く残る。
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
        x_in, x_out = sx * (w - 0.5), sx * (w + depth)
        # くさびの底の 4 点だけを、くさびの側面の稜に沿って 0.01 mm ベゼルの中へ延ばす（どの面も同じ平面のまま）。
        # 底がベゼルの側面と同じ平面に載ると、爪がベゼルに面で接するだけになり、STL が閉じた形にならない。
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
    """コーナーファセットの窓へ内側からカチッと嵌め込む、サポート不要のスナップ式トラックボールカップ。

    印刷向き：z = 0（外面ベゼル）を造形面にベタ置き。down は、組んだ姿勢での重力の向き（カップの座標）。
    nubs = False は、支持突起を付けない形（突起がボウルの壁に埋まっているかを確かめるのに使う）。
    - 左右のベゼルの爪が、傾斜台の窓の縁の受け溝に掛かる。爪は厚み FLEX_BEAM の片持ちの梁に載り、梁の裏の
      スリットで内へたわむ。梁は下端だけでカップにつながり、上端は切り込みで切り離す（ベゼルの面に、スリットと
      切り込みが細い線で見える）。爪はのこぎり歯の形で、内側から押し込むときは前のゆるい斜面で梁がたわみ、
      内側へ抜けようとすると奥の急な肩が受け溝に当たる。
    - 球を押し込むと、カップのボウルの後ろの端の面が、右黒ベース（foot）の背面ロック支柱に
      設計すき間 shell.LOCK_GAP で当たって止まる。
    - フランジは左右と下だけ窓より外へ出す。屋根側は窓の輪郭で止め、ファセットの上端を低く抑える。
    - 前面開口は球径より狭く（ball_prot = 15.0 mm で、STL のいちばん狭い所が Ø 49.9 mm、かかり約 2.5 mm）脱落を防ぎ、背面 32° 挿入口から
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
    from .fixtures import cup_ears
    cup = shell_body - (bowl_cutters(p) + flex_slots) + cup_ears(p)

    # 5. 3 点トライポッド支持突起（重力の向きを囲む 3 点。すべて下後ろのボウル壁の中に埋める）
    if nubs:
        cup += geom.union_all(ball_cup_nubs(p, down)) ^ shell_body
    return cup


def snap_clear_travel(p: Params) -> float:
    """カップを窓からファセットの法線に沿って奥へ引いたとき、爪の前の端が窓の縁（傾斜台の壁の内面）を過ぎるまでの長さ。"""
    return p.wall - SNAP_Z[0]


def flex_slot_cutters(p: Params) -> Manifold:
    """爪を載せる片持ちの梁を切り出す、左右のスリットと上端の切り込み（カップの座標）。

    外面（ベゼル、フレア、フランジ）から FLEX_BEAM の所に、外面に沿ってフランジの奥の面までスリットを抜き
    （vert_cs。下の端は半径 FLEX_SLOT / 2 の半円で丸め、梁の根もとの角に力が集まらないようにする）、梁の上端は
    横の切り込み（tip_cs）で切り離す。梁は下端だけでカップにつながる。フレアの所では外へ広がる（垂直から 34°、
    支えなしで刷れる）ので、梁の厚みはどこでも同じ。フランジの奥の面より奥は、梁とスリットの裏を back_clear の
    箱で逃がし、ボウルの外殻が梁の上端の裏につながらないようにする。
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

        # back_clear：スリットの面、切り込みの上の面と同じ平面に載らないよう、0.01 mm ずらす。
        # 箱は 2 つの _sweep の後で作る（Manifold は形を作った順で出力の並びが変わり、案 2 とバイト一致しなくなる）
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
    """重力で球が載る3個の印刷突起。公称球の面から0.002 mm離す。"""
    centre = np.array([0.0, 0.0, ball_cup_centre_z(p)])
    reach = p.ball_d / 2.0 + NUB_R + 0.002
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


# ---- キャップの柱と十字穴の試し刷り（cap_fit_test.stl）------------------------------
# 床板（キャップの天井と同じ厚み cap_roof）に、柱の径と十字穴の幅を変えた柱を 4 段 × 3 列に立てる。印刷の向きは
# キャップと同じで、床板を造形面に置き、柱は上を向く（柱の根元から先までの高さ、十字穴の深さ、柱が床板に
# 食い込む量はキャップと同じ）。上の見出しが十字穴の幅、左の見出しが柱の外径。どちらも浮き彫りの数字。
# 板の 4 辺は十字の腕と平行で、各柱のまわりには、スイッチのつば（15 mm 角）の外形を 0.3 mm 外へ広げた角の目印を置く。

CAP_FIT_POSTS = (5.0, 5.1, 5.2, 5.3)    # 段（上から）：柱の外径（mm）。5.3 が A-5.5.0 のキャップ
CAP_FIT_SLOTS = (1.30, 1.35, 1.40)      # 列（左から）：十字穴の幅（mm）。1.35 が A-5.5.0 のキャップ
CAP_FIT_PITCH = 20.0                    # 柱の中心の間隔。スイッチのつば 15 mm 角を挿しても、隣と 5 mm 空く
CAP_FIT_HEAD = (12.0, 9.0)              # 左の見出しの幅、上の見出しの高さ
CAP_FIT_EDGE = 1.0                      # 右と下の縁
CAP_FIT_MARK = 0.6                      # 数字と目印の浮き彫りの高さ（0.2 mm の層 3 枚）
CAP_FIT_STROKE = 1.0                    # 数字と目印の線の幅（0.42 mm の線 2 本が入る）
CAP_FIT_DIGIT = (3.6, 6.0)              # 数字 1 文字の幅と高さ
CAP_FIT_FRAME = 0.3                     # スイッチのつばの外形から、角の目印の内側まで
CAP_FIT_ARM = 3.0                       # 角の目印の腕の長さ

SEGMENTS = {"0": "abcdef", "1": "bc", "2": "abged", "3": "abgcd", "4": "fgbc", "5": "afgcd",
            "6": "afgedc", "7": "abc", "8": "abcdefg", "9": "abcdfg"}


def _box2(x0: float, x1: float, y0: float, y1: float) -> CrossSection:
    return geom.rect((x0 + x1) / 2.0, (y0 + y1) / 2.0, x1 - x0, y1 - y0)


def _glyphs(text: str, x: float, y: float, stroke: float = CAP_FIT_STROKE) -> list[tuple[str, list]]:
    """7 本の線で書く数字（と小数点）を 1 文字ずつ、(文字, 線の長方形の並び) で返す。(x, y) は左下。"""
    w, h = CAP_FIT_DIGIT
    s, gap = stroke, 0.9
    out = []
    for ch in text:
        if ch == ".":
            out.append((ch, [_box2(x, x + s, y, y + s)]))
            x += s + gap
            continue
        seg = {"a": (0, w, h - s, h), "b": (w - s, w, h / 2 - s / 2, h), "c": (w - s, w, 0, h / 2 + s / 2),
               "d": (0, w, 0, s), "e": (0, s, 0, h / 2 + s / 2), "f": (0, s, h / 2 - s / 2, h),
               "g": (0, w, h / 2 - s / 2, h / 2 + s / 2)}
        boxes = []
        for name in SEGMENTS[ch]:
            x0, x1, y0, y1 = seg[name]
            boxes.append(_box2(x + x0, x + x1, y + y0, y + y1))
        out.append((ch, boxes))
        x += w + gap
    return out


def digits(text: str, x: float, y: float, stroke: float = CAP_FIT_STROKE) -> CrossSection:
    """7 本の線で書く数字（と小数点）。(x, y) は左下。"""
    return geom.union_all([box for _ch, boxes in _glyphs(text, x, y, stroke) for box in boxes])


def text_width(text: str, stroke: float = CAP_FIT_STROKE) -> float:
    w, _h = CAP_FIT_DIGIT
    return sum(stroke if ch == "." else w for ch in text) + 0.9 * (len(text) - 1)


def cap_fit_size() -> tuple[float, float]:
    lw, th = CAP_FIT_HEAD
    return (lw + CAP_FIT_PITCH * len(CAP_FIT_SLOTS) + CAP_FIT_EDGE,
            CAP_FIT_EDGE + CAP_FIT_PITCH * len(CAP_FIT_POSTS) + th)


def cap_fit_centre(i: int, j: int) -> tuple[float, float]:
    """列 i（十字穴の幅）、段 j（柱の外径、上から）の柱の中心。印刷の向きの座標。"""
    lw, _th = CAP_FIT_HEAD
    return (lw + CAP_FIT_PITCH * (i + 0.5),
            CAP_FIT_EDGE + CAP_FIT_PITCH * (len(CAP_FIT_POSTS) - j - 0.5))


def _cap_fit_labels() -> list[tuple[str, str, float, float]]:
    """見出しの数字。(呼び名, 文字列, 左下の x, y)。上の見出し（十字穴の幅）、左の見出し（柱の外径）の順。"""
    lw, th = CAP_FIT_HEAD
    _w, h = CAP_FIT_DIGIT
    _width, depth = cap_fit_size()
    out = []
    for i, slot in enumerate(CAP_FIT_SLOTS):
        cx, _cy = cap_fit_centre(i, 0)
        text = f"{slot:.2f}"
        out.append((f"上の見出し {i + 1}", text, cx - text_width(text) / 2.0, depth - th + (th - h) / 2.0))
    for j, post in enumerate(CAP_FIT_POSTS):
        _cx, cy = cap_fit_centre(0, j)
        text = f"{post:.1f}"
        out.append((f"左の見出し {j + 1}", text, (lw - text_width(text)) / 2.0, cy - h / 2.0))
    return out


def _cap_fit_brackets(p: Params) -> list[tuple[str, list]]:
    """柱ごとに 4 か所の角の目印。(呼び名, L 字の 2 本の長方形)。"""
    half = p.sw_flange / 2.0 + CAP_FIT_FRAME
    s, arm = CAP_FIT_STROKE, CAP_FIT_ARM
    out = []
    for j in range(len(CAP_FIT_POSTS)):
        for i in range(len(CAP_FIT_SLOTS)):
            cx, cy = cap_fit_centre(i, j)
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    xs = sorted((cx + sx * (half - arm), cx + sx * (half + s)))
                    ys = sorted((cy + sy * half, cy + sy * (half + s)))
                    first = _box2(*xs, *ys)
                    xs = sorted((cx + sx * half, cx + sx * (half + s)))
                    ys = sorted((cy + sy * (half - arm), cy + sy * (half + s)))
                    corner = ("左" if sx < 0 else "右") + ("下" if sy < 0 else "上")
                    out.append((f"段 {j + 1} 列 {i + 1} の{corner}の目印", [first, _box2(*xs, *ys)]))
    return out


def cap_fit_marks(p: Params) -> CrossSection:
    """浮き彫りにする数字と、角の目印（平面）。"""
    shapes = [digits(text, x, y) for _name, text, x, y in _cap_fit_labels()]
    for _name, boxes in _cap_fit_brackets(p):
        shapes += boxes
    return geom.union_all(shapes)


def cap_fit_mark_items(p: Params) -> list[tuple[str, CrossSection]]:
    """浮き彫りを 1 文字（小数点を含む）と 1 つの目印ずつに分けたもの。検査で 1 つずつ照らす。"""
    items = []
    for name, text, x, y in _cap_fit_labels():
        for k, (ch, boxes) in enumerate(_glyphs(text, x, y)):
            items.append((f"{name}（{text}）の {k + 1} 文字め「{ch}」", geom.union_all(boxes)))
    for name, boxes in _cap_fit_brackets(p):
        items.append((name, geom.union_all(boxes)))
    return items


def cap_fit_test(p: Params) -> Manifold:
    """キャップの柱の外径と十字穴の幅の組み合わせを、実物のスイッチで選ぶ試し刷り（印刷の向き）。"""
    width, depth = cap_fit_size()
    m = geom.box(0.0, width, 0.0, depth, 0.0, p.cap_roof)
    m += geom.prism(cap_fit_marks(p), p.cap_roof - EPS, p.cap_roof + CAP_FIT_MARK)
    z1 = p.cap_top
    a, _b = p.stem_slot
    for j, post in enumerate(CAP_FIT_POSTS):
        for i, slot in enumerate(CAP_FIT_SLOTS):
            cx, cy = cap_fit_centre(i, j)
            socket = stem_socket(p, z1, post, (a, slot))
            m += geom.move(socket, geom.rot_x(180.0), np.array([cx, cy, z1]))
    return m


def insert_fit_test(p: Params) -> Manifold:
    """Five diameters at both working depths plus horizontal teardrop bores."""
    from .fasteners import crown, pilot, shaft
    body = geom.box(-7, 38, -10.8, 17, 0, 1.2)
    marks = geom.section([(-6, 16), (-6, 12.4), (-2.4, 16)])
    for i, d in enumerate((2.8, 2.9, 3., 3.1, 3.2)):
        x = 1 + 8.2 * i
        label = f"{d:.1f}"
        marks += digits(label, -text_width(label) / 2, 0).scale((.68, .68)).translate((x, 12.25))
        body += geom.box(x-3.35,x+3.35,-10.8,-4.55,1.1,8.)
        body -= crown(p,p.insert_depth,d).rotate((90,0,0)).translate((x,-10.8,4.25))
        for j, depth in enumerate((p.insert_depth,p.encoder_depth)):
            site = (x, j * 8.)
            top = depth + 1.2
            body += shaft(6.6, 1.1, top, site)
            body -= pilot(p, depth, d).translate((*site, top))
    for i, n in enumerate(("5", "6")):
        marks += digits(n, 0, 0).scale((.72, .72)).translate((-6.2, i * 8 - 2.15))
    return geom.weld(body + geom.prism(marks, 1.1, 1.6))
