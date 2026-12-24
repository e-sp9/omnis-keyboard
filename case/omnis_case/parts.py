"""プレートとアッパーケースのほかの部品。キーキャップ、ホイール、コーナーファセットのトラックボールカップ、球、スイッチ。"""

from __future__ import annotations

import math

import numpy as np
from manifold3d import CrossSection, Manifold

from . import keycaps, cap_stand, geom, layout as lay_mod
from .geom import EPS
from .layout import Key, Layout
from .params import Params


# ---- キーキャップ ---------------------------------------------------------------

def cap_heights(p: Params, key: Key) -> tuple[float, float]:
    name = keycaps.kind(key)
    return keycaps.hem(name), keycaps.height(name, 0., 0.)


def cap_flat(p: Params, key: Key) -> tuple[float, float, float]:
    name = keycaps.kind(key)
    radius = keycaps.CORNER - 0.64 * (keycaps.TAPER + keycaps.fit(name, "edge"))
    return *keycaps.span(name), radius


def keycap(p: Params, key: Key) -> Manifold:
    return cap_stand.shape(keycaps.kind(key))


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
    """カップの背面の輪（ボウルの後ろの端の平らな面）の z。右ボトムベースの背面ロック支柱がここを受ける。"""
    return ball_cup_centre_z(p) + 0.5 * (p.ball_d / 2.0 + p.ball_gap)


def ball_cup_ring(p: Params) -> tuple[float, float]:
    """カップの背面の輪の内径と外径の半分（球の中心の軸から）。"""
    r_hole = p.ball_d / 2.0 + p.ball_gap
    dz = 0.5 * r_hole
    r_in = math.sqrt(max(4.0, r_hole * r_hole - dz * dz))
    r_out = max(r_in + 2.4, r_hole + 2.4 - dz * 0.85)
    return r_in, r_out


# Keep the right window's existing two recesses. The left window has a straight edge.
SNAP_Y = (-9.0, -5.5)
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
    """カップの左右の縦の辺に設ける、のこぎり歯の爪（expand > 0 でアッパーケースの窓の縁の受け溝）。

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


def bowl_cutters(p: Params) -> Manifold:
    """左右共通の耳と首の内側を逃がす。右の背面の円錐は球面だけで抜く。"""
    r_hole = p.ball_d / 2.0 + p.ball_gap
    cz = ball_cup_centre_z(p)
    r_open = math.sqrt(max(0.0, r_hole * r_hole - cz * cz))
    z_back = ball_cup_back_z(p)
    r_back_hole, _r_back_out = ball_cup_ring(p)
    sphere_cut = Manifold.sphere(r_hole, 96).translate((0.0, 0.0, cz))
    front_bevel = Manifold.cylinder(0.62, r_open + 0.55, r_open, 96).translate((0.0, 0.0, -0.02))
    entry_cyl = geom.move(Manifold.cylinder(45.0, r_hole, r_hole, 64), geom.rot_x(-32), np.array([0.0, 0.0, cz]))
    back_hole = Manifold.cylinder(z_back + 2.0 - cz, r_back_hole, r_back_hole, 64).translate((0.0, 0.0, cz))
    return sphere_cut + front_bevel + entry_cyl + back_hole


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


# Raised numerals shared by the remaining gauges.
CAP_FIT_STROKE = 1.0                    # 数字と目印の線の幅（0.42 mm の線 2 本が入る）
CAP_FIT_DIGIT = (3.6, 6.0)              # 数字 1 文字の幅と高さ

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


def insert_fit_test(p: Params) -> Manifold:
    """Production diameters at both working depths plus horizontal teardrop bores."""
    from .fasteners import crown, pilot, shaft
    body = geom.box(-7, 38, -10.8, 17, 0, 1.2)
    marks = geom.section([(-6, 16), (-6, 12.4), (-2.4, 16)])
    from .params import INSERT_DIAMETERS
    for i, d in enumerate(INSERT_DIAMETERS):
        x = 1 + 8.2 * i
        label = f"{d:.2f}"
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
