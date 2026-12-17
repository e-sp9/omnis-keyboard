"""底面の電池蓋（Issue #46、てこ蓋）。

座標は机の座標（右手は反転する前、内側が +x）。黒ベースの底を p.foot_extra だけ下へ足してあり、
新しい底面は z = -p.foot_extra。

BH-311-1D は開口を下にして、旧位置から奥へ 0.05 mm、下へ 0.80 mm 移す。箱の天面を押さえ板に貼って高さの基準にする。

蓋は二隅を落とした板 1 枚で、てこを兼ねる。前後の端の壁から出た円錐の突起 2 個が支点になり、蓋は電池と平行な
軸のまわりに回る。支点は電池の軸から外側へ door_hinge だけ寄せてある。外側の帯を押すと帯が沈み、
内側の長辺が底面から立ち上がる。押す力は支点で受ける設計。電池が蓋に載っても、蓋を開ける
向きに効く腕は door_hinge しかない。蓋がいちばん傾いても、内側の長辺と受けの間は電池の径より狭い。

閉じる力は、外側の帯の立ち上がり 2 か所に封じた磁石と、黒ベースの壁に封じた磁石が横向きに引き合って作る。
磁石は蓋を外側へ引くので、蓋の溝の行き止まりが突起に当たり、支点の位置が決まる。蓋を外すには、内側の長辺が
底面より上へ出た姿勢で、蓋を内側へ RELEASE だけずらして突起を溝の口へ合わせる。閉じた姿勢では内側の壁が
あるので、ずらせない。

外側の帯が沈む空洞は、蓋を外すと電池の側面へ指を入れる逃げになる。屋根は外側の壁から 45° で立ち上げ、
支えなしで造形する。箱の浮きは、L 字の押さえ板で止める。
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom as g

FOOT_CHAMFER = 0.30      # 造形台に載る縁の 45° の面取り（初層の太りで、目地が埋まらないようにする）
LAND = 1.96               # 蓋の縁の垂直な高さ（その上を 45° に寝かせる）
FAR_TOP = 2.4            # 内側の縁の厚み（新しい底面から）
PRESS_TOP = 2.6          # 支点の線での厚み（同上）。電池の逃げで決まる
STRIP_TOP = 3.0          # 外側の帯の厚み（同上）。前後の支点の間の曲げを受ける
STRIP_X = 1.5            # 帯を厚くし始める位置（支点から外側へ）
LEDGE = 0.44              # 内側の受けの幅（壁から）。下面はすべて 45° の面
POCKET_WALL = 7.85        # 空洞の外側の壁を垂直に立てる高さ（新しい底面から）。その上を 45° に寝かせる
UNDERCUT = 0.0           # 空洞の外側の壁を、蓋の縁の厚みより上で外へ逃がす量（立ち上がりを外へ出す）
ROOF = 2.0               # 空洞の屋根の厚み（垂直に測る。45° 面に垂直には約 1.41 mm）
ROOF_PAD = 1.0           # 屋根の前後の壁の厚み
RISER_TOP = 7.4          # 立ち上がりの高さ（新しい底面から）
RISER_BACK = 0.95         # 磁石の裏（箱の側）に残す壁
RISER_PAD = 0.95          # 磁石の前後に残す壁
MAGNET_Z = 1.2           # 磁石の下端（新しい底面から）。下にも外周 2 本の厚みを残す
MAGNET_FIT = 0.40        # 磁石と穴のすき間（長さと高さ、厚み）
CONE = (0.84, 1.12)        # 支点の円錐の基準半径と突き出し
GROOVE_FIT = 0.47        # 円錐と溝のすき間
RELEASE = 1.39            # 蓋を外すときに内側へずらす量（閉じた姿勢の遊び 0.44 mm より大きい）
END_RELIEF = (1.35, 1.8, 1.2)  # 外側の帯の端を低くする範囲：端からの長さ、支点からの控え、下げる量
HOLDER = SimpleNamespace(   # BH-311-1D の形（別型番 BH-311-1A の図面 3111A-1099 の読み取り値。実測で直す）
    wall=1.0,            # 側壁の厚み
    end=2.0,             # 端壁の厚み
    low=8.4,             # 低い側壁の高さ（天面から）
    wing=12.8,           # 中央の高い側壁の高さ（天面から）
    wing_y=(-11.0, 11.8),    # 高い側壁の前後の範囲（箱の中心から。斜めの部分を含む）
)
STRAP_X = (-7.63, -4.83)  # 押さえ板の手前の脚の幅の範囲（箱の中心から）
STRAP_ARM = (1.40, 2.6)   # 奥の腕：ウエイト区画の壁の端から窓までの控えと、腕の幅
STRAP_SWING = 2.2         # 板を手前の突起のまわりに回して入れる角度（度）
STRAP_LIFT = 0.4         # 板が浮ける量。突起の高さ 0.4 mm を越えるのに使う
POST = (4.4, 0.95, 0.8)   # 手前の柱：奥行き、窓の両側の壁、窓の上の壁
PEGS = (1.2, 3.2)         # 柱の窓の床の突起（柱の奥の面から）。板の穴 2 個を落として留める
PEG = (0.8, 0.4, 1.2)     # 突起の一辺と高さ、板の穴の一辺
XZ = np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], dtype=float)     # 断面 (x, z) を y へ押し出す
YZ = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)     # 断面 (y, z) を x へ押し出す


def frame(p) -> SimpleNamespace:
    cx, cy = p.aa_xy
    w, length = p.aa_size
    zb = -p.foot_extra
    top = p.aa_floor + p.aa_height
    radius = max(p.aa_cell_d) / 2
    axis = top - p.aa_axis
    x0, x1 = cx + p.door_x[0], cx + p.door_x[1]
    y0, y1 = cy - p.door_end, cy + p.door_end
    ra = x0 - UNDERCUT
    return SimpleNamespace(
        cx=cx, cy=cy, w=w, length=length, zb=zb, rim=p.aa_floor, sill=p.aa_floor - p.aa_sill, top=top, axis=axis,
        radius=radius, trough=radius + p.door_cell_gap, x0=x0, x1=x1, y0=y0, y1=y1, gap=p.door_gap,
        xh=cx - p.door_hinge, zh=zb + p.door_pivot_z, wall=x0 - p.door_gap, far=x1 + p.door_gap,
        back=x0 - p.door_gap - UNDERCUT,
        riser=(ra, ra + p.door_magnet_skin + p.door_magnet[2] + MAGNET_FIT + RISER_BACK),
        ledge=x1 + p.door_gap - LEDGE, cradle=cx - w / 2 - p.aa_play,
        box_x=(cx - w / 2, cx + w / 2), box_y=(cy - length / 2, cy + length / 2),
        magnets=(cy - p.door_magnet_y, cy + p.door_magnet_y),
    )


def cell_axis(p, diameter) -> float:
    """箱の底（裏返したので上）に当たって止まるときの、電池の軸の高さ。"""
    f = frame(p)
    return f.axis + f.radius - diameter / 2


# ---- 蓋 ---------------------------------------------------------------------------

def _trough_z(f, u) -> float:
    return f.axis - float(np.sqrt(max(f.trough ** 2 - max(0, abs(u) - 1.45) ** 2, 0.0)))


def profile(p) -> np.ndarray:
    """蓋の断面（x, z）。閉じた位置。"""
    f = frame(p)
    c = FOOT_CHAMFER
    far_top, press_top = f.zb + FAR_TOP, f.zb + PRESS_TOP
    pts = [(f.x0 + c, f.zb), (f.x1 - c, f.zb), (f.x1, f.zb + c), (f.x1, f.zb + LAND),
           (f.x1 - (far_top - f.zb - LAND), far_top)]
    # 電池の逃げ。最大径の電池から door_cell_gap だけ離した円弧。
    u_far = float(np.sqrt(f.trough ** 2 - (f.axis - far_top) ** 2))
    u_press = float(np.sqrt(f.trough ** 2 - (f.axis - press_top) ** 2))
    for u in np.linspace(u_far + 1.45, -u_press - 1.45, 81):
        pts.append((f.cx + u, _trough_z(f, u)))
    pts[5] = (pts[5][0], far_top)
    pts[-1] = (pts[-1][0], press_top)
    strip = f.zb + STRIP_TOP
    rise = min(f.xh - STRIP_X, pts[-1][0] - 0.1)
    pts += [(rise, press_top), (rise - (strip - press_top), strip), (f.x0, strip), (f.x0, f.zb + c)]
    return np.array(pts)


def _along_y(points, y0, y1) -> Manifold:
    cs = points if isinstance(points, CrossSection) else g.section(points)
    return g.move(g.prism(cs, y0, y1), XZ, np.zeros(3))


def _cone(x, y, z, sign, radius, height) -> Manifold:
    """根元を (x, y, z) に置き、先を sign の向き（+y か -y）へ向けた円錐。"""
    cone = Manifold.cylinder(height, radius, 0.0, 48)
    return cone.rotate((-90.0 * sign, 0, 0)).translate((x, y, z))


def pivots(p) -> Manifold:
    """黒ベースの前後の壁から出る支点の円錐 2 個。根元は壁に 0.2 mm 埋める。"""
    f = frame(p)
    r, h = CONE
    sink = 0.2
    return (_cone(f.xh, f.y0 - f.gap - sink, f.zh, 1, r + sink, h + sink)
            + _cone(f.xh, f.y1 + f.gap + sink, f.zh, -1, r + sink, h + sink))


def _slot(p, y_face, sign) -> Manifold:
    """蓋の端面の溝。支点の円錐が座る行き止まりと、外すときに円錐を通す口。sign は壁のある向き。"""
    f = frame(p)
    r, h = CONE
    fit = GROOVE_FIT
    # 端面は壁から door_gap だけ離れている。溝は円錐より fit だけ大きい。
    y_wall = y_face + sign * f.gap
    seat = _cone(f.xh, y_wall, f.zh, -sign, r + fit, h + fit)
    run = _cone(f.xh - RELEASE, y_wall, f.zh, -sign, r + fit, h + fit)
    groove = Manifold.batch_hull([seat, run])
    depth = h - f.gap + fit
    half = depth + 0.01
    ya, yb = sorted((y_face + sign * 0.01, y_face - sign * depth))
    mouth = g.box(f.xh - RELEASE - half, f.xh - RELEASE + half, ya, yb, f.zh, f.zb + STRIP_TOP + 1)
    return groove + mouth


def riser_spans(p) -> list[tuple[float, float]]:
    f = frame(p)
    half = p.door_magnet[0] / 2 + MAGNET_FIT / 2 + RISER_PAD
    return [(y - half, y + half) for y in f.magnets]


def magnet_boxes(p, fit: float = 0.0) -> dict[str, list[tuple]]:
    """磁石の位置（x0, x1, y0, y1, z0, z1）。lid は蓋の立ち上がりの中、base は黒ベースの壁の中。

    黒ベース側は厚さ door_magnet_base の磁石を使う。
    """
    f = frame(p)
    length, height, thick = p.door_magnet
    z0 = f.zb + MAGNET_Z - fit / 2
    z1 = z0 + height + fit
    lid_x = f.riser[0] + p.door_magnet_skin
    deep = p.door_magnet_base
    base_x = f.back - p.door_magnet_skin - deep - fit
    out = {"lid": [], "base": []}
    for y in f.magnets:
        ya, yb = y - length / 2 - fit / 2, y + length / 2 + fit / 2
        out["lid"].append((lid_x, lid_x + thick + fit, ya, yb, z0, z1))
        out["base"].append((base_x, base_x + deep + fit, ya, yb, z0 - 0.2, z1 - 0.2))
    return out


def magnets(p) -> dict[str, Manifold]:
    """磁石そのもの（干渉と距離の検査、図に使う）。"""
    return {k: g.union_all(g.box(*b) for b in boxes) for k, boxes in magnet_boxes(p).items()}


def _magnet_voids(p, which: str, top: float) -> Manifold:
    """磁石を封じる穴。上まで閉じる。配布する造形データは磁石を入れない形状試験用。"""
    out = []
    for x0, x1, y0, y1, z0, z1 in magnet_boxes(p, MAGNET_FIT)[which]:
        out.append(g.box(x0, x1, y0, y1, z0, z1))
        if which == "base":
            # 先に短い辺を両端から狭め、最後の一層を短い向きに渡す。
            centre = ((x0 + x1) / 2, (y0 + y1) / 2)
            mouth = g.rect(*centre, x1 - x0, y1 - y0)
            out.append(g.loft(mouth, z1, g.grow(mouth, -1.4), z1 + 1.4))

    return g.union_all(out)


def door(p) -> Manifold:
    """蓋（机の座標、閉じた位置）。"""
    f = frame(p)
    m = _along_y(profile(p), f.y0, f.y1)
    # 前後の端面も、造形台に載る縁を面取りする。
    c = FOOT_CHAMFER
    for y, sign in ((f.y0, 1), (f.y1, -1)):
        tri = [(y - sign * 0.01, f.zb - 0.01), (y + sign * c, f.zb - 0.01), (y - sign * 0.01, f.zb + c)]
        m -= g.move(g.prism(g.section(tri[::sign]), f.x0 - 1, f.x1 + 1), YZ, np.zeros(3))
    # 磁石を封じる立ち上がり。箱の側壁が低い範囲に置き、蓋の縁より UNDERCUT だけ外へ出す。
    # 内側の上の角は落とす（傾けたときに電池へ寄る角）。外へ出る段は 45° で、支えなしで刷れる。
    top = f.zb + RISER_TOP
    ra, rb = f.riser
    base = f.zb + STRIP_TOP
    for ya, yb in riser_spans(p):
        xs = g.section([(f.x0, base - UNDERCUT - 0.1), (f.x0 + 0.5, base - 0.1), (rb + 0.8, base - 0.1), (rb, base + 0.7),
                        (rb, top - 0.7), (rb - 0.7, top), (ra, top), (ra, base)])
        m += _along_y(xs, ya, yb)
    m -= _magnet_voids(p, "lid", top)
    for ya, yb in ((f.y0, f.y0 + 1.05), (f.y1 - 1.05, f.y1)):
        m += g.box(f.xh - 1.7, f.xh + 0.18, ya, yb, f.zb + 1.1, f.zb + 2.92)
    m -= _slot(p, f.y0, -1) + _slot(p, f.y1, 1)
    # 外側の帯の前後の端は、上を END_RELIEF だけ低くする。帯が沈むと箱の端壁の縁（遊びの端で蓋の上に来る）に近づく。
    for ya, yb in ((f.y0 - 1, f.y0 + END_RELIEF[0]), (f.y1 - END_RELIEF[0], f.y1 + 1)):
        m -= g.box(f.x0 - 1, f.xh - END_RELIEF[1], ya, yb, f.zb + STRIP_TOP - END_RELIEF[2], top + 1)
    return g.weld(m ^ (g.prism(panel(p), f.zb + c, top + 1) + g.loft(panel(p, -c), f.zb, panel(p), f.zb + c)))


def door_print(p, side: str = "left") -> Manifold:
    """印刷する向き（外面を造形台に置く）。前後が対称なので、左右で同じ部品を使う。"""
    return door(p).translate((0, 0, p.foot_extra))


def from_print(p, printed: Manifold) -> Manifold:
    return printed.translate((0, 0, -p.foot_extra))


def tilt(p, solid: Manifold, deg: float, shift: float = 0.0, drop: float = 0.0) -> Manifold:
    """支点のまわりに deg だけ傾けた蓋（外側の帯が沈み、内側の長辺が底面から出る）。

    shift は蓋の面に沿って内側へずらす量、drop は面に垂直に底面の外へ離す量（外すときの経路）。
    """
    f = frame(p)
    moved = solid.translate((shift - f.xh, 0, -drop - f.zh)).rotate((0, deg, 0))
    return moved.translate((f.xh, 0, f.zh))


# ---- 黒ベース側 -------------------------------------------------------------------

def panel(p, e: float = 0.0) -> CrossSection:
    """ゴム足に近い二隅を 45° で切る。斜辺もほかの辺と同じ幅だけ広げる。"""
    f = frame(p)
    a, b, c, d = f.x0 - e, f.x1 + e, f.y0 - e, f.y1 + e
    cut = p.door_chamfer + (2 - np.sqrt(2)) * e
    return g.section([(a, c + cut), (a + cut, c), (b, c), (b, d), (a + cut, d), (a, d - cut)])


def recess_plan(p) -> CrossSection:
    """蓋の受けが底面に開く範囲（入口の面取りを含む）。"""
    f = frame(p)
    e = f.gap + FOOT_CHAMFER
    return panel(p, e)


def foot_marks(p) -> Manifold:
    """底面の彫り込みは作らない（極性は、蓋を外すと見える箱の成形の印で分かる）。"""
    return Manifold()


def _roof_z(f, x) -> float:
    return f.zb + POCKET_WALL + max(x - f.back, 0.0)


def pocket(p) -> Manifold:
    """外側の帯が沈む空洞。蓋を外すと、電池の側面へ指を入れる逃げになる。

    外側の壁は、蓋の縁の厚みまでは目地の幅で立て、その上を 45° で UNDERCUT だけ外へ逃がす。
    """
    f = frame(p)
    step = f.zb + STRIP_TOP - UNDERCUT - 0.4
    xs = g.section([(f.wall, f.sill - 0.2), (f.cradle + 0.4, f.sill - 0.2), (f.cradle + 0.4, _roof_z(f, f.cradle + 0.4)),
                    (f.back, f.zb + POCKET_WALL), (f.back, step + UNDERCUT), (f.wall, step)])
    return _along_y(xs, f.y0 - f.gap, f.y1 + f.gap) ^ g.prism(panel(p, f.gap), f.zb, 25)


def hood(p) -> Manifold:
    """空洞の屋根（中まで詰まった形。あとで空洞を抜く）。外側の壁から 45° で箱の側面まで立ち上がる。"""
    f = frame(p)
    start = f.back - (f.zb + POCKET_WALL + ROOF - p.foot_h)       # 屋根の上面が黒ベースの上面から出る位置
    xs = g.section([(start - 0.5, p.foot_h - 0.1), (f.cradle, p.foot_h - 0.1), (f.cradle, _roof_z(f, f.cradle) + ROOF),
                    (start, p.foot_h)])
    return _along_y(xs, f.y0 - f.gap - ROOF_PAD, f.y1 + f.gap + ROOF_PAD)


def _ledge(p) -> Manifold:
    """内側の長辺の受け。下面は 45° で、蓋の縁の斜面を door_gap だけ離して受ける。"""
    f = frame(p)
    seat = f.zb + LAND
    xs = g.section([(f.far + 0.5, seat - 0.5), (f.far + 0.5, f.sill + 0.05), (f.box_x[1] + p.aa_play - 0.08, f.sill + 0.05),
                    (f.ledge, f.sill + 0.05 - (f.ledge - f.box_x[1] - p.aa_play + 0.08)), (f.ledge, seat + LEDGE),
                    (f.far, seat)])
    land = _along_y(xs, f.y0 - f.gap - 0.5, f.y1 + f.gap + 0.5)
    for y in (f.cy - 21, f.cy, f.cy + 21):
        land += g.box(f.ledge - 0.60, f.ledge + 0.2, y - 2, y + 2, f.zb + FAR_TOP, f.sill)
    return land


def _opening(p) -> Manifold:
    """蓋の通る穴（切る形）。入口は初層だけ FOOT_CHAMFER 広げる。"""
    f = frame(p)
    c = FOOT_CHAMFER
    hole = g.prism(panel(p, f.gap), f.zb - 1, f.sill + 0.02)
    rim = g.loft(recess_plan(p), f.zb - 0.01, panel(p, f.gap), f.zb + c)
    return (hole + rim) - _ledge(p)


def _strap_frame(p) -> SimpleNamespace:
    f = frame(p)
    w, t = p.strap
    lane = (f.cx + STRAP_X[0], f.cx + STRAP_X[1])
    x, y, _turned, _n = p.weight_cells[0]
    wall0 = x - p.weight_pitch / 2 - p.weight_edge_gap - p.weight_wall      # 区画の壁の、箱の側の面
    wall_end = y + p.weight_w / 2 + p.weight_edge_gap + p.weight_wall       # 壁の奥の端
    arm1 = wall_end - STRAP_ARM[0] - 0.6          # 回して入れるとき、腕の先は奥へ 0.6 mm 振れる
    z0 = f.top + p.aa_tape                          # 箱の天面との間に両面テープ 1 枚
    front = f.box_y[0] - p.aa_play
    return SimpleNamespace(lane=lane, front=front, tip=front - POST[0] - 0.6, arm=(arm1 - STRAP_ARM[1], arm1),
                           wall=(wall0, wall0 + p.weight_wall), wall_end=wall_end, reach=wall0 + p.weight_wall + 0.25,
                           z0=z0, z1=z0 + t + STRAP_LIFT, top=z0 + t + STRAP_LIFT + POST[2],
                           pegs=tuple(front - d for d in PEGS), peg_x=(lane[0] + lane[1]) / 2)


def strap_slot(p) -> CrossSection:
    """ウエイト区画の壁に開ける窓の平面形（囲いの検査から除く範囲）。腕の先が振れるぶん、奥へ長い。"""
    s = _strap_frame(p)
    return g.section([(s.wall[0] - 0.1, s.arm[0] - 0.15), (s.wall[1] + 0.1, s.arm[0] - 0.15),
                      (s.wall[1] + 0.1, s.arm[1] + 0.75), (s.wall[0] - 0.1, s.arm[1] + 0.75)])


def strap_posts(p) -> tuple[Manifold, Manifold]:
    """押さえ板を通す窓の付いた手前の柱と突起（足す形）と、柱とウエイト区画の壁に開ける窓（切る形）。"""
    s = _strap_frame(p)
    depth, wall, _roof = POST
    side, high, _hole = PEG
    x0, x1 = s.lane[0] - 0.3, s.lane[1] + 0.3
    # 手前の角は平面で 0.3 mm 落とす（銀ケースを 1° 傾けて下ろすとき、角だけが触れるのを避ける）。
    c, xa, xb, ya = 0.3, x0 - wall, x1 + wall, s.front - depth
    post = g.prism(g.section([(xa + c, ya), (xb - c, ya), (xb, ya + c), (xb, s.front), (xa, s.front), (xa, ya + c)]),
                   p.foot_h - 0.1, s.top)
    windows = g.box(x0, x1, s.front - depth - 0.1, s.front + 0.1, s.z0, s.z1)
    windows += g.prism(strap_slot(p), s.z0, s.z1)
    pegs = g.union_all(g.box(s.peg_x - side / 2, s.peg_x + side / 2, y - side / 2, y + side / 2, s.z0 - 0.2, s.z0 + high)
                       for y in s.pegs)
    return post, windows - pegs


def strap_plan(p) -> CrossSection:
    """押さえ板の平面形（机の座標）。手前の端は柱の窓、奥の腕の先はウエイト区画の壁の窓に入る。"""
    s = _strap_frame(p)
    c = 0.5
    x0, x1 = s.lane
    plan = g.section([(x0 + c, s.tip), (x1 - c, s.tip), (x1, s.tip + c), (x1, s.arm[0]),
                      (s.reach - c, s.arm[0]), (s.reach, s.arm[0] + c), (s.reach, s.arm[1] - c),
                      (s.reach - c, s.arm[1]), (x0, s.arm[1]), (x0, s.tip + c)])
    hole = PEG[2]
    return plan - g.union_all(g.rect(s.peg_x, y, hole, hole) for y in s.pegs)


def strap(p) -> Manifold:
    """電池箱の浮きを止める L 字の板（印刷する向き。右手は裏返して使う）。

    手前の端を柱の窓に通し、板を少し浮かせたまま奥の腕を区画の壁の窓へ回し入れ、穴 2 個を突起に落とす。
    """
    s = _strap_frame(p)
    return g.prism(strap_plan(p), 0, p.strap[1]).translate((-s.lane[0], -s.tip, 0))


def strap_world(p, solid=None, swing: float = 0.0, lift: float = 0.0) -> Manifold:
    """組んだ位置の押さえ板。swing（度）は奥の突起のまわりに回した入れる途中の姿勢、lift は浮かせた量。"""
    s = _strap_frame(p)
    solid = strap(p) if solid is None else solid
    placed = solid.translate((s.lane[0], s.tip, s.z0 + lift))
    if swing:
        pivot = (s.peg_x, s.pegs[0], 0.0)
        placed = placed.translate(tuple(-v for v in pivot)).rotate((0, 0, swing)).translate(pivot)
    return placed


def foot(p, lay, m: Manifold, clear: Manifold) -> Manifold:
    """黒ベースに電池蓋まわりの形を足して切る。clear は銀ケースの柱などを通す逃げ。"""
    f = frame(p)
    skin = f.axis - f.trough - f.zb
    if abs(skin - p.door_skin) > 1e-6:
        raise ValueError(f"電池の真下の蓋の厚みが {skin:.2f} mm です（foot_extra = door_skin + door_cell_gap + 1.6 - aa_floor にする）")
    post, windows = strap_posts(p)
    m += (hood(p) + post) - clear
    m -= windows
    # 箱の受け。縁の下の受けは、公称の縁より aa_sill だけ低い。箱の四隅と前後の壁で位置を決める。
    m -= g.prism(g.rect(f.cx, f.cy, f.w + 2 * p.aa_play, f.length + 2 * p.aa_play), f.sill, p.foot_h + 3)
    m -= _opening(p)
    m -= pocket(p)
    # 中央だけに、沈む帯を止める斜面を残す。両脇の磁石はこの範囲に入らない。
    stop = f.zb + 4.56
    toe = f.back + 2.7
    bank = [(f.back - 0.1, stop - 0.1), (toe, stop + 2.7), (toe, _roof_z(f, toe) + 0.3),
            (f.back - 0.1, _roof_z(f, f.back) + 0.3)]
    m += _along_y(bank, f.cy - 5, f.cy + 5)
    m += pivots(p)
    return m - _magnet_voids(p, "base", p.foot_h)


def cell(p, diameter, length, seat: float = 0.0, side: float = 0.0) -> Manifold:
    """箱に収まった電池（机の座標）。正極の突起を奥、負極を手前に向ける。seat は箱から下がった量、side は横ずれ。"""
    f = frame(p)
    plus = f.box_y[1] - 2.0 - 0.8          # 正極の接点（端壁 2 mm と接点の板）
    body = Manifold.cylinder(length - 1.0, diameter / 2, diameter / 2, 96).rotate((-90, 0, 0))
    nub = Manifold.cylinder(1.0, 2.75, 2.75, 48).rotate((-90, 0, 0))
    solid = body.translate((0, plus - length, 0)) + nub.translate((0, plus - 1.0, 0))
    return solid.translate((f.cx + side, 0, cell_axis(p, diameter) - seat))


def holder(p, dw: float = 0.0, dh: float = 0.0, dl: float = 0.0, low: float = 0.0) -> Manifold:
    """BH-311-1D の殻（机の座標。天面を押さえ板の側に置いた位置）。

    dw、dh、dl は幅、高さ、長さの仮公差の端。low は側壁の高さの読み取り誤差（正なら側壁が長い）。
    検査用の箱形（fasteners.battery）は中まで詰まっているので、蓋の動きを調べるときはこの殻を使う。
    """
    f = frame(p)
    w, length, height = f.w + dw, f.length + dl, p.aa_height + dh
    x0, x1 = f.cx - w / 2, f.cx + w / 2
    y0, y1 = f.cy - length / 2, f.cy + length / 2
    t = HOLDER
    roof = p.aa_axis - f.radius             # 天面の板の厚み（最大径の電池が当たる）
    shell = g.box(x0, x1, y0, y1, f.top - roof, f.top)
    shell += g.box(x0, x1, y0, y0 + t.end, f.top - height, f.top) + g.box(x0, x1, y1 - t.end, y1, f.top - height, f.top)
    wa, wb = f.cy + t.wing_y[0] - low, f.cy + t.wing_y[1] + low
    for xa, xb in ((x0, x0 + t.wall), (x1 - t.wall, x1)):
        shell += g.box(xa, xb, y0, y1, f.top - t.low - low, f.top)
        shell += g.box(xa, xb, wa, wb, f.top - t.wing - low, f.top)
    return shell


def coupon_box(p) -> tuple:
    """試験片に切り出す範囲（印刷する向きの座標）。"""
    f = frame(p)
    e = p.foot_extra
    base_x0 = magnet_boxes(p, MAGNET_FIT)["base"][0][0]
    return (base_x0 - 2.4, f.far + 2.6, f.y0 - 4.2, f.y1 + 4.2, -1.0, _roof_z(f, f.cradle) + ROOF + e + 0.1)


def coupon(p, printed: Manifold) -> Manifold:
    """電池室の開口まわりの試験片。左の黒ベース（印刷する向き）から、蓋と空洞のまわりだけを切り出す。"""
    f = frame(p)
    e = p.foot_extra
    x0, x1, y0, y1, z0, z1 = coupon_box(p)
    low = g.box(x0, x1, y0, y1, z0, p.foot_h + e - 0.2)
    tall = g.box(x0, f.cradle + 0.05, f.y0 - f.gap - ROOF_PAD - 0.05, f.y1 + f.gap + ROOF_PAD + 0.05, z0, z1)
    return printed ^ (low + tall)


def ribbon(p) -> Manifold:
    """幅 10 mm の引き帯。奥の面で片端を固定し、電池に沿わせた自由端を底面からつまむ。"""
    f = frame(p)
    # 奥の接点から離し、箱の高い側壁のある部分に収める。
    arc = np.radians(np.linspace(120, -112.5, 63))
    def edge(radius):
        return np.column_stack((f.cx + radius * np.cos(arc), f.axis - p.door_ribbon + radius * np.sin(arc)))
    return _along_y(np.vstack([edge(f.radius), edge(f.radius + p.door_ribbon)[::-1]]), f.cy - 5, f.cy + 5)
