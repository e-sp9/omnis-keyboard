"""底面の電池蓋（Issue #46、案L：片側の固定爪と反対側の弾性ラッチ）。

座標は机の座標（右手は反転する前、内側が +x）。黒ベースの底を p.foot_extra だけ下へ足してあり、
新しい底面は z = -p.foot_extra。

BH-311-1D は開口を下にして、これまでと同じ位置に置く（箱の外形は z = aa_floor から上）。
電池は箱の中央のつかみ爪で保持され、蓋には触れない。

蓋は、内側の長い縁の固定爪 2 か所（黒ベース側の歯に、蓋の切り欠きを掛ける）と、外側のラッチ 1 か所で
支える。3 か所が作る三角形の中に、蓋の重心と電池の軸の中央が入る。蓋の縁と受けは 45° の面で合わせる。
ラッチの梁は黒ベース側に作る（蓋側に作ると、爪の反力が梁の根元を回って蓋をねじり、蓋が大きく垂れる）。
梁は底面の溝の中で外側へたわみ、先の爪が、蓋から奥へ伸びた小さな腕の下に掛かる。
箱の浮きは、L 字の押さえ板で止める。板の手前は外側の柱の窓、奥の腕はウエイト区画の壁の窓に入る
（奥の外側は主基板の背面線束プラグの抜き代、奥の内側は背面基板と線束があり、柱を立てられない）。
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
from manifold3d import CrossSection, Manifold, Mesh, triangulate

from . import geom as g

LAYER = 0.2
FOOT_CHAMFER = 0.3       # 造形台に載る縁の 45° の面取り（初層の太りで、すき間が埋まらないようにする）
SLOT_HALF = 7.6          # 電池の通る穴の半幅（最大径 14.5 mm に片側 0.35 mm）
SLOT_END = 26.3          # 同じ穴の、箱の中心から前後の端まで（箱の端壁の下には受けを残す）
SCOOP_Y = (-23.75, -9.15)    # 親指を入れるくぼみと、電池を振り出す逃げの前後（箱の中心から）。ゴム足から 2.5 mm 以上
SCOOP_X0 = 6.0           # くぼみの外側の壁（机の x）
SCOOP_TOP = 10.6         # くぼみの天井の棟の下面（机の z）
SCOOP_RISE = 7.2         # 天井を前後から 45° で寄せる高さ。平らな天井を作らず、切妻の形で閉じる
SCOOP_FLAT = 0.1         # 棟に残す平らな帯の半幅（前後）。平らな天井は、支えのない外周の線になるので作らない
BAY_TOP = 8.6            # 内側の逃げの上に残す壁の上端（机の z）
SCOOP_ROOF = 1.0         # 天井の厚み
BAY = 3.8                # 電池の手前の端を内側へ寄せられる逃げ（箱の側面から）。この縁の歯が、箱の側面の真下に出ない幅
EAR = 2.4                # 箱のつかみ爪が外へ開く逃げ（外側）
EAR_Y = 12.5             # つかみ爪の前後の半幅（箱の中心から）
EAR_Z = 0.8              # 逃げの下端（箱の開口面から）
EAR_HOOD = 1.0           # くぼみの屋根と重なる範囲で、屋根を箱から離す量
BEVEL = (1.0, 0.6)       # 蓋の縁：垂直な高さ（縁の厚み）、その上の 45° の面の高さ。歯の上面 0.8 mm と同じ高さに段を作らない
TOOTH = (1.6, 0.8)       # 固定爪の歯：受けの壁からの出、厚み
HINGE_HALF = 3.0         # 手前の歯の前後の半幅（くぼみを覆う板の内側の縁の中央に置く）
HINGE_LIFT = 0.3         # 固定爪の側の受けを、この分だけ高くする（蓋を回すと、歯より内側の縁が少し上がる）
TAB = (1.28, 15.85, 22.85)   # 奥の歯を置く、蓋の内側の縁の出っ張り：出、前後（箱の中心から）。歯が電池の通り道に出ない
RIB = (5.9, 7.0, 0.9)    # 蓋の内面の長いリブ：箱の中心からの範囲と高さ。箱の縁（開口面）の 0.1 mm 手前で止める。
                         # 蓋を回して開けるとき、外側のリブが穴の壁に当たらない位置（XY が各 0.15 mm 太った場合も）
LATCH_X = 14.33          # ラッチの梁の内面（蓋に向く面。箱の中心から外側へ）
LATCH_END = 32.2         # 梁の根元（くぼみを覆う板の奥の縁から）。溝は、奥のゴム足のくぼみから 2.5 mm 以上離す
LATCH_TRAVEL = 1.35      # 梁の先が外側へ逃げられる量（溝の壁で止まる）
LATCH_GAP = 0.4          # 梁と溝の内側の壁・天井・先端のすき間（一体で造形しても付かない幅）
LATCH_ROOT = (1.6, 2.4, 6.0)  # 梁の根元の丸め：外側、内側（押したときに引っ張られる側）、丸めのために溝を広げる長さ
LIP = (1.9, 4.9, 0.5)    # 梁の爪の前後（くぼみを覆う板の奥の縁から）と、下の角の面取り
ARM = (2.8, 6.8, 0.5)    # 蓋の腕：幅、長さ、梁の側の上の角の面取り
PAD_LEN = 10.8           # 指で押すくぼみの前後の長さ（腕のすぐ奥から）。根元に近い所を押すほど、根元のひずみが増える
DIMPLE = 2.4             # 指を入れるくぼみの深さ。奥行きは、梁から蓋の受けの手前 0.8 mm まで
STRAP_X = (-7.63, -4.83)  # 押さえ板の手前の脚の幅の範囲（箱の中心から）
STRAP_ARM = (1.40, 2.6)   # 奥の腕：ウエイト区画の壁の端から窓までの控えと、腕の幅
STRAP_SWING = 2.2         # 板を手前の突起のまわりに回して入れる角度（度）
STRAP_LIFT = 0.4         # 板が浮ける量。突起の高さ 0.4 mm を越えるのに使い、箱の浮きの止めにもなる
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
    ys = (cy + SCOOP_Y[0], cy + SCOOP_Y[1])
    root = ys[1] + p.door_margin                       # くぼみを覆う板の奥の縁
    bx = cx - LATCH_X                                  # 梁の内面
    return SimpleNamespace(
        cx=cx, cy=cy, w=w, length=length, zb=zb, rim=p.aa_floor, top=top, axis=top - p.aa_axis, radius=radius,
        x0=cx - w / 2, x1=cx + w / 2, y0=cy - length / 2, y1=cy + length / 2, ys=ys,
        bay=cx + w / 2 + p.aa_play + BAY, yf=cy - SLOT_END - p.door_margin, yr=cy + SLOT_END + p.door_margin,
        root=root, bx=bx, anchor=root + LATCH_END,
        nose=root + p.door_gap + LAYER + 0.8 + LATCH_GAP,      # 溝の先と蓋の受けの間に 0.8 mm の壁を残す
        arm=(bx + p.door_gap, bx + p.door_gap + ARM[0], root + ARM[1]),
        lip=(root + LIP[0], root + LIP[1]), xi=cx + SLOT_HALF + p.door_margin,
        xd=cx - SLOT_HALF - p.door_margin - p.door_gap - LAYER - 0.8,
        pad=root + ARM[1] + p.door_gap + LAYER + 0.8,
    )


def cell_axis(p, diameter) -> float:
    """箱の底（裏返したので上）に当たって止まるときの、電池の軸の高さ。"""
    f = frame(p)
    return f.top - (p.aa_axis - f.radius) - diameter / 2


# ---- 平面の輪郭 -------------------------------------------------------------------

def _holes(p) -> CrossSection:
    """底を貫く穴のもとになる長方形。電池の通る穴、外側の親指のくぼみ、内側の振り出しの逃げと、
    奥の歯を置く出っ張り（箱の内側の側壁の下。蓋が覆う）。"""
    f = frame(p)
    slot = g.section([(f.cx - SLOT_HALF, f.cy - SLOT_END), (f.cx + SLOT_HALF, f.cy - SLOT_END),
                      (f.cx + SLOT_HALF, f.cy + SLOT_END), (f.cx - SLOT_HALF, f.cy + SLOT_END)])
    cross = g.section([(SCOOP_X0, f.ys[0]), (f.bay, f.ys[0]), (f.bay, f.ys[1]), (SCOOP_X0, f.ys[1])])
    # 内側の逃げは、電池の手前の端まで延ばす（端を内側へ振るとき、穴の壁に当たらない）。
    cross += g.section([(f.cx, f.cy - SLOT_END), (f.bay, f.cy - SLOT_END), (f.bay, f.ys[0] + 1.0), (f.cx, f.ys[0] + 1.0)])
    out, y0, y1 = TAB
    xa, xb = f.cx + SLOT_HALF - 1.0, f.cx + SLOT_HALF + out
    tab = g.section([(xa, f.cy + y0), (xb, f.cy + y0), (xb, f.cy + y1), (xa, f.cy + y1)])
    return slot + cross + tab


def _base(p) -> np.ndarray:
    """蓋の外面の輪郭（反時計回りの頂点列）。出隅は半径 1.2 mm、入隅は半径 0.9 mm に丸める。

    蓋の縁と受けの 45° の面は、この頂点を 1 つずつ内外へ動かした輪どうしを結んで作る
    （出隅の半径は内へ動かす量 0.6 mm より、入隅の半径は外へ動かす量 0.55 mm より大きくして、
    輪が折り返したり、つぶれたりしないようにする）。
    """
    if abs(p.door_margin - (BEVEL[1] - p.door_gap)) > 1e-9:
        raise ValueError("door_margin は、縁の 45° の面の高さから door_gap を引いた値にする（受けに平らな天井を残さない）")
    cs = g.grow(_holes(p), p.door_margin)
    cs = g.grow(g.grow(cs, 0.9, True), -0.9, True)
    cs = g.grow(g.grow(cs, -1.2, True), 1.2, True).simplify(0.01)
    poly = max(g.polygons(cs), key=len)
    x, y = poly[:, 0], poly[:, 1]
    if float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))) < 0:
        poly = poly[::-1]
    return poly


def _ring(poly: np.ndarray, d: float) -> np.ndarray:
    """各頂点を、両隣の辺の外向きの法線の二等分線に沿って動かす（d が負なら内へ）。辺は d だけ平行に動く。"""
    before, after = poly - np.roll(poly, 1, axis=0), np.roll(poly, -1, axis=0) - poly
    n0 = np.stack([before[:, 1], -before[:, 0]], axis=1) / np.linalg.norm(before, axis=1)[:, None]
    n1 = np.stack([after[:, 1], -after[:, 0]], axis=1) / np.linalg.norm(after, axis=1)[:, None]
    mid = n0 + n1
    mid /= np.linalg.norm(mid, axis=1)[:, None]
    return poly + d * mid / np.sum(mid * n0, axis=1)[:, None]


def _stack(poly: np.ndarray, levels) -> Manifold:
    """levels = [(z, 輪郭を動かす量), ...] を下から上へ結び、上下をふさいだ立体。"""
    n = len(poly)
    rings = [np.column_stack([_ring(poly, d), np.full(n, z)]) for z, d in levels]
    tris = []
    for k in range(len(levels) - 1):
        a, b = k * n, (k + 1) * n
        for i in range(n):
            j = (i + 1) % n
            tris += [(a + i, a + j, b + j), (a + i, b + j, b + i)]
    tris += [tuple(tri[::-1]) for tri in triangulate([rings[0][:, :2]])]
    tris += [tuple(tri + (len(levels) - 1) * n) for tri in triangulate([rings[-1][:, :2]])]
    return Manifold(Mesh(np.vstack(rings).astype(np.float32), np.asarray(tris, dtype=np.uint32)))


def opening(p) -> CrossSection:
    """黒ベースの底を貫く穴（蓋の受けの上端）。蓋の外面の輪郭から door_margin だけ内側。"""
    return g.section(_ring(_base(p), -p.door_margin))


def hinge(p) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """固定爪の歯 2 個：蓋の縁の x と、歯の前後の範囲。

    手前の歯は、くぼみを覆う板の内側の縁の中央。奥の歯は、蓋の内側の縁の出っ張りの中央。
    蓋は、この 2 個を結ぶ線を軸にして、外側が下がる向きに開く。
    """
    f = frame(p)
    ym = (f.ys[0] + f.ys[1]) / 2
    out, y0, y1 = TAB
    half = (y1 - y0) / 2 - 1.2 - 0.5 - p.door_gap     # 出隅の丸みにかからない範囲
    yt = f.cy + (y0 + y1) / 2
    return ((f.bay + p.door_margin, ym - HINGE_HALF, ym + HINGE_HALF),
            (f.cx + SLOT_HALF + out + p.door_margin, yt - half, yt + half))


def hinge_axis(p) -> tuple[np.ndarray, np.ndarray]:
    """蓋が回る軸（点と向き）。固定爪の歯 2 個の、先の上の角を結ぶ線。"""
    f = frame(p)
    z = f.zb + TOOTH[1]
    pts = [np.array([edge + p.door_gap - TOOTH[0], (y0 + y1) / 2, z]) for edge, y0, y1 in hinge(p)]
    d = pts[1] - pts[0]
    return pts[0], d / np.linalg.norm(d)


def _teeth(p) -> Manifold:
    """黒ベースに残す固定爪の歯。蓋の内側の縁の下へ、受けの壁から出す。"""
    f = frame(p)
    reach, t = TOOTH
    out = []
    for edge, y0, y1 in hinge(p):
        wall = edge + p.door_gap
        for z0, back in ((0.0, LAYER), (LAYER, 0.0)):
            out.append(g.box(wall - reach + back, wall + 0.5, y0, y1, f.zb + z0, f.zb + t))
    return g.union_all(out)


def _wedge(p, grow: float, top: float, chamfer: float, nick: float = 0.0) -> Manifold:
    """蓋の腕、または腕の受け（grow だけ外へ広げた形）。

    腕は、くぼみを覆う板の奥の縁から梁に沿って奥へ伸びる。梁の側の面は垂直。内側と奥の面は、
    下の 0.8 mm を垂直に、その上を 45° に寝かせる（黒ベース側の受けを、支えなしで造形できる）。
    chamfer は造形台に載る縁の面取り（受けでは入口を広げる向き）、nick は梁の側の上の角の面取り。
    """
    f = frame(p)
    x0, x1, y1 = f.arm
    x0, x1, y1 = x0 - grow, x1 + grow, y1 + grow
    land = f.zb + TOOTH[1]
    c = chamfer
    low = f.zb - 1 if grow else f.zb
    foot_out = [(x0, low)] if grow else [(x0 + c, low)]
    foot_in = [(x1 + c, low), (x1 + c, f.zb), (x1, f.zb + c)] if grow else [(x1 - c, low), (x1, f.zb + c)]
    head = [(x0 + nick, top), (x0, top - nick)] if nick else [(x0, top)]
    if not grow:
        head.append((x0, f.zb + c))
    xs = g.section([*foot_out, *foot_in, (x1, land), (x1 - (top - land), top), *head])
    across = g.move(g.prism(xs, f.root - 1.0, y1 + 1), XZ, np.zeros(3))
    end = [(y1 + c, low), (y1 + c, f.zb), (y1, f.zb + c)] if grow else [(y1 - c, low), (y1, f.zb + c)]
    ys = g.section([(f.root - 1.0, low), *end, (y1, land), (y1 - (top - land), top), (f.root - 1.0, top)])
    along = g.move(g.prism(ys, x0 - 1, x1 + 1), YZ, np.zeros(3))
    return across ^ along


def arm(p) -> Manifold:
    """蓋の腕（机の座標）。梁の爪が、この下に掛かる。

    梁の側の上の角は落とす（閉じるとき、この面が梁の爪を外へ押しのける）。
    """
    f = frame(p)
    # 面取りの高さを蓋の縁（0.30 mm）と少し変えて、同じ高さに稜線を重ねない。
    return _wedge(p, 0.0, f.zb + p.door_t, FOOT_CHAMFER - 0.06, ARM[2]) ^ g.box(-99, 99, f.root - 0.9, 99, -99, 99)


def door(p) -> Manifold:
    """蓋（机の座標、閉じた位置）。"""
    f = frame(p)
    # 造形台に載る縁は 45° に面取りする。縁は 1.0 mm の厚みの上を 45° に落とす。
    m = _stack(_base(p), [(f.zb, -FOOT_CHAMFER), (f.zb + FOOT_CHAMFER, 0.0), (f.zb + BEVEL[0], 0.0),
                          (f.zb + p.door_t, -BEVEL[1])])
    m += arm(p)
    # 固定爪の歯を受ける切り欠き。上に残る 0.8 mm の板は前後に橋として渡る。
    reach, t = TOOTH
    for edge, y0, y1 in hinge(p):
        m -= g.box(edge - reach - 0.1, edge + 1, y0 - p.door_gap, y1 + p.door_gap, f.zb - 1, f.zb + t)
    # 梁の爪を受ける切り欠き。
    m -= g.box(f.arm[0] - 1, f.bx + p.door_gap + p.latch_nose + p.door_gap, f.lip[0] - p.door_gap,
               f.lip[1] + p.door_gap, f.zb - 1, f.zb + t)
    # 内面の長いリブ。板の曲げを強くする（電池の通る穴の中に収まり、箱の縁の手前で止まる）。
    lo, hi, high = RIB
    for sign in (-1, 1):
        xa, xb = sorted((f.cx + sign * lo, f.cx + sign * hi))
        m += g.box(xa, xb, f.yf + 1.6, f.yr - 1.6, f.zb + p.door_t - 0.3, f.zb + p.door_t + high)
    # 電池の逃げ。最大径の電池の下に door_skin を残す。
    trough = Manifold.cylinder(2 * SLOT_END - 2.4, f.radius + 0.2, f.radius + 0.2, 128, True)
    m -= trough.rotate((90, 0, 0)).translate((f.cx, f.cy + 0.3, f.axis))
    # 向きの表示（蓋の内面の彫り込み、深さ 0.4 mm）。奥が＋、手前が−。浮き彫りにすると最大径の電池に当たる。
    return m - marks(p, f.cx + 4.7, f.zb + p.door_t - 0.4, 1.0, 2.2)


def _sign(x, y, z, height, plus: bool, arm_len: float = 3.0) -> Manifold:
    bar = 0.8
    out = g.box(x - arm_len / 2, x + arm_len / 2, y - bar / 2, y + bar / 2, z, z + height)
    if plus:
        out += g.box(x - bar / 2, x + bar / 2, y - arm_len / 2, y + arm_len / 2, z, z + height)
    return out


def marks(p, x, z, height, size) -> Manifold:
    """蓋の内面の＋と−の形（電池の逃げとリブの間）。奥が＋、手前が−。"""
    f = frame(p)
    return _sign(x, f.cy + 19.0, z, height, True, size) + _sign(x, f.cy - 19.0, z, height, False, size)


def foot_marks(p) -> Manifold:
    """底面の彫り込み（深さ 0.4 mm）。蓋の奥に＋、手前に−。蓋を閉じていても見える。"""
    f = frame(p)
    return (_sign(f.cx + 5.0, f.yr + 3.7, f.zb - 1, 1.4, True)
            + _sign(f.cx + 8.2, f.yf - 4.2, f.zb - 1, 1.4, False))


def door_print(p, side: str) -> Manifold:
    """印刷する向き（外面を造形台に置く）。右手用は左右を反転する。"""
    m = door(p).translate((0, 0, p.foot_extra))
    return m.mirror((1, 0, 0)) if side == "right" else m


# ---- 黒ベース側 -------------------------------------------------------------------

def _beam_plan(p) -> np.ndarray:
    """梁の平面形。内面はまっすぐ、外面を先へ向かって細くする（根元 latch_t、先 latch_tip）。"""
    f = frame(p)
    # 根元の 2 mm はまっすぐ（丸めと面をそろえる）。
    return np.array([(f.bx, f.nose), (f.bx, f.anchor + 2.0), (f.bx - p.latch_t, f.anchor + 2.0),
                     (f.bx - p.latch_t, f.anchor - 2.0), (f.bx - p.latch_tip, f.nose)])


def _groove_plan(p) -> CrossSection:
    """梁がたわむ溝の平面形。外側は梁の先が LATCH_TRAVEL だけ動ける幅、内側は LATCH_GAP。

    根元は、両側に大きな丸めを付けるために溝を広げる（内側は押したときに、外側は爪を下へ引かれたときに効く）。
    """
    f = frame(p)
    x0 = f.bx - p.latch_tip - LATCH_TRAVEL
    x1 = f.bx + LATCH_GAP
    r_out, r_in, wide = LATCH_ROOT
    x2 = f.bx + r_in + LATCH_GAP
    x3 = min(x0, f.bx - p.latch_t - r_out - LATCH_GAP)
    return g.section([(x0, f.nose - LATCH_GAP), (x1, f.nose - LATCH_GAP), (x1, f.anchor - wide),
                      (x2, f.anchor - wide + (x2 - x1)), (x2, f.anchor), (x3, f.anchor),
                      (x3, f.anchor - wide + (x0 - x3)), (x0, f.anchor - wide)])


def latch(p) -> Manifold:
    """黒ベース側のラッチ（机の座標）。溝の中に立つ片持ちの梁と、先の爪、根元の丸め。"""
    f = frame(p)
    top = f.zb + p.latch_h
    # 造形台に載る縁は 45° に面取りする（初層が太っても、溝の壁に付かない）。
    beam = _stack(_beam_plan(p), [(f.zb, -FOOT_CHAMFER), (f.zb + FOOT_CHAMFER, 0.0), (top, 0.0)])
    # 爪。蓋の腕の下に latch_nose だけ掛かる。下の角は 45° に落とす（蓋を閉じるとき、腕が爪を外へ押しのける）。
    x1 = f.bx + p.door_gap + p.latch_nose
    c = LIP[2]
    lip = g.box(f.bx - 0.3, x1, f.lip[0], f.lip[1], f.zb, f.zb + TOOTH[1])
    cut = g.section([(x1 - c, f.zb - 0.01), (x1 + 0.01, f.zb - 0.01), (x1 + 0.01, f.zb + c)])
    lip -= g.move(g.prism(cut, f.lip[0] - 1, f.lip[1] + 1), XZ, np.zeros(3))
    # 根元の丸め。溝の奥の壁と梁の面を、円弧でつなぐ。
    r_out, r_in, _wide = LATCH_ROOT
    fillets = []
    for sign, x, r in ((-1, f.bx - p.latch_t, r_out), (1, f.bx, r_in)):
        xa, xb = sorted((x - sign * 0.2, x + sign * r))
        corner = g.section([(xa, f.anchor - r), (xb, f.anchor - r), (xb, f.anchor + 0.5), (xa, f.anchor + 0.5)])
        corner -= CrossSection.circle(r, 96).translate((x + sign * r, f.anchor - r))
        fillets.append(g.prism(corner, f.zb, top + LATCH_GAP + 0.2))
    # 根元の上の角（梁の上面と溝の奥の壁の入隅）を 45° で埋める。爪を下へ引かれたとき、ここが引っ張られる。
    brace = g.section([(f.anchor - LATCH_GAP, top - 0.2), (f.anchor + 0.5, top - 0.2), (f.anchor + 0.5, top + LATCH_GAP + 0.2),
                       (f.anchor, top + LATCH_GAP + 0.2), (f.anchor, top + LATCH_GAP), (f.anchor - LATCH_GAP, top)])
    fillets.append(g.move(g.prism(brace, f.bx - p.latch_t, f.bx), YZ, np.zeros(3)))
    return beam + lip + g.union_all(fillets)


def _groove(p) -> Manifold:
    f = frame(p)
    return g.prism(_groove_plan(p), f.zb - 1, f.zb + p.latch_h + LATCH_GAP)


def recess_plan(p) -> CrossSection:
    """蓋と腕の受け、ラッチの溝、指のくぼみが底面に開く範囲（入口の面取りを含む）。"""
    f = frame(p)
    x0, x1, y1 = f.arm
    gap = p.door_gap + LAYER
    arm_seat = g.section([(x0 - gap, f.root - 1), (x1 + gap, f.root - 1), (x1 + gap, y1 + gap), (x0 - gap, y1 + gap)])
    return g.section(_ring(_base(p), gap)) + arm_seat + _groove_plan(p) + dimple_plan(p)


def _recess(p) -> Manifold:
    """蓋の受け。蓋の縁を door_gap だけ外へずらした 45° の面と、入口の 0.2 mm の面取り。腕の受けも含む。"""
    f = frame(p)
    gap = p.door_gap
    seat = _stack(_base(p), [(f.zb - 1, gap + LAYER), (f.zb, gap + LAYER), (f.zb + LAYER, gap), (f.zb + BEVEL[0], gap),
                             (f.zb + p.door_t, gap - BEVEL[1])])
    # 腕の受け。内側と奥の 45° の面は、溝の内側の壁に当たるまで上へ伸ばす。
    x0, x1, _y1 = f.arm
    arm_seat = _wedge(p, gap, f.zb + TOOTH[1] + (x1 + gap - f.bx), LAYER) ^ g.box(f.bx, 99, f.root - 0.5, 99, -9, 99)
    # 軸より内側では、受けの垂直な面を HINGE_LIFT だけ高くしてから 45° に寝かせる（蓋を回す余地）。
    lifted = _stack(_base(p), [(f.zb + LAYER, gap - 0.05), (f.zb + BEVEL[0] + HINGE_LIFT, gap - 0.05),
                               (f.zb + p.door_t + HINGE_LIFT, gap - 0.05 - BEVEL[1])])
    origin, axis = hinge_axis(p)
    inward = np.array([axis[1], -axis[0]]) * np.sign(axis[1])
    a, b = origin[:2] - 80 * axis[:2] - 0.4 * inward, origin[:2] + 80 * axis[:2] - 0.4 * inward
    side = g.section([tuple(b), tuple(a), tuple(a + 30 * inward), tuple(b + 30 * inward)])
    return seat + arm_seat + (lifted ^ g.prism(side, -9, 9))


def dimple_plan(p) -> CrossSection:
    f = frame(p)
    x0 = f.bx + LATCH_GAP - 0.01
    y0 = f.pad
    return g.section([(x0, y0), (f.xd, y0), (f.xd, y0 + PAD_LEN), (x0, y0 + PAD_LEN)])


def _dimple(p) -> Manifold:
    """ラッチを外へ押す指のくぼみ（梁と蓋の間）。蓋の側と前後の壁は 45° に寝かせる。"""
    f = frame(p)
    x0 = f.bx + LATCH_GAP - 0.01
    y0 = f.pad
    y1 = y0 + PAD_LEN
    deep = DIMPLE
    side = g.section([(x0, -1.0), (f.xd, -1.0), (f.xd, 0.0), (f.xd - deep, deep), (x0, deep)])
    across = g.move(g.prism(side, y0 - 1, y1 + 1), XZ, np.array([0, 0, f.zb]))
    arch = g.section([(y0, -1.0), (y1, -1.0), (y1, 0.0), (y1 - deep, deep), (y0 + deep, deep), (y0, 0.0)])
    along = g.move(g.prism(arch, x0, f.xd + 1), YZ, np.array([0, 0, f.zb]))
    return across ^ along


def _vault(p, x_out, pad, top, low_x, low_y, flat, over=0.0) -> Manifold:
    """前後は中央の平らな橋と 45° の肩、外側は 45° の斜面で閉じる形。over は箱の側へはみ出す量。"""
    f = frame(p)
    ym = (f.ys[0] + f.ys[1]) / 2
    x1 = f.x0 - p.aa_play + over
    y0, y1 = f.ys[0] - pad, f.ys[1] + pad
    arch = g.section([(y0, f.zb - 1), (y1, f.zb - 1), (y1, low_y), (ym + flat, top), (ym - flat, top), (y0, low_y)])
    along = g.move(g.prism(arch, x_out - 1, x1), YZ, np.zeros(3))
    side = g.section([(x_out, f.zb - 1), (x1, f.zb - 1), (x1, top), (x_out + top - low_x, top), (x_out, low_x)])
    across = g.move(g.prism(side, y0 - 1, y1 + 1), XZ, np.zeros(3))
    return along ^ across


def scoop(p) -> Manifold:
    """親指のくぼみ（空洞）。天井は、前後の壁から 45° で寄せて棟で閉じる。"""
    if abs((SCOOP_Y[1] - SCOOP_Y[0]) / 2 - SCOOP_FLAT - SCOOP_RISE) > 1e-9:
        raise ValueError("SCOOP_RISE は、くぼみの前後の半幅から SCOOP_FLAT を引いた値にする（45° で棟まで届く高さ）")
    low = SCOOP_TOP - SCOOP_RISE
    return _vault(p, SCOOP_X0, 0.0, SCOOP_TOP, low, low, SCOOP_FLAT, 0.6)


def scoop_hood(p) -> Manifold:
    """くぼみを覆う屋根（中まで詰まった形。あとで空洞を抜く）。斜面でも 0.99 mm の厚みが残る。"""
    low = SCOOP_TOP - SCOOP_RISE + 0.4
    return _vault(p, SCOOP_X0 - SCOOP_ROOF, SCOOP_ROOF, SCOOP_TOP + SCOOP_ROOF, low, low, SCOOP_FLAT + 0.4)


def _bay(p) -> tuple[Manifold, Manifold]:
    """電池の端を内側へ振り出す逃げ（切る形）と、その上に残す壁（足す形）。"""
    f = frame(p)
    x0 = f.x1 + p.aa_play
    edge = f.rim + p.aa_height - p.aa_axis + 0.15      # 箱の低い側壁の下端（電池の軸の高さの近く）
    side = g.section([(f.cx, f.zb - 1), (f.bay, f.zb - 1), (f.bay, edge - BAY), (x0, edge), (f.cx, edge)])
    front = f.cy - SLOT_END
    cut = g.move(g.prism(side, front, f.ys[1]), XZ, np.zeros(3))
    wall = g.box(x0, x0 + 1.42, front - 1.0, f.ys[1] + 1.0, p.foot_h - 0.1, BAY_TOP)
    # 壁の外側の足もと。逃げの 45° の面は壁の真下を通るので、壁を黒ベースの上面までつなぐ段を足す。
    wall += g.box(x0 + 1.0, x0 + 2.2, front - 1.0, f.ys[1] + 1.0, p.foot_h - 0.1, p.foot_h + 0.8)
    return cut, wall


def _ears(p) -> Manifold:
    """箱のつかみ爪が開く逃げ。外側は EAR、内側はウエイトの壁の手前まで。"""
    f = frame(p)
    z0, z1 = f.rim + EAR_Z, p.foot_h + 3
    xo, xi = f.x0 - p.aa_play, f.x1 + p.aa_play
    out = g.box(xo - EAR, xo + 0.01, f.ys[1] + SCOOP_ROOF, f.cy + EAR_Y, z0, z1)
    # 親指のくぼみの屋根は、全長で箱から離す（爪の根元寄りは開く量が小さい）。
    # 爪の範囲だけを切ると、屋根の斜面との間に、下に支えのない小さなかけらが残る。
    out += g.box(xo - EAR_HOOD, xo + 0.01, f.ys[0] - SCOOP_ROOF - 0.01, f.ys[1] + SCOOP_ROOF + 0.01, z0,
                 SCOOP_TOP + SCOOP_ROOF + 1)
    out += g.box(xi - 0.01, xi + EAR, f.cy - EAR_Y, f.cy - 2.9, z0, z1)
    out += g.box(xi - 0.01, xi + 0.54, f.cy - 2.9, f.cy + EAR_Y, z0, z1)
    return out


def _strap_frame(p) -> SimpleNamespace:
    f = frame(p)
    w, t = p.strap
    lane = (f.cx + STRAP_X[0], f.cx + STRAP_X[1])
    x, y, _turned, _n = p.weight_cells[0]
    wall0 = x - p.weight_pitch / 2 - p.weight_edge_gap - p.weight_wall      # 区画の壁の、箱の側の面
    wall_end = y + p.weight_w / 2 + p.weight_edge_gap + p.weight_wall       # 壁の奥の端
    arm1 = wall_end - STRAP_ARM[0] - 0.6          # 回して入れるとき、腕の先は奥へ 0.6 mm 振れる
    z0 = f.top + 0.1
    front = f.y0 - p.aa_play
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
    skin = f.axis - f.radius - f.zb - p.door_skin
    if skin < 0.15:
        raise ValueError(f"最大径の電池と蓋のすき間が {skin:.2f} mm しかありません（foot_extra と aa_floor を見直す）")
    hollow = scoop(p)
    hood = scoop_hood(p) ^ g.box(0, 60, -60, 60, p.foot_h - 0.1, 30)
    bay_cut, bay_wall = _bay(p)
    post, windows = strap_posts(p)
    m += (hood + bay_wall + post) - clear
    # 受けより上は、穴の輪郭（角を丸めた形）の内側だけを抜く。
    shaft = g.prism(opening(p), f.zb + p.door_t - 0.1, 30)
    m -= _ears(p) + windows + ((hollow + bay_cut) ^ shaft)
    m -= shaft ^ g.box(-50, 150, -90, 90, f.zb, f.rim + 0.1)
    m -= (_recess(p) - _teeth(p)) + _dimple(p) + _groove(p)
    return (m - foot_marks(p)) + latch(p)


def cell(p, diameter, length, seat: float = 0.0) -> Manifold:
    """箱に収まった電池（机の座標）。正極の突起を奥、負極を手前に向ける。"""
    f = frame(p)
    plus = f.y1 - 2.0 - 0.8          # 正極の接点（端壁 2 mm と接点の板）
    body = Manifold.cylinder(length - 1.0, diameter / 2, diameter / 2, 96).rotate((-90, 0, 0))
    nub = Manifold.cylinder(1.0, 2.75, 2.75, 48).rotate((-90, 0, 0))
    solid = body.translate((0, plus - length, 0)) + nub.translate((0, plus - 1.0, 0))
    return solid.translate((f.cx, 0, cell_axis(p, diameter) - seat))


def coupon(p, printed: Manifold) -> Manifold:
    """電池室の開口まわりの試験片。左の黒ベース（印刷する向き）から、蓋とラッチのまわりだけを切り出す。"""
    f = frame(p)
    e = p.foot_extra
    x0 = min(SCOOP_X0, f.bx - p.latch_tip - LATCH_TRAVEL) - 3.2
    low = g.box(x0, f.bay + 3.4, f.yf - 5.2, f.yr + 2.6, -1, p.foot_h + 1.7 + e)
    tall = g.box(x0, f.x1 + p.aa_play + 1.5, f.ys[0] - 2.2, f.ys[1] + 2.2, -1, SCOOP_TOP + SCOOP_ROOF + 0.1 + e)
    return printed ^ (low + tall)
