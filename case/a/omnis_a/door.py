"""横てこ式電池蓋。机座標、右は左右反転前、外側が −x。

幅広い二つの受けに蓋の前後端が載る。外側の縁を押すと、内側が上がり、
外側にある歯は受けを越えて内側に移る。その角度のまま真上に外せる。
中央の板ばねだけが屋根の斜面を越えるときに曲がる。ばねは蓋と一緒に交換できる。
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
DOG = (10.30, 11.95, 13.23, 7.76, 8.80)  # 歯先、根元、背、歯の下と上の高さ
LEDGE_X = 11.10
LEDGE_Z = 6.40
PIVOT = (0.98, 0.72, .94, .65)  # 支点から両側へ、壁から先端、水平な受けの長さ
CAM_X = 9.48
CAM_GAP = .06
CAM_RUN = .80
CAM_SLOPE = 2.2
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
STRAP_LIFT = 0.30         # 板が浮ける量。突起の高さ 0.2 mm を越えるのに使う
POST = (4.4, 0.95, 0.8)   # 手前の柱：奥行き、窓の両側の壁、窓の上の壁
PEGS = (1.2, 3.2)         # 柱の窓の床の突起（柱の奥の面から）。板の穴 2 個を落として留める
PEG = (0.8, 0.2, 1.2)     # 突起の一辺と高さ、板の穴の一辺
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
    return SimpleNamespace(
        cx=cx, cy=cy, w=w, length=length, zb=zb, rim=p.aa_floor, sill=p.aa_floor - p.aa_sill, top=top, axis=axis,
        radius=radius, trough=radius + p.door_cell_gap, x0=x0, x1=x1, y0=y0, y1=y1, gap=p.door_gap,
        xh=cx - p.door_hinge, zh=zb + p.door_pivot_z, wall=x0 - p.door_gap, far=x1 + p.door_gap,
        back=x0 - p.door_gap - UNDERCUT,
        ledge=x1 + p.door_gap - LEDGE, cradle=cx - w / 2 - p.aa_play,
        box_x=(cx - w / 2, cx + w / 2), box_y=(cy - length / 2, cy + length / 2),
        dogs=(cy - p.door_dog_y, cy + p.door_dog_y),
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
    # 押す側だけ長い斜面。外側の二隅との間で自然に幅が変わる。
    pts[0] = (f.x0 + .56, f.zb)
    pts[-1] = (f.x0, f.zb + .56)
    return np.array(pts)


def _along_y(points, y0, y1) -> Manifold:
    cs = points if isinstance(points, CrossSection) else g.section(points)
    return g.move(g.prism(cs, y0, y1), XZ, np.zeros(3))


def _along_x(points, x0, x1) -> Manifold:
    return g.move(g.prism(g.section(points), x0, x1), YZ, np.zeros(3))


def pivots(p) -> Manifold:
    """壁から45°で出し、最後は水平にする。根元から先まで同じ幅。"""
    f = frame(p)
    a, b, depth, land = PIVOT
    z = f.zb + PRESS_TOP
    out = []
    for y, sign in ((f.y0-f.gap, 1), (f.y1+f.gap, -1)):
        pts = [(-.2, z-depth+land-.2), (depth-land, z), (depth, z),
               (depth, f.sill), (-.2, f.sill)]
        out.append(_along_x([(y+sign*u,h) for u,h in pts[::sign]], f.xh-a, f.xh+b))
    return g.union_all(out)


def dog_spans(p):
    half = p.door_dog_width/2
    return [(y-half, y+half) for y in frame(p).dogs]


def latch(p):
    """黒ベースの受け。下は45°、上は平らな荷重面。"""
    f = frame(p)
    z = f.zb + LEDGE_Z
    start = f.wall-.2
    section = [(start, z-(LEDGE_X-start)-.86), (LEDGE_X,z-.86),
               (LEDGE_X,z), (start,z)]
    return g.union_all(_along_y(section, a-.6, b+.6) for a,b in dog_spans(p))


def cam(p):
    """板ばねが乗り越える斜面。入口の45°と奥の急斜面をつなぐ。"""
    f = frame(p)
    _, w, h = p.door_leaf
    x0, x1 = f.wall-.1, CAM_X+CAM_RUN
    z = f.zb+h+CAM_GAP+CAM_RUN
    section = [(x0,z-(x1-x0)),(x1,z)]
    # 急斜面が屋根を越えたところで止める。
    cross = (_roof_z(f,x1)-z)/(CAM_SLOPE-1)
    xe = x1+cross+.1
    return _along_y([*section, (xe, _roof_z(f,xe)+.12), (x0,_roof_z(f,x0)+.1)], f.cy-w/2-.55, f.cy+w/2+.55)


def leaf(p):
    f = frame(p)
    t, w, h = p.door_leaf
    return g.box(CAM_X,CAM_X+t, f.cy-w/2, f.cy+w/2, f.zb+STRIP_TOP-.15,f.zb+h)


def door(p) -> Manifold:
    f = frame(p)
    c = FOOT_CHAMFER
    m = _along_y(profile(p), f.y0, f.y1)
    tip, root, back, low, high = DOG
    z, top = f.zb+STRIP_TOP, f.zb+high
    dog = [(root,z-.1),(back,z-.1),(back,top-.65),(back-.65,top),(tip,top),
           (tip,f.zb+low),(root,f.zb+low-(root-tip))]
    for a, b in dog_spans(p):
        m += _along_y(dog,a,b)
        x = f.x0
        m -= _along_y([(x-.1,f.zb+1.2),(x+.38,f.zb+1.2),(x+2.18,z),
                       (x+2.18,z+.1),(x-.1,z+.1)],a-1.0,b+1.0)
    m += leaf(p)
    # 支点の両端で半径1.1 mmの円弧を転がす。軸の内側は平面。
    a,b,depth,land = PIVOT
    r = f.zb + PRESS_TOP - f.zh
    arc = [(f.xh+r*np.sin(v),f.zh+r*np.cos(v)) for v in np.linspace(-np.pi/2,0,25)]
    for y,sign in ((f.y0,1), (f.y1,-1)):
        ya,yb = sorted([y-sign*.1,y+sign*1.8])
        outline = [(f.xh-r-.48,f.zh),*arc,(f.xh+b+.5,f.zh+r),(f.xh+b+.5,z+1),(f.xh-r-.48,z+1)]
        m -= _along_y(outline,ya,yb)
        # 受けの斜面に前後の逃げを設け、先端に平面を残す。
        z0 = f.zh+r-(depth-land-f.gap)-.40
        ends = [(-.1,z0-.1),(1.2,z0+1.2),(1.2,z+1),(-.1,z+1)]
        m -= _along_x([(y+sign*u,h) for u,h in ends[::sign]],f.xh-r-.42,f.xh+b+.55)
        m -= g.box(f.x0-1,f.xh-r-.45,ya,yb,f.zb+1.62,top+1)
    c = .36
    return g.weld(m ^ (g.prism(panel(p), f.zb + c, top + 1) + g.loft(panel(p, -c), f.zb, panel(p), f.zb + c)))


def door_print(p, side: str = "left") -> Manifold:
    """印刷する向き（外面を造形台に置く）。前後が対称なので、左右で同じ部品を使う。"""
    return door(p).translate((0, 0, p.foot_extra))


def from_print(p, printed: Manifold) -> Manifold:
    return printed.translate((0, 0, -p.foot_extra))


def tilt(p, solid: Manifold, deg: float, drop: float = 0.0) -> Manifold:
    """支点のまわりに deg だけ傾けた蓋（外側の帯が沈み、内側の長辺が底面から出る）。

    drop は底面から垂直に離す量。
    """
    f = frame(p)
    moved = solid.translate((-f.xh, 0, -f.zh)).rotate((0, deg, 0))
    return moved.translate((f.xh, 0, f.zh-drop))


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
    z0 = f.top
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


def seats(p):
    """箱の端壁の直下に残す座面。高さは組付け前に個体の寸法から選ぶ。"""
    f = frame(p)
    if abs(p.aa_measured_h-p.aa_height) > p.aa_box_tol:
        raise ValueError("箱の実測高が検査範囲外です")
    z = f.top - p.aa_measured_h - .14
    pads = []
    for sign in (-1,1):
        y = f.cy+sign*28.05
        for a,b in ((-8.95,-5.90),(5.90,8.95)):
            pads.append(g.box(f.cx+a,f.cx+b,y-.89,y+.89, f.sill-.20,z))
        # 目地から基板を見通せる四隅を座面の下で閉じる。
        for a,b in ((-9.10,-7.85),(7.85,8.95)):
            ya, yb = sorted((f.cy+sign*26.48,f.cy+sign*27.62))
            pads.append(g.box(f.cx+a,f.cx+b,ya,yb,f.zb+2.94,f.sill))
    return g.union_all(pads)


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
    m += seats(p)
    # 押し過ぎを防ぐ壁。歯とばねの間で蓋の両端を受ける。
    z = f.zb + 4.58
    start = f.back-.1
    bank = [(start,z-.1),(start+2.8,z+2.7),(start+2.8,_roof_z(f,start+2.8)+.3),
            (start,_roof_z(f,f.back)+.3)]
    for sign in (-1,1):
        y = f.cy + sign*7.35
        m += _along_y(bank, y-1.6, y+1.6)
    return m + pivots(p) + latch(p) + cam(p)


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
    base_x0 = f.back-4.4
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


def cam_contact(p, angle, drop=0., x_error=0., z_error=0.):
    """屋根を越えるのに必要なばね先端の横変位。誤差は枠と蓋の相対値。"""
    f = frame(p)
    a = np.radians(angle)
    c, s = np.cos(a), np.sin(a)
    dx, dz = CAM_X-f.xh, f.zb+p.door_leaf[2]-f.zh
    x = dx*c + dz*s
    z = -dx*s + dz*c
    corner = CAM_X + CAM_RUN - f.xh + x_error
    ceiling = dz + CAM_GAP + CAM_RUN + z_error
    # 屋根は2平面の上包絡。先端は蓋の面に沿ってたわむ。
    u, slope = min(((z-drop-ceiling-k*(x-corner))/(s+k*c), k) for k in (1., CAM_SLOPE))
    u = max(0., u)
    return u, slope, x+u*c, z-u*s


def moving(p, lid, angle, drop=0., x_error=0., z_error=0.):
    """板ばねを片持ち梁のたわみ曲線に沿わせ、支点まわりに回す。"""
    u = cam_contact(p,angle,drop,x_error,z_error)[0]
    if u:
        f = frame(p)
        _,width,h = p.door_leaf
        z0 = f.zb + STRIP_TOP
        cut = g.box(CAM_X-.05, CAM_X+p.door_leaf[0]+.05, f.cy-width/2-.05, f.cy+width/2+.05, z0, f.zb+h+.1)
        def warp(pos):
            t = np.clip((pos[2]-z0)/(h-STRIP_TOP),0.,1.)
            return (pos[0]+u*t*t*(3-t)/2, pos[1], pos[2])
        tip = (lid ^ cut.translate((0,0,-.025))).refine_to_length(.48).warp(warp)
        lid = (lid-cut)+tip
    return tilt(p,lid,angle,drop)


def exchange(p, item, push, angle, lift):
    """負極をばねに寄せ、正極を起こし、底面から引き出す。帯は電池と一緒に動く。"""
    f = frame(p)
    origin = np.array([f.cx, f.box_y[1]-2.8-max(p.aa_cell_l), f.axis-p.door_ribbon])
    return item.translate(-origin).rotate((-angle,0,0)).translate(origin-[0,push,lift])


def extraction():
    """負極へ0.6 mm寄せる。正極が上がるにつれ負極壁から離す。"""
    for q in np.linspace(0.,.6,7):
        yield q,0.,0.
    for a in np.arange(.5,12.01,.5):
        yield min(.6,1.45-7.30*np.sin(np.radians(a))),a,0.
    for q in np.linspace(-.07,-.55,9):
        yield q,12.,0.
    for z in np.arange(.25,25.01,.25):
        yield -.55,12.,z
