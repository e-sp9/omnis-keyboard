"""横てこ式電池蓋。机座標、右は左右反転前、外側が −x。

短辺の円弧を受け、耳の段で引き上げを止める。高さの寸法は黒ベースの底から測る。
"""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom as g

FOOT_CHAMFER = .24
POCKET_WALL = 9.05
ROOF = 2.
ROOF_PAD = 1.

HOLDER = SimpleNamespace(  # COMF 3211W-0320。側壁厚、中央の前後長、内底厚は仮定。
    wall=1.0, end=2., low=8.1, wing=13., wing_y=(-9., 9.),
)
STRAP_X = (-7.63, -5.20)  # 押さえ板の手前の脚の幅の範囲（箱の中心から）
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
        back=x0 - p.door_gap,
        ledge=x1 + p.door_gap, cradle=cx - w / 2 - p.aa_play,
        box_x=(cx - w / 2, cx + w / 2), box_y=(cy - length / 2, cy + length / 2),

    )


def cell_axis(p, diameter) -> float:
    """箱の底（裏返したので上）に当たって止まるときの、電池の軸の高さ。"""
    f = frame(p)
    return f.axis + f.radius - diameter / 2


# ---- 蓋 ---------------------------------------------------------------------------



def _along_y(points, y0, y1) -> Manifold:
    cs = points if isinstance(points, CrossSection) else g.section(points)
    return g.move(g.prism(cs, y0, y1), XZ, np.zeros(3))


def _along_x(points, x0, x1) -> Manifold:
    return g.move(g.prism(g.section(points), x0, x1), YZ, np.zeros(3))


def along(p, points, a, b):
    f = frame(p)
    return _along_y([(x, f.zb+h) for x,h in points],f.cy+a,f.cy+b)


def ends(p, points, lo, hi):
    return along(p,points,lo,hi)+along(p,points,-hi,-lo)


def ear(p):
    f=frame(p)
    r=p.door_radius
    arc=[(f.xh+x,p.door_pivot_z+np.sqrt(r*r-x*x)) for x in np.linspace(1.8,-1.8,73)]
    return ends(p,[(f.xh-1.8,1.2),(f.xh+1.8,1.2),*arc],26.85,p.door_end)


def jaws(p, x=16.95, r=5.72, end=26.73, play=.02):
    """The face is a sector of the same circle in XZ at both short ends."""
    f=frame(p)
    def arc(a,b,rad):
        return [(u,p.door_pivot_z+np.sqrt(rad**2-(u-f.xh)**2)) for u in np.linspace(a,b,49)]
    edge=x+1.04
    curve=arc(x,edge,r)
    top=curve[0][1]+1.85
    crown=top+.46
    # Close the lower edge into the underside of the panel towards the centre.
    lug=ends(p,[*curve,(edge,crown),(x,top)],25.45,end)
    for sign in (-1,1):
        ramp=[(25.56,1.96),(27.02,3.42),(27.02,1.),(25.56,1.)]
        lug-=_along_x([(f.cy+sign*y,f.zb+h) for y,h in ramp[::-sign]],x-.1,edge+.1)
    web=ends(p,[(x,1.25),(edge,1.25),(edge,top),(x,top)],24.70,25.56)
    # The bearing only occupies the ground outside the diagonal seam.
    lip=ends(p,[(x-.08,.55),(19.35,.55),*arc(19.35,x-.08,r-play)],24.75,end+.20)
    lip-=g.prism(panel(p,p.door_gap),f.zb-1.,f.zb+8.)
    return lug+web,lip


def keys(p):
    # 段を端子の外へ離す。沈めると、外側の張り出しが入口の内側へ回り込む。
    return ends(p,[(6.6,2.2),(9.45,1.35),(9.45,5.4),(4.86,5.4),(4.86,3.4),(5.4,3.4)],14.,18.)


def spring(p):
    span,width,depth=p.door_leaf
    # 固定端の間を一度だけ橋渡しする。押している間だけ中央が箱側へたわむ。
    beam=along(p,[(7.30,3.),(7.30+width,3.),(7.30+width,3.+depth),(7.30,3.+depth)],-span/2-1,span/2+1)
    nose=along(p,[(7.30,3.),(8.2,3.),(8.2,4.8),(7.30,4.8),(6.40,4.44),(6.40,3.95)],-2.,2.)
    return beam+nose


def door(p, flex=True):
    f=frame(p)
    c=.26
    z=f.zb+p.door_recess
    m=bevel(p,-c,z,0.,z+c)+g.prism(panel(p),z+c,f.zb+1.4)
    # 外側の二隅を一直線で切る。中央の薄い面から両長辺へ厚みを増す。
    h=p.door_skin+p.door_recess
    pts=[(6.,1.2),(34.25,1.2),(34.25,2.80),(33.65,3.4),(32.,3.4)]
    pts += [(x,h+min(1.2,max(0.,abs(x-f.cx)-1.5)**2/19)) for x in np.linspace(31.,23.,17)]
    pts += [(20.,h),(16.,2.),(11.,2.),(10.4,2.2),(6.,2.2)]
    core=along(p,pts,-26.6,26.6)
    for sign in (-1,1):
        a,b=sorted((sign*p.door_leaf[0]/2,sign*18))
        core+=along(p,[(6.,1.4),(12.,1.4),(12.,3.4),(8.72,3.4),(8.72,5.4),(7.30,5.4),(7.30,3.4),(6.,3.4)],a,b)
    m+=core^g.prism(panel(p),z,f.zb+6)
    m+= (ear(p)^g.prism(panel(p),z,z+6))+keys(p)+jaws(p)[0]
    if flex:
        m+=spring(p)
    return g.weld(m)




def door_print(p, side: str = "left") -> Manifold:
    """印刷する向き（外面を造形台に置く）。前後が対称なので、左右で同じ部品を使う。"""
    return door(p).translate((0, 0, p.foot_extra-p.door_recess))


def from_print(p, printed: Manifold) -> Manifold:
    return printed.translate((0, 0, p.door_recess-p.foot_extra))


def tilt(p, solid: Manifold, deg: float, drop: float = 0.0) -> Manifold:
    """支点のまわりに deg だけ傾けた蓋（外側の帯が沈み、内側の長辺が底面から出る）。

    drop は底面から垂直に離す量。
    """
    f = frame(p)
    moved = solid.translate((-f.xh, 0, -f.zh)).rotate((0, deg, 0))
    return moved.translate((f.xh, 0, f.zh-drop))


def moving(p,lid,angle,drop=0.):
    return tilt(p,lid,angle,drop)


def core_panel(p, e: float = 0.0) -> CrossSection:
    """ゴム足に近い二隅を縦1、横1.60の割合で落とす。"""
    f = frame(p)
    a, b, c, d = f.x0 - e, f.x1 + e, f.y0 - e, f.y1 + e
    cut = p.door_chamfer + .5*e
    length = cut * 1.60
    return g.section([(a, c + cut), (a + length, c), (b, c), (b, d), (a + length, d), (a, d - cut)])


def panel(p,e=0.):
    return core_panel(p,e)


def bevel(p,e0,z0,e1,z1):
    return g.loft(panel(p,e0),z0,panel(p,e1),z1)


def recess_plan(p) -> CrossSection:
    """蓋の受けが底面に開く範囲（入口の面取りを含む）。"""
    f = frame(p)
    e = f.gap + FOOT_CHAMFER
    return panel(p, e)


def foot_marks(p) -> Manifold:
    """底面の彫り込みは作らない（極性は、蓋を外すと見える箱の成形の印で分かる）。"""
    return Manifold()


def _roof_z(f, x) -> float:
    return -5 + POCKET_WALL + max(x - f.back, 0.0)


def pocket(p) -> Manifold:
    """外側の帯が沈む空洞。蓋を外すと、電池の側面へ指を入れる逃げになる。

    外壁は底から2.6 mmまで立て、斜辺の外に空洞を作らない。
    """
    f = frame(p)
    step = f.zb + 2.6
    xs = g.section([(f.wall, f.zb+2), (f.cradle + 0.4, f.zb+2), (f.cradle + 0.4, _roof_z(f, f.cradle + 0.4)),
                    (f.back, -5 + POCKET_WALL), (f.wall, step)])
    return _along_y(xs, f.y0 - f.gap, f.y1 + f.gap) ^ g.prism(panel(p, f.gap), f.zb, 25)


def hood(p) -> Manifold:
    """空洞の屋根（中まで詰まった形。あとで空洞を抜く）。外側の壁から 45° で箱の側面まで立ち上がる。"""
    f = frame(p)
    start = f.back - (-5 + POCKET_WALL + ROOF - p.foot_h)       # 屋根の上面が黒ベースの上面から出る位置
    xs = g.section([(start - 0.5, p.foot_h - 0.1), (f.cradle, p.foot_h - 0.1), (f.cradle, _roof_z(f, f.cradle) + ROOF),
                    (start, p.foot_h)])
    return _along_y(xs, f.y0 - f.gap - ROOF_PAD, f.y1 + f.gap + ROOF_PAD)


def bearings(p):
    f=frame(p)
    r=p.door_radius+.001
    curve=[(f.xh+x,p.door_pivot_z+np.sqrt(r*r-x*x)) for x in np.linspace(-.4,1.25,34)]
    seat=ends(p,[(21.8,5.48),*curve,(24.3,2.22),(33.,2.22),(33.,5.48)],27.24,29.3)
    for sign in (-1,1):
        pts=[(26.9,1.),(29.1,1.),(29.1,1.92),(28.55,1.92),(27.80,2.67),(26.9,2.67)]
        seat-=_along_x([(f.cy+sign*y,f.zb+z) for y,z in pts[::sign]],21.,33.5)
    return seat ^ g.box(21.,24.38,-35.,35.,f.zb,f.zb+6.)


def keyways(p):
    return ends(p,[(4.3,3.0),(4.9,3.),(6.16,1.74),(7.3,1.74),(7.3,11.7),(4.3,8.7)],13.5,18.5)


def cam(p):
    return along(p,[(4.8,3.2),(5.07,3.2),(7.09,6.35),(7.09,6.66),(4.8,8.96)],-2.8,2.8)


def stops(p):
    h=p.door_stop_z
    return ends(p,[(4.1,h-5.25),(9.35,h),(9.96,h),(12.65,h+2.69),(12.65,16.2),(4.1,h+.4)],13.32,18.68)




def _opening(p) -> Manifold:
    """蓋の通る穴（切る形）。入口は初層だけ FOOT_CHAMFER 広げる。"""
    f = frame(p)
    c = FOOT_CHAMFER
    hole = g.prism(panel(p, f.gap), f.zb - 1, f.zb+1.97)
    hole += bevel(p, f.gap, f.zb+1.96,f.gap-.62,f.zb+2.58)
    hole += g.box(14.7,f.far,f.cy-27.04,f.cy+27.04,f.zb+1.6,f.sill+.02)
    throat = g.box(16.1,33.4,f.cy-27.18,f.cy+27.18,f.zb+1.6,f.sill+.02)
    # Preserve the full insulated negative-tab footprint down to the circular seat.
    throat -= g.box(20.79,28.67,f.cy-27.25,f.cy-27.05,f.zb+2.64,f.sill+.03)
    hole += throat
    hole += g.prism(panel(p,f.gap),f.zb,f.zb+2.64)^g.box(18.,24.45,-35.,35.,f.zb,f.zb+4.)
    hole += g.box(24.3,33.55,f.cy-27.9,f.cy+27.9,f.zb,f.zb+2.64)
    hole += g.prism(panel(p,f.gap),f.zb,f.zb+5.45)^g.box(5.,19.25,-35,35,f.zb,f.zb+7)
    hole += g.prism(panel(p,f.gap),f.zb,f.zb+2.64)^g.box(19.,22.7,-35,35,f.zb,f.zb+7)


    rim = bevel(p,f.gap+c,f.zb-.01,f.gap,f.zb+c)
    return hole + rim


def _strap_frame(p) -> SimpleNamespace:
    f = frame(p)
    w, t = p.strap
    lane = (f.cx + STRAP_X[0], f.cx + STRAP_X[1])
    x, y, _turned, _n = p.weight_cells[0]
    wall0 = x - p.weight_pitch / 2 - p.weight_edge_gap - p.weight_wall      # 区画の壁の、箱の側の面
    wall_end = y + p.weight_w / 2 + p.weight_edge_gap + p.weight_wall       # 壁の奥の端
    arm1 = wall_end - STRAP_ARM[0] - 0.6          # 回して入れるとき、腕の先は奥へ 0.6 mm 振れる
    z0 = f.top
    front = f.box_y[0] - p.aa_end_play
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
    # 支えなしで閉じる45°の屋根。溝の縁の厚みを維持する。
    roof = 1.40
    xm = (x0+x1)/2
    cap = [(x0-wall,s.z1-.1),(x1+wall,s.z1-.1),(x1+wall,s.z1+.45),
           (xm+.45,s.z1+roof+.9),(xm-.45,s.z1+roof+.9),(x0-wall,s.z1+.45)]
    post += _along_y(cap,ya+.32,s.front)
    windows += _along_y([(x0,s.z1-.1),(x1,s.z1-.1),(x1-.02,s.z1),
                         (xm+.20,s.z1+roof),(xm-.20,s.z1+roof),(x0+.02,s.z1)],ya-.1,s.front+.1)
    windows += g.prism(strap_slot(p), s.z0, s.z1)
    # 奥の腕の窓も45°で閉じ、窓の上の長い壁が空中から始まらないようにする。
    lo,hi = s.arm[0]-.15,s.arm[1]+.75
    mid = (lo+hi)/2
    windows += _along_x([(lo,s.z1-.02),(hi,s.z1-.02),(mid+.17,s.z1+1.58),
                         (mid-.17,s.z1+1.58)],s.wall[0]-.1,s.wall[1]+.1)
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
    z = f.top - p.aa_measured_h - min(.14, f.top-p.aa_measured_h-f.sill-.02)
    pads = []
    if abs(p.aa_measured_l-f.length)>p.aa_length_tol:
        raise ValueError("箱の長さが検査範囲外です")
    for sign in (-1,1):
        y = f.cy+sign*(p.aa_measured_l/2-.64)
        for a,b in ((-8.95,-6.15),(6.15,8.95)):
            pads.append(g.box(f.cx+a,f.cx+b,y-.78,y+.78, f.sill-.20,z))
        # 端壁の外で前後の寄りを止める。左右に一対ずつ置く。
        lo,hi=sorted((f.cy+sign*(p.aa_measured_l/2+p.aa_end_play),f.cy+sign*29.20))
        for a,b in ((-7.8,-6.),(6.,7.8)):
            if p.aa_measured_l<f.length and hi-lo>1.e-5:
                pads.append(g.box(f.cx+a,f.cx+b,lo,hi,f.sill-.1,p.foot_h))
        # 目地から基板を見通せる四隅を座面の下で閉じる。
        for a,b in ((-8.55,-7.55),(7.85,8.95)):
            ya, yb = sorted((f.cy+sign*27.06,f.cy+sign*27.62))
            pads.append(g.box(f.cx+a,f.cx+b,ya,yb,f.sill-.45,f.sill))
    return g.union_all(pads)


def foot(p, lay, m: Manifold, clear: Manifold) -> Manifold:
    """黒ベースに電池蓋まわりの形を足して切る。clear は銀ケースの柱などを通す逃げ。"""
    f = frame(p)


    post, windows = strap_posts(p)
    # 押さえ板の経路の外に屋根を収める。
    m += ((hood(p) ^ g.box(0,40,-40,40,-5,f.top+.10)) + post) - clear
    m -= windows
    # 箱の受け。縁の下の受けは、公称の縁より aa_sill だけ低い。箱の四隅と前後の壁で位置を決める。
    m -= g.prism(g.rect(f.cx, f.cy, f.w + 2 * p.aa_play, f.length + 2 * p.aa_end_play), f.sill, p.foot_h + 3)
    m -= _opening(p)
    m -= pocket(p)
    m += seats(p)
    # 銀ケースの支えの奥まで切れ目を通す。片持ちの線で天井を閉じない。
    m -= g.box(9.32,16.12,9.72,12.28,p.foot_h,15.1)

    m-=along(p,[(5.3,2.85),(6.9,1.25),(7.,1.25),(7.,7.6),(5.3,5.9)],-3.4,3.4)
    m-=keyways(p)
    for sign in (-1,1):
        section=[(27.18,2.96),(27.86,2.96),(28.90,1.95),(29.8,1.95),(29.8,4.),(27.18,4.)]
        m+=_along_x([(f.cy+sign*y,f.zb+h) for y,h in section[::sign]],24.41,34.8)
        shoulder=[(27.15,2.48),(27.74,2.48),(28.46,1.76),(29.3,1.76),(29.3,4.),(27.14,4.)]
        m+=_along_x([(f.cy+sign*y,f.zb+h) for y,h in shoulder[::sign]],26.95,29.75)
        # 端子の床を下から支える。中央は回転する耳のために空ける。
        for x0, x1, ramp in (
            (19.25, 21.15, [(27.30,2.64),(27.70,2.24),(28.3,2.24),(28.3,2.67),(27.30,2.67)]),
            (24.38, 27.10, [(27.65,2.64),(28.01,2.28),(28.7,2.28),(28.7,2.70),(27.65,2.70)]),
        ):
            m += _along_x([(f.cy+sign*y,f.zb+h) for y,h in ramp[::sign]],x0,x1)
    m+=jaws(p)[1]+bearings(p)+cam(p)+(stops(p) ^ (hood(p)+g.box(2.,15.,-25,25,-1.,p.foot_h)))
    m+=along(p,[(33.55,4.1),(34.7,2.95),(35.,2.95),(35.,6.85),(33.55,6.85)],-27.84,27.84)
    for y in (-22.,-7.,7.,22.):
        m+=along(p,[(33.55,3.4),(34.18,3.4),(34.53,3.05),(34.95,3.05),(34.95,4.28),(33.55,4.28)],y-2.,y+2.)


    # ケースの柱と押し縁の間に残る細長い窓を、下から見通せないようにする。
    m += _along_y([(5.3,.85),(9.3,4.85),(9.30,5.45),(5.3,5.45)],8.0,11.75)
    if lay.side=="right":
        m -= _along_y([(5.7,5.61),(6.42,5.61),(12.5,11.69),(12.5,15),(5.7,15)],2.,27.)

    # 側壁の中央は箱のつかみ部が開く。上下の位置決めには使わない。
    for a,b in ((13.00,f.cradle+.5),(f.box_x[1],34.14)):
        m -= g.box(a,b,f.cy-11.6,f.cy+11.6,.15,f.top+.1)
    # 低い側壁の端寄りと、端の背面まで手が掛かる位置だけに柱を置く。
    rails = []
    for sign in (-1,1):
        ya,yb = sorted((f.cy+sign*22.,f.cy+sign*27.2))
        for a,b in ((f.cradle-1.22,f.cradle),(33.65,34.95)):
            if a < f.cx:
                continue
            base = p.foot_h-.15
            rails.append(g.box(a,b,ya,yb,base,f.top))
        ya,yb = sorted((f.cy+sign*(28.5+p.aa_end_play), f.cy+sign*(29.75+p.aa_end_play)))
        for a,b in ((30.7,32.5),):
            if sign < 0:
                continue
            rails.append(g.box(a,b,ya,yb,p.foot_h-.1,f.top))
    for sign in (-1,1):
        lo,hi=sorted((f.cy+sign*11.15,f.cy+sign*16.30))
        m-=g.box(15.15,16.35,lo,hi,f.top-9.5,f.top+1.2)
    return m + (g.union_all(rails)-clear)


def cell(p, diameter, length, seat: float = 0.0, side: float = 0.0) -> Manifold:
    """箱に収まった電池（机の座標）。正極の突起を奥、負極を手前に向ける。seat は箱から下がった量、side は横ずれ。"""
    f = frame(p)
    plus = f.box_y[1] - 2.0 - 0.8          # 正極の接点（端壁 2 mm と接点の板）
    body = Manifold.cylinder(length - 1.0, diameter / 2, diameter / 2, 96).rotate((-90, 0, 0))
    nub = Manifold.cylinder(1.0, 2.75, 2.75, 48).rotate((-90, 0, 0))
    solid = body.translate((0, plus - length, 0)) + nub.translate((0, plus - 1.0, 0))
    return solid.translate((f.cx + side, 0, cell_axis(p, diameter) - seat))


def holder(p, dw: float = 0.0, dh: float = 0.0, dl: float = 0.0, low: float = 0.0, *, end: float = HOLDER.end) -> Manifold:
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
    shell += g.box(x0, x1, y0, y0 + end, f.top - height, f.top) + g.box(x0, x1, y1 - end, y1, f.top - height, f.top)
    wa, wb = f.cy + t.wing_y[0] - low, f.cy + t.wing_y[1] + low
    for xa, xb in ((x0, x0 + t.wall), (x1 - t.wall, x1)):
        shell += g.box(xa, xb, y0, y1, f.top - t.low - low, f.top)
        shell += g.box(xa, xb, wa, wb, f.top - t.wing - low, f.top)
    return shell


def coupon_box(p) -> tuple:
    """試験片に切り出す範囲（印刷する向きの座標）。"""
    f = frame(p)
    e = p.foot_extra
    return (0.62, 38.84, f.y0 - 2.6, f.y1 + 2.6, -1.0, _roof_z(f, f.cradle) + ROOF + e + 0.1)


def coupon(p, printed: Manifold) -> Manifold:
    """電池室の開口まわりの試験片。左の黒ベース（印刷する向き）から、蓋と空洞のまわりだけを切り出す。"""
    f = frame(p)
    e = p.foot_extra
    x0, x1, y0, y1, z0, z1 = coupon_box(p)
    low = g.box(x0, x1, y0, y1, z0, p.foot_h + e - 0.2)
    tall = g.box(2., 14.65, f.y0 - f.gap - ROOF_PAD - 0.05, f.y1 + f.gap + ROOF_PAD + 0.05, z0, 16.6)
    return printed ^ (low + tall)


def ribbon(p,raised=False):
    """外側の脚を一周する二本の帯。自由端は中央の一枚の折り返しでつなぐ。"""
    f=frame(p)
    t=p.door_ribbon
    z=f.axis-t
    r=f.radius
    # 箱背面の上で押さえ板に巻く部分。裏面の一層は箱の座までの遊びを使う。
    xa,xb=_strap_frame(p).lane
    top=f.top+p.strap[1]
    lo=f.top-HOLDER.low-.85
    root=[(xb-.2,top+.125),(xa-.12,top+.125),(xa-.12,f.top+.025),
          (xb+.12,f.top+.025),(xb+.12,top+.175),(15.45,top+.175),(15.45,lo),
          (f.cx-r-t/2,lo),(f.cx-r-t/2,z)]
    def strip(points,a,b):
        from shapely import LineString
        loop=LineString(points).buffer(t/2,cap_style="square",join_style="mitre")
        piece=_along_y(list(loop.exterior.coords)[-2::-1],f.cy+a,f.cy+b)
        for hole in loop.interiors:
            piece -= _along_y(list(hole.coords)[:-1],f.cy+a-.1,f.cy+b+.1)
        return piece
    arc=np.arange(180,-90.1,-1.875)*np.pi/180
    curved=[(f.cx+(r+t/2)*np.cos(a),z+(r+t/2)*np.sin(a)) for a in arc]
    legs=g.union_all(strip(root+curved+[(f.cx-.65,z-r-.04)],a,a+3.5) for a in (-15.75,12.25))
    base=z-r-.09
    fold=[(f.cx-.55,z-r-.04),(f.cx-.55,base),(f.cx-2.35,base)]
    if raised:
        fold.extend([(f.cx-2.35,base-9.5),(f.cx-2.17,base-9.5),(f.cx-2.17,base-.5)])
    else:
        fold.extend([(f.cx+7.15,base-.065),(f.cx+7.15,base-.13),(f.cx-2.10,base-.13)])
    return legs+strip(fold,-15.75,15.75)


def sling(p):
    """セルに沿う部分の占有範囲。根元とつまみは移動体に含めない。"""
    f=frame(p)
    t=p.door_ribbon
    arc=np.radians(np.arange(180.,-90.01,-1.875))
    def edge(r):
        return np.column_stack((f.cx+r*np.cos(arc),f.axis-t+r*np.sin(arc)))
    strip=np.vstack([edge(f.radius),edge(f.radius+t)[::-1]])
    return g.union_all(_along_y(strip,f.cy+a,f.cy+a+3.5) for a in (-15.75,12.25))


def exchange(p, item, push, angle, lift):
    """負極から入れる経路を逆向きにたどる。固定した帯の端は動かさない。"""
    f = frame(p)
    origin = np.array([f.cx, f.box_y[1]-2.8-max(p.aa_cell_l), f.axis-p.door_ribbon])
    return item.translate(-origin).rotate((-angle,0,0)).translate(origin-[0,push,lift])


def extraction():
    """負極へ0.6 mm寄せる。正極が上がるにつれ負極壁から離す。"""
    for q in np.linspace(0.,.6,7):
        yield q,0.,0.
    # 負極側の下端が開口を横切る前に、正極の突起を先に奥の端壁の上へ出す。
    for a in np.arange(.25,16.01,.25):
        yield float(np.interp(a,[0,3,8,12,13,14,15,16],[.60,.60,0.,-.36,-.48,-.59,-.71,-.90])),a,0.
    for q in np.linspace(-.90,-1.16,9):
        yield q,16.,0.
    for z in np.arange(.25,25.01,.25):
        yield -1.16,16.,z
