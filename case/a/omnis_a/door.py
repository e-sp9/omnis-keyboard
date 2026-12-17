"""横てこ式電池蓋。机座標、右は左右反転前、外側が −x。

前後の短辺に支点を置き、両長辺の裏の張り出しを四つの溝で受ける。
"""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom as g

FOOT_CHAMFER = 0.30      # 造形台に載る縁の 45° の面取り（初層の太りで、目地が埋まらないようにする）
RECESS = .20
FAR_TOP = 2.4
PRESS_TOP = 2.2
STRIP_TOP = 3.0
STRIP_X = 1.5
LEDGE = .44
POCKET_WALL = 11.55
UNDERCUT = 0.
ROOF = 2.
ROOF_PAD = 1.
TOE = 1.70
OUTER_Z = 1.6
LEDGE_Z = 2.6
CROWN = 3.8
STROKE = 1.0
END_LIP = .08
PAD_X = 9.2
PAD_Z = 14.0
PIVOT = (0., 1.04, .93, .78)
TRAVEL = 2.30
GUIDE_SLOPE = .55
GUIDE_Z = 3.80
BEARING = 35.70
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
    pts = [(f.x0 + c, f.zb+RECESS), (f.x1 - c, f.zb+RECESS),
           (f.x1, f.zb+RECESS+c), (f.x1, far_top)]
    # 電池の逃げ。最大径の電池から door_cell_gap だけ離した円弧。
    u_far = float(np.sqrt(f.trough ** 2 - (f.axis - far_top) ** 2))
    u_press = float(np.sqrt(f.trough ** 2 - (f.axis - press_top) ** 2))
    for u in np.linspace(u_far + 1.45, -u_press - 1.45, 81):
        pts.append((f.cx + u, _trough_z(f, u)))
    pts[4] = (pts[4][0], far_top)
    pts[-1] = (pts[-1][0], press_top)
    strip = f.zb + STRIP_TOP
    rise = 12.9
    pts += [(rise, press_top), (rise - (strip - press_top), strip), (f.x0, strip), (f.x0, f.zb + c)]
    # 押す側だけ長い斜面。外側の二隅との間で自然に幅が変わる。
    pts[0] = (f.x0 + .56, f.zb+RECESS)
    pts[-1] = (f.x0, f.zb+RECESS+.56)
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
    z = f.zb + PRESS_TOP + STROKE
    out = []
    for y, sign in ((f.y0-f.gap, 1), (f.y1+f.gap, -1)):
        pts = [(-.2, z-depth+land-.2), (depth-land, z), (depth, z),
               (depth, f.sill), (-.2, f.sill)]
        out.append(_along_x([(y+sign*u,h) for u,h in pts[::sign]], f.xh-a, f.xh+b))
        step=[(u,h+.6 if h<f.sill else h) for u,h in pts]
        out.append(_along_x([(y+sign*u,h) for u,h in step[::sign]],f.xh-.94,f.xh+.1))
    return g.union_all(out)


def dog_spans(p):
    half = p.door_dog_width/2
    return [(y-half, y+half) for y in frame(p).dogs]


def teeth(p):
    """同じ長手位置で、外と内を別々の受けに載せる。"""
    f = frame(p)
    out = []
    for edge,sign in ((f.x0,-1),(f.x1,1)):
        h = OUTER_Z if sign<0 else LEDGE_Z
        points = [(-1.6,h-1.),(.0,h-1.),(1.,h),(TOE,h),(TOE,CROWN),(-1.6,CROWN)]
        for a,b in dog_spans(p):
            out.append(_along_y([(edge+sign*x,f.zb+z) for x,z in points[::sign]],a,b))
    return g.union_all(out)


def pad_seat(p):
    f=frame(p)
    z=f.zb+PAD_Z
    y=f.cy
    start = (GUIDE_Z-2.45)/(1.-GUIDE_SLOPE)
    end = 8.65
    stop = end*GUIDE_SLOPE+GUIDE_Z
    rib=[(2.8,f.zb+5.25),(start,f.zb+start+2.45),(end,f.zb+stop),
         (11.84,f.zb+stop+11.84-end),(11.84,z+1.5),(10.8,z+1.5),(2.8,f.zb+7.5)]
    walls=g.union_all(_along_y(rib,y+v-0.65,y+v+.65) for v in (-2.70,2.70))
    return walls+g.box(9.12,11.84,y-2.3,y+2.3,z,z+1.2)


def pad_preload(p):
    return p.door_pad[2]-(PAD_Z-STRIP_TOP)


def contact_height(p,angle,xs,drop=0.):
    """蓋の中央断面と、戻し材の幅内を通る鉛直線との最初の交点。"""
    f=frame(p)
    u,rise=displacement(p,angle,drop)
    a=np.radians(angle)
    c,s=np.cos(a),np.sin(a)
    shape=np.array([(6.1,1.4),(9.1,1.4),(9.1,3.),(12.1,3.),(12.9,2.2),(16.5,2.2)])
    line=(shape-[f.xh,PRESS_TOP])@np.array([[c,-s],[s,c]])+[f.xh+u,PRESS_TOP+rise-drop]
    top=np.full_like(xs,PAD_Z-p.door_pad[2],dtype=float)
    for (x,z),(y,w) in zip(line,line[1:]):
        if abs(x-y)>1.e-8:
            visible=(xs>=min(x,y))&(xs<=max(x,y))
            top=np.where(visible,np.maximum(top,z+(xs-x)*(w-z)/(y-x)),top)
    return top


def buffer(p,angle=0.,drop=0.):
    f=frame(p)
    w,l,h=p.door_pad
    u,_=displacement(p,angle,drop)
    a=np.radians(angle)
    corners=[f.xh+u+(x-f.xh)*np.cos(a)+(z-PRESS_TOP)*np.sin(a)
             for x,z in ((6.1,1.4),(9.1,1.4),(9.1,3.))]
    xs=np.unique(np.r_[np.linspace(PAD_X,PAD_X+w,53),np.clip(corners,PAD_X,PAD_X+w)])
    heights=contact_height(p,angle,xs,drop)
    # 上端が段をまたぐときは高いほうの外形に合わせる。
    z=np.maximum.reduce([heights,np.r_[heights[1:],heights[-1]],np.r_[heights[0],heights[:-1]]])
    pts=list(zip(xs,z+f.zb))+[(xs[-1],f.zb+PAD_Z),(xs[0],f.zb+PAD_Z)]
    return _along_y(pts,f.cy-l/2,f.cy+l/2)


def door(p):
    f=frame(p)
    m=_along_y(profile(p),f.y0,f.y1)
    for y,sign in ((f.y0,1),(f.y1,-1)):
        lo,hi=sorted((y,y+sign*2.2))
        m -= g.box(8,22,lo,hi,f.zb+PRESS_TOP,f.zb+4)
        m += g.box(15.0,21.05,lo,hi,f.zb+.6,f.zb+PRESS_TOP)
        trim=[(-.1,2.07),(.03,2.2),(.03,4),(-.1,4)]
        m -= _along_x([(y+sign*u,f.zb+z) for u,z in trim[::sign]],14.0,23.9)
        m -= g.box(8.,14.9,lo,hi,f.zb+1.4,f.zb+4)
    m += _along_y([(6.1,f.zb+.2),(9.9,f.zb+.2),(9.9,f.zb+2.2),(9.1,f.zb+1.4),(6.1,f.zb+1.4)],f.cy-8.3,f.cy+8.3)
    c=.36
    m ^= g.prism(panel(p),f.zb+RECESS+c,f.zb+6)+bevel(p,-c,f.zb+RECESS,0.,f.zb+RECESS+c)
    for y,sign in ((f.y0,-1),(f.y1,1)):
        points = [(-.94,.60),(0.,.60),(END_LIP,.60+END_LIP),(END_LIP,1.60),(-.94,1.60)]
        m += _along_x([(y+sign*u,f.zb+z) for u,z in points[::sign]],24.,31.85)
        m += g.box(f.cx-3,f.cx+5,*sorted((y-sign*.68,y+sign*END_LIP)),f.zb+1.3,f.zb+2.0)
    return g.weld(m+teeth(p))


def door_print(p, side: str = "left") -> Manifold:
    """印刷する向き（外面を造形台に置く）。前後が対称なので、左右で同じ部品を使う。"""
    return door(p).translate((0, 0, p.foot_extra-RECESS))


def from_print(p, printed: Manifold) -> Manifold:
    return printed.translate((0, 0, RECESS-p.foot_extra))


def tilt(p, solid: Manifold, deg: float, drop: float = 0.0) -> Manifold:
    """支点のまわりに deg だけ傾けた蓋（外側の帯が沈み、内側の長辺が底面から出る）。

    drop は底面から垂直に離す量。
    """
    f = frame(p)
    moved = solid.translate((-f.xh, 0, -f.zh)).rotate((0, deg, 0))
    return moved.translate((f.xh, 0, f.zh-drop))


def displacement(p,angle,drop=0.,*,growth=0.):
    f=frame(p)
    a=np.radians(angle)
    s,c=np.sin(a),np.cos(a)
    t=s/c
    first=(BEARING-f.xh)*s+(LEDGE_Z-PRESS_TOP)*(1-c)
    # 先に内側の歯の先端で転がす。次に、支点に触れたまま内側の段を乗り越える。
    # 二面の高さが等しいときの横移動量で両者をつなぐ。
    first+=growth*s
    wall=f.x0-TOE-TRAVEL+growth
    tip=f.xh+(f.x0-TOE-growth-f.xh)*c+(OUTER_Z-PRESS_TOP)*s
    u=max(wall-tip,min(0.,(STROKE-first)/t-growth)) if angle else 0.
    # 蓋の張り出しが戻し材の両脇の斜面を滑る。支点と斜面で位置が決まる。
    x=f.xh+(6.1-growth-f.xh)*c+(1.4-PRESS_TOP)*s
    z=PRESS_TOP+STROKE+(1.4-PRESS_TOP)*c+(f.xh-6.1+growth)*s-growth*t
    u=max(u,(z-GUIDE_SLOPE*(x-growth)-GUIDE_Z)/(GUIDE_SLOPE+t))
    return u,min(first,STROKE-(u+growth)*t)


def moving(p,lid,angle,drop=0.):
    u,rise=displacement(p,angle,drop)
    return tilt(p,lid,angle,drop).translate((u,0,rise))


def core_panel(p, e: float = 0.0) -> CrossSection:
    """ゴム足に近い二隅を 45° で切る。斜辺もほかの辺と同じ幅だけ広げる。"""
    f = frame(p)
    a, b, c, d = f.x0 - e, f.x1 + e, f.y0 - e, f.y1 + e
    cut = p.door_chamfer + (2 - np.sqrt(2)) * e
    return g.section([(a, c + cut), (a + cut, c), (b, c), (b, d), (a + cut, d), (a, d - cut)])


def extended(p,e=0.):
    f=frame(p)
    ext=g.section([(6.1,f.cy-4.4),(10.,f.cy-8.3),(10.,f.cy+8.3),(6.1,f.cy+4.4)])
    return g.grow(ext,e) if e else ext


def panel(p,e=0.):
    return core_panel(p,e)+extended(p,e)


def bevel(p,e0,z0,e1,z1):
    return g.union_all(g.loft(fn(p,e0),z0,fn(p,e1),z1) for fn in (core_panel,extended))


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


def sockets(p):
    f=frame(p)
    out=[]
    for edge,sign in ((f.x0,-1),(f.x1,1)):
        for a,b in dog_spans(p):
            top=4.4 if sign>0 else 15.6
            d=2.25 if sign>0 else TOE+TRAVEL
            pts=[(-.2,1.60),(.44,1.60),(1.44,LEDGE_Z),(d,LEDGE_Z),
                 (d,top),(d-.55,top+.55),(-.2,top+.55)]
            if sign>0:
                pts=pts[:4]+[(d,top),(-.2,top)]
            out.append(_along_y([(edge+sign*x,f.zb+z) for x,z in pts[::sign]],a-.94,b+.94))
    return g.union_all(out)


def guides(p):
    f=frame(p)
    out=[]
    for y in (-24.,0.,24.):
        pts=[(33.35,2.8),(34.04,2.8),(34.64,2.20),(34.64,4.8),(33.35,4.8)]
        out.append(_along_y([(x,f.zb+z) for x,z in pts],f.cy+y-1.55,f.cy+y+1.55))
    slope=[(33.65,4.8),(34.58,3.87),(34.58,4.82),(33.65,4.82)]
    out.append(_along_y([(x,f.zb+z) for x,z in slope],f.y0-.44,f.y1+.44))
    return g.union_all(out)


def _opening(p) -> Manifold:
    """蓋の通る穴（切る形）。入口は初層だけ FOOT_CHAMFER 広げる。"""
    f = frame(p)
    c = FOOT_CHAMFER
    hole = g.prism(panel(p, f.gap), f.zb - 1, f.sill + 0.02)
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
            pads.append(g.box(f.cx+a,f.cx+b,ya,yb,f.zb+4.32,f.sill))
    return g.union_all(pads)


def foot(p, lay, m: Manifold, clear: Manifold) -> Manifold:
    """黒ベースに電池蓋まわりの形を足して切る。clear は銀ケースの柱などを通す逃げ。"""
    f = frame(p)
    skin = f.axis - f.trough - f.zb
    if abs(skin - RECESS - p.door_skin) > 1e-6:
        raise ValueError(f"電池の真下の蓋の厚みが {skin:.2f} mm です（foot_extra = RECESS + door_skin + door_cell_gap + 1.6 - aa_floor にする）")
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

    # 外縁を沈めたときだけ、ゴム足側の壁の裏に入る。
    relief = g.prism(panel(p,f.gap).translate((-TRAVEL-.50,0)), f.zb+1.2,f.zb+15.6)
    relief ^= g.box(2.,15.4,f.y0-1,f.y1+1,f.zb+1,f.zb+16)
    roof=_along_y([(2.,f.zb),(38.,f.zb),(38.,f.zb+40.89),(2.,f.zb+4.89)],f.y0-1,f.y1+1)
    m += guides(p)
    m -= (relief+sockets(p))^roof
    # 外側は深い逃げの下に段を残す。内側と同じ高さでは、押して送る途中で縁が当たる。
    seat=[(4.8,.5),(8.66,.5),(8.66,.6),(7.66,OUTER_Z),(4.8,OUTER_Z)]
    clearance=[(7.66,OUTER_Z),(8.66,.6),(8.66,1.7),(7.66,1.7)]
    for y in f.dogs:
        m -= _along_y([(x,f.zb+z) for x,z in clearance],y-3.45,y+3.45)
        m += _along_y([(x,f.zb+z) for x,z in seat],y-3.25,y+3.25)
    # 定厚の戻し材を受ける平面と、両脇の傾いた案内。
    m += g.box(9.12,11.84,f.cy-3.35,f.cy+3.35,f.zb+14.,f.zb+15.4)
    m -= g.box(9.12,11.84,f.cy-2.05,f.cy+2.05,f.zb+8.,f.zb+PAD_Z)
    m += pad_seat(p)
    stop=[(5.3,6.),(9.6,10.3),(10.36,10.3),(10.36,13.7),(5.3,8.64)]
    for dy in (-10.2,9.2):
        m += _along_y([(x,f.zb+z) for x,z in stop],f.cy+dy-1.4,f.cy+dy+1.4)
    # 銀ケースとの隙間は上に、歯が通る隙間は下に残して視線を遮る。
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
    return m + pivots(p) + (g.union_all(rails)-clear)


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
    return (0.62, f.far + 2.6, f.y0 - 4.2, f.y1 + 4.2, -1.0, _roof_z(f, f.cradle) + ROOF + e + 0.1)


def coupon(p, printed: Manifold) -> Manifold:
    """電池室の開口まわりの試験片。左の黒ベース（印刷する向き）から、蓋と空洞のまわりだけを切り出す。"""
    f = frame(p)
    e = p.foot_extra
    x0, x1, y0, y1, z0, z1 = coupon_box(p)
    low = g.box(x0, x1, y0, y1, z0, p.foot_h + e - 0.2)
    tall = g.box(2., f.cradle + 0.05, f.y0 - f.gap - ROOF_PAD - 0.05, f.y1 + f.gap + ROOF_PAD + 0.05, z0, z1)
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
    lo=f.top-HOLDER.low-.65
    root=[(xb-.2,top+.125),(xa-.12,top+.125),(xa-.12,f.top+.025),
          (xb+.12,f.top+.025),(xb+.12,top+.175),(f.cradle+.08,top+.175),(f.cradle+.08,lo),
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
    legs=g.union_all(strip(root+curved+[(f.cx-.65,z-r-.04)],a,a+3.5) for a in (-15.,11.5))
    base=z-r-.09
    fold=[(f.cx-.55,z-r-.04),(f.cx-.55,base),(f.cx-2.35,base)]
    if raised:
        fold.extend([(f.cx-2.35,base-6.2),(f.cx-2.17,base-6.2),(f.cx-2.17,base-.5)])
    else:
        fold.extend([(f.cx+3.85,base-.065),(f.cx+3.85,base-.13),(f.cx-2.10,base-.13)])
    return legs+strip(fold,-15.,15.)


def sling(p):
    """セルに沿う部分の占有範囲。根元とつまみは移動体に含めない。"""
    f=frame(p)
    t=p.door_ribbon
    arc=np.radians(np.arange(180.,-90.01,-1.875))
    def edge(r):
        return np.column_stack((f.cx+r*np.cos(arc),f.axis-t+r*np.sin(arc)))
    strip=np.vstack([edge(f.radius),edge(f.radius+t)[::-1]])
    return g.union_all(_along_y(strip,f.cy+a,f.cy+a+3.5) for a in (-15.,11.5))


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
