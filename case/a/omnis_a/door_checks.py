"""底面の電池蓋（Issue #46、てこ蓋）を、出力した STL で確かめる。

蓋と黒ベースの当たり、蓋を傾ける動きと外す経路、箱と電池の寸法のばらつき、指や金属棒の届く範囲、
カムの反力、蓋のたわみ、押さえ板、壁の厚みを調べる。座標は机の座標（右手は反転する前）。
"""

from __future__ import annotations

import itertools
import math

import numpy as np
import shapely
from manifold3d import Manifold
from scipy import ndimage

from . import battery as bat
from . import analysis, assembly, door, door_fem, fasteners, geom as g

ZERO = 5e-4               # 干渉 0.000 mm³ とみなす上限（表示の丸めより小さい値）
FAT = 0.15                # 造形物の XY の太り・痩せ（片側）
TOUCH = 0.001             # 太らせる量から引く値。ちょうど接するだけの面を、干渉に数えない
PUSH = 15.0               # 電池を箱へ押し込む力の見積もりの上限 N
CYCLES = 300              # 想定する開閉回数
FINGER = 5.6              # 指のかわりの球の直径。規格の試験子とは形が違う
ROD = 1.0                 # 金属棒の直径
WALL_MIN = 0.8            # 壁の厚みの下限（外周 2 本）
LOAD = 5.0                # 片側や中央に掛ける力 N
CELL_G = (23.0, 31.0)     # 単三の重さの幅（アルカリ、ニッケル水素の重いもの）


def _fat(m: Manifold, r: float) -> Manifold:
    """XY の向きだけ r 太らせる（高さは積層で決まるので変えない）。"""
    return m.minkowski_sum(Manifold.cylinder(2e-6, r, r, 24, True))


def _local(foot: Manifold, p) -> Manifold:
    """電池室のまわりだけを切り出した黒ベース（当たりの計算を速くする）。"""
    f = door.frame(p)
    return foot ^ g.box(f.x0 - 2, f.x1 + 4, f.y0 - 2, f.y1 + 2, f.zb - 1, f.zb + 13)


def conductors(p, lay, h) -> dict[str, Manifold]:
    """触れてはいけない導体の形。＋極のラグ基板、−極の端子の出、電池線 2 本、ウエイト、基板。"""
    w, length = p.aa_size
    a, b, c = p.aa_lug
    c += p.terminal_lift
    root = length / 2 + p.lug_setback
    here = (*p.aa_xy, p.aa_floor)
    lug = (g.prism(g.rect(0, root + b / 2, a, b), 0, c) + g.box(-1, 1, length / 2 - 0.1, root + 0.1, 0, c)).translate(here)
    out = {"＋極のラグ基板": lug, "−極の端子": fasteners.negative_tab(p).translate(here),
           "BAT+ の線": bat.lead(p, lay, 0, False)[0], "BAT- の線": bat.lead(p, lay, 0, True)[0],
           "ウエイト": h["weights"], "主基板とソケット": h["main_pcb"] + h["sockets"], "背面基板": h["rear_pcb"]}
    return out


def _raster(solids, xs, ys, zs) -> np.ndarray:
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    out = np.zeros((len(xs), len(ys), len(zs)), dtype=bool)
    for m in solids:
        x0, y0, z0, x1, y1, z1 = m.bounding_box()
        ix = (xs >= x0 - 1e-6) & (xs <= x1 + 1e-6)
        iy = (ys >= y0 - 1e-6) & (ys <= y1 + 1e-6)
        if not ix.any() or not iy.any():
            continue
        sub = np.ix_(ix, iy)
        for k, z in enumerate(zs):
            if not z0 < z < z1:
                continue
            inside = np.zeros(gx[sub].shape, dtype=bool)
            for ring in m.slice(float(z)).to_polygons():
                if len(ring) >= 3:
                    inside ^= shapely.contains_xy(shapely.Polygon(ring), gx[sub], gy[sub])
            layer = out[:, :, k]
            layer[sub] |= inside
    return out


def reach(p, h, lid: Manifold | None, cell: Manifold | None, diameter: float, step: float,
          targets: dict[str, Manifold]) -> dict[str, float]:
    """底面の外から、直径 diameter の球を、すき間を通して動かせる範囲を調べる。

    返すのは、球の表面から各導体までの最短距離（0 以下なら触れる）。球は曲がった通り道も進めるので、
    まっすぐな棒や指より届く範囲が広い（安全側の見積もり）。底のネジの穴は、ネジでふさがっているものとする。
    lid が None なら蓋を外した状態、cell が None なら電池を抜いた状態。箱は側壁の窓まで形にした殻を使う。
    """
    f = door.frame(p)
    r = diameter / 2
    xs = np.arange(f.x0 - 13.0, f.x1 + 14.0, step)
    ys = np.arange(f.y0 - 12.0, f.y1 + 12.0, step)
    zs = np.arange(f.zb - 2 * r - 4 * step, f.top + 4.0, step)
    solids = [h["foot"], door.holder(p), door.strap_world(p), *targets.values()]
    solids += [m for m in (lid, cell) if m is not None]
    block = _raster(solids, xs, ys, zs)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    # 黒ベースの外形の外と、格子の縁は、底面より上では壁にする（底面の穴からしか入れない）。
    outline = max((shapely.Polygon(ring) for ring in h["foot"].slice(float(f.zb + 0.9)).to_polygons()), key=lambda q: q.area)
    outside = ~shapely.contains_xy(outline, gx, gy)
    above = zs >= f.zb
    block[:, :, above] |= outside[:, :, None]
    for k in np.flatnonzero(above):
        block[[0, -1], :, k] = True
        block[:, [0, -1], k] = True
    block[:, :, -1] = True
    for x, y in p.base_screws:
        plug = (gx - x) ** 2 + (gy - y) ** 2 < (p.m2_head_d / 2 + 0.5) ** 2
        block[:, :, zs >= f.zb + 0.5] |= plug[:, :, None]
    room = ndimage.distance_transform_edt(~block, sampling=step) >= r - step * math.sqrt(3) / 2
    labels, _ = ndimage.label(room, structure=np.ones((3, 3, 3)))
    seeds = np.unique(labels[:, :, 0])
    reachable = np.isin(labels, seeds[seeds > 0])
    far = ndimage.distance_transform_edt(~reachable, sampling=step)
    out = {}
    for name, m in targets.items():
        mask = _raster([m], xs, ys, zs)
        out[name] = float(far[mask].min() - r - math.sqrt(3) * step) if mask.any() else float("inf")
    return out


# ---- 押さえ板 ---------------------------------------------------------------------

def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def strap_path(p, block: Manifold, strap: Manifold) -> float:
    """押さえ板を入れる経路。手前の端を柱の窓に通し、浮かせたまま奥の腕を回し入れて、突起へ落とす。"""
    worst = 0.0
    for swing in np.linspace(door.STRAP_SWING, 0.0, 12):
        worst = max(worst, abs((door.strap_world(p, strap, swing, door.STRAP_LIFT - 0.05) ^ block).volume()))
    for lift in np.linspace(door.STRAP_LIFT - 0.05, 0.0, 5):
        worst = max(worst, abs((door.strap_world(p, strap, 0.0, lift) ^ block).volume()))
    return worst


def holder_lift(p, h) -> dict:
    """電池を下から押し込むと、箱は押さえ板ごと STRAP_LIFT まで浮く。浮いた姿勢で、まわりに当たらないかを見る。

    押さえ板が箱を確実に止めるのは、手前の柱の窓の所と、奥のウエイト区画の壁の窓の所の 2 か所。
    箱は、この 2 か所を結ぶ線を軸に傾き、下がった側の角が黒ベースの受けに戻った所で止まる。
    """
    f = door.frame(p)
    s = door._strap_frame(p)
    free = door.STRAP_LIFT
    x0, x1 = f.box_x
    y0, y1 = f.box_y
    s1 = np.array([s.peg_x, s.front])
    s2 = np.array([x1, (s.arm[0] + s.arm[1]) / 2])
    along = (s2 - s1) / np.linalg.norm(s2 - s1)
    normal = np.array([-along[1], along[0]])
    corners = {"外側の手前": (x0, y0), "内側の手前": (x1, y0), "外側の奥": (x0, y1), "内側の奥": (x1, y1)}
    off = {k: float(np.dot(np.array(v) - s1, normal)) for k, v in corners.items()}
    box = h["battery"]
    others = {k: m for k, m in h.items() if k not in ("battery", "foot", "wire")}
    rises, worst = {"まっすぐ": free}, 0.0
    poses = [box.translate((0, 0, free))]
    origin = np.array([s1[0], s1[1], f.top + free])
    axis = np.array([along[0], along[1], 0.0])
    drop = free + .14
    for low in ("内側の手前", "外側の奥"):
        high = max((k for k in off if np.sign(off[k]) != np.sign(off[low])), key=lambda k: abs(off[k]))
        theta = drop / abs(off[low])
        best = None
        for sign in (-1, 1):
            r = _rotation(axis, sign * theta)
            moved = g.move(box.translate((0, 0, free)), r, origin - r @ origin)
            corner = r @ (np.array([*corners[high], f.top + free]) - origin) + origin
            if best is None or corner[2] > best[1]:
                best = (moved, corner[2])
        poses.append(best[0])
        rises[high] = float(best[1] - f.top)
    for moved in poses:
        worst = max([worst, *(abs((moved ^ m).volume()) for m in others.values())])
    # 止めの力。押す力は箱の中心、受けは下がった側の角（内側の手前）として、つり合いから求める。
    centre = np.array([f.cx, f.cy])
    ledge = np.array(corners["内側の手前"])
    a = np.array([[1.0, 1.0, -1.0],
                  [np.dot(s1 - centre, along), np.dot(s2 - centre, along), -np.dot(ledge - centre, along)],
                  [np.dot(s1 - centre, normal), np.dot(s2 - centre, normal), -np.dot(ledge - centre, normal)]])
    front, rear, seat = np.linalg.solve(a, [PUSH, 0.0, 0.0])
    w, t = p.strap
    tongue = 6 * front * (p.aa_play + 0.4) / (w * t * t)                  # 柱の窓の縁から箱の縁までの板の曲げ
    arm = 6 * rear * (s.wall[0] - x1) / (door.STRAP_ARM[1] * t * t)       # 区画の壁から箱の縁までの腕の曲げ
    return dict(rises=rises, poses=poses, worst=worst, front=float(front), rear=float(rear), seat=float(seat),
                stress=float(max(tongue, arm)))


# ---- 壁の厚み ---------------------------------------------------------------------

def _spans(m: Manifold, a, b) -> list[float]:
    """a から b への線分が立体の中を通る区間の長さ。"""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    length = float(np.linalg.norm(b - a))
    hits = sorted(float(np.linalg.norm(np.asarray(hit.position) - a)) for hit in m.ray_cast(tuple(a), tuple(b)))
    hits = [0.0] * (len(hits) % 2) + hits
    return [min(q, length) - t for t, q in zip(hits[::2], hits[1::2])]


POSITION = .50        # 組み付けは X、Y、Z 各軸別。箱の外寸公差と独立。
WEAR = .05            # 支点と受けの摩耗の仮定。実測して差し替える。
Z_PRINT = .10         # 積層方向の面のずれ
ANTENNA_LIMIT = 6.524


def antenna_zone(p, side):
    from . import fixtures, pcb, shell
    u, v = pcb.snapshot(side)["antenna_origin"]
    z = fixtures.main_datum(p) - p.pcb_t
    return shell.to_world(p, assembly.layout(p, side), g.box(u-4, u+4, v-7.9, v-4.4, z-2.5, z+p.pcb_t))


def rod_examples(p, foot, lid):
    """直径1 mmの棒を底面の外から斜めに入れる。電池先端に接する経路と閉じた蓋の遮蔽を区別。"""
    f = door.frame(p)
    # 正極突起の中央。電池の外周絶縁に頼らず、突起まで届くかを見る。
    end = f.box_y[1]-3.3
    rod = Manifold.cylinder(24, .5, .5, 96).translate((0, 0, -24)).rotate((0, 15, 0))
    rod = rod.translate((f.cx, end, f.axis))
    return dict(block=abs((rod ^ (foot + door.holder(p))).volume()), closed=abs((rod ^ lid).volume()),
                plus=abs((rod ^ door.cell(p, 14.5, 50.5)).volume()))


def travel(p):
    for a in np.arange(0,p.door_tilt+.01,.50):
        yield float(a),0.
    for z in np.arange(.25,13.01,.25):
        yield p.door_tilt,float(z)


def cell_path(p, foot, cell):
    """電池と帯を一体で動かす。端子ばねの力は未測定。"""
    f = door.frame(p)
    shell = door.holder(p)
    block = _local(foot,p)
    plus = f.box_y[1]-2.8
    button = Manifold.cylinder(1.,2.75,2.75,48).rotate((-90,0,0)).translate(
        (f.cx,plus-1.,f.axis-p.door_ribbon))
    scenarios = list(door.extraction())
    bodies = [door.exchange(p,cell,*pose) for pose in scenarios]
    # 印刷差が開口を狭める方向へ、箱と電池の位置誤差を加える。
    # 箱内幅から決まる片寄りは最大幅で最大になる。
    width = f.w+p.aa_box_tol
    dx = POSITION + (width-2*door.HOLDER.wall-2*f.radius)/2
    dy = POSITION+p.aa_box_tol/2
    target = block.minkowski_sum(g.box(-dx-FAT,dx+FAT,-dy-FAT,dy+FAT,-.60,.60))
    result = dict(samples=len(scenarios))
    for label, obstacle in (("frame",block),("holder",shell),("free_frame",target)):
        collisions = [abs((shape ^ obstacle).volume()) for shape in bodies]
        result[label] = max(collisions)
        result[label+"_pose"] = scenarios[int(np.argmax(collisions))]
    # シャッターを外した後、正極を外側に起こして端壁を越す。
    result["button_clear"] = f.rim-door.exchange(p,button,-.07,12,0).bounding_box()[5]
    result["vertical_control"] = abs((cell.minkowski_sum(g.box(-.0001,.0001,-.0001,.0001,-25,0)) ^ block).volume())
    return result


def stack(p, side, lid, foot):
    """箱の外寸と取付位置は独立。拘束を外した対照と座面による限界を両方調べる。"""
    f = door.frame(p)
    r, t = POSITION,p.aa_box_tol
    wall, loose = p.aa_play+FAT+WEAR, r+t/2
    free_z = r+Z_PRINT
    # 実物に合わせて四隅を造形した場合だけ、下限を座面で決められる。
    lower = .14 + Z_PRINT + WEAR
    upper = door.STRAP_LIFT+2*Z_PRINT+WEAR
    antenna = antenna_zone(p,side)
    def envelope(xy,dz):
        return g.box(f.box_x[0]-xy,f.box_x[1]+xy,f.box_y[0]-xy,f.box_y[1]+xy,f.sill-free_z,f.top+dz)
    result = {key:antenna.min_gap(envelope(xy,dz),30) for key,xy,dz in (
        ("fixed",wall,upper),("free",loose,free_z),("rim",loose,free_z+t))}
    result.update(fit=2*(p.aa_play-FAT)-t,
                  inner=f.w-t-2*door.HOLDER.wall-2*(f.radius+p.door_ribbon),
                  lug=p.terminal_lift+p.aa_terminal_well-p.lug_wrap-p.lug_tolerance-lower-t-Z_PRINT,
                  lug_free=p.terminal_lift+p.aa_terminal_well-p.lug_wrap-p.lug_tolerance-free_z-t-Z_PRINT,
                  pack_drop=lower,pack_rise=upper,wrong_box_drop=p.aa_sill+t+Z_PRINT+WEAR)
    block = _local(foot,p)
    # 全外寸の端。内壁も外壁も調べる。天面を基準に、背が高い分は下へ出す。
    shells = g.union_all(door.holder(p,dw,t,dl,.30) for dw,dl in itertools.product((-t,t),repeat=2))
    band = door.cell(p,14.5,50.5,p.door_ribbon)+door.ribbon(p)
    result["extract"] = cell_path(p,foot,band)
    result["assembly"] = abs((shells.minkowski_sum(g.box(-r,r,-r,r,-free_z,free_z)) ^ block).volume())
    enlarged = lid.minkowski_sum(g.box(-FAT,FAT,-FAT,FAT,-Z_PRINT,Z_PRINT+WEAR))
    paths = list(travel(p))
    poses = [door.tilt(p,enlarged,a,d) for a,d in paths]
    axis = band.translate((0,0,-p.aa_axis_tol))
    # 電池位置は内壁を越えない。帯のない場所では電池殻までを使う。
    for key,limit,down,up in (("fixed",wall,lower,upper),("free",loose,free_z,free_z)):
        dx = f.w/2+limit-door.HOLDER.wall-f.radius
        bounds = g.box(-dx,dx,-limit,limit,-down,up)
        shifted = axis.minkowski_sum(bounds)
        shell = shells.minkowski_sum(g.box(-r,r,-r,r,-down,up))
        result[key+"_holder"] = max(abs((m ^ shell).volume()) for m in poses)
        result[key+"_battery"] = max(abs((m ^ shifted).volume()) for m in poses)
        result[key+"_gap"] = min(m.min_gap(shifted,2) for m in poses)
        result[key+"_closed"] = poses[0].min_gap(shifted,2)
    # 公称は板ばねを変形させた姿勢でSTL全体を照合する。
    moved = [door.moving(p,lid,a,d) for a,d in paths]
    result["nominal"] = max(abs((m ^ block).volume()) for m in moved)
    result["nominal_box"] = max(abs((m ^ door.holder(p)).volume()) for m in moved)
    result["nominal_cell"] = max(abs((m ^ band).volume()) for m in moved)
    result["rigid_cam"] = max(abs((door.tilt(p,lid,a) ^ block).volume()) for a in range(9))
    result["straight_pull"] = abs((door.tilt(p,lid,0,1.8)^block).volume())
    result["stopped"] = next((a/10 for a in range(150,320) if abs((door.tilt(p,lid,a/10)^block).volume())>ZERO),None)
    # 印刷差と摩耗は独立。ばねを取り除いた剛体部分だけでも詰まるかを確認。
    cut = door.leaf(p).minkowski_sum(g.box(-.03,.03,-.03,.03,-.02,.02))
    hard = _fat(lid-cut,FAT)
    tight = _fat(block,FAT)
    bias = 2*Z_PRINT+WEAR
    for name,offset in (("low",-bias),("high",bias)):
        hits = [abs((door.tilt(p,hard,a,d).translate((0,0,offset)) ^ tight).volume()) for a,d in paths]
        result[name+"_closed"] = hits[0]
        result[name+"_motion"] = max(hits[1:])
    result["engagement"] = door.LEDGE_X-door.DOG[0]
    result["engagement_min"] = result["engagement"]-2*FAT-WEAR-(f.gap+2*FAT)
    result["seam"] = 2*(f.gap+2*FAT)+WEAR
    for dia,arm in ((8,4.6),(12,3.6),(12,4.6)):
        finger = Manifold.sphere(dia/2,48).translate((f.xh-arm,f.cy,f.zb-dia/2))
        result[f"finger_{dia}_{arm}"] = min(door.tilt(p,finger,a).min_gap(block,4) for a,d in paths if not d)
    return result


def seat_tests(p,foot):
    f = door.frame(p)
    # 測定位置は端壁が最も短い場合にも残る四隅。箱は上下を逆にして検査。
    levels = []
    for dx,dy in itertools.product((-7.,7.),(-28.2,28.2)):
        hits = foot.ray_cast((f.cx+dx,f.cy+dy,f.top),(f.cx+dx,f.cy+dy,f.zb))
        levels.append(hits[0].position[2] if hits else -100.)
    box = door.holder(p)
    wrong = door.holder(p,dh=.5)
    offsets = [(x,y,z) for x,y,z in itertools.product((-.5,.5),repeat=3)]
    def hits(m,obstacle):
        return sum(abs((m.translate(v)^obstacle).volume())>ZERO for v in offsets)
    # 各面を別々に押し当てる。上は押さえ板の窓で決まる。
    signs = np.vstack((np.eye(3),-np.eye(3)))
    wall = foot+door.strap_world(p,lift=door.STRAP_LIFT)
    axis = [float(abs((box.translate(.5*s)^wall).volume())) for s in signs]
    return dict(levels=levels,axis_blocks=axis,wrong_box=abs((wrong^foot).volume()),
                free_corners=hits(box,wall),nominal=abs((box^foot).volume()))


def rod_sweep(p, foot, lid):
    """正極に向けた実体の直線棒。斜めの周方向を15°ごと、傾きを5°ごとに変える。"""
    f = door.frame(p)
    cell = door.cell(p,14.5,50.5,p.door_ribbon)
    block = _local(foot,p) + door.holder(p)
    rod = Manifold.cylinder(34,.5,.5,48).translate((0,0,-34))
    targets = [(f.cx,f.box_y[1]-3.3,f.axis-p.door_ribbon),
               (f.cx,f.box_y[1]-2.8-50.5+.25,f.axis-p.door_ribbon)]
    counts = {}
    for label,dest in zip(("positive","negative"),targets):
        hits = []
        for theta,phi in itertools.product(range(5,61,5),range(0,360,15)):
            tool = rod.rotate((0,theta,phi)).translate(dest)
            if tool.bounding_box()[2]>f.zb-1 or (tool^cell).volume()<=ZERO:
                continue
            if abs((tool^block).volume())<ZERO:
                hits.append((theta,phi,abs((tool^lid).volume())))
        counts[label]=dict(open=len(hits),closed=sum(q[2]<ZERO for q in hits),
                           example=hits[0] if hits else None)
    return counts


def inspect(rep, p, stl, files, read, poses):
    import json
    f = door.frame(p)
    lid = door.from_print(p,read(stl/files["battery_door"])[1])
    strap = read(stl/files["battery_strap"])[1]
    rep.add("## 横てこ式の着脱と独立公差")
    rep.expect(abs(lid.bounding_box()[2]-f.zb)<1e-4 and p.pad_lift>=1.60,"底の段差または机間")
    fem = door_fem.press(p,LOAD)
    effort = door_fem.effort(p)
    rep.add("ばねと押圧の線形弾性計算")
    rep.add(json.dumps([effort,fem],ensure_ascii=False))
    cases = effort["cases"]
    rep.expect(cases["loose"]["cell_N"]>=LOAD and cases["loose"]["end_N"]>=LOAD,
               "摩耗と印刷差を含む電池側と端からの5 N保持")
    rep.expect(cases["tight"]["MPa"]<35,"カム通過時の積層方向応力が強度を超える")
    rows=[]
    for side,h in poses.items():
        foot=h["foot"]
        result=stack(p,side,lid,foot)
        seats=seat_tests(p,foot)
        rods=rod_sweep(p,foot,lid)
        rep.add(f"### {side}")
        rep.add(json.dumps(dict(sweep=result,seats=seats,rods=rods),ensure_ascii=False))
        for key in ("nominal","nominal_box","nominal_cell","fixed_holder","fixed_battery","high_motion","low_motion"):
            rep.expect(result[key] < ZERO,f"{side} 蓋の掃引 {key} {result[key]:.9f} mm³")
        for key in ("frame","holder","free_frame"):
            rep.expect(result["extract"][key] < ZERO,f"{side} 電池抜き差し {key}")
        rep.expect(result["fixed"]>=ANTENNA_LIMIT,f"{side} 天面基準のU5離隔 {result['fixed']:.9f} mm")
        rep.expect(result["free"]>=ANTENNA_LIMIT,f"{side} 無拘束のU5離隔 {result['free']:.9f} mm")
        rep.expect(min(result["fit"],result["inner"],result["lug"])>=0,f"{side} 最大電池と帯、箱内寸、端子の公差")
        rep.expect(min(seats["axis_blocks"])>ZERO and seats["nominal"]<ZERO,f"{side} 四隅と押さえ板による位置決め")
        rep.expect(result["straight_pull"]>ZERO and result["engagement_min"]>0,f"{side} 片寄り時に歯の掛かりがない")
        rep.expect(result["rigid_cam"]>ZERO and result["stopped"] is not None,f"{side} カムまたは行き止まりがない")
        rep.expect(result["finger_12_3.6"]>0,f"{side} 指腹の逃げ")
        for name,v in fem.items():
            if name=="model" or name.startswith(("電池から","内縁","押す側")):
                continue
            rep.expect(v["peak"]<result["fixed_closed"] and v["seat"]>0 and min(v["pivots"])>=0,
                       f"{side} {name}で5 Nの支持またはすき間が不足")
        rep.expect(all(not v["open"] and not v["closed"] for v in rods.values()),f"{side} 斜棒が電池端に届く")
        targets = conductors(p, assembly.layout(p,side),h)
        for dia,step in ((ROD,.15),(FINGER,.4)):
            got = reach(p, h, None, None, dia, step, targets)
            rows.append([side,dia,*[f"{got[k]:.2f}" if np.isfinite(got[k]) else "範囲外" for k in targets]])
            rep.expect(min(got.values()) > 0, f"{side} 開口から直径{dia:g} mm球の導体到達を排除できない")
    rep.add("開口からの球の距離は格子誤差を引いた値。負値は経路を否定できないことを表す。")
    rep.table(["側","直径 mm",*targets.keys()],rows)
    rows = []
    for side,h in poses.items():
        path = strap_path(p, h["foot"]+h["battery"], strap)
        placed = door.strap_world(p, strap)
        closed = max(abs((placed ^ m).volume()) for m in h.values())
        lift = holder_lift(p,h)
        antenna = antenna_zone(p,side)
        minimum = min(antenna.min_gap(m,30) for m in lift["poses"])
        rep.expect(max(path,closed,lift["worst"]) < ZERO, f"{side} 押さえ板または浮いた箱の干渉")
        rep.expect(lift["stress"] < .6*door_fem.TENSILE_XY, f"{side} 押さえ板の曲げ応力")
        rep.expect(minimum >= ANTENNA_LIMIT, f"{side} 箱の浮きでU5まで {minimum:.6f} mm")
        rows.append([side,f"{path:.4f}",f"{closed:.4f}",f"{lift['worst']:.4f}",f"{max(lift['rises'].values()):.3f}",
                     f"{lift['stress']:.2f}",f"{minimum:.6f}"])
    rep.table(["側","押さえ板の経路","装着時","浮いた箱の干渉","15 N時の角の浮き mm","板の応力 MPa","U5まで mm"],rows)


def roads(layers, name, p):
    f = door.frame(p)
    if name == "door_fit_test":
        edges = [a[0] for a, b, w, k in layers[0.4] if k == "Outer wall" and min(a[1], b[1]) < 0 < max(a[1], b[1])]
        if abs(max(edges) - min(edges) - 34.742) > .002:
            raise ValueError("試験片の外側の線の間隔")
    return {}
