"""底面の電池蓋（Issue #46、案L）を、出力した STL で確かめる。

蓋と黒ベースの当たり、蓋の開閉と電池の出し入れの経路、蓋の支え方、壁の厚み、指や金属棒の届く範囲、
押さえ板、ラッチの強さ（有限要素法）を調べる。座標は机の座標（右手は反転する前）。
"""

from __future__ import annotations

import numpy as np
import shapely
from manifold3d import Manifold
from scipy import ndimage

from . import battery as bat
from . import assembly, door, fasteners, geom as g, latch_fem

ZERO = 5e-4               # 干渉 0.000 mm³ とみなす上限（表示の丸めより小さい値）
FAT = 0.15                # 造形物の XY の太り・痩せ（片側）
TOUCH = 0.001             # 太らせる量から引く値。ちょうど接するだけの面を、干渉に数えない
RETAIN = 5.0              # 蓋を外へ引く力の目安 N
OPEN_MAX = 15.0           # 開ける力の上限 N
PUSH = 15.0               # 電池を箱へ押し込む力の見積もりの上限 N（つかみ爪を越える力）
CYCLES = 300              # 想定する開閉回数
FINGER = 5.6              # 指のかわりの球の直径（IEC 61032 の小さい指の試験子の太さ）
ROD = 1.0                 # 金属棒の直径
WALL_MIN = 0.8            # 壁の厚みの下限


def _fat(m: Manifold, r: float) -> Manifold:
    """XY の向きだけ r 太らせる（高さは積層で決まるので変えない）。"""
    return m.minkowski_sum(Manifold.cylinder(2e-6, r, r, 24, True))


def _local(foot: Manifold, p) -> Manifold:
    """電池室のまわりだけを切り出した黒ベース（当たりの計算を速くする）。"""
    f = door.frame(p)
    return foot ^ g.box(-2, f.bay + 14, f.y0 - 12, f.y1 + 12, -5, 30)


def _lip_box(p) -> Manifold:
    """梁の爪が蓋の腕の下へ出ている範囲。開閉の経路では、梁が外へ逃げた状態としてここを除く。"""
    f = door.frame(p)
    return g.box(f.bx + 0.01, f.bx + 3, f.lip[0] - 0.2, f.lip[1] + 0.2, f.zb - 1, f.zb + door.TOOTH[1] + 0.01)


def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def _walk(body: Manifold, block: Manifold, poses, moves):
    """poses（姿勢を作る関数の並び）を順にたどる。moves = [(ずらす向き, 1 段で探す幅, 刻み), ...]。
    各段で、前の段のずらし量の近くから、当たらないずらし量を探す。
    返すのは、たどれたか、経路全体の最大干渉、最後のずらし量。"""
    vectors = [np.asarray(v, dtype=float) for v, _, _ in moves]
    shift = np.zeros(len(moves))
    axes = [np.round(np.arange(-reach, reach + 1e-9, step), 4) for _, reach, step in moves]
    grid = np.array(np.meshgrid(*axes, indexing="ij")).reshape(len(moves), -1).T
    # 小さなずらしから試す。戻る向き（負）は、進む向きの 3 倍の重みで後回しにする。
    grid = grid[np.argsort((np.abs(grid) + 2 * np.clip(-grid, 0, None)).sum(axis=1), kind="stable")]
    worst = 0.0
    for pose in poses:
        best = None
        for delta in grid:
            offset = shift + delta
            moved = pose(body).translate(tuple(sum(o * v for o, v in zip(offset, vectors))))
            v = abs((moved ^ block).volume())
            if v < ZERO:
                best = (offset, v)
                break
            if best is None or v < best[1]:
                best = (offset, v)
        shift, v = best
        worst = max(worst, v)
        if v >= ZERO:
            return False, worst, shift
    return True, worst, shift


def door_path(p, lid: Manifold, block: Manifold, angle: float = 40.0) -> dict:
    """蓋を開ける経路（閉じるのは逆順）。固定爪の歯を軸に外側を下げながら、歯から外れる向きへずらす。"""
    origin, axis = door.hinge_axis(p)
    out = np.cross(axis, [0, 0, 1.0])                 # 軸に直角で水平な向き
    out *= -np.sign(out[0])                           # 外側（-x）へ
    centre = np.array(lid.bounding_box()).reshape(2, 3).mean(axis=0)
    sign = 1.0
    if (_rotation(axis, np.radians(5)) @ (centre - origin))[2] > (centre - origin)[2]:
        sign = -1.0                                   # 外側が下がる向きに回す

    def turned(a):
        r = _rotation(axis, sign * np.radians(a))
        return lambda m: g.move(m, r, origin - r @ origin)

    poses = [turned(a) for a in np.arange(0.0, angle + 1e-9, 1.0)]
    # 外側へ、上下へ、軸に沿って（軸は蓋の縁に対して少し斜めなので、太った場合に 0.03 mm ほど要る）。
    ok, worst, shift = _walk(lid, block, poses, [(out, 0.3, 0.025), ((0, 0, -1.0), 0.2, 0.025), (axis, 0.05, 0.025)])
    if ok:
        # 歯から外れたあとは、そのまま下へ抜く。
        last = poses[-1]
        base = tuple(shift[0] * out - shift[1] * np.array([0, 0, 1.0]) + shift[2] * axis)
        for drop in np.arange(2.0, 30.1, 2.0):
            worst = max(worst, abs((last(lid).translate(base).translate((0, 0, -drop)) ^ block).volume()))
        ok = worst < ZERO
    return dict(ok=ok, worst=worst, slide=float(shift[0]), drop=float(shift[1]), angle=angle)


def cell_paths(p, block: Manifold, fat: float = 0.0) -> dict:
    """電池の出し入れ（蓋は外してある）。箱のつかみ爪は形にしていないので、ここで見るのは黒ベースとの当たりだけ。

    - まっすぐ：電池を真下へ 25 mm。
    - 手前を下げる：奥（＋極）の端を支点に、手前（−極、ばねの側）を親指で下げる。ばねを縮める向きへのずらしを探す。
    """
    f = door.frame(p)
    d, length = max(p.aa_cell_d) + 2 * fat, max(p.aa_cell_l)
    cell = door.cell(p, d, length)
    if fat:
        cell = cell.translate((0, 0, -fat))               # 太らせた分、箱の底から離す
    pivot = np.array([f.cx, f.y1 - 2.8, door.cell_axis(p, max(p.aa_cell_d))])
    forward, up = np.array([0, -1.0, 0]), np.array([0, 0, 1.0])
    out = {}
    worst = max(abs((cell.translate((0, 0, -z)) ^ block).volume()) for z in np.arange(0.0, 25.1, 1.0))
    out["まっすぐ下へ 25 mm"] = dict(ok=worst < ZERO, worst=worst, slide=0.0)
    angles = np.arange(0.0, 30.1, 1.5)

    def tilted(a):
        r = g.rot_x(a)
        return lambda m: g.move(m, r, pivot - r @ pivot)

    poses = [tilted(a) for a in angles]
    ok, worst, shift = _walk(cell, block, poses, [(forward, 0.8, 0.1), (up, 0.4, 0.1)])
    if ok:
        last, base = poses[-1], tuple(shift[0] * forward + shift[1] * up)
        pull = g.rot_x(angles[-1]) @ np.array([0, -1.0, 0])                 # 電池の軸の向きへ抜く
        for t in np.arange(2.0, 40.1, 2.0):
            worst = max(worst, abs((last(cell).translate(base).translate(tuple(t * pull)) ^ block).volume()))
        ok = worst < ZERO
    out["手前を下げて抜く"] = dict(ok=ok, worst=worst, slide=float(shift[0]))
    return out


def _hits(m: Manifold, a, b) -> list[float]:
    """a から b への線が立体の面を横切る位置（a からの距離）。三角形の辺の上を通って二重に数えた分は除く。"""
    hits = sorted(np.linalg.norm(np.array(h.position) - np.array(a)) for h in m.ray_cast(tuple(a), tuple(b)))
    return [d for i, d in enumerate(hits) if i == 0 or d - hits[i - 1] > 1e-6]


def _spans(m: Manifold, a, b) -> list[float]:
    """a から b への線が、立体の中を通る区間の長さ（a は立体の外）。"""
    hits = _hits(m, a, b)
    return [float(q - r) for r, q in zip(hits[::2], hits[1::2])]


def _gaps(m: Manifold, a, b) -> list[float]:
    hits = _hits(m, a, b)
    return [float(q - r) for r, q in zip(hits[1::2], hits[2::2])]


def walls(p, foot: Manifold, lid: Manifold) -> list[tuple[str, float]]:
    """新しく作った形の、壁や板の厚み（STL に線を通して測る）。"""
    f = door.frame(p)
    zt = f.zb + door.TOOTH[1]
    (e1, a1, b1), (e2, a2, b2) = door.hinge(p)
    y_pad = f.pad + door.PAD_LEN / 2
    y_beam = f.nose + 0.3
    x_ear = f.x0 - p.aa_play - door.EAR + 0.15        # つかみ爪の逃げの、外側の端のすぐ内側
    s = door._strap_frame(p)
    px = (s.lane[0] + s.lane[1]) / 2
    rows = [
        ("蓋：電池の真下の板", _spans(lid, (f.cx, f.cy, -9), (f.cx, f.cy, 9))[0]),
        ("蓋：手前の歯の上に残る板", _spans(lid, (e1 - 0.9, (a1 + b1) / 2, -9), (e1 - 0.9, (a1 + b1) / 2, 9))[0]),
        ("蓋：奥の歯の上に残る板", _spans(lid, (e2 - 0.9, (a2 + b2) / 2, -9), (e2 - 0.9, (a2 + b2) / 2, 9))[0]),
        ("蓋：梁の爪の上に残る腕（面取りの内側）",
         _spans(lid, (f.arm[0] + door.ARM[2] + 0.05, sum(f.lip) / 2, -9), (f.arm[0] + door.ARM[2] + 0.05, sum(f.lip) / 2, 9))[0]),
        ("蓋：内面のリブの幅", door.RIB[1] - door.RIB[0]),
        ("黒ベース：手前の歯の厚み", _spans(foot, (e1 - 0.5, (a1 + b1) / 2, f.zb - 3), (e1 - 0.5, (a1 + b1) / 2, zt + 0.05))[0]),
        ("黒ベース：奥の歯の厚み", _spans(foot, (e2 - 0.5, (a2 + b2) / 2, f.zb - 3), (e2 - 0.5, (a2 + b2) / 2, zt + 0.05))[0]),
        ("黒ベース：梁の爪の厚み（根元）", _spans(foot, (f.bx + 0.15, sum(f.lip) / 2, f.zb - 3), (f.bx + 0.15, sum(f.lip) / 2, zt + 0.05))[0]),
        ("黒ベース：梁の先の幅", _spans(foot, (f.bx - p.latch_tip - 0.5, y_beam, f.zb + 2.0), (f.bx + 0.2, y_beam, f.zb + 2.0))[0]),
        ("黒ベース：梁の根元の幅", p.latch_t),
        ("黒ベース：溝の天井", p.foot_h - (f.zb + p.latch_h + door.LATCH_GAP)),
        ("黒ベース：指のくぼみと蓋の受けの間の壁（底面）",
         _spans(foot, (f.xd - 0.4, y_pad, f.zb + 0.02), (f.xd + 2.0, y_pad, f.zb + 0.02))[0]),
        ("黒ベース：腕の受けと指のくぼみの間の壁（底面）",
         _spans(foot, (f.arm[0] + 1.0, f.arm[2] + 0.1, f.zb + 0.02), (f.arm[0] + 1.0, f.arm[2] + 3.0, f.zb + 0.02))[0]),
        ("黒ベース：溝の先と蓋の受けの間の壁",
         _spans(foot, (f.bx - 0.6, f.root + 0.05, f.zb + 0.02), (f.bx - 0.6, f.nose, f.zb + 0.02))[0]),
        ("黒ベース：指のくぼみの天井から、つかみ爪の逃げの底まで",
         _spans(foot, (x_ear, y_pad, f.zb + 0.2), (x_ear, y_pad, f.rim + door.EAR_Z + 0.2))[-1]),
        ("黒ベース：親指のくぼみの屋根", door.SCOOP_ROOF),
        ("黒ベース：押さえ板の柱の壁", door.POST[1]),
        ("黒ベース：押さえ板の柱の窓の上", _spans(foot, (px, s.front - 2.2, s.z1 - 0.2), (px, s.front - 2.2, s.top + 2))[0]),
        ("押さえ板：厚み", p.strap[1]),
        ("押さえ板：穴と縁の間", (p.strap[0] - door.PEG[2]) / 2),
    ]
    return rows


def conductors(p, lay) -> dict[str, Manifold]:
    """触れてはいけない導体の形。＋極のラグ基板、−極の端子の出、電池線 2 本。"""
    w, length = p.aa_size
    a, b, c = p.aa_lug
    c += p.terminal_lift
    root = length / 2 + p.lug_setback
    here = (*p.aa_xy, p.aa_floor)
    lug = (g.prism(g.rect(0, root + b / 2, a, b), 0, c) + g.box(-1, 1, length / 2 - 0.1, root + 0.1, 0, c)).translate(here)
    return {"＋極のラグ基板": lug, "−極の端子": fasteners.negative_tab(p).translate(here),
            "BAT+ の線": bat.lead(p, lay, 0, False)[0], "BAT- の線": bat.lead(p, lay, 0, True)[0]}


def _raster(solids, xs, ys, zs) -> np.ndarray:
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    out = np.zeros((len(xs), len(ys), len(zs)), dtype=bool)
    for m in solids:
        x0, y0, z0, x1, y1, z1 = m.bounding_box()
        for k, z in enumerate(zs):
            if not z0 < z < z1:
                continue
            inside = np.zeros(gx.shape, dtype=bool)
            for ring in m.slice(float(z)).to_polygons():
                if len(ring) >= 3:
                    inside ^= shapely.contains_xy(shapely.Polygon(ring), gx, gy)
            out[:, :, k] |= inside
    return out


def reach(p, h, lid: Manifold | None, diameter: float, step: float, targets: dict[str, Manifold]) -> dict[str, float]:
    """底面の外から、直径 diameter の球を、すき間を通して動かせる範囲を調べる。

    返すのは、球の表面から各導体までの最短距離（0 以下なら触れる）。球は曲がった通り道も進めるので、
    まっすぐな棒や指より届く範囲が広い（安全側の見積もり）。底のネジの穴は、ネジでふさがっているものとする。
    lid が None なら蓋を外した状態。
    """
    f = door.frame(p)
    r = diameter / 2
    xs = np.arange(-1.0, f.bay + 12.0, step)
    ys = np.arange(f.y0 - 12.0, f.y1 + 10.0, step)
    zs = np.arange(f.zb - 2 * r - 4 * step, f.top + 4.0, step)
    solids = [h["foot"], h["battery"], h["weights"], *targets.values()]
    if lid is not None:
        solids.append(lid)
    block = _raster(solids, xs, ys, zs)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    # 黒ベースの外形の外と、格子の縁は、底面より上では壁にする（底面の穴からしか入れない）。
    outline = max((shapely.Polygon(ring) for ring in h["foot"].slice(float(f.zb + 0.6)).to_polygons()), key=lambda q: q.area)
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
    room = ndimage.distance_transform_edt(~block, sampling=step) >= r
    labels, _ = ndimage.label(room)
    seeds = np.unique(labels[:, :, 0])
    reachable = np.isin(labels, seeds[seeds > 0])
    far = ndimage.distance_transform_edt(~reachable, sampling=step)
    out = {}
    for name, m in targets.items():
        mask = _raster([m], xs, ys, zs)
        out[name] = float(far[mask].min() - r) if mask.any() else float("inf")
    return out


def strap_path(p, block: Manifold, strap: Manifold) -> float:
    """押さえ板を入れる経路。手前の端を柱の窓に通し、浮かせたまま奥の腕を回し入れて、突起へ落とす。"""
    worst = 0.0
    for swing in np.linspace(door.STRAP_SWING, 0.0, 12):
        worst = max(worst, abs((door.strap_world(p, strap, swing, door.STRAP_LIFT - 0.05) ^ block).volume()))
    for lift in np.linspace(door.STRAP_LIFT - 0.05, 0.0, 5):
        worst = max(worst, abs((door.strap_world(p, strap, 0.0, lift) ^ block).volume()))
    return worst


def holder_lift(p, h) -> dict:
    """電池を下から押し込むと、箱は押さえ板に当たるまで浮く。浮いた姿勢で、まわりに当たらないかを見る。

    押さえ板が箱を確実に止めるのは、手前の柱の窓の所と、奥のウエイト区画の壁の窓の所の 2 か所
    （板のほかの部分はたわむので、止めに数えない）。箱は、この 2 か所を結ぶ線を軸に傾き、
    下がった側の角が黒ベースの受けに戻った所で止まる。
    """
    f = door.frame(p)
    s = door._strap_frame(p)
    free = 0.1 + door.STRAP_LIFT
    s1 = np.array([s.peg_x, s.front])
    s2 = np.array([f.x1, (s.arm[0] + s.arm[1]) / 2])
    along = (s2 - s1) / np.linalg.norm(s2 - s1)
    normal = np.array([-along[1], along[0]])
    corners = {"外側の手前": (f.x0, f.y0), "内側の手前": (f.x1, f.y0), "外側の奥": (f.x0, f.y1), "内側の奥": (f.x1, f.y1)}
    off = {k: float(np.dot(np.array(v) - s1, normal)) for k, v in corners.items()}
    box = h["battery"]
    others = {k: m for k, m in h.items() if k not in ("battery", "foot", "wire")}
    rises, worst = {"まっすぐ": free}, 0.0
    poses = [box.translate((0, 0, free))]
    origin = np.array([s1[0], s1[1], f.top + free])
    axis = np.array([along[0], along[1], 0.0])
    for low in ("内側の手前", "外側の奥"):
        high = max((k for k in off if np.sign(off[k]) != np.sign(off[low])), key=lambda k: abs(off[k]))
        theta = free / abs(off[low])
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
    arm = 6 * rear * (s.wall[0] - f.x1) / (door.STRAP_ARM[1] * t * t)     # 区画の壁から箱の縁までの腕の曲げ
    return dict(rises=rises, worst=worst, front=float(front), rear=float(rear), seat=float(seat),
                stress=float(max(tongue, arm)))


def support(p, lid: Manifold) -> dict:
    """蓋を支える 3 点（固定爪の歯 2 個と梁の爪）の三角形と、蓋の重心・電池の軸の中央の位置。"""
    f = door.frame(p)
    (e1, a1, b1), (e2, a2, b2) = door.hinge(p)
    reach_ = door.TOOTH[0] - p.door_gap
    pts = [np.array([e1 - reach_ / 2, (a1 + b1) / 2]), np.array([e2 - reach_ / 2, (a2 + b2) / 2]),
           np.array([f.bx + p.door_gap + p.latch_nose / 2, sum(f.lip) / 2])]
    props = lid.volume()
    box = np.array(lid.bounding_box()).reshape(2, 3)
    # 重心は、薄い板を重ねた和で求める。
    zs = np.arange(box[0, 2] + 0.05, box[1, 2], 0.1)
    area = np.array([lid.slice(float(z)).area() for z in zs])
    cents = []
    for z in zs:
        polys = lid.slice(float(z)).to_polygons()
        a_sum, c_sum = 0.0, np.zeros(2)
        for ring in polys:
            poly = shapely.Polygon(ring)
            sign = 1.0 if shapely.LinearRing(ring).is_ccw else -1.0
            a_sum += sign * poly.area
            c_sum += sign * poly.area * np.array(poly.centroid.coords[0])
        cents.append(c_sum / a_sum)
    centroid = (np.array(cents) * area[:, None]).sum(axis=0) / area.sum()

    def margin(q):
        out = []
        for i in range(3):
            a, b, o = pts[i], pts[(i + 1) % 3], pts[(i + 2) % 3]
            n = np.array([-(b - a)[1], (b - a)[0]])
            n /= np.linalg.norm(n)
            out.append(float(np.dot(q - a, n) * np.sign(np.dot(o - a, n))))
        return min(out)

    return dict(mass=props * 1.24e-3, centroid=centroid, door=margin(centroid),
                cell=margin(np.array([f.cx, f.y1 - 2.8 - max(p.aa_cell_l) / 2])))


def inspect(rep, p, stl, files, read, poses) -> None:
    """poses = {側: 部品を机の座標に置いた dict}。"""
    f = door.frame(p)
    rep.add("## 底面の電池蓋（案L：固定爪と弾性ラッチ）")
    rep.add()
    rep.add("蓋は、内側の長い縁の固定爪 2 か所（黒ベースの歯に蓋の切り欠きを掛ける）と、外側のラッチ 1 か所で支える。"
            "ラッチの梁は黒ベース側にあり、指で外側へ押すと、先の爪が蓋の腕の下から外れる。")
    rep.add(f"黒ベースは底へ {p.foot_extra:.2f} mm 足した（新しい底面は、これまでの底面から {p.foot_extra:.2f} mm 下）。"
            f"蓋の厚みは縁で {p.door_t:.2f} mm、電池の真下で {p.door_skin:.2f} mm。")
    rep.add()
    strap = read(stl / files["battery_strap"])[1]
    limits = latch_fem.limits()
    for side, h in poses.items():
        jp = "左" if side == "left" else "右"
        lid = read(stl / files[f"{side}_battery_door"])[1]
        lid = (lid.mirror((1, 0, 0)) if side == "right" else lid).translate((0, 0, -p.foot_extra))
        foot = h["foot"]
        local = _local(foot, p)
        rep.add(f"### {jp}手")
        rep.add()
        # 1. 閉じた位置
        fat_lid = _fat(lid, 2 * FAT - 2 * TOUCH)
        closed = {"公称": abs((lid ^ foot).volume()), f"XY が各 {FAT:.2f} mm 太った場合": abs((fat_lid ^ foot).volume())}
        others = {k: abs((lid ^ h[k]).volume()) for k in ("battery", "weights", "base", "main_pcb", "rear_pcb")}
        placed = door.strap_world(p, strap)
        others["押さえ板"] = abs((lid ^ placed).volume())
        big = door.cell(p, max(p.aa_cell_d), max(p.aa_cell_l))
        others["最大の電池"] = abs((lid ^ big).volume())
        for name, v in {**closed, **others}.items():
            rep.expect(v < ZERO, f"{jp} 閉じた蓋の干渉 {name} {v:.4f} mm³")
        low = float(lid.bounding_box()[2])
        proud = f.zb - low
        skin = _gaps(lid + big, (f.cx, f.cy, f.zb - 3), (f.cx, f.cy, f.axis))
        rep.add(f"- 閉じた蓋と黒ベースの干渉は、公称で {closed['公称']:.3f} mm³、蓋と黒ベースが XY に各 {FAT:.2f} mm 太った場合"
                f"（ちょうど接する面を数えないよう、{TOUCH:g} mm 引いて計算）で "
                f"{closed[f'XY が各 {FAT:.2f} mm 太った場合']:.3f} mm³。電池箱、ウエイト、銀ケース、主基板、背面基板、押さえ板、"
                f"最大の電池との干渉は最大 {max(others.values()):.3f} mm³。")
        rep.add(f"- 蓋の外面は黒ベースの底面から {proud:+.3f} mm（正は出っ張り）。面一で、机との間は "
                f"{p.pad_h - p.pad_pocket_depth:.2f} mm のまま。")
        rep.expect(proud < 1e-3, f"{jp} 蓋が底面から {proud:.3f} mm 出ている")
        rep.add(f"- 最大の電池（直径 {max(p.aa_cell_d):g} mm）と蓋のすき間は {skin[0]:.3f} mm。最小の電池（直径 {min(p.aa_cell_d):g} mm）は、"
                f"箱の底に当たった位置で {skin[0] + max(p.aa_cell_d) - min(p.aa_cell_d):.3f} mm。電池は箱のつかみ爪とばねで保持し、蓋には触れない。")
        rep.expect(skin[0] >= 0.15, f"{jp} 最大の電池と蓋のすき間 {skin[0]:.3f}")
        rim_gap = f.rim - (f.zb + p.door_t + door.RIB[2])
        rep.add(f"- 蓋のリブの上面から電池箱の縁まで {rim_gap:.3f} mm。蓋の遊びは、水平に ±{p.door_gap:.2f} mm、"
                f"上（黒ベースの奥）へ {p.door_gap:.2f} mm。下へは歯と爪に載るので動かない。")
        rep.expect(rim_gap >= 0.099, f"{jp} 蓋のリブと電池箱の縁 {rim_gap:.3f}")
        # 2. 開閉と電池の経路
        block = (local - _lip_box(p)) + h["battery"] + placed
        rows = []
        for name, body in (("公称", lid), (f"XY が各 {FAT:.2f} mm 太った場合", fat_lid)):
            r = door_path(p, body, block)
            rep.expect(r["ok"], f"{jp} 蓋の開閉の経路 {name} {r['worst']:.4f} mm³")
            rows.append(["蓋の開閉", name, f"{r['worst']:.3f}",
                         f"固定爪の歯を軸に {r['angle']:.0f}° まで回しながら、外側へ {r['slide']:.2f} mm、下へ {r['drop']:.2f} mm ずらし、そのまま下へ抜く"])
        cellblock = local + placed
        for fat, name in ((0.0, "公称"), (FAT, f"黒ベースが XY に {FAT:.2f} mm 太った場合")):
            for path, r in cell_paths(p, cellblock, fat).items():
                rep.expect(r["ok"], f"{jp} 電池の経路 {path} {name} {r['worst']:.4f} mm³")
                note = "" if not r["slide"] else f"ばねを縮める向きへ {r['slide']:.1f} mm"
                rows.append([f"電池：{path}", name, f"{r['worst']:.3f}", note])
        rep.table(["動かすもの", "条件", "最大干渉（mm³）", "経路"], rows)
        rep.add("蓋の経路は、梁を指で外へ押して爪が腕の下から外れた状態で調べた（閉じるときは、腕の角が爪を押しのける）。"
                "痩せた場合は、すき間が広がるだけなので干渉は増えない。電池の経路で見たのは黒ベースとの当たりで、"
                "箱のつかみ爪を越える力は実物で確かめる。")
        rep.add()
        # 3. 支え方
        s = support(p, lid)
        rep.add(f"- 蓋の重さは {s['mass']:.2f} g。支えの 3 点（固定爪の歯 2 個と梁の爪）が作る三角形の辺から、蓋の重心まで "
                f"{s['door']:.2f} mm、電池の軸の中央まで {s['cell']:.2f} mm（どちらも内側）。蓋は自重でも、電池が載っても傾かない。")
        rep.expect(s["door"] >= 3.0 and s["cell"] >= 3.0, f"{jp} 蓋の支えの三角形 {s['door']:.2f} / {s['cell']:.2f}")
        thin = p.latch_nose - 2 * FAT
        teeth = door.TOOTH[0] - p.door_gap
        cam = door.ARM[2] + door.LIP[2]
        rep.add(f"- 掛かりは、固定爪の歯が {teeth:.2f} mm、梁の爪が {p.latch_nose:.2f} mm。XY が各 {FAT:.2f} mm 痩せると "
                f"{teeth - 2 * FAT:.2f} mm と {thin:.2f} mm、太ると {teeth + 2 * FAT:.2f} mm と {p.latch_nose + 2 * FAT:.2f} mm。"
                f"閉じるとき爪を押しのける面取りは合わせて {cam:.2f} mm。")
        rep.expect(thin >= 0.25 and cam >= p.latch_nose + 2 * FAT, f"{jp} 爪の掛かり {thin:.2f} / 面取り {cam:.2f}")
        # 4. 壁の厚み
        rows = walls(p, foot, lid)
        for name, t in rows:
            rep.expect(t >= WALL_MIN - 1e-3, f"{jp} {name} {t:.3f} mm")
        if side == "left":
            rep.table(["場所", "厚み（mm）"], [[name, f"{t:.3f}"] for name, t in rows])
        else:
            rep.add(f"- 壁と板の厚み {len(rows)} か所は、最小 {min(t for _, t in rows):.3f} mm（左手と同じ表）。")
        # 5. 指と金属棒
        cond = conductors(p, assembly.layout(p, side))
        open_ = reach(p, h, None, FINGER, 0.25, {**cond, "ウエイト": h["weights"]})
        shut = reach(p, h, lid, ROD, 0.15, {**cond, "電池と箱の接点": h["battery"]})
        for name, d in open_.items():
            rep.expect(d > 0.5, f"{jp} 蓋を開けたとき指が {name} に届く（{d:.2f} mm）")
        for name, d in shut.items():
            rep.expect(d > 0.3, f"{jp} 蓋を閉じたとき金属棒が {name} に届く（{d:.2f} mm）")
        rep.add(f"- 蓋を開けた状態で、直径 {FINGER:g} mm の球（指のかわり）を底面の穴から入れる。球の表面から導体までの最短距離は、"
                + "、".join(f"{k} {v:.2f} mm" for k, v in open_.items()) + "。触れられるのは、電池の端子と箱の接点だけ。")
        rep.add(f"- 蓋を閉じた状態で、直径 {ROD:g} mm の球（金属棒のかわり）を底面のすき間から入れる。球の表面から導体までの最短距離は、"
                + "、".join(f"{k} {v:.2f} mm" for k, v in shut.items()) + "。どこにも届かない。")
        # 6. 押さえ板
        v = strap_path(p, local + h["battery"] + h["weights"] + h["base"], strap)
        rep.expect(v < ZERO, f"{jp} 押さえ板を入れる経路 {v:.4f} mm³")
        hold = _gaps(placed + h["battery"], (door._strap_frame(p).peg_x, f.cy, f.rim - 1), (door._strap_frame(p).peg_x, f.cy, f.top + 3))
        lift = (hold[0] if hold else 0.0) + door.STRAP_LIFT
        rep.add(f"- 押さえ板は、{door.STRAP_SWING:g}° 回した姿勢から入れて突起 2 個に落とす。経路の最大干渉 {v:.3f} mm³。"
                f"電池箱が浮ける量は {lift:.2f} mm。熱も接着も使わず、板を持ち上げて回せば外せる。")
        rep.expect(lift <= 0.55, f"{jp} 電池箱の浮き {lift:.2f}")
        up = holder_lift(p, h)
        tilt = "、".join(f"{k}の角 {v:.2f} mm" for k, v in up["rises"].items() if k != "まっすぐ")
        rep.add(f"- 電池を下から押し込むと、箱は押さえ板に当たるまで浮く。まっすぐなら {up['rises']['まっすぐ']:.2f} mm。"
                f"板が箱を止める 2 か所（柱の窓と区画の壁の窓）を結ぶ線を軸に傾いた場合は、{tilt} まで上がる。"
                f"どの姿勢でも、銀ケース、主基板、ソケット、スイッチ、背面基板、ウエイトとの干渉は {up['worst']:.3f} mm³。")
        rep.add(f"- 押す力を {PUSH:g} N（つかみ爪を越える力の見積もりの上限）とすると、止めの力は柱の窓で {up['front']:.1f} N、"
                f"区画の壁の窓で {up['rear']:.1f} N、黒ベースの受けで {up['seat']:.1f} N。板の曲げ応力は最大 {up['stress']:.1f} MPa"
                f"（引張強さ {latch_fem.TENSILE_XY:.0f} MPa の {up['stress'] / latch_fem.TENSILE_XY * 100:.0f} %）。"
                "電池を抜くときに箱を下へ引く力は、箱の縁が黒ベースの受けに載って受ける。")
        rep.expect(up["worst"] < ZERO and up["stress"] <= 0.7 * latch_fem.TENSILE_XY and min(up["front"], up["rear"], up["seat"]) > 0,
                   f"{jp} 電池箱の浮きの止め {up['worst']:.4f} mm³ / {up['stress']:.1f} MPa")
        rep.add()

    # 7. ラッチの強さ
    rep.add("### ラッチと蓋の強さ（有限要素法）")
    rep.add()
    lm = latch_fem.latch_model(p)
    solver = latch_fem._latch_solver(p, lm)
    rel = latch_fem.release(p, lm, solver)
    clo = latch_fem.closing(p, lm, solver)
    hold = latch_fem.holding(p, 1.0, lm, solver)
    dm = latch_fem.door_model(p)
    sup = latch_fem.supports(p, dm)
    own = latch_fem.pull(p, 0.0, dm, sup, hold["sag"], gravity=True)
    rest = latch_fem.pull(p, 0.3, dm, sup, hold["sag"])
    proof = latch_fem.pull(p, RETAIN, dm, sup, hold["sag"])
    rep.add(f"材料は Bambu Lab PLA Basic（技術資料 V2.0、造形面内）：弾性率 {latch_fem.E_XY:.0f} MPa、引張強さ {latch_fem.TENSILE_XY:.0f} MPa。"
            f"降伏ひずみを {latch_fem.YIELD_STRAIN * 100:.2f} %（引張強さ ÷ 弾性率）と見積もり、Bayer のスナップ設計の手引きに従って、"
            f"1 回だけの変形は {limits['once'] * 100:.2f} %、繰り返す変形は {limits['repeat'] * 100:.2f} % までを許す。"
            f"ここでは、さらに {latch_fem.MARGIN * 100:.0f} % の余裕を取り、{limits['once_target'] * 100:.2f} % と "
            f"{limits['repeat_target'] * 100:.2f} % を上限にする。梁は造形面内でたわむので、曲げの応力は積層をはがす向きに働かない。")
    rep.add()
    rows = []
    for name, r in rel.items():
        rows.append([f"開ける（くぼみの{name}を押す）", f"{r['open_force']:.2f}", f"{r['stop_force']:.2f}",
                     f"{r['strain_open'] * 100:.3f}", f"{r['strain_stop'] * 100:.3f}",
                     f"{(1 - r['strain_stop'] / limits['repeat']) * 100:.0f}"])
        rep.expect(r["strain_stop"] <= limits["repeat_target"], f"ラッチのひずみ {name} {r['strain_stop'] * 100:.3f} %")
        rep.expect(r["stop_force"] <= OPEN_MAX, f"開ける力 {r['stop_force']:.2f} N")
        fat_travel = (door.LATCH_TRAVEL - 2 * FAT) * r["lip_at_stop"] / door.LATCH_TRAVEL
        rep.expect(fat_travel >= p.latch_nose + 2 * FAT - 0.011,
                   f"太った場合に爪が外れない {name} {fat_travel:.3f} < {p.latch_nose + 2 * FAT:.3f}")
    rep.table(["荷重", "爪が外れる力（N）", "溝の壁に当たるまで押した力（N）", "爪が外れた瞬間のひずみ（%）",
               "溝の壁に当たるまで押したひずみ（%）", f"繰り返しの許容 {limits['repeat'] * 100:.2f} % に対する余裕（%）"], rows)
    worst = max(rel.values(), key=lambda r: r["strain_stop"])
    fat_travel = (door.LATCH_TRAVEL - 2 * FAT) * worst["lip_at_stop"] / door.LATCH_TRAVEL
    rep.add(f"梁の先は、溝の壁で {door.LATCH_TRAVEL:.2f} mm までしか動かない。このとき爪は {worst['lip_at_stop']:.2f} mm 動く"
            f"（掛かり {p.latch_nose:.2f} mm）。XY が各 {FAT:.2f} mm 太った場合でも爪は {fat_travel:.2f} mm 動き、"
            f"掛かり {p.latch_nose + 2 * FAT:.2f} mm を外せる。{CYCLES} 回の開閉は、繰り返しの許容ひずみの範囲で考えた。")
    rep.add(f"- 閉じるとき：蓋の腕が爪を {p.latch_nose:.2f} mm 押しのける。横の力 {clo['side_force']:.2f} N、"
            f"蓋を押す力は摩擦係数 {latch_fem.FRICTION:g} で {clo['push_force']:.2f} N、ひずみ {clo['strain'] * 100:.3f} %。")
    rep.add("- 閉じた状態では、梁は歯にも蓋にも押されず、常時の荷重はない（蓋の自重 "
            f"{own['share']['ラッチ'] * 1000:.0f} mN を除く）。")
    latch_load = proof["share"]["ラッチ"]
    latch_strain = hold["strain"] * latch_load
    drift = hold["drift"] * latch_load
    rep.add(f"- 蓋を外へ {RETAIN:g} N で引く（電池の軸に沿った帯に掛ける）：手前の歯 {proof['share']['手前の歯']:.2f} N、"
            f"奥の歯 {proof['share']['奥の歯']:.2f} N、梁の爪 {latch_load:.2f} N で受け、蓋は外れない。"
            f"蓋の下がりは最大 {proof['sag']:.2f} mm（うち梁の爪の沈み {proof['latch_sag']:.2f} mm）。"
            f"ひずみは梁の根元で {latch_strain * 100:.2f} %、蓋で {proof['strain_max'] * 100:.2f} %"
            f"（1 回だけの変形の上限 {limits['once_target'] * 100:.2f} %）。爪は外れる向きへ {drift:.3f} mm 動く"
            f"（痩せた場合の掛かり {p.latch_nose - 2 * FAT:.2f} mm）。")
    rep.expect(latch_strain <= limits["once_target"] and proof["strain_max"] <= limits["once_target"],
               f"{RETAIN:g} N で引いたときのひずみ {latch_strain * 100:.2f} % / {proof['strain_max'] * 100:.2f} %")
    rep.expect(drift < (p.latch_nose - 2 * FAT) / 2 and min(proof["share"].values()) > 0,
               f"{RETAIN:g} N で引いたときの爪の掛かり")
    rep.add(f"- 電池 1 本（約 0.3 N）が蓋に載った場合の下がりは {rest['sag']:.3f} mm、蓋の自重だけなら {own['sag']:.3f} mm。"
            f"どちらも 3 点すべてに下向きの力が掛かり、蓋は傾かない。")
    rep.expect(own["sag"] < 0.05 and rest["sag"] < 0.2 and min(own["share"].values()) > 0 and min(rest["share"].values()) > 0,
               f"蓋の下がり {own['sag']:.3f} / {rest['sag']:.3f}")
    rep.add()


def roads(layers, name: str, p) -> dict:
    """スライス結果（G-code の線）で、電池蓋まわりの細い所が 2 本以上の外周で刷られているかを数える。

    layers は印刷の座標（黒ベースは、底へ足した foot_extra の分だけ高い。右手は左右が逆）。
    返す値の名前は _perimeters で終わり、estimate.py が 2 本未満を不合格にする。
    """
    from .toolpaths import _walls

    f = door.frame(p)
    sign = -1 if name.startswith("right_") else 1
    lift = p.foot_extra

    def count(z, a, b):
        z = round(round((z + lift) / p.layer) * p.layer, 3)
        return _walls(layers[z], (sign * a[0], a[1]), (sign * b[0], b[1]), end_radius=0.08)

    out = {}
    if name.endswith("_foot"):
        (e1, a1, b1), (e2, a2, b2) = door.hinge(p)
        tip = f.bx - p.latch_tip
        out["latch_tip_perimeters"] = min(count(z, (tip - 0.45, f.nose + 1.0), (f.bx + 0.2, f.nose + 1.0))
                                          for z in (f.zb + 1.4, f.zb + 3.0, f.zb + 4.6))
        out["latch_root_perimeters"] = min(count(z, (f.bx - p.latch_t - 0.3, f.anchor - 3.5), (f.bx + 0.2, f.anchor - 3.5))
                                           for z in (f.zb + 1.4, f.zb + 3.0, f.zb + 4.6))
        out["latch_lip_perimeters"] = count(f.zb + 0.6, (f.bx + 0.45, f.lip[0] - 0.25), (f.bx + 0.45, f.lip[1] + 0.25))
        out["door_tooth_perimeters"] = min(
            count(f.zb + 0.6, (edge - 0.5, y0 - 0.25), (edge - 0.5, y1 + 0.25)) for edge, y0, y1 in ((e1, a1, b1), (e2, a2, b2)))
        y_pad = f.pad + door.PAD_LEN / 2
        out["dimple_wall_perimeters"] = count(f.zb + 0.4, (f.xd - 0.5, y_pad), (f.xd + 0.8 + door.LAYER + 0.25, y_pad))
    if name.endswith("_battery_door"):
        top = f.zb + p.door_t
        out["door_rib_perimeters"] = min(
            count(top + door.RIB[2] - 0.3, (f.cx + s_ * door.RIB[0] - s_ * 0.3, f.cy), (f.cx + s_ * door.RIB[1] + s_ * 0.3, f.cy))
            for s_ in (-1, 1))
        out["door_arm_perimeters"] = count(f.zb + 1.2, (f.arm[0] - 0.3, sum(f.lip) / 2), (f.arm[1] - 0.6, sum(f.lip) / 2))
    return out
