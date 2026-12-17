"""底面の電池蓋（Issue #46、てこ蓋）を、出力した STL で確かめる。

蓋と黒ベースの当たり、蓋を傾ける動きと外す経路、箱と電池の寸法のばらつき、指や金属棒の届く範囲、
磁石の力、蓋のたわみ、押さえ板、壁の厚みを調べる。座標は机の座標（右手は反転する前）。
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
BR = {"N35": (1.17, 1.21), "N45": (1.32, 1.37)}    # 採用候補のデータシートの残留磁束密度 T
DERATE = 0.8              # 理想の式に対して見込む低下（めっき、角の欠け、加熱、等級のばらつき）
MU0 = 4e-7 * math.pi
PLA = 1.24e-3             # g/mm³
NDFEB = 7.5e-3            # g/mm³
CELL_G = (23.0, 31.0)     # 単三の重さの幅（アルカリ、ニッケル水素の重いもの）


def _fat(m: Manifold, r: float) -> Manifold:
    """XY の向きだけ r 太らせる（高さは積層で決まるので変えない）。"""
    return m.minkowski_sum(Manifold.cylinder(2e-6, r, r, 24, True))


def _local(foot: Manifold, p) -> Manifold:
    """電池室のまわりだけを切り出した黒ベース（当たりの計算を速くする）。"""
    f = door.frame(p)
    return foot ^ g.box(f.x0 - 2, f.x1 + 4, f.y0 - 2, f.y1 + 2, f.zb - 1, f.zb + 13)


# ---- 磁石 -------------------------------------------------------------------------

def magnet_force(size1, size2, offset, j1: float, j2: float) -> np.ndarray:
    """直方体の磁石 2 個の間の力（Akoun と Yonnet の式、1984）。

    size は (x, y, z) の全寸 mm、着磁は z。offset は磁石 2 の中心 − 磁石 1 の中心 mm。j は残留磁束密度 T。
    返すのは磁石 2 に働く力 N（同じ向きに着磁して z に並べると引き合う）。
    """
    a, b, c = (s / 2000.0 for s in size1)
    aa, bb, cc = (s / 2000.0 for s in size2)
    al, be, ga = (o / 1000.0 for o in offset)
    total = np.zeros(3)
    for i, j, k, l, m, n in itertools.product((0, 1), repeat=6):
        u = al + (-1) ** j * aa - (-1) ** i * a
        v = be + (-1) ** l * bb - (-1) ** k * b
        w = ga + (-1) ** n * cc - (-1) ** m * c
        r = math.sqrt(u * u + v * v + w * w)
        ln_u = math.log(r - u) if r - u > 1e-15 else 0.0
        ln_v = math.log(r - v) if r - v > 1e-15 else 0.0
        at = math.atan(u * v / (r * w)) if abs(w) > 1e-15 else 0.0
        fx = 0.5 * (v * v - w * w) * ln_u + u * v * ln_v + v * w * at + 0.5 * r * u
        fy = 0.5 * (u * u - w * w) * ln_v + u * v * ln_u + u * w * at + 0.5 * r * v
        fz = -u * w * ln_u - v * w * ln_v + u * v * at - r * w
        total += (-1) ** (i + j + k + l + m + n) * np.array([fx, fy, fz])
    return total * j1 * j2 / (4 * math.pi * MU0)


def latch(p, deg: float = 0.0, br: float = math.sqrt(1.17*1.32), air: float = 0.0, steel: bool = False,
          delta=0., offset=0., slide=0.) -> dict:
    """蓋を deg だけ傾けたときに、磁石が蓋を閉じる向きに回すトルク N·mm と、磁石 1 組の力 N。

    air は蓋と壁のすき間の増減（造形の太りと痩せ）。蓋の磁石の傾きは無視する。
    steel を立てると、電池の缶（鋼）が蓋の磁石を引く分を、缶を平らな鋼板とみなして近似する。
    """
    f = door.frame(p)
    boxes = door.magnet_boxes(p)
    length, height, thick = p.door_magnet
    length, height, thick = length+delta, height+delta, thick+delta
    torque, pair = 0.0, np.zeros(2)
    th = math.radians(deg)
    for lid, base in zip(boxes["lid"], boxes["base"]):
        cl = np.array([(lid[0] + lid[1]) / 2, (lid[4] + lid[5]) / 2])
        cb = np.array([(base[0] + base[1]) / 2, (base[4] + base[5]) / 2])
        cl += [delta/2 + slide, offset/2]
        cb -= [delta/2, offset/2]
        rx, rz = cl[0] - f.xh, cl[1] - f.zh
        moved = np.array([f.xh + rx * math.cos(th) + rz * math.sin(th) + air,
                          f.zh - rx * math.sin(th) + rz * math.cos(th)])
        dx, dz = moved - cb
        # 式の軸（着磁 z）へ置き換える：式の z = 机の x、式の x = 机の y、式の y = 机の z。
        fy_, fz_, fx_ = magnet_force((length, height, base[1] - base[0] + delta), (length, height, thick), (0.0, dz, dx), br, br)
        if steel:
            # 缶の面までの距離の 2 倍だけ離れた鏡像との力（平板とみなした近似）。
            near = math.hypot(moved[0] + thick / 2 - f.cx, moved[1] - f.axis) - f.radius
            fx_ += abs(magnet_force((length, height, thick), (length, height, thick), (0.0, 0.0, thick + 2 * near), br, br)[2])
        arm = moved - [f.xh, f.zh]
        torque += arm[0] * fz_ - arm[1] * fx_
        pair = np.array([fx_, fz_])
    return dict(torque=float(torque), pull=float(-pair[0]), lift=float(pair[1]))


# ---- 動き -------------------------------------------------------------------------

def holder_cases(p) -> list[tuple[str, Manifold, Manifold, bool]]:
    """箱の外寸の公差の端と、受けの中での位置の端を組み合わせた箱と、その中の最大の電池。

    外寸（幅、高さ、長さの ±aa_box_tol）と、組み付けた位置（受けの遊びの端、天面が押さえ板に付いた高さと、
    両面テープがはがれて縁が受けに載った高さ）を分けて振る。電池は軸の読み取り誤差の分だけ蓋へ寄せ、
    取り出し用の帯の厚みを径に足す。
    """
    f = door.frame(p)
    tol = p.aa_box_tol
    out = []
    for dw, dh, dl, low in itertools.product((-tol, tol), (-tol, tol), (-tol, min(tol, 2 * p.aa_play - 0.02)), (0.0, 0.3)):
        px, py = p.aa_play - dw / 2, p.aa_play - dl / 2
        for sx, sy, dropped in itertools.product((-1, 1), (-1, 1), (False, True)):
            dz = p.aa_height + dh - (f.top - f.sill) if dropped else 0.0
            if dz > 0:
                continue      # 背の高い箱は、受けに載る前に押さえ板に当たる
            shell = door.holder(p, dw, dh, dl, low).translate((sx * px, sy * py, dz))
            cell = door.cell(p, max(p.aa_cell_d) + 2 * p.door_ribbon, max(p.aa_cell_l), p.aa_axis_tol)
            cell = cell.translate((sx * px + sx * max(0.0, (f.w + dw) / 2 - door.HOLDER.wall - f.radius), sy * py, dz))
            name = f"幅{dw:+.1f} 高さ{dh:+.1f} 長さ{dl:+.2f} 側壁{low:+.1f} 位置({sx * px:+.2f},{sy * py:+.2f}) {'受けに載る' if dropped else '天面基準'}"
            out.append((name, shell, cell, dropped))
    return out


def sweep(p, lid: Manifold, foot: Manifold) -> dict:
    """蓋を閉じた位置から押し切るまで傾ける。黒ベース、箱、電池との干渉と、最小のすき間。"""
    f = door.frame(p)
    block = _local(foot, p)
    fat_lid, fat_block = _fat(lid, FAT - TOUCH), _fat(block, FAT - TOUCH)
    angles = np.arange(0.0, p.door_tilt + 1.01, 1.0)
    out = dict(nominal=0.0, fat=0.0, holder=0.0, cell=0.0, worst="", cases=0, gap_foot=9.0, gap_holder=9.0, gap_cell=9.0)
    shell, cell = door.holder(p), door.cell(p, max(p.aa_cell_d), max(p.aa_cell_l))
    for deg in angles:
        t = door.tilt(p, lid, deg)
        out["nominal"] = max(out["nominal"], abs((t ^ block).volume()), abs((t ^ shell).volume()), abs((t ^ cell).volume()))
        out["fat"] = max(out["fat"], abs((door.tilt(p, fat_lid, deg) ^ fat_block).volume()))
        if deg > 0:
            out["gap_foot"] = min(out["gap_foot"], t.min_gap(block, 2.0))
        out["gap_holder"] = min(out["gap_holder"], t.min_gap(shell, 2.0))
        out["gap_cell"] = min(out["gap_cell"], t.min_gap(cell, 2.0))
    poses = [door.tilt(p, fat_lid, deg) for deg in angles]
    # 天面基準の箱は干渉 0 を求める。受けに載った箱（テープがはがれた場合）は、電池が蓋に触れるかを別に数える。
    rest = 0.0
    for name, shell, cell, dropped in holder_cases(p):
        out["cases"] += 1
        hit_holder = max(abs((t ^ shell).volume()) for t in poses)
        hit_cell = max(abs((t ^ cell).volume()) for t in poses)
        if dropped:
            rest = max(rest, hit_cell)
            hit_cell = 0.0
        if max(hit_holder, hit_cell) > max(out["holder"], out["cell"]):
            out["worst"] = name
        out["holder"], out["cell"] = max(out["holder"], hit_holder), max(out["cell"], hit_cell)
    out["rest"] = rest
    return out


def removal(p, lid: Manifold, foot: Manifold) -> dict:
    """蓋を外す経路：傾けたまま内側へ RELEASE だけずらし、底面の外へ離す。付けるときは逆にたどる。"""
    block = _local(foot, p)
    fat_lid, fat_block = _fat(lid, FAT - TOUCH), _fat(block, FAT - TOUCH)
    shell, cell = door.holder(p), door.cell(p, max(p.aa_cell_d), max(p.aa_cell_l))
    out = dict(lowest=None, worst=0.0, fat=0.0, blocked=0.0)
    for deg in np.arange(1.0, p.door_tilt + 0.01, 1.0):
        path = [door.tilt(p, lid, deg, s) for s in np.linspace(0, door.RELEASE, 7)]
        path += [door.tilt(p, lid, deg, door.RELEASE, d) for d in np.linspace(0.25, 11.0, 44)]
        hit = max(abs((t ^ m).volume()) for t in path for m in (block, shell, cell))
        if hit >= ZERO and out["lowest"] is None:
            continue
        fat = [door.tilt(p, fat_lid, deg, s) for s in np.linspace(0, door.RELEASE, 9)]
        fat += [door.tilt(p, fat_lid, deg, door.RELEASE, d) for d in np.linspace(0.25, 11.0, 44)]
        overlap = max(abs((t ^ fat_block).volume()) for t in fat)
        if overlap < ZERO and out["lowest"] is None:
            out["lowest"] = float(deg)
        if out["lowest"] is not None or deg == p.door_tilt:
            out["worst"] = max(out["worst"], hit)
            out["fat"] = max(out["fat"], overlap)
    # 閉じた姿勢では、内側の壁が蓋を止める。溝の口まで（RELEASE）ずらすと、必ず当たる。
    out["blocked"] = abs((door.tilt(p, lid, 0.0, door.RELEASE) ^ block).volume())
    out["play"] = p.door_gap
    return out


# ---- 指と金属棒 -------------------------------------------------------------------

def conductors(p, lay, h) -> dict[str, Manifold]:
    """触れてはいけない導体の形。＋極のラグ基板、−極の端子の出、電池線 2 本、ウエイト、基板、磁石。"""
    w, length = p.aa_size
    a, b, c = p.aa_lug
    c += p.terminal_lift
    root = length / 2 + p.lug_setback
    here = (*p.aa_xy, p.aa_floor)
    lug = (g.prism(g.rect(0, root + b / 2, a, b), 0, c) + g.box(-1, 1, length / 2 - 0.1, root + 0.1, 0, c)).translate(here)
    out = {"＋極のラグ基板": lug, "−極の端子": fasteners.negative_tab(p).translate(here),
           "BAT+ の線": bat.lead(p, lay, 0, False)[0], "BAT- の線": bat.lead(p, lay, 0, True)[0],
           "ウエイト": h["weights"], "主基板とソケット": h["main_pcb"] + h["sockets"], "背面基板": h["rear_pcb"],
           "黒ベースの磁石": door.magnets(p)["base"]}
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
    drop = free + p.aa_sill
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


def walls(p, foot: Manifold, lid: Manifold) -> list[tuple[str, float]]:
    """細い所の厚み（STL に線を通して測る）。"""
    f = door.frame(p)
    boxes = door.magnet_boxes(p, door.MAGNET_FIT)
    lx0, lx1, ly0, ly1, lz0, lz1 = boxes["lid"][1]
    bx0, bx1, by0, by1, bz0, bz1 = boxes["base"][1]
    ym, zm = (ly0 + ly1) / 2, (lz0 + lz1) / 2
    xm = (lx0 + lx1) / 2
    out = [
        ("蓋：電池の真下", min(_spans(lid, (f.cx, f.cy, f.zb - 1), (f.cx, f.cy, f.zb + 3)))),
        ("蓋：磁石の表の壁", _spans(lid, (f.riser[0] - 1, ym, zm), (xm, ym, zm))[0]),
        ("蓋：磁石の裏の壁", _spans(lid, (xm, ym, zm), (f.riser[1] + 1, ym, zm))[-1]),
        ("蓋：磁石の前後の壁", _spans(lid, (xm, ly1 - 0.5, zm), (xm, ly1 + 3, zm))[-1]),
        ("蓋：磁石の下", _spans(lid, (xm, ym, f.zb - 1), (xm, ym, zm))[0]),
        ("蓋：支点の溝の下", _spans(lid, (f.xh + 0.1, f.y1 - 0.25, f.zb - 1), (f.xh + 0.1, f.y1 - 0.25, f.zh))[0]),
        ("蓋：支点の溝の上", _spans(lid, (f.xh + 0.1, f.y1 - 0.25, f.zh), (f.xh + 0.1, f.y1 - 0.25, f.zb + 4))[-1]),
        ("黒ベース：磁石の表の壁", _spans(foot, ((bx0 + bx1) / 2, ym, zm), (f.back + 1, ym, zm))[-1]),
        ("黒ベース：磁石の下", _spans(foot, ((bx0 + bx1) / 2, ym, f.zb - 1), ((bx0 + bx1) / 2, ym, zm))[0]),
        ("黒ベース：内側の受けの先", _spans(foot, (f.ledge + 0.05, f.cy, f.zb - 1), (f.ledge + 0.05, f.cy, f.sill + 1))[-1]),
        ("黒ベース：空洞の屋根（垂直に測る）", _spans(foot, (f.back + 1.5, f.cy, f.zb + door.POCKET_WALL), (f.back + 1.5, f.cy, 20))[0]),
        ("黒ベース：箱の端壁の下の受け", _spans(foot, (f.cx, f.y1 + f.gap + 1.0, f.zb - 1), (f.cx, f.y1 + f.gap + 1.0, f.sill + 1))[0]),
    ]
    return [(name, float(value)) for name, value in out]


POSITION = .50        # 組み付けは X、Y、Z 各軸別。箱の外寸公差と独立。
WEAR = .05            # 支点と受けの摩耗の仮定。実測して差し替える。
Z_PRINT = .10         # 積層方向の面のずれ
ANTENNA_LIMIT = 6.524


def antenna_zone(p, side):
    from . import fixtures, pcb, shell
    u, v = pcb.snapshot(side)["antenna_origin"]
    z = fixtures.main_datum(p) - p.pcb_t
    return shell.to_world(p, assembly.layout(p, side), g.box(u-4, u+4, v-7.9, v-4.4, z-2.5, z+p.pcb_t))


def stack(p, side, lid, foot):
    """外寸の増減と取り付け位置を独立に振る。自由な位置の包絡には組み付かない姿勢も含む。"""
    f = door.frame(p)
    r = POSITION
    t = p.aa_box_tol
    wall = p.aa_play + FAT + WEAR
    loose = r + t/2
    z = r + Z_PRINT
    antenna = antenna_zone(p, side)

    def envelope(xy, dz):
        return g.box(f.box_x[0]-xy, f.box_x[1]+xy, f.box_y[0]-xy, f.box_y[1]+xy, f.sill-z, f.top+dz)

    # 高さ公差は箱の天面から下へ。天面を基準にできない場合は開口面から上へ。
    result = {name: antenna.min_gap(envelope(xy, dz), 30) for name, xy, dz in (
        ("fixed", wall, z), ("free", loose, z), ("rim", loose, z+t))}
    boxes = door.magnet_boxes(p, door.MAGNET_FIT)
    result["magnet"] = min(antenna.min_gap(g.box(*b), 40) for a in boxes.values() for b in a)
    result["fit"] = 2 * (p.aa_play - FAT) - t
    result["inner"] = f.w - t - 2 * door.HOLDER.wall - 2 * (f.radius + p.door_ribbon)
    result["seat"] = p.aa_sill - Z_PRINT - t
    result["lug"] = p.terminal_lift - (p.lug_wrap + p.lug_tolerance) - z - t
    # 側壁と端壁の内面は小さい箱、外面は大きい箱が最悪。隣り合う壁の中間寸法は両側の包絡に含む。
    limits = g.box(-r, r, -r, r, -z, z)
    holder = g.union_all(door.holder(p, dw, t, dl, .3).minkowski_sum(limits)
                         for dw, dl in itertools.product((-t, t), repeat=2))
    # 帯が背と腹に各1層。電池を電極の突起まで最大径にした円柱で保守的に囲う。
    l = max(p.aa_cell_l)
    end = f.box_y[1]-2.8
    radius = (f.radius+p.door_ribbon) / math.cos(math.pi/96)
    x = r + (f.w+t)/2 - door.HOLDER.wall - f.radius
    axis = f.axis - p.door_ribbon - p.aa_axis_tol
    metal = Manifold.cylinder(l+2*loose, radius, radius, 96).rotate((-90, 0, 0))
    metal = metal.translate((f.cx, end-l-loose, axis))
    travel = metal.minkowski_sum(g.box(-x,x,-.0001,.0001,-z-25,z))
    cell = metal.minkowski_sum(g.box(-x,x,-.0001,.0001,-z,z))
    block = _local(foot, p)
    result["exit"] = abs((travel ^ _fat(block, FAT)).volume())
    result["exit_nom"] = abs((block ^ (door.cell(p, 14.5, l, p.door_ribbon) + door.ribbon(p))
                              .minkowski_sum(g.box(-.0001,.0001,-.0001,.0001,-25,0))).volume())
    result["assembly"] = abs((holder ^ block).volume())
    # 取り付け位置の自由度に加えて蓋自体の厚さ誤差と支点摩耗も別に足す。
    enlarged = _fat(lid, FAT).translate((0, 0, Z_PRINT+WEAR))
    paths = [(a, 0., 0.) for a in np.arange(0, p.door_tilt+.01, .5)]
    paths += [(p.door_tilt, d, 0.) for d in np.linspace(0, door.RELEASE, 15)]
    paths += [(p.door_tilt, door.RELEASE, d) for d in np.arange(.25, 11.01, .25)]
    moved = [door.tilt(p, enlarged, *pose) for pose in paths]
    for name, target in (("holder", holder), ("cell", cell)):
        hits = [abs((m ^ target).volume()) for m in moved]
        result[name] = max(hits)
        result[name + "_pose"] = tuple(map(float, paths[int(np.argmax(hits))]))
    # 上の円柱は帯のない端部まで膨らませる。帯と電極を実際の位置に置いた包絡も別に測る。
    aa = door.cell(p, 14.5, l, p.door_ribbon) + door.ribbon(p)
    scaled = aa.translate((0,0,-p.aa_axis_tol)).minkowski_sum(g.box(-x, x, -loose, loose, -z, z))
    result["band_hits"] = max(abs((m ^ scaled).volume()) for m in moved)
    result["cell_gap"] = min(m.min_gap(scaled, 1) for m in moved)
    result["seat_gap"] = moved[0].min_gap(scaled, 1)
    result["band_exit"] = abs((scaled.minkowski_sum(g.box(-.0001,.0001,-.0001,.0001,-25,0))
                               ^ _fat(block, FAT)).volume())
    # 球で指腹を近似し、帯の中央を押したときに周囲の面に当たるか調べる。
    for dia in (8, 12):
        finger = Manifold.sphere(dia/2, 48).translate(((f.xh+f.x0)/2, f.cy, f.zb-dia/2))
        result[f"finger{dia}"] = min(door.tilt(p, finger, a).min_gap(block, 4)
                                     for a in np.arange(0, p.door_tilt+.01, .5))
    finger = Manifold.sphere(6, 48).translate((f.xh-3.6, f.cy, f.zb-6))
    result["finger_shift"] = min(door.tilt(p, finger, a).min_gap(block, 4)
                                  for a in np.arange(0, p.door_tilt+.01, .5))
    result["grip"] = door.CONE[1] - 2*(p.door_gap + 2*FAT) - WEAR
    result["seam"] = 2*(p.door_gap + 2*FAT) + WEAR
    return result


def rod_examples(p, foot, lid):
    """直径1 mmの棒を底面の外から斜めに入れる。電池先端に接する経路と閉じた蓋の遮蔽を区別。"""
    f = door.frame(p)
    # 正極突起の中央。電池の外周絶縁に頼らず、突起まで届くかを見る。
    end = f.box_y[1]-3.3
    rod = Manifold.cylinder(24, .5, .5, 96).translate((0, 0, -24)).rotate((0, 15, 0))
    rod = rod.translate((f.cx, end, f.axis))
    return dict(block=abs((rod ^ (foot + door.holder(p))).volume()), closed=abs((rod ^ lid).volume()),
                plus=abs((rod ^ door.cell(p, 14.5, 50.5)).volume()))


# ---- まとめ -----------------------------------------------------------------------

def magnetic_range(p, angle=0., slide=0.):
    """上下限を想定した感度計算。平行・一様着磁を仮定。端面のずれは高さ方向も両符号で試す。"""
    samples = []
    for i, delta, air, offset in itertools.product(
            (0, 1), (-.10, .10), (-2*FAT, 2*FAT+WEAR+2*(door.MAGNET_FIT+.10)), (-.50, 0, .50)):
        br = math.sqrt(BR["N35"][i] * BR["N45"][i])
        sample = latch(p, angle, br, air, i == 0, delta, offset, slide)
        samples.append([sample[key] * (DERATE if i == 0 else 1.) for key in ("pull", "torque")])
    return np.min(samples, axis=0), np.max(samples, axis=0)


def inspect(rep, p, stl, files, read, poses) -> None:
    f = door.frame(p)
    lid = door.from_print(p, read(stl / files["battery_door"])[1])
    strap = read(stl / files["battery_strap"])[1]
    rep.add("## 電池蓋の着脱と独立公差")
    design = door.door(p)
    same = abs((lid - design).volume()) + abs((design - lid).volume())
    rep.expect(same < 0.05 and sum(piece.volume() > 0 for piece in lid.decompose()) == 1, f"電池蓋の STL 差 {same:.3f} mm³")
    flush = f.zb - lid.bounding_box()[2]
    rep.expect(abs(flush) < 1e-4 and p.pad_lift >= 1.60, f"電池蓋の段差 {flush:+.3f} mm")
    a = math.radians(p.door_tilt)
    rise = (f.x1-f.xh)*math.sin(a) - p.door_pivot_z*(1-math.cos(a))
    sink = (f.xh-f.x0)*math.sin(a) + p.door_pivot_z*(1-math.cos(a))
    rep.add(f"底面を {p.foot_extra:g} mm 下げる。机間 {p.pad_lift:.2f} mm、蓋の段差 {flush:.3f} mm、目地 {f.gap:.2f} mm。"
            f"外側を {sink:.2f} mm 押すと内側が {rise:.2f} mm 浮く。傾き {p.door_tilt:g}° で内へ {door.RELEASE:g} mm 寄せて持ち上げる。")
    rep.expect(rise + f.gap < min(p.aa_cell_d)-2, "傾いたときに電池が通る")
    rep.add("箱の外寸と位置は別々に各軸 ±0.50 mm。印刷は XY 各面 ±0.15 mm、Z ±0.10 mm。摩耗は 0.05 mm と仮定。"
            "干渉量は mm³、距離は mm。自由位置の包絡には受けの壁を越す姿勢も含む。")
    rows, cases = [], {}
    for side, h in poses.items():
        foot = h["foot"]
        s, r = sweep(p, lid, foot), removal(p, lid, foot)
        c = cases[side] = stack(p, side, lid, foot)
        rep.expect(max(s["nominal"], s["fat"], s["holder"], s["cell"], s["rest"]) < ZERO, f"{side} 回転干渉 {s}")
        rep.expect(min(s["gap_holder"], s["gap_cell"]) > .15, f"{side} 箱または電池との余裕不足")
        rep.expect(r["lowest"] is not None and r["lowest"] <= p.door_tilt-5 and max(r["worst"], r["fat"]) < ZERO,
                   f"{side} 蓋の着脱 {r}")
        rep.expect(r["blocked"] > 1 and door.RELEASE > f.gap + FAT + .2, f"{side} 閉位置での横ずれ")
        rows.append([side, s["cases"], *[f"{s[k]:.6f}" for k in ("nominal","fat","holder","cell","rest","gap_holder","gap_cell")],
                     r["lowest"], f"{r['worst']:.6f}", f"{r['fat']:.6f}", f"{r['blocked']:.2f}"])
        rep.expect(min(c["fixed"], c["free"], c["rim"]) >= ANTENNA_LIMIT, f"{side} U5 離隔を全条件で保証できない")
        rep.expect(c["assembly"] < ZERO and min(c["inner"], c["fit"], c["seat"], c["lug"]) >= 0,
                   f"{side} 独立公差で箱と端子を収められない")
        rep.expect(max(c[k] for k in ("exit","exit_nom","holder","cell","band_hits","band_exit")) < ZERO,
                   f"{side} 最大包絡の干渉を排除できない")
        rep.expect(c["grip"] > 0 and c["seam"] < ROD, f"{side} 摩耗後の支点の掛かりと目地")
        rep.expect(c["finger_shift"] > 0 and c["finger8"] > 0, f"{side} 押し位置で指腹の逃げ不足")
    rep.table(["側","箱の条件数","回転","XY太り","箱","電池","貼付剥離","公称の箱まで","電池まで","外せる角度","外す","外す太り","閉じたまま移動"], rows)
    rep.add("回転は目標角＋1°まで1°刻み。独立公差の着脱は0.5°刻み、横移動14等分、持ち上げ11 mmを0.25 mm刻み。"
            "電池は突起まで帯の外径に広げた円柱と、帯と正極を所定の位置に置く形で比較した。")
    fields = {"fixed":"U5まで 四隅で拘束","free":"U5まで 天面基準・位置自由","rim":"U5まで 開口面基準・位置自由",
              "magnet":"U5から磁石穴まで","fit":"箱と受けの総すき間","inner":"箱内幅と帯の差","seat":"背高の箱の縁まで",
              "lug":"被覆下の余裕（自由位置）","assembly":"箱と受けの重なり","holder":"蓋と箱","cell":"蓋と円柱",
              "band_hits":"蓋と帯付き電池","seat_gap":"閉じた蓋から帯付き電池まで","cell_gap":"経路全体の最小距離",
              "exit_nom":"公称での抜き差し","exit":"円柱の抜き差し","band_exit":"帯付き電池の抜き差し",
              "finger8":"指腹径8の逃げ","finger12":"指腹径12の逃げ","finger_shift":"支点から3.6の位置で径12の逃げ",
              "grip":"片寄り時の掛かり","seam":"片寄り時の目地"}
    rep.table(["条件","左","右"], [[label, *[f"{cases[side][k]:.6f}" for side in ("left","right")]] for k,label in fields.items()])

    rep.add("### 閉じる力と5 N押し")
    nominal = latch(p)
    (pmin, weak), (pmax, strong) = magnetic_range(p)
    full = magnetic_range(p, p.door_tilt)[0][1]
    t0 = nominal["torque"] * DERATE
    mass = lid.volume()*PLA + 2*np.prod(p.door_magnet)*NDFEB
    unbalance = mass * .00981 * abs(analysis.centroid(lid)[0][0]-f.xh)
    cell_torque = max(CELL_G)*.00981*p.door_hinge
    rep.expect(weak > 3*(cell_torque + unbalance), f"閉じるトルク {weak:.2f} N·mm は3倍の余裕に届かない")
    rep.expect(full > 3*unbalance, "傾けた位置からの戻りが弱い")
    rep.expect(strong/(f.xh-f.x0-1) < 8, "縁での操作力が8 N以上")
    rep.expect(weak >= LOAD*p.door_hinge, "電池側から5 Nで押すと蓋が傾く")
    rep.add(f"磁石は片側 N35 10×5×1 と N45 10×5×3 を各2個。平行な磁石の近似で、"
            f"1組の横力は公称 {nominal['pull']:.2f} N、想定範囲 {pmin:.2f}〜{pmax:.2f} N。"
            f"閉じるトルクは公称の8割で {t0:.3f} N·mm、感度計算で {weak:.3f}〜{strong:.3f} N·mm。"
            f"傾けた状態の下側は {full:.2f} N·mm。31 gの単三が載ると {cell_torque:.2f} N·mm。")
    rep.table(["位置","腕 mm","弱 N","公称×0.8 N","強 N"], [
        [name, f"{arm:.2f}", *[f"{t/arm:.2f}" for t in (weak,t0,strong)]]
        for name,arm in (("外縁から1 mm",f.xh-f.x0-1),("指腹径12",3.6),("電池の中心",p.door_hinge),("反対端",f.x1-f.xh))])
    r, height = door.CONE
    travel = 2*CYCLES*(a*r*.7 + door.RELEASE)
    rep.add(f"支点一つで5 Nを受ける単純な片持ちの根元応力は {4*LOAD*height/(math.pi*r**3):.2f} MPa。"
            f"300往復で接触面が滑る距離の目安は {travel:.0f} mm。積層面の疲労、衝撃、摩耗係数は未測定。")
    fem = door_fem.press(p, LOAD)
    gap = min(c["seat_gap"] for c in cases.values())
    rows = []
    for name,v in fem.items():
        if name == "model":
            continue
        rep.expect(v["seat"] > 0 and v["peak"] < gap, f"{name} 5 Nでの余裕を確認できない")
        rows.append([name, *[f"{v[k]:.4f}" for k in ("rise","peak","seat")], f"{100*v['strain']:.3f}"])
    rep.add(f"弾性率 {door_fem.E_XY:g} MPa、節点 {fem['model']['nodes']}。支点2点と内縁の受け3か所を固定し8 mm角を押した。")
    rep.table(["荷重位置","軸下の変位 mm","最大変位 mm","受け反力 N","主ひずみ99.9百分位 %"],rows)
    thick = walls(p, poses["left"]["foot"], lid)
    rep.expect(min(v for n,v in thick if "溝" not in n) >= WALL_MIN-.001, "磁石の壁または受けが薄い")
    rep.table(["測定箇所","厚み mm"], [[name, f"{value:.3f}"] for name,value in thick])

    rep.add("### 直径1 mmの棒と押さえ板")
    rows = []
    for side, h in poses.items():
        hit = rod_examples(p,h["foot"],lid)
        rep.add(f"- {side} 正極突起へ15°から入る棒の干渉は箱とベース {hit['block']:.4f}、蓋 {hit['closed']:.4f}、正極側 {hit['plus']:.4f} mm³。")
        rep.expect(hit["block"] >= ZERO or hit["plus"] < ZERO, f"{side} 蓋を外すと棒が電池端に届く")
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


def roads(layers, name: str, p) -> dict:
    """スライス結果（G-code の線）で、電池蓋まわりの細い所が 2 本以上の外周で刷られているかを数える。

    layers は印刷の座標（黒ベースは、底へ足した foot_extra の分だけ高い。右手は左右が逆）。
    返す値の名前は _perimeters で終わり、estimate.py が 2 本未満を不合格にする。
    """
    from .toolpaths import _walls

    f = door.frame(p)
    sign = -1 if name.startswith("right_") else 1
    lift = p.foot_extra
    boxes = door.magnet_boxes(p, door.MAGNET_FIT)

    def count(z, a, b):
        z = round(round((z + lift) / p.layer) * p.layer, 3)
        return _walls(layers[z], (sign * a[0], a[1]), (sign * b[0], b[1]), end_radius=0.08)

    out = {}
    zs = [boxes["lid"][0][4] + 0.5, (boxes["lid"][0][4] + boxes["lid"][0][5]) / 2, boxes["lid"][0][5] - 0.5]
    if name == "door_fit_test":
        edges = [a[0] for a, b, w, k in layers[0.4] if k == "Outer wall" and min(a[1], b[1]) < 0 < max(a[1], b[1])]
        if abs(max(edges) - min(edges) - 34.742) > .002:
            raise ValueError("試験片の外側の線の間隔")
    if name.endswith("_foot") or name == "door_fit_test":
        skins, pads = [], []
        for x0, x1, y0, y1, _z0, _z1 in boxes["base"]:
            ym = (y0 + y1) / 2
            skins += [count(z, (x1 - 0.2, ym), (f.back + 0.2, ym)) for z in zs]
            pads += [count(z, (x0 - 1.6, ym), (x0 + 0.2, ym)) for z in zs]
        out["magnet_skin_perimeters"] = min(skins)
        out["magnet_back_perimeters"] = min(pads)
        out["ledge_perimeters"] = min(count(f.zb + door.LAND + 0.7, (f.ledge - 0.3, y), (f.far + 1.2, y))
                                      for y in (f.cy - 15, f.cy, f.cy + 15))
        out["roof_perimeters"] = min(count(f.zb + door.POCKET_WALL + 2.8, (f.back + 0.3, y), (f.back + 3.2, y))
                                     for y in (f.cy - 15, f.cy, f.cy + 15))
    if name == "battery_door":
        skins, backs, ends = [], [], []
        for x0, x1, y0, y1, _z0, _z1 in boxes["lid"]:
            ym = (y0 + y1) / 2
            xm = (x0 + x1) / 2
            skins += [count(z, (f.riser[0] - 0.2, ym), (x0 + 0.2, ym)) for z in zs]
            backs += [count(z, (x1 - 0.2, ym), (f.riser[1] + 0.2, ym)) for z in zs]
            ends += [count(z, (xm, y1 - 0.2), (xm, y1 + door.RISER_PAD + 0.2)) for z in zs]
        out["riser_skin_perimeters"] = min(skins)
        out["riser_back_perimeters"] = min(backs)
        out["riser_end_perimeters"] = min(ends)
    return out
