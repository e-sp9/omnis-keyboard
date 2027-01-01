"""形を作るための小さな道具。manifold3d の上に載せている。"""

from __future__ import annotations

import itertools
import math
from typing import Iterable, Sequence

import numpy as np
from manifold3d import CrossSection, Error, JoinType, Manifold, Mesh

BIG = 600.0   # 「十分に大きい」箱の半分の大きさ
EPS = 0.02    # 面をぴったり重ねないための食い込み
TINY = 0.01   # これより短い辺は輪郭から落とす


def unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


class Plane:
    """半空間 n·p <= d。n は外向きの単位ベクトル。"""

    __slots__ = ("n", "d")

    def __init__(self, n, d: float):
        self.n = unit(n)
        self.d = float(d)

    @classmethod
    def through(cls, n, point) -> "Plane":
        n = unit(n)
        return cls(n, float(n @ np.asarray(point, dtype=float)))

    def shifted(self, delta: float) -> "Plane":
        """外向きに delta だけ動かす（負なら内へ）。"""
        return Plane(self.n, self.d + delta)

    def moved(self, rot: np.ndarray, trans: np.ndarray) -> "Plane":
        """p' = rot·p + trans で写した半空間。"""
        n2 = rot @ self.n
        return Plane(n2, self.d + float(n2 @ trans))

    def value(self, point) -> float:
        """点から面までの符号つき距離（外が正）。"""
        return float(self.n @ np.asarray(point, dtype=float)) - self.d


def chamfer(a: Plane, b: Plane, c: float) -> Plane:
    """a と b の稜を、両方の面で稜から c のところを通る面で落とす。"""
    s = a.n + b.n
    length = float(np.linalg.norm(s))
    cos_half = length / 2.0
    sin_half = math.sqrt(max(0.0, 1.0 - cos_half * cos_half))
    return Plane(s / length, (a.d + b.d) / length - c * sin_half)


def convex(planes: Iterable[Plane], bound: float = BIG) -> Manifold:
    """半空間の共通部分（凸多面体）。"""
    m = Manifold.cube((2 * bound, 2 * bound, 2 * bound), center=True)
    for pl in planes:
        m = m.trim_by_plane(tuple(-pl.n), -pl.d)
    return m


def support_planes(points, tol: float = 1e-6, chunk: int = 20000) -> list[Plane]:
    """点の集まりを囲む凸包の面（外向きの半空間）を、3 点の組をすべて調べて求める。

    Manifold.hull_points（QuickHull）は、同じ面に載る点の多い集まりで、いちばん外の点を落とした形や、
    凸でない形を返すことがある（右手のアッパーケースの凸包で起きた）。点が数十個なら、すべての 3 点の組の面の
    うち、ほかの点がどれも内側（tol まで）にあるものを集めれば、凸包の面がそろう。

    同じ面から出た平面は、入力のどの点でも面からの距離の差が tol 以内のものだけを 1 枚にまとめる
    （向きの差でまとめると、浅い稜をはさむ別の面まで消える）。3 点の組は chunk 個ずつ作って調べる。
    点が一直線や 1 枚の平面（斜めの平面も）に並ぶとき、面が 4 枚そろわないときは ValueError を出す（そのまま
    convex に渡すと、大きな立方体や厚みのない形が返る）。平面に並ぶかは、丸める前の点で見る。
    """
    raw = np.asarray(points, dtype=float).reshape(-1, 3)
    if len(raw) < 4:
        raise ValueError(f"凸包を作るには 4 点以上が要ります（{len(raw)} 点）")
    # 丸める前の点が 3 次元に広がっているか（いちばん合う平面から、いちばん離れた点の距離が tol を超えるか）。
    # 斜めの平面に並ぶ点は、小数 9 桁に丸めると平面から外れて、面が 4 枚以上そろうことがあるので、先に見る
    centred = raw - raw.mean(axis=0)
    normal = np.linalg.svd(centred, full_matrices=False)[2][-1]
    if float(np.abs(centred @ normal).max()) <= tol:
        raise ValueError("点が一直線か 1 枚の平面に並んでいて、凸包が立体になりません")
    pts = np.unique(np.round(raw, 9), axis=0)
    n = len(pts)
    triples = itertools.combinations(range(n), 3)
    found = {1.0: ([], []), -1.0: ([], [])}          # 向き -> (法線, 原点からの距離)
    while True:
        part = np.array(list(itertools.islice(triples, chunk)), dtype=int).reshape(-1, 3)
        if len(part) == 0:
            break
        a, b, c = pts[part[:, 0]], pts[part[:, 1]], pts[part[:, 2]]
        cross = np.cross(b - a, c - a)
        length = np.linalg.norm(cross, axis=1)
        keep = length > 1e-9
        normals = cross[keep] / length[keep][:, None]
        offsets = np.einsum("ij,ij->i", normals, a[keep])
        side = pts @ normals.T - offsets
        for sign in (1.0, -1.0):
            ok = (sign * side).max(axis=0) <= tol
            found[sign][0].append(sign * normals[ok])
            found[sign][1].append(sign * offsets[ok])
    out: list[Plane] = []
    kept = np.zeros((0, n))                             # 採った面の、入力の点ごとの距離
    for sign in (1.0, -1.0):
        normals, offsets = np.concatenate(found[sign][0]), np.concatenate(found[sign][1])
        for nv, dv in zip(normals, offsets):
            dist = pts @ nv - dv
            if len(kept) and float(np.abs(kept - dist).max(axis=1).min()) <= tol:
                continue
            kept = np.vstack([kept, dist])
            out.append(Plane(nv, dv))
    if len(out) < 4:
        raise ValueError(f"点が一直線か 1 枚の平面に並んでいて、凸包の面が {len(out)} 枚しかありません")
    return out


def point_hull(points, tol: float = 1e-6) -> Manifold:
    """点の集まりの凸包。Manifold.hull_points の結果の外に残った点があれば、作り直す。

    点が多い（STL の頂点など）ときに使う。作り直すときは、いろいろな向き（球面上に 4000 方向）で
    いちばん外にある点と、外に残った点だけで support_planes を求め、すべての点が内側（tol まで）に
    入るまで、外に残った点を足して繰り返す。
    """
    pts = np.asarray(points, dtype=float)
    m = Manifold.hull_points(pts)

    def outside_of(planes_n: np.ndarray, planes_d: np.ndarray) -> np.ndarray:
        return pts[(pts @ planes_n.T - planes_d).max(axis=1) > tol]

    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(float)
    t = np.asarray(mesh.tri_verts)
    cross = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    length = np.linalg.norm(cross, axis=1)
    ok = length > 1e-9
    normals = cross[ok] / length[ok][:, None]
    if len(outside_of(normals, np.einsum("ij,ij->i", normals, v[t[ok, 0]]))) == 0:
        return m
    k = np.arange(4000) + 0.5
    phi = np.arccos(1.0 - 2.0 * k / 4000.0)
    theta = math.pi * (1.0 + math.sqrt(5.0)) * k
    dirs = np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], axis=1)
    cand = pts[np.unique((pts @ dirs.T).argmax(axis=0))]
    for _ in range(6):
        planes = support_planes(cand, tol)
        rest = outside_of(np.array([pl.n for pl in planes]), np.array([pl.d for pl in planes]))
        if len(rest) == 0:
            return convex(planes)
        cand = np.vstack([cand, rest])
    raise RuntimeError("凸包を作れませんでした")


def affine(rot: np.ndarray, trans: np.ndarray) -> np.ndarray:
    m = np.zeros((3, 4))
    m[:, :3] = rot
    m[:, 3] = trans
    return m


def move(m: Manifold, rot: np.ndarray, trans: np.ndarray) -> Manifold:
    return m.transform(affine(rot, trans))


def rot_z(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_y(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_x(deg: float) -> np.ndarray:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


# ---- 2次元の輪郭 ---------------------------------------------------------------

def section(points: Sequence[Sequence[float]]) -> CrossSection:
    return CrossSection([np.asarray(points, dtype=float)])


def rect(cx: float, cy: float, w: float, h: float, rot_deg: float = 0.0) -> CrossSection:
    """中心 (cx, cy)、幅 w、奥行き h の長方形。rot_deg は中心まわりの回転。"""
    hw, hh = w / 2.0, h / 2.0
    pts = np.array([[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]])
    a = math.radians(rot_deg)
    r = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return section(pts @ r.T + np.array([cx, cy]))


def rect_corners(cx: float, cy: float, w: float, h: float, rot_deg: float = 0.0) -> np.ndarray:
    return np.asarray(rect(cx, cy, w, h, rot_deg).to_polygons()[0])


def grow(cs: CrossSection, delta: float, round_: bool = False) -> CrossSection:
    """輪郭を delta だけ太らせる（負なら痩せさせる）。角はとがらせたまま。"""
    if abs(delta) < 1e-9:
        return cs
    if round_:
        return cs.offset(delta, JoinType.Round, 2.0, 64)
    return cs.offset(delta, JoinType.Miter, 4.0).simplify(TINY)


def close_gaps(cs: CrossSection, gap: float) -> CrossSection:
    """幅が 2·gap より細いすき間を埋める。"""
    return grow(grow(cs, gap), -gap)


def union_all(items: Iterable):
    out = None
    for it in items:
        out = it if out is None else out + it
    return out


def prism(cs: CrossSection, z0: float, z1: float) -> Manifold:
    """輪郭を z0 から z1 まで押し出す。"""
    return cs.extrude(z1 - z0).translate((0.0, 0.0, z0))


def loft(cs_low: CrossSection, z_low: float, cs_high: CrossSection, z_high: float) -> Manifold:
    """2枚の凸な輪郭を結ぶ錐台。"""
    pts = []
    for cs, z in ((cs_low, z_low), (cs_high, z_high)):
        for poly in cs.to_polygons():
            for x, y in poly:
                pts.append((x, y, z))
    return Manifold.hull_points(np.asarray(pts, dtype=float))


def box(x0, x1, y0, y1, z0, z1) -> Manifold:
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def planar_slice(solid: Manifold, z: float):
    """Build an even-odd section, including nested holes and disjoint islands."""
    from functools import reduce
    import shapely as sh

    rings = (sh.Polygon(ring) for ring in solid.slice(z).to_polygons())
    return reduce(sh.symmetric_difference, rings, sh.Polygon())


def polygons(cs: CrossSection) -> list[np.ndarray]:
    return [np.asarray(p, dtype=float) for p in cs.to_polygons()]


def weld(m: Manifold, tol: float = 1e-3) -> Manifold:
    """tol より近い頂点を 1 つにまとめ、つぶれた三角形を捨てた形。

    多くの面がほぼ 1 点で交わる所には、1e-4 mm ほど離れた頂点と細い三角形ができ、STL（単精度）に
    書くと閉じた形でなくなる。まとめた結果が閉じた形にならなければ、元の形を返す。
    """
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(float)
    t = np.asarray(mesh.tri_verts)
    key = np.round(v / tol).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    merged = np.zeros((len(uniq), 3))
    count = np.zeros(len(uniq))
    np.add.at(merged, inv, v)
    np.add.at(count, inv, 1.0)
    merged /= count[:, None]
    tri = inv[t]
    tri = tri[(tri[:, 0] != tri[:, 1]) & (tri[:, 1] != tri[:, 2]) & (tri[:, 0] != tri[:, 2])]
    out = Manifold(Mesh(vert_properties=merged.astype(np.float32), tri_verts=tri.astype(np.uint32)))
    return out if out.status() == Error.NoError and not out.is_empty() else m


def slab_yz(outline, x, thick):
    """A profile in the y-z plane of the print with a thickness along x."""
    # (u, v, w) = (y, z, x), a cyclic change of the axes.
    import shapely as sh
    turn = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
    ring = sh.geometry.polygon.orient(sh.Polygon(outline)).exterior.coords[:-1]
    return move(prism(section(ring), x - thick / 2, x + thick / 2), turn, np.zeros(3))
