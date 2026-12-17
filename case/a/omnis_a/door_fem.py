"""閉位置の蓋の線形弾性。支持点を固定した場合に限る。離れる方向の反力も記録する。"""
from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache

import numpy as np
import scipy.sparse as sp
import shapely
from scipy.sparse.linalg import splu

from . import door

# Bambu Lab PLA Basic の技術資料 V2.0（造形面内の値）。
E_XY = 2680.0            # 引張弾性率 MPa
TENSILE_XY = 39.0        # 引張強さ MPa
NU = 0.35                # ポアソン比の仮定

_CORNERS = np.array([[i, j, k] for k in (-1, 1) for j in (-1, 1) for i in (-1, 1)], dtype=float)
_GAUSS = _CORNERS / np.sqrt(3.0)


def _elastic() -> np.ndarray:
    lam = E_XY * NU / ((1 + NU) * (1 - 2 * NU))
    mu = E_XY / (2 * (1 + NU))
    d = np.zeros((6, 6))
    d[:3, :3] = lam
    d[np.arange(3), np.arange(3)] += 2 * mu
    d[np.arange(3, 6), np.arange(3, 6)] = mu
    return d


def _b(point, size) -> tuple[np.ndarray, np.ndarray]:
    """点 (ξ, η, ζ) でのひずみ行列。節点の変位 24 個の分と、曲げの形 9 個の分。"""
    grad = np.empty((8, 3))
    for n, c in enumerate(_CORNERS):
        terms = 1 + c * point
        for a in range(3):
            others = [terms[b] for b in range(3) if b != a]
            grad[n, a] = c[a] * others[0] * others[1] / 8 * 2 / size[a]
    b = np.zeros((6, 24))
    for n in range(8):
        gx, gy, gz = grad[n]
        b[:, 3 * n:3 * n + 3] = [[gx, 0, 0], [0, gy, 0], [0, 0, gz], [gy, gx, 0], [0, gz, gy], [gz, 0, gx]]
    g = np.zeros((6, 9))
    for a in range(3):                      # 形 1 - ξ_a² の勾配は、a の向きだけ
        slope = -2 * point[a] * 2 / size[a]
        rows = {0: [(0, 0), (3, 1), (5, 2)], 1: [(1, 1), (3, 0), (4, 2)], 2: [(2, 2), (4, 1), (5, 0)]}[a]
        for row, comp in rows:
            g[row, 3 * a + comp] = slope
    return b, g


@lru_cache(maxsize=None)
def _element(size: tuple[float, float, float]) -> tuple[np.ndarray, np.ndarray]:
    """剛性行列（24 × 24）と、角 8 か所のひずみを節点の変位から求める行列（8 × 6 × 24）。"""
    d = _elastic()
    kuu, kua, kaa = np.zeros((24, 24)), np.zeros((24, 9)), np.zeros((9, 9))
    weight = np.prod(size) / 8
    for q in _GAUSS:
        b, g = _b(q, size)
        kuu += b.T @ d @ b * weight
        kua += b.T @ d @ g * weight
        kaa += g.T @ d @ g * weight
    back = np.linalg.solve(kaa, kua.T)
    recover = np.stack([b - g @ back for b, g in (_b(c, size) for c in _CORNERS)])
    return kuu - kua @ back, recover


def lines(lo: float, hi: float, snaps, coarse: float, zones=()) -> np.ndarray:
    """lo から hi までの格子線。snaps の位置には必ず線を置き、zones = [(a, b, 幅)] の中は細かく切る。"""
    cuts = sorted({round(v, 6) for v in (lo, hi, *snaps, *(z for a, b, _ in zones for z in (a, b))) if lo <= v <= hi})
    out = [cuts[0]]
    for a, b in zip(cuts, cuts[1:]):
        if b - a < 1e-6:
            continue
        mid = (a + b) / 2
        step = min([h for za, zb, h in zones if za <= mid <= zb], default=coarse)
        n = max(1, int(np.ceil((b - a) / step - 1e-9)))
        out += list(a + (b - a) * np.arange(1, n + 1) / n)
    return np.array(out)


@dataclass
class Model:
    xs: np.ndarray
    ys: np.ndarray
    zs: np.ndarray
    solid: np.ndarray            # 要素が実材かどうか（nx, ny, nz）
    node_id: np.ndarray          # 格子の節点 → 詰めた番号（使わない節点は -1）
    xyz: np.ndarray              # 詰めた節点の座標
    elements: np.ndarray         # 要素ごとの節点 8 個
    sizes: np.ndarray            # 要素ごとの寸法
    cells: np.ndarray            # 要素ごとの格子の位置
    stiffness: sp.csr_matrix

    @property
    def dof(self) -> int:
        return 3 * len(self.xyz)

    def nodes(self, lo, hi) -> np.ndarray:
        """直方体 lo〜hi に入る節点。"""
        lo, hi = np.asarray(lo, dtype=float) - 1e-6, np.asarray(hi, dtype=float) + 1e-6
        return np.flatnonzero(np.all((self.xyz >= lo) & (self.xyz <= hi), axis=1))

    def face_load(self, axis: int, side: int, lo, hi, total: float, direction) -> np.ndarray:
        """lo〜hi に中心が入る、axis に垂直で外（side の向き）に空いた面へ、合計 total の力を一様に掛ける。"""
        lo, hi = np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
        shape = self.solid.shape
        force = np.zeros(self.dof)
        chosen = []
        for e, (i, j, k) in enumerate(self.cells):
            nb = [i, j, k]
            nb[axis] += side
            if 0 <= nb[axis] < shape[axis] and self.solid[tuple(nb)]:
                continue
            ids = self.elements[e]
            on_face = ids[_CORNERS[:, axis] == side]
            centre = self.xyz[on_face].mean(axis=0)
            if np.all(centre >= lo - 1e-6) and np.all(centre <= hi + 1e-6):
                others = [a for a in range(3) if a != axis]
                chosen.append((on_face, self.sizes[e][others[0]] * self.sizes[e][others[1]]))
        if not chosen:
            raise ValueError("力を掛ける面がありません")
        area = sum(a for _, a in chosen)
        direction = np.asarray(direction, dtype=float)
        for on_face, a in chosen:
            for n in on_face:
                force[3 * n:3 * n + 3] += direction * total * a / area / 4
        return force

    def factor(self, fixed) -> "Solver":
        """fixed の自由度を拘束した剛性行列を分解しておく（荷重を変えて何度も解くため）。"""
        return Solver(self, np.array(sorted(fixed), dtype=int))

    def solve(self, force: np.ndarray, fixed: dict[int, float]) -> np.ndarray:
        """fixed = {自由度: 変位} を拘束して解く。"""
        solver = self.factor(fixed.keys())
        return solver(force, np.array([fixed[int(i)] for i in solver.idx]))

    def reactions(self, u: np.ndarray, force: np.ndarray) -> np.ndarray:
        return self.stiffness @ u - force

    def strain(self, u: np.ndarray) -> np.ndarray:
        """節点ごとの最大主ひずみ（まわりの要素の角の値の平均）。"""
        total = np.zeros((len(self.xyz), 6))
        count = np.zeros(len(self.xyz))
        keys = np.round(self.sizes, 6)
        for key in np.unique(keys, axis=0):
            pick = np.flatnonzero(np.all(keys == key, axis=1))
            _, recover = _element(tuple(key))
            ids = self.elements[pick]
            ue = u[(3 * ids[:, :, None] + np.arange(3)).reshape(len(pick), 24)]
            eps = np.einsum("cij,ej->eci", recover, ue)          # 要素, 角, 6 成分
            np.add.at(total, ids.ravel(), eps.reshape(-1, 6))
            np.add.at(count, ids.ravel(), 1)
        eps = total / count[:, None]
        tensor = np.zeros((len(eps), 3, 3))
        for a in range(3):
            tensor[:, a, a] = eps[:, a]
        for (a, b), col in (((0, 1), 3), ((1, 2), 4), ((2, 0), 5)):
            tensor[:, a, b] = tensor[:, b, a] = eps[:, col] / 2
        return np.linalg.eigvalsh(tensor)[:, -1]


class Solver:
    def __init__(self, model: Model, idx: np.ndarray):
        self.model, self.idx = model, idx
        self.free = np.setdiff1d(np.arange(model.dof), idx)
        k = model.stiffness
        self.coupling = k[self.free][:, idx]
        self.lu = splu(k[self.free][:, self.free].tocsc())

    def __call__(self, force: np.ndarray, values=None) -> np.ndarray:
        u = np.zeros(self.model.dof)
        rhs = force[self.free]
        if values is not None:
            u[self.idx] = values
            rhs = rhs - self.coupling @ np.asarray(values, dtype=float)
        u[self.free] = self.lu.solve(rhs)
        return u


def _mask(solid, zs, xs, ys) -> np.ndarray:
    """各層のまん中の高さで立体を切り、要素の中心が断面の中にあるかを調べる。"""
    xc, yc = (xs[:-1] + xs[1:]) / 2, (ys[:-1] + ys[1:]) / 2
    gx, gy = np.meshgrid(xc, yc, indexing="ij")
    out = np.zeros((len(xc), len(yc), len(zs) - 1), dtype=bool)
    for k, z in enumerate((zs[:-1] + zs[1:]) / 2):
        inside = np.zeros(gx.shape, dtype=bool)
        for ring in solid.slice(float(z)).to_polygons():
            if len(ring) >= 3:
                inside ^= shapely.contains_xy(shapely.Polygon(ring), gx, gy)
        out[:, :, k] = inside
    return out


def build(solid, xs, ys, zs) -> Model:
    mask = _mask(solid, zs, xs, ys)
    cells = np.argwhere(mask)
    nx, ny, nz = len(xs), len(ys), len(zs)
    grid = lambda i, j, k: (i * ny + j) * nz + k                     # noqa: E731
    corner = ((_CORNERS + 1) / 2).astype(int)
    raw = np.stack([grid(cells[:, 0] + c[0], cells[:, 1] + c[1], cells[:, 2] + c[2]) for c in corner], axis=1)
    used, elements = np.unique(raw, return_inverse=True)
    elements = elements.reshape(raw.shape)
    node_id = np.full(nx * ny * nz, -1)
    node_id[used] = np.arange(len(used))
    i, rest = np.divmod(used, ny * nz)
    j, k = np.divmod(rest, nz)
    xyz = np.column_stack([xs[i], ys[j], zs[k]])
    sizes = np.column_stack([np.diff(xs)[cells[:, 0]], np.diff(ys)[cells[:, 1]], np.diff(zs)[cells[:, 2]]])
    rows, cols, vals = [], [], []
    keys = np.round(sizes, 6)
    for key in np.unique(keys, axis=0):
        pick = np.flatnonzero(np.all(keys == key, axis=1))
        ke, _ = _element(tuple(key))
        dofs = (3 * elements[pick][:, :, None] + np.arange(3)).reshape(len(pick), 24)
        rows.append(np.repeat(dofs, 24, axis=1).ravel())
        cols.append(np.tile(dofs, (1, 24)).ravel())
        vals.append(np.tile(ke.ravel(), len(pick)))
    n = 3 * len(xyz)
    k = sp.coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)).tocsr()
    return Model(xs, ys, zs, mask, node_id, xyz, elements, sizes, cells, k)


def _fix(nodes, comps=(0, 1, 2), value=0.0) -> dict[int, float]:
    return {3 * int(n) + c: value for n in nodes for c in comps}


def deformed_cell_gap(p, model, motion):
    """Lower bound for the displaced brick mesh, including lateral movement.

    Bound each deformed trilinear element by its eight corners. Sweep a full
    maximum cylinder, even across the button and between the ribbon loops.
    The bound applies to this mesh, not the curved, unmeshed solid.
    """
    from . import door_checks as audit
    f = door.frame(p)
    displaced = (model.xyz+motion.reshape(-1,3))[model.elements]
    low, high = displaced.min(axis=1), displaced.max(axis=1)
    play = p.aa_play + audit.FAT + audit.WEAR
    dx = f.w/2+play-door.HOLDER.wall-f.radius+audit.FAT
    dy = p.aa_end_play+2*audit.FAT+audit.WEAR+.20
    plus = f.box_y[1]-door.HOLDER.end-.8
    bottom = f.axis-p.door_ribbon-p.aa_axis_tol-.14-2*audit.Z_PRINT-2*audit.WEAR
    top = f.axis-p.door_ribbon+p.aa_axis_tol+door.STRAP_LIFT+3*audit.Z_PRINT+audit.WEAR
    lo = np.array((f.cx-dx,plus-max(p.aa_cell_l)-dy,bottom))
    hi = np.array((f.cx+dx,plus+dy,top))
    gaps = np.maximum(lo-high,low-hi)
    x,y,z = gaps.T
    radial = np.hypot(np.maximum(x,0),np.maximum(z,0))-f.radius-p.door_ribbon
    # A negative value means the boxes overlap, not proof of a collision.
    return float(np.min(np.maximum(y,radial)))


def test_supports(p, solid, coarse):
    """座、段、内側の縁で位置を固定した楽観側の対照。力と変位は机の座標で表す。"""
    f = door.frame(p)
    x0,y0,z0,x1,y1,z1 = solid.bounding_box()
    xs = lines(x0,x1,[5.4,6.16,7.30,8.34,16.95,17.47,17.99,22.1,22.9,33.55,33.65],coarse)
    ys = lines(y0,y1,[f.cy+v for v in (-28.2,-27.4,-26.73,-26.20,-25.56,-24.70,-18,-14,-4.8,4.8,14,18,24.70,25.56,26.20,26.73,27.4,28.2)],coarse*1.35)
    zs = lines(z0,z1,[f.zb+h for h in (1.4,2.2,2.6,3.,3.4,3.8,4.8)],coarse)
    m=build(solid,xs,ys,zs)
    x,y,z=m.xyz.T-[ [0.],[f.cy],[f.zb] ]
    groups=dict(bearing=(abs(y)>=27.39)&(abs(x-f.xh)<.41)&(z>=2.59),
                edge=(x>=33.549)&(x<=33.651)&(abs(z-3.4)<.01)&
                ((abs(abs(y)-7)<2.)|(abs(abs(y)-22)<2.)),
                jaw=(abs(abs(y)-26.2)<.01)&(abs(x-17.47)<.01)&(abs(z-3.)<.01),
                keys=(abs(y)>=13.99)&(abs(y)<=18.01)&(x<5.41)&(abs(z-3.4)<.01))
    for missed in (False,True):
        sets={key: np.flatnonzero(val & ((y<=0.) if missed else True)) for key,val in groups.items()}
        assert all(len(a) for a in sets.values())
        solve=m.factor(_fix(np.concatenate(list(sets.values()))))
        for name,cx,cy,force in (("centre",f.cx,0,5),("corner",32.,24.,5),
                                 ("press",12.,0.,5),("short",24.,26.,5),("pry",32.,24.,-5)):
            load=m.face_load(2,-1,(cx-2,f.cy+cy-2,z0-.01),(cx+2,f.cy+cy+2,z0+.01),force,(0,0,1))
            u=solve(load)
            reaction=m.reactions(u,load).reshape(-1,3)
            if max(abs(u))>20 or np.linalg.norm(reaction.ravel()[solve.free])>1.e-3:
                raise ValueError("支持点と格子の連結を再確認してください")
            yield dict(step=coarse,missing=missed,load=name,nodes=len(x),
                       max_z=max(abs(u[2::3])),gap=deformed_cell_gap(p,m,u),
                       strain=max(m.strain(u)),
                       reactions={key:reaction[v,2].sum() for key,v in sets.items()})
        del solve


if __name__=="__main__":
    import json
    from .params import DEFAULT
    from .rocker_motion import meshes
    lid,_=meshes(DEFAULT)
    for size in (.9,.7):
        for result in test_supports(DEFAULT,lid,size):
            print(json.dumps(result),flush=True)
