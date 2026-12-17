"""電池蓋を、直方体の要素を並べた線形弾性の有限要素法で確かめる。

板の式では、電池の逃げで薄くなった中央、外側の帯の厚み、立ち上がりの効きが分からない。
ここでは STL と同じ形（door.door）を格子に切り、底面を指で押したときのたわみを解く。

- 中央を押す：電池の軸の真下、前後の中央を 5 N で押す。蓋の内面が電池へ近づく量を見る。
- 角を押す：内側の長辺の端を 5 N で押す。

蓋は、前後の端の支点 2 個（上下と前後左右）と、内側の長辺の受け（上下）で支える。押す向きの荷重では
受けに押し付けられるので、受けは両方向の拘束として扱い、反力の向きを確かめる。

要素は 8 節点の直方体に、曲げの形を足したもの（非適合モード）。曲げを数層の要素で正しく表せる。
ひずみは要素の角で求めて節点で平均し、最大主ひずみの最大値を取る。
"""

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


def lid_model(p, coarse: float = 0.6) -> Model:
    """蓋（閉じた位置、机の座標）の格子。"""
    f = door.frame(p)
    solid = door.door(p)
    x0, y0, z0, x1, y1, z1 = solid.bounding_box()
    xs = lines(x0, x1, [f.x0, door.CAM_X, door.CAM_X+p.door_leaf[0], *door.DOG[:3],
                        f.xh, f.cx, f.cx - 2.0, f.cx + 2.0, f.x1-(door.FAR_TOP-door.LAND)], coarse)
    spans = [v for span in door.dog_spans(p) for v in span]
    ys = lines(y0,y1,[f.cy, f.cy-4, f.cy+4, f.y0+.38, f.y1-.38, *spans],coarse*1.5)
    zs = lines(z0,z1,[f.zh, f.zb+p.door_skin, f.zb+door.FAR_TOP, f.zb+door.PRESS_TOP,
                      f.zb+door.STRIP_TOP, f.zb+door.DOG[3], f.zb+p.door_leaf[2]],coarse*1.3)
    return build(solid, xs, ys, zs)


def spring(p, step=.32):
    """蓋裏の板ばねの面内方向の先端剛性と、単位変位あたりのひずみ。"""
    f = door.frame(p)
    low = f.zb+door.STRIP_TOP
    m = door.leaf(p)
    x0,y0,_,x1,y1,z1 = m.bounding_box()
    mesh = build(m,lines(x0,x1,[],step),lines(y0,y1,[],2*step),lines(low,z1,[],step))
    fixed = _fix(mesh.nodes((x0,y0,low),(x1,y1,low)))
    force = mesh.face_load(2,1,(x0,y0,z1),(x1,y1,z1),1,(1,0,0))
    u = mesh.solve(force,fixed)
    k = 1/np.dot(u,force)
    return float(k),float(mesh.strain(k*u).max())


def effort(p, step=.32):
    """たわみ量をFEMで求めた剛性で力に変換。移動方向に逆らう摩擦を加える。"""
    f = door.frame(p)
    k, strain = spring(p,step)
    cases = {}
    for name,xy,z,mu,modulus in (("loose",-.35,.25,.05,.65),("nominal",0.,0.,.2,1.),
                                ("tight",.3,-.2,.35,1.1),("frictionless",0.,0.,0.,1.)):
        torques, disps = [], []
        angles = np.arange(0,p.door_tilt+.001,.05)
        for angle in angles:
            a = np.radians(angle)
            c,s = np.cos(a),np.sin(a)
            disp,slope,x,zarm = door.cam_contact(p,angle,0.,xy,z)
            # At opening, +X is towards the cell. The roof normal points
            # (+slope, -1) and friction resists the tangent (+1,+slope).
            fx, fz = slope-mu, -1-mu*slope
            factor = k*modulus*disp/(fx*c-fz*s)
            torques.append(max(0.,factor*(x*fz-zarm*fx)))
            disps.append(disp)
        i = int(np.argmax(torques))
        cases[name] = dict(deflection_mm=float(max(disps)), strain=float(max(disps)*strain),
                           MPa=float(max(disps)*strain*E_XY*modulus),peak_deg=float(angles[i]),
                           torque_Nmm=float(torques[i]), finger_N=float(torques[i]/3.6),
                           edge_N=float(torques[i]/(f.xh-f.x0-1)), cell_N=float(torques[i]/p.door_hinge),
                           end_N=float(torques[i]/(f.x1-f.xh)))
    return dict(k_N_mm=k,strain_per_mm=strain,cases=cases)


def press(p, load: float = 5.0, model: Model | None = None) -> dict:
    """底面を外から load で押す。返すのは荷重ごとの、蓋の内面の動きと反力、ひずみ。"""
    f = door.frame(p)
    m = model or lid_model(p)
    ends = []
    for y in (f.y0+.38,f.y1-.38):
        z = f.zb+door.PRESS_TOP
        contact = m.nodes((f.xh-.02,y-.02,z),(f.xh+door.PIVOT[1],y+.02,z))
        if not len(contact):
            raise ValueError("支点の面に節点がない")
        ends.append(contact)
    z = f.zb + door.FAR_TOP
    seat = np.concatenate([m.nodes((f.ledge - 0.60, y - 2, z), (f.ledge, y + 2, z))
                           for y in (f.cy - 21, f.cy, f.cy + 21)])
    if not len(seat):
        raise ValueError("内側の受けに節点がない")
    fixed = {**_fix(ends[0]), **_fix(ends[1], (0, 2)), **_fix(seat, (2,))}
    solver = m.factor(fixed.keys())
    half = 4.0                                                             # 指の腹の当たる範囲（8 mm 角）
    cases = {
        "中央": (f.cx, f.cy),
        "内側の長辺の端": (f.x1 - half, f.y1 - half),
        "蓋の中央": ((f.x0 + f.x1) / 2, f.cy),
        "支点から内へ 4 mm": (f.xh + half, f.cy),
        "電池の端": (f.cx, f.y0 + half),
        "押す側の端": (f.x0+half, f.y1-half-3.0),
        "電池から中央": (f.cx,f.cy),
        "電池から端": (f.cx,f.y0+half),
        "内縁を引く": (f.x1-half,f.y1-half),
    }
    out = {}
    inner = m.nodes((f.cx - 0.31, f.y0, f.zb + p.door_skin - 0.01), (f.cx + 0.31, f.y1, f.zb + p.door_skin + 0.01))
    for name, (x, y) in cases.items():
        force = m.face_load(2, -1, (x - half, y - half, f.zb - 0.01), (x + half, y + half, f.zb + 0.01), load, (0, 0, 1))
        if name.startswith("電池から"):
            force = m.face_load(2,1,(x-2,y-half,f.zb),(x+2,y+half,f.zb+door.FAR_TOP),load,(0,0,-1))
        if name == "内縁を引く":
            force *= -1
        u = solver(force)
        react = m.reactions(u, force)
        eps = m.strain(u)
        out[name] = dict(
            rise=float(u[3 * inner + 2].max()),                           # 電池の真下の内面が電池へ近づく量
            peak=float(u[2::3].max()),
            unload=float(u[2::3].min()),
            drift=float(np.max(np.abs(u[::3]))),
            seat=float(-react[3 * seat + 2].sum()),                       # 受けの反力（正なら受けを押している）
            pivots=[float(-react[3 * n + 2].sum()) for n in ends],
            strain=float(np.percentile(eps, 99.9)),
        )
    out["model"] = dict(nodes=len(m.xyz), elements=len(m.elements))
    return out


def coupled(p, coarse=.6):
    """Release with the whole lid compliant. Solve contact and an unknown applied load.

    A third Z restraint removes the rigid rotation mode during factorization. Its
    resultant must vanish after superposition. This is a local linearization at
    each pose. A negative Z support reaction (as reported with the sign below)
    requires a tensile restraint, so that branch cannot establish retention.
    """
    m = lid_model(p,coarse)
    f = door.frame(p)
    z = f.zb+door.PRESS_TOP
    pivots = [m.nodes((f.xh-.01,y-.01,z),(f.xh+.01,y+.01,z)) for y in (f.y0+.38,f.y1-.38)]
    datum = m.nodes((f.x1-.6,f.cy-.01,f.zb),(f.x1,f.cy+.01,f.zb))
    tip = m.nodes((door.CAM_X-.01,f.cy-4,f.zb+p.door_leaf[2]),
                  (door.CAM_X+.01,f.cy+4,f.zb+p.door_leaf[2]))
    if not all(map(len,[tip,datum,*pivots])):
        raise ValueError("板ばね、支点、角度基準の節点がありません")
    solver = m.factor({**_fix(pivots[0]),**_fix(pivots[1],(0,2)),**_fix(datum,(2,))})

    def influence(force):
        u = solver(force)
        react = m.reactions(u,force)
        return np.array([u[3*tip].mean(),u[3*tip+2].mean(),react[3*datum+2].sum(),
                         *[-react[3*q+2].sum() for q in pivots]])
    terms = []
    for comp in (0,2):
        force = np.zeros(m.dof)
        force[3*tip+comp] = 1/len(tip)
        terms.append(influence(force))
    normal = np.column_stack(terms)
    rows = {}
    for label,x,y,width,sign in (("edge",f.x0+1,f.cy,1,+1),("finger",f.xh-3.6,f.cy,4,+1),
                                 ("cell",f.cx,f.cy,2,-1),("cell_end",f.cx,f.y1-4,2,-1),
                                 ("far",f.x1-2,f.cy,2,-1)):
        response = []
        for direction in ((1,0,0),(0,0,1)):
            inside = label.startswith("cell")
            hi = f.zb+(door.FAR_TOP if inside else .01)
            response.append(influence(m.face_load(2,1 if inside else -1,
                             (x-width,y-4,f.zb-.01),(x+width,y+4,hi),sign,direction)))
        samples, invalid = [], []
        for angle in np.arange(0,p.door_tilt+.01,.10):
            u,k,_,_ = door.cam_contact(p,angle)
            if not u:
                continue
            c,s = np.cos(np.radians(angle)),np.sin(np.radians(angle))
            applied = np.column_stack(response) @ [-s,c]
            contact = normal @ np.array([[c,-s],[s,c]]) @ [k-.2,-1-.2*k]
            # Balance moment and close the gap at the nose.
            ratio = -contact[2]/applied[2]
            relief = np.array([k*c+s,k*s-c])
            demand = u*(k*c+s)
            combined = contact+ratio*applied
            compliance = relief @ combined[:2]
            if ratio<=0 or compliance<=0:
                invalid.append(float(angle))
                continue
            scale = demand/compliance
            samples.append((float(ratio*scale),float(angle),(combined[3:]*scale).tolist()))
        rows[label]=dict(samples=len(samples),invalid=invalid,peak=max(samples,default=None))
    return rows
