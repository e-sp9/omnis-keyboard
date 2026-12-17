"""電池蓋を、直方体の要素を並べた線形弾性の有限要素法で確かめる。

板の式では、電池の逃げで薄くなった中央、外側の帯の厚み、立ち上がりの効きが分からない。
ここでは STL と同じ形（door.door）を格子に切り、底面を指で押したときのたわみを解く。

- 中央を押す：電池の軸の真下、前後の中央を 5 N で押す。蓋の内面が電池へ近づく量を見る。
- 角を押す：内側の長辺の端を 5 N で押す。

支点、前後の歯の下面と段の側面、内縁、外縁は、離れることのできる片側拘束とする。
面の当たりを節点群の平均変位で代表させ、摩擦ゼロの接触反力を求める。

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
    xs = lines(x0, x1, [f.x0, f.x0+.6, f.x1-.15, *door.DOG[:3],
                        f.xh, f.cx, f.cx - 2.0, f.cx + 2.0, f.x1-(door.FAR_TOP-door.LAND)], coarse)
    spans = [v for span in door.dog_spans(p) for v in span]
    ys = lines(y0,y1,[f.cy, f.cy-4, f.cy+4, f.y0+.38, f.y1-.38, *spans],coarse*1.5)
    zs = lines(z0,z1,[f.zh, f.zb+p.door_skin, f.zb+door.FAR_TOP, f.zb+door.PRESS_TOP,
                      f.zb+door.STRIP_TOP, f.zb+door.DOG[3], f.zb+door.DOG[3]+.4, f.zb+1., f.zb+.56],coarse*1.3)
    return build(solid, xs, ys, zs)



def effort(p, step=.05):
    """弾性材の反力と、指の位置の仮想仕事。反力特性は試験片で満たすべき仮定。"""
    f = door.frame(p)
    pad = door.PAD_X+door.PAD_TOE/2
    output = {}
    pre0 = door.pad_preload(p)
    for name,k,pre,mu,stroke in (("loose",.20,pre0-.30,0.,.65), ("nominal",.22,pre0,.15,.90),
                                 ("tight",.24,pre0+.30,.35,1.15)):
        moments = []
        for deg in np.arange(0.,p.door_tilt+.001,step):
            a = np.radians(deg)
            c,s = np.cos(a),np.sin(a)
            pivot = f.ledge-.8 if (f.ledge-.80-f.xh)*s < stroke else f.xh
            rise = min(stroke, (f.ledge-.80-f.xh)*s)
            # Slide of the compressed face along the inclined underside.
            dx = f.xh-pad
            h = door.STRIP_TOP-p.door_pivot_z
            d = pre+rise+dx*s+h*(c-1)
            arm = pivot-pad
            lever = (pivot-f.xh+2.7)*c-p.door_pivot_z*s
            push = k*d
            moment = push*(arm*c-h*s+mu*(dx*s+h*c))
            moments.append((moment/lever,d,deg,push,lever))
        maximum = max(moments)
        output[name] = dict(open_N=maximum[0],peak_deg=maximum[2],compression_mm=max(v[1] for v in moments),
                            compression_fraction=max(v[1] for v in moments)/p.door_pad[2],
                            lift_N=k*pre, force_at_stop_N=moments[-1][0], k_N_mm=k)
    return output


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


def press(p, load=5., model=None, error=0., lid_grams=None):
    """Frictionless Signorini contacts, solved in the space of support reactions.

    Six point constraints only define a reference for computing the compliance.
    At equilibrium the total resultant and moments are zero, so no point
    restraint carries load. A support can push but cannot pull the cover.
    """
    from scipy.optimize import minimize, linprog
    from scipy.linalg import null_space
    f = door.frame(p)
    m = model or lid_model(p)
    x,y,z = m.xyz.T
    z = z-f.zb
    xyz = np.column_stack((x-f.xh,y-f.cy,z-p.door_pivot_z))
    rigid = np.zeros((m.dof,6))
    for i in range(3):
        rigid[i::3,i] = 1.
        rigid[:,i+3] = np.cross(np.eye(3)[i],xyz).ravel()
    def nearest(at):
        return int(np.argmin(np.sum((xyz-at)**2,axis=1)))
    solver = m.factor({**_fix([nearest((0,-25,-1))]), **_fix([nearest((0,25,-1))],(0,2)),
                       **_fix([nearest((15,0,-1))],(2,))})
    names, forces, gaps = [],[],[]
    def plane(name, nodes, direction, gap):
        nodes = np.flatnonzero(nodes)
        if not len(nodes):
            raise ValueError(name)
        vec = np.zeros((len(x),3))
        vec[nodes] = np.asarray(direction)/len(nodes)
        names.append(name)
        gaps.append(gap)
        forces.append(vec.ravel())
    right = door.DOG[1]
    low = door.LEDGE_Z
    for i,cy in enumerate(f.dogs):
        band = abs(y-cy)<=2.01
        height = z+np.maximum(abs(y-cy)-.16,0.)
        plane(f"hook{i}",band & (x>=right-.65)&(x<=right+.01)&(abs(height-low)<.46),(0,0,1),0.)
        plane(f"gate{i}",band & (abs(x-right)<.01)&(height>=low-.10)&(height<=low+.60),(-1,0,0),door.GATE_X-right)
        plane(f"wall{i}",(abs(y-cy)<=4.5)&(abs(x-f.x0)<.01)&(z>.55)&(z<=1.01),(1,0,0),f.gap)
    for i,cy in enumerate((f.y0+.38,f.y1-.38)):
        plane(f"pivot{i}",(abs(y-cy)<.01)&(abs(x-f.xh)<.31)&(abs(z-door.PRESS_TOP)<.01),(0,0,-1),door.STROKE)
    for i,cy in enumerate((f.cy-21,f.cy,f.cy+21)):
        plane(f"far{i}",(abs(y-cy)<=2.01)&(x>=f.x1-.16)&(abs(z-door.FAR_TOP)<.01),(0,0,-1),0.)
    for i,cy in enumerate((f.cy-7.35,f.cy+7.35)):
        # The bank is a 45 degree stop, active only after the arm has rocked.
        nodes = (abs(y-cy)<1.60)&(abs(x-f.x0)<.01)&(abs(z-door.STRIP_TOP)<.01)
        plane(f"stop{i}",nodes,(0,0,-1),door.BANK-door.STRIP_TOP)
    plane("return",(abs(y-f.cy)<4.1)&(x>=door.PAD_X)&(x<=door.PAD_X+door.PAD_TOE)&
          (abs(z-door.STRIP_TOP)<.01),(0,0,-1),-(door.pad_preload(p)-.30*error))
    for i,name in enumerate(names):
        if name.startswith(("gate","wall")):
            gaps[i] += .35*error
        if name.startswith(("pivot","stop")):
            gaps[i] += .25*error
    depth = door.RIDGE-.25*error
    if not all(np.linalg.norm(u)>0 for u in forces):
        raise ValueError("荷重面の節点不足")
    contact = np.stack(forces,axis=1)
    influence = np.stack([solver(u) for u in forces],axis=1)
    balance = rigid.T@contact
    h = contact.T@influence
    h[-1,-1] += 1/(.22-.02*error)
    inner = (abs(x-f.cx)<2.6) & (z>1.18)
    throat = (abs(x-right)<.01)&(abs(z+np.maximum(abs(abs(y-f.cy)-p.door_dog_y)-.16,0.)-low)<.46)
    out = {}
    scenarios = (
            ("centre",(f.x0+f.x1)/2,f.cy,4,1,False), ("axis",f.cx,f.cy,4,1,False),
            ("cell_end",f.cx,f.y0+4,4,1,False), ("far_press",f.x1-3,f.y1-4,3,1,False),
            ("near_end",f.x0+4,f.y1-7,4,1,False),
            ("far_pull",f.x1-1,f.cy,1,-1,False), ("twist",f.x1-1,f.y1-3,1,-1,False),
            ("near_pull",f.x0+2,f.cy,2,-1,False),
            ("outward",f.cx,f.cy,2,-1,True), ("outward_end",f.cx,f.y0+4,2,-1,True))
    if lid_grams is not None:
        scenarios += (("gravity",0,0,0,-1,False),)
    for name,cx,cy,width,sign,inside in scenarios:
        if name == "gravity":
            # Distribute the sliced weight by solid element volume.
            volumes = np.prod(m.sizes,axis=1)
            weights = np.bincount(m.elements.ravel(),np.repeat(volumes/8,8),minlength=len(x))
            force = np.zeros(m.dof)
            force[2::3] = -9.80665 * lid_grams / 1000 * weights / weights.sum()
        else:
            force = m.face_load(2,1 if inside else -1,
                                (cx-width,cy-4,f.zb-.01),(cx+width,cy+4,f.zb+(2.4 if inside else .01)),
                                load,(0,0,sign))
        imposed = solver(force)
        rhs = -rigid.T@force
        linear = contact.T@imposed+gaps
        rows = np.abs(balance).max(axis=1)>1e-10
        a,b = balance[rows],rhs[rows]
        allowed = np.ones(len(gaps),dtype=bool)
        for attempt in range(3):
            bounds = [(0,None) if use else (0,0) for use in allowed]
            seed = linprog(np.ones(len(gaps)),A_eq=a,b_eq=b,bounds=bounds,method="highs")
            if not seed.success:
                break
            result = minimize(lambda v: .5*v@h@v+linear@v,seed.x,jac=lambda v:h@v+linear,
                              method="SLSQP",bounds=bounds,
                              constraints=[dict(type="eq",fun=lambda v:a@v-b,jac=lambda v:a)],
                              options={"ftol":1e-11,"maxiter":400})
            r = result.x
            active = r>1e-5
            # Recover the rigid motion from the active contacts. Check every gap.
            q = np.linalg.lstsq(balance[:,active].T,-(h@r+linear)[active],rcond=1e-10)[0]
            slack = h@r+linear+balance.T@q
            # A normal load can leave lateral translation and yaw undetermined.
            # Retain all active equalities and choose the smallest free shift
            # satisfying the remaining unilateral constraints.
            initial_slack = float(min(slack[allowed]))
            if initial_slack < -1e-6:
                free = null_space(balance[:,active].T,rcond=1e-10)
                left = allowed & ~active
                plane = balance[:,left].T@free
                if free.shape[1]:
                    correction = minimize(lambda v: .5*v@v,np.zeros(free.shape[1]),jac=lambda v:v,
                                          constraints=[dict(type="ineq",fun=lambda v:plane@v+slack[left],
                                                            jac=lambda v:plane)],method="SLSQP",
                                          options={"ftol":1e-11,"maxiter":200})
                    if correction.success:
                        q += free@correction.x
                        slack = h@r+linear+balance.T@q
            elastic = imposed+influence@r
            motion = elastic+rigid@q
            dz = motion[2::3]
            teeth = [float(dz[throat&(abs(y-cy)<=2.01)].max()) for cy in f.dogs]
            freed = [names.index(f"gate{i}") for i,v in enumerate(teeth) if v>=depth]
            if not any(allowed[freed]):
                break
            allowed[freed] = False
        if not seed.success:
            out[name] = dict(unsupported=True)
            continue
        stress = m.strain(elastic)*E_XY
        out[name] = dict(success=bool(result.success), active={n:float(v) for n,v in zip(names,r) if v>1e-5},
                         equilibrium=float(np.max(abs(balance@r-rhs))),unadjusted_slack=initial_slack,
                         x_shift=float(q[0]),min_slack=float(min(slack[allowed])),
                         elastic_MPa=float(max(stress)),stress_999_MPa=float(np.percentile(stress,99.9)),
                         rise=float(max(dz[inner])),edge=float(min(dz)),stroke=teeth,roll_deg=float(np.degrees(q[4])),
                         released=[n for n,q in zip(names,allowed) if not q], residual_mm=float(depth-min(teeth)))
        if lid_grams is not None:
            out[name]["cell_bound_mm"] = deformed_cell_gap(p,m,motion)
        if name == "gravity":
            out[name].update(mass_g=lid_grams,desk_mm=float(p.pad_lift+min(z+dz)))
    out["model"] = dict(nodes=len(x),elements=len(m.elements))
    return out
