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
    xs = lines(x0,x1,[f.x0-door.TOE, f.x0-1.45, f.x1+1.45, f.x1+door.TOE,
                      f.xh,f.x1,f.x1-.6,f.cx],coarse)
    spans = [v for span in door.dog_spans(p) for v in span]
    ys = lines(y0,y1,[f.cy, f.y0+.24, f.y1-.24, *spans],coarse*1.5)
    zs = lines(z0,z1,[f.zh, f.zb+door.RECESS+p.door_skin,f.zb+door.FAR_TOP,
                      f.zb+door.OUTER_Z,f.zb+door.LEDGE_Z, f.zb+door.STRIP_TOP],coarse*1.3)
    return build(solid, xs, ys, zs)



def foam(p, compression):
    """L-24、φ50 mm、1 mm/min の代表値を面積換算。細い試験片では未測定。"""
    w,l,h=p.door_pad
    return w*l*np.interp(compression/h,[0,.1,.2,.25,.3,.4,.5,.6,.7,.8,.9],
                         [0,.035,.043,.046,.050,.063,.084,.133,.275,.803,1.47])


def effort(p,step=.1):
    """支点を回るときの垂直荷重。溝を送る指の横力は含めない。"""
    f=door.frame(p)
    result={}
    for label,change,mu in (("loose",-.3,0.),("nominal",0.,.15),("tight",.3,.35)):
        data=[]
        for angle in np.arange(0,p.door_tilt+.001,step):
            u,r=door.displacement(p,angle)
            a=np.radians(angle)
            c,s=np.cos(a),np.sin(a)
            pivot=f.xh if r+u*s/c>=door.STROKE-1.e-6 else door.BEARING
            xs=door.PAD_X+p.door_pad[0]*(np.arange(12)+.5)/12
            depth=door.pad_preload(p)+change+door.contact_height(p,angle,xs)-door.STRIP_TOP
            load=foam(p,depth)
            moment=np.mean(load*(pivot-xs+mu*abs((pivot-xs)*s/c+.8/c)))
            data.append((float(moment),float(max(depth)),float(np.mean(load)),pivot,angle))
        by_x={}
        follows={}
        for x in np.arange(10.,18.51,.25):
            arm=np.array([o[3]-x for o in data])
            by_x[x]=float(max(np.array([o[0] for o in data])/arm)) if min(arm)>0 else None
            # The same point on the plastic is carried sideways and rotates with the lid.
            moving=np.array([o[3]-f.xh-door.displacement(p,o[4])[0]-(x-f.xh)*np.cos(np.radians(o[4]))
                             +(p.door_pivot_z-door.RECESS)*np.sin(np.radians(o[4])) for o in data])
            follows[x]=float(max(np.array([o[0] for o in data])/moving)) if min(moving)>0 else None
        result[label]=dict(open_N=by_x[15.5],at_x=by_x,follows=follows,lift_N=data[0][2],
                           max_compression=max(v[1] for v in data),peak_pad_N=max(v[2] for v in data))
    return result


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


def press(p, load=5., model=None, error=0., lid_grams=None, *, no_pad=False, missed=None, skew=0., compare_ends=False, replay=None):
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
    if not hasattr(m,"solver"):
        m.solver = m.factor({**_fix([nearest((0,-25,-1))]), **_fix([nearest((0,25,-1))],(0,2)),
                       **_fix([nearest((15,0,-1))],(2,))})
    solver=m.solver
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
    for i,cy in enumerate(f.dogs):
        bias=(2*i-1)*skew
        for key,x0 in (("outer",f.x0-1.575),("inner",f.x1+1.575)):
            height=door.OUTER_Z if key=="outer" else door.LEDGE_Z
            band=(abs(y-cy)<=2.81)&(abs(z-height)<.01)
            if key+str(i)!=missed:
                plane(key+str(i),band&(abs(x-x0)<.14),(0,0,1),bias)
    for i,cy in enumerate((f.y0+.24,f.y1-.24)):
        plane(f"pivot{i}",(abs(y-cy)<.01)&(abs(x-f.xh)<.01)&(abs(z-door.PRESS_TOP)<.01),
              (0,0,-1),door.STROKE+.25*error+(2*i-1)*skew)
    for i,cy in enumerate((f.cy-24,f.cy,f.cy+24)):
        plane(f"far{i}",(abs(y-cy)<1.56)&(x>=f.x1-.61)&(x<=f.x1+.01)&(abs(z-door.FAR_TOP)<.01),
              (0,0,-1),.4+.25*error)
    # The end of the tooth trench is a second compression stop.
    for i,cy in enumerate(f.dogs):
        plane(f"roof{i}",(abs(y-cy)<2.81)&(x>=f.x1+.5)&(abs(z-door.CROWN)<.01),
              (0,0,-1),.6+.25*error)
    if not no_pad:
        plane("return",(abs(y-f.cy)<2.01)&(x>=door.PAD_X)&(x<=door.PAD_X+p.door_pad[0])&
              (abs(z-door.STRIP_TOP)<.01),(0,0,-1),-(door.pad_preload(p)-.30*error))
    contact = np.stack(forces,axis=1)
    influence = np.stack([solver(u) for u in forces],axis=1)
    balance = rigid.T@contact
    h = contact.T@influence
    # Integrate the inverse of the piecewise linear L-24 curve in reaction space.
    depths=np.array([0,.1,.2,.25,.3,.4,.5,.6,.7,.8,.9])*p.door_pad[2]
    loads=foam(p,depths)
    areas=np.r_[0.,np.cumsum(np.diff(loads)*(depths[:-1]+depths[1:])/2)]
    def pad_work(force):
        if no_pad:
            return 0.,0.
        j=max(0,min(len(loads)-2,int(np.searchsorted(loads,force))-1))
        du=force-loads[j]
        depth=depths[j]+du*(depths[j+1]-depths[j])/(loads[j+1]-loads[j])
        return areas[j]+du*(depths[j]+depth)/2,depth
    inner=(abs(x-f.cx)<2.6) & (z>1.38)
    out = {}
    scenarios = (
            ("centre",(f.x0+f.x1)/2,f.cy,4,1,False), ("axis",f.cx,f.cy,4,1,False),
            ("cell_end",f.cx,f.y0+4,4,1,False), ("far_press",f.x1-3,f.y1-4,3,1,False),
            ("near_end",f.x0+4,f.y1-7,4,1,False),
            ("far_pull",f.x1-1,f.cy,1,-1,False), ("twist",f.x1-1,f.y1-3,1,-1,False),
            ("near_pull",f.x0+2,f.cy,2,-1,False),
            ("outward",f.cx,f.cy,2,-1,True), ("outward_end",f.cx,f.y0+4,2,-1,True))
    for i,xx in enumerate((f.x0+3.,f.x1-1.)):
        for j,yy in enumerate((f.y0+5,f.y1-5)):
            scenarios+=((f"corner_{i}{j}_press",xx,yy,2,1,False),(f"corner_{i}{j}_pull",xx,yy,2,-1,False))
    if lid_grams is not None:
        scenarios += (("gravity",0,0,0,-1,False),)
    if missed or no_pad or skew or load!=5.:
        scenarios=[v for v in scenarios if v[0] in ("gravity","twist","far_pull","near_pull","corner_11_pull","corner_10_pull")]
    if compare_ends:
        scenarios=(("twist",f.x1-1,f.y1-3,1,-1,False),
                   ("both_ends",f.x1-1,f.y1-3,1,-1,False))
    for name,cx,cy,width,sign,inside in scenarios:
        if name == "gravity":
            # Distribute the sliced weight by solid element volume.
            volumes = np.prod(m.sizes,axis=1)
            weights = np.bincount(m.elements.ravel(),np.repeat(volumes/8,8),minlength=len(x))
            force = np.zeros(m.dof)
            force[2::3] = -9.80665 * lid_grams / 1000 * weights / weights.sum()
        else:
            force = m.face_load(2,1 if inside else -1,
                                (cx-width,cy-4,f.zb-.01),(cx+width,cy+4,f.zb+(2.4 if inside else door.RECESS+.01)),
                                load,(0,0,sign))
            if name=="both_ends":
                # Same total load and same patches as the single-corner pull.
                force += m.face_load(2,-1,(cx-width,f.y0-1,f.zb-.01),
                                     (cx+width,f.y0+7,f.zb+door.RECESS+.01),load,(0,0,sign))
                force *= .5
        imposed = solver(force)
        rhs = -rigid.T@force
        linear = contact.T@imposed+gaps
        rows = np.abs(balance).max(axis=1)>1e-10
        a,b = balance[rows],rhs[rows]
        allowed = np.ones(len(gaps),dtype=bool)
        bounds = [(0,None) if use else (0,0) for use in allowed]
        seed = linprog(np.ones(len(gaps)),A_eq=a,b_eq=b,bounds=bounds,method="highs")
        if not seed.success:
            out[name]=dict(unsupported=True)
            continue
        def objective(v):
            w,d=pad_work(v[-1])
            grad=h@v+linear
            val=.5*v@(grad+linear)+w
            grad[-1]+=d
            return val,grad
        result = minimize(objective,seed.x,jac=True,method="SLSQP",bounds=bounds,
                          constraints=[dict(type="eq",fun=lambda v:a@v-b,jac=lambda v:a)],
                          options={"ftol":1e-11,"maxiter":400})
        r = result.x
        linear[-1]+=pad_work(r[-1])[1]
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
        stress = m.strain(elastic)*E_XY
        out[name] = dict(success=bool(result.success), active={n:float(v) for n,v in zip(names,r) if v>1e-5},
                         equilibrium=float(np.max(abs(balance@r-rhs))),unadjusted_slack=initial_slack,
                         x_shift=float(q[0]),min_slack=float(min(slack[allowed])),
                         elastic_MPa=float(max(stress)),stress_999_MPa=float(np.percentile(stress,99.9)),
                         rise=float(max(dz[inner])),edge=float(min(dz)),roll_deg=float(np.degrees(q[4])),
                         small_angle=bool(abs(q[4])<.10 and abs(q[3])<.10),
                         layer_strength_verified=False)
        if replay is not None:
            out[name]["replay"] = replay(name,m.xyz,q,elastic.reshape(-1,3))
        if lid_grams is not None:
            out[name]["cell_bound_mm"] = deformed_cell_gap(p,m,motion)
            # Repeat with the complete fold, conservatively filling the rectangular
            # envelope even between layers of film. Keep a negative lower bound.
            from . import door_checks as audit
            low,high=np.array(door.ribbon(p).bounding_box()).reshape(2,3)
            pad=p.aa_play+2*audit.FAT+audit.WEAR+f.w/2-door.HOLDER.wall-f.radius
            bottom=low[2]-p.aa_axis_tol-.14-2*audit.Z_PRINT-2*audit.WEAR
            corners=(m.xyz+motion.reshape(-1,3))[m.elements]
            lo,hi=corners.min(axis=1),corners.max(axis=1)
            out[name]["fold_bound_mm"]=float(np.min(np.maximum.reduce([
                f.cx-2.4-pad-hi[:,0],lo[:,0]-f.cx-3.9-pad,
                f.cy-16.2-hi[:,1],lo[:,1]-f.cy-16.2,bottom-hi[:,2]])))
        if name == "gravity":
            out[name].update(mass_g=lid_grams,desk_mm=float(p.pad_lift+min(z+dz)))
    out["model"] = dict(nodes=len(x),elements=len(m.elements))
    return out
