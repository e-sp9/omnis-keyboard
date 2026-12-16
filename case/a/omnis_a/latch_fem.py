"""電池蓋のラッチと蓋を、直方体の要素を並べた線形弾性の有限要素法で確かめる。

片持ち梁の式では、根元の丸めの応力集中、先細りの梁のたわみ、蓋の板のねじれが分からない。
ここでは STL と同じ形（door.latch と door.door）を格子に切り、次の荷重を解く。

- 開ける：指のくぼみの中で、梁の内面を外側へ押す。梁の先が溝の壁に当たるまで押し込んだときのひずみを見る。
- 閉じる：蓋の腕が梁の爪を外側へ押しのける。
- 引き抜く：蓋を外へ引く（電池が蓋に載って揺すられた場合）。固定爪の歯 2 個と梁の爪で支える。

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
TENSILE_Z = 35.0         # 積層方向の引張強さ MPa
NU = 0.35                # ポアソン比（PLA の一般的な値）
# 許容ひずみ。Bayer のスナップ設計の手引き：非晶性樹脂は降伏ひずみの 70 %（1 回だけの組み付け）、
# 繰り返し外すものは、その 60 %。降伏ひずみは、引張強さ ÷ 弾性率で見積もる。
YIELD_STRAIN = TENSILE_XY / E_XY
ALLOW_ONCE = 0.70 * YIELD_STRAIN
ALLOW_REPEAT = 0.60 * ALLOW_ONCE
MARGIN = 0.30            # 許容値に対して取る余裕
FRICTION = 0.30          # PLA どうしの摩擦係数の見積もり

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


def latch_model(p, fine: float = 0.10) -> Model:
    """黒ベース側のラッチ（机の座標）。梁と、根元のまわりの黒ベースを 5 mm ぶん切り出した塊。"""
    from . import geom as g

    f = door.frame(p)
    top = f.zb + p.latch_h
    r_out, r_in, _wide = door.LATCH_ROOT
    xa, xb = f.bx - p.latch_t - 3.0, f.bx + r_in + 3.0
    high = top + door.LATCH_GAP + 1.0                                  # 溝の天井の上面まで
    block = g.box(xa, xb, f.anchor, f.anchor + 5.0, f.zb, high)
    solid = (door.latch(p) ^ g.box(-99, 99, -99, 99, f.zb, high)) + block
    xs = lines(xa, xb, [f.bx, f.bx - p.latch_t, f.bx - p.latch_tip, f.bx + p.door_gap + p.latch_nose], 0.5,
               [(f.bx - p.latch_t - r_out - 0.2, f.bx + r_in + 0.2, fine)])
    ys = lines(f.nose, f.anchor + 5.0, [f.lip[0], f.lip[1], f.anchor, f.anchor - r_in], 0.5,
               [(f.anchor - r_in - 1.5, f.anchor + 0.6, fine), (f.anchor - 9.0, f.anchor - r_in - 1.5, 2.5 * fine)])
    zs = lines(f.zb, high, [f.zb + door.FOOT_CHAMFER, f.zb + door.TOOTH[1], f.zb + door.DIMPLE, top,
                            top + door.LATCH_GAP], 0.65, [(top - 0.8, top + door.LATCH_GAP, 0.2)])
    return build(solid, xs, ys, zs)


def _latch_solver(p, m: Model) -> Solver:
    f = door.frame(p)
    top = f.zb + p.latch_h + door.LATCH_GAP + 1.0
    hold = np.concatenate([m.nodes((-99, f.anchor + 5.0, -99), (99, f.anchor + 5.0, 99)),
                           m.nodes((-99, f.anchor, top), (99, 99, top)),
                           m.nodes((f.bx - p.latch_t - 3.0, f.anchor, -99), (f.bx - p.latch_t - 3.0, 99, 99)),
                           m.nodes((f.bx + door.LATCH_ROOT[1] + 3.0, f.anchor, -99),
                                   (f.bx + door.LATCH_ROOT[1] + 3.0, 99, 99))])
    return m.factor(_fix(np.unique(hold)))


def pad_range(p) -> tuple[float, float]:
    """指のくぼみの中で、梁の内面を押せる前後の範囲（両端の 45° の壁の分を除く）。"""
    f = door.frame(p)
    return f.pad + 1.0, f.pad + door.PAD_LEN - 1.0


def release(p, model: Model | None = None, solver: Solver | None = None) -> dict:
    """指で梁を外側へ押して開ける。押す位置は、くぼみの中央と、根元寄りの端（ひずみが大きい側）の 2 通り。"""
    f = door.frame(p)
    m = model or latch_model(p)
    solver = solver or _latch_solver(p, m)
    free = m.nodes((-99, -99, -99), (99, f.anchor - 0.05, 99))
    lip = m.nodes((f.bx, f.lip[0], f.zb), (f.bx + 9, f.lip[1], f.zb + door.TOOTH[1]))
    tip = m.nodes((-99, f.nose, -99), (99, f.nose, 99))
    need = p.latch_nose                              # 爪が腕から外れるのに要る量
    span = 8.0                                       # 指の腹が梁に当たる長さ
    lo, hi = pad_range(p)
    out = {}
    for name, ya in (("中央", (lo + hi - span) / 2), ("根元寄り", hi - span)):
        force = m.face_load(0, 1, (f.bx, ya, f.zb), (f.bx, ya + span, f.zb + door.DIMPLE), 1.0, (-1, 0, 0))
        u = solver(force)
        eps = m.strain(u)[free]
        at_lip, at_tip = -u[3 * lip].max(), -u[3 * tip].min()     # 爪のいちばん動かない所、先のいちばん動く所
        out[name] = dict(
            open_force=need / at_lip,                # 爪が外れた瞬間の力
            stop_force=door.LATCH_TRAVEL / at_tip,   # 梁の先が溝の壁に当たるまで押した力
            lip_at_stop=at_lip * door.LATCH_TRAVEL / at_tip,
            strain_open=eps.max() * need / at_lip,
            strain_stop=eps.max() * door.LATCH_TRAVEL / at_tip,
            peak=m.xyz[free[int(np.argmax(eps))]],
        )
    return out


def closing(p, model: Model | None = None, solver: Solver | None = None) -> dict:
    """蓋を押し込んで閉じる。腕の上の角が爪の斜面に当たり、梁が爪の掛かりの分だけ外側へ逃げる。"""
    f = door.frame(p)
    m = model or latch_model(p)
    solver = solver or _latch_solver(p, m)
    free = m.nodes((-99, -99, -99), (99, f.anchor - 0.05, 99))
    x1 = f.bx + p.door_gap + p.latch_nose
    lip = m.nodes((x1, f.lip[0], f.zb), (x1, f.lip[1], f.zb + door.TOOTH[1]))
    force = np.zeros(m.dof)
    force[3 * lip] = -1.0 / len(lip)
    u = solver(force)
    side = p.latch_nose / -u[3 * lip].max()          # 梁を爪の掛かりの分だけ逃がす横の力
    mu = FRICTION                                    # 45° の斜面を押す力（摩擦込み）
    return dict(side_force=side, push_force=side * (1 + mu) / (1 - mu), strain=m.strain(u)[free].max() * side)


def holding(p, load: float, model: Model | None = None, solver: Solver | None = None) -> dict:
    """蓋の腕が爪を下へ引く（load は爪が受ける力）。梁は高さの向きに曲がり、少しねじれる。"""
    f = door.frame(p)
    m = model or latch_model(p)
    solver = solver or _latch_solver(p, m)
    free = m.nodes((-99, -99, -99), (99, f.anchor - 0.05, 99))
    zt = f.zb + door.TOOTH[1]
    top = m.nodes((f.bx + p.door_gap, f.lip[0], zt), (f.bx + p.door_gap + p.latch_nose, f.lip[1], zt))
    force = np.zeros(m.dof)
    force[3 * top + 2] = -load / len(top)
    u = solver(force)
    eps = m.strain(u)[free]
    return dict(sag=float(-u[3 * top + 2].mean()), drift=float(-u[3 * top].min()), strain=float(eps.max()),
                peak=m.xyz[free[int(np.argmax(eps))]])


def door_model(p, coarse: float = 0.5) -> Model:
    """蓋（閉じた位置、机の座標）の格子。"""
    f = door.frame(p)
    solid = door.door(p)
    x0, y0, _, x1, y1, z1 = solid.bounding_box()
    edges = [v for edge, a, b in door.hinge(p) for v in (edge - door.TOOTH[0] - 0.1, a - p.door_gap, b + p.door_gap)]
    xs = lines(x0, x1, [f.cx - door.RIB[1], f.cx - door.RIB[0], f.cx + door.RIB[0], f.cx + door.RIB[1],
                        f.cx - door.SLOT_HALF - p.door_margin, f.cx + door.SLOT_HALF + p.door_margin,
                        f.arm[0], f.arm[1], f.bx + p.door_gap + p.latch_nose + p.door_gap, edges[0], edges[3]], coarse)
    ys = lines(y0, y1, [f.root, f.arm[2], f.lip[0] - p.door_gap, f.lip[1] + p.door_gap, edges[1], edges[2], edges[4],
                        edges[5]], coarse)
    top = f.zb + p.door_t
    zs = np.unique(np.round([f.zb, f.zb + door.FOOT_CHAMFER, f.zb + 0.55, f.zb + door.TOOTH[1], f.zb + door.BEVEL[0],
                             f.zb + 1.3, top, top + door.RIB[2] / 2, top + door.RIB[2]], 6))
    return build(solid, xs, ys, zs)


def _spread(nodes: np.ndarray, count: int) -> np.ndarray:
    return nodes if len(nodes) <= count else nodes[np.round(np.linspace(0, len(nodes) - 1, count)).astype(int)]


def supports(p, m: Model) -> dict:
    """蓋を引いたときに当たる所の候補と、候補ごとに単位の力を掛けたときの変位（1 回の分解で求める）。

    歯と爪は蓋を下から支えるだけで、蓋が浮く向きには効かない。蓋が浮く向きは、まわりの 45° の受けが
    door_gap だけ動いた所で止める。
    """
    f = door.frame(p)
    zt = f.zb + door.TOOTH[1]
    reach = door.TOOTH[0] - p.door_gap
    groups = {name: _spread(m.nodes((edge - reach, y0, zt), (edge, y1, zt)), 9)
              for name, (edge, y0, y1) in zip(("手前の歯", "奥の歯"), door.hinge(p))}
    groups["ラッチ"] = _spread(m.nodes((f.arm[0], f.lip[0], zt), (f.bx + p.door_gap + p.latch_nose, f.lip[1], zt)), 9)
    top = f.zb + p.door_t
    rim = m.nodes((-1e3, -1e3, top), (1e3, 1e3, top))
    ring = shapely.LinearRing(door._ring(door._base(p), -door.BEVEL[1]))
    rim = rim[shapely.distance(ring, shapely.points(m.xyz[rim, :2])) < 0.45]
    rim = _spread(rim[np.argsort(shapely.line_locate_point(ring, shapely.points(m.xyz[rim, :2])))], 72)
    nodes = np.concatenate([*groups.values(), rim])
    sign = np.concatenate([np.ones(len(nodes) - len(rim)), -np.ones(len(rim))])
    gap0 = np.concatenate([np.zeros(len(nodes) - len(rim)), np.full(len(rim), p.door_gap)])
    a, b, c = groups["手前の歯"][0], groups["奥の歯"][0], groups["ラッチ"][0]
    solver = m.factor([3 * a, 3 * a + 1, 3 * a + 2, 3 * b, 3 * b + 2, 3 * c + 2])
    unit = np.zeros((len(nodes), m.dof))
    for j, (n, sg) in enumerate(zip(nodes, sign)):
        force = np.zeros(m.dof)
        force[3 * n + 2] = sg
        unit[j] = solver(force)
    return dict(groups=groups, rim=rim, nodes=nodes, sign=sign, gap0=gap0, solver=solver, unit=unit)


def pull(p, load: float = 5.0, model: Model | None = None, sup: dict | None = None, spring: float = 0.0,
         gravity: bool = False) -> dict:
    """蓋を外へ引く。電池の軸に沿った帯に、合計 load の力を下向きに掛ける。

    spring は梁の爪の沈みやすさ（mm/N）。gravity を立てると、load の代わりに蓋の自重だけを掛ける。
    どこが当たるかは、反力が引っ張りにならず、すき間が負にならない組み合わせを、非負の最小二乗で求める。
    """
    from scipy.optimize import nnls

    f = door.frame(p)
    m = model or door_model(p)
    sup = sup or supports(p, m)
    nodes, sign, gap0, unit = sup["nodes"], sup["sign"], sup["gap0"], sup["unit"]
    if gravity:
        force = np.zeros(m.dof)
        weight = 1.24e-6 * 9.81 * np.prod(m.sizes, axis=1)             # 要素ごとの重さ N
        np.add.at(force, 3 * m.elements.ravel() + 2, -np.repeat(weight / 8, 8))
    else:
        force = m.face_load(2, 1, (f.cx - 2.0, f.cy - 24.0, -1e3), (f.cx + 2.0, f.cy + 24.0, f.zb + p.door_t),
                            load, (0, 0, -1))
    base = sup["solver"](force)
    centre = np.array([f.cx, f.cy])
    xy = m.xyz[nodes, :2] - centre
    rigid = np.column_stack([np.ones(len(nodes)), xy[:, 1], -xy[:, 0]])     # 剛体の上下と傾きによる z の動き
    w0 = base[3 * nodes + 2]
    flex = sign[:, None] * unit[:, 3 * nodes + 2].T                         # すき間 i ← 候補 j の力（unit は向き込み）
    first = len(sup["groups"]["手前の歯"]) + len(sup["groups"]["奥の歯"])
    latch = np.arange(first, first + len(sup["groups"]["ラッチ"]))
    flex[np.ix_(latch, latch)] += spring                                    # 爪は梁ごと沈む
    fz = force[2::3]
    rel = m.xyz[:, :2] - centre
    resultant = np.array([fz.sum(), (fz * rel[:, 1]).sum(), -(fz * rel[:, 0]).sum()])
    # 最小化：1/2 λ'Fλ + c'λ、条件：Σ sign·λ·剛体の形 = -合力、λ ≥ 0。釣り合いは大きな重みの罰で入れる。
    equil = (sign[:, None] * rigid).T
    c = gap0 + sign * w0
    scale = np.abs(flex).max()
    rho = 1e7 * scale / np.abs(equil).max() ** 2
    hess = flex + rho * equil.T @ equil
    chol = np.linalg.cholesky((hess + hess.T) / 2 + 1e-9 * scale * np.eye(len(nodes)))
    lam, _ = nnls(chol.T, -np.linalg.solve(chol, c + rho * equil.T @ resultant), maxiter=20000)
    active = lam > 1e-9 * max(lam.max(), 1e-12)
    q = np.linalg.lstsq(sign[active, None] * rigid[active], -(c + flex @ lam)[active], rcond=None)[0]
    gap = c + flex @ lam + sign * (rigid @ q)
    unbalanced = float(np.abs(equil @ lam + resultant)[0] / max(abs(resultant[0]), 1e-12))
    u = base + lam @ unit
    uz = u[2::3] + q[0] + q[1] * rel[:, 1] - q[2] * rel[:, 0]
    uz_latch = -spring * lam[latch].sum()
    share, start = {}, 0
    for name, group in sup["groups"].items():
        share[name] = float(lam[start:start + len(group)].sum())
        start += len(group)
    bottom = m.nodes((-1e3, -1e3, f.zb), (1e3, 1e3, f.zb))
    eps = m.strain(u)
    worst = bottom[int(np.argmin(uz[bottom]))]
    return dict(share=share, seat=float(lam[start:].sum()), sag=float(-uz[bottom].min()), sag_at=m.xyz[worst],
                lift=float(uz[bottom].max()), latch_sag=float(-uz_latch), min_gap=float(gap.min()),
                unbalanced=unbalanced, strain=float(np.percentile(eps, 99.9)), strain_max=float(eps.max()),
                strain_at=m.xyz[int(np.argmax(eps))], u=u, uz=uz, model=m)


def limits() -> dict:
    return dict(once=ALLOW_ONCE, repeat=ALLOW_REPEAT, once_target=ALLOW_ONCE * (1 - MARGIN),
                repeat_target=ALLOW_REPEAT * (1 - MARGIN))
