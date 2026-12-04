"""トラックボールカップの爪を載せた片持ちの梁を、3 次元の有限要素法で解く（check.py と snapfit.py が使う）。

カップの STL（カップの座標＝印刷の向き）の、梁のまわり（+x の側）だけを一辺 h mm の立方体の要素に分け、8 節点の
六面体（線形弾性、PLA の弾性率 3000 MPa、ポアソン比 0.35）で解く。箱の x の小さい面、y の小さい面、z の大きい面の
節点は動かないとする。梁はベゼル、フレア、フランジの外面に沿って折れた板で、上端は切れ目で、フランジより奥は
逃げで切り離してあるので、根もと（y = FLEX_Y[0]）から遠いほど大きくたわみ、ねじれも入る。

爪が受け溝から抜けるには、いちばんたわまない爪の下の端（y = SNAP_Y[0]）が掛かり（ball_snap）のぶん引っ込む必要が
ある。押し込むときは、窓の縁が爪の下の端を押す。梁の上端がスリットの奥の壁に当たると、そこから先は両端で支えた
曲げになり、押し込む力が急に増える。そこで、爪の下の端を基準に、スリットがどれだけ閉じるかを測る。
"""

from __future__ import annotations

import math

import numpy as np
from manifold3d import Manifold

from . import geom, parts
from .params import Params

E_PLA, NU_PLA = 3000.0, 0.35     # MPa
LOW_BAND = 0.4                   # 爪の下の端として力を掛け、動きを測る y の幅（mm）
TOOL_Z = (2.3, 4.5)              # 外すときに工具で押すフレアの外面の範囲（ファセットの外面から奥へ、mm）
TOOL_Y = 3.0                     # 同じく、梁の上端から押す範囲の長さ（mm）


def _bmat(xi: tuple, h: float) -> np.ndarray:
    corners = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]], dtype=float)
    s = 2.0 * corners - 1.0
    dn = np.zeros((8, 3))
    for i in range(8):
        for d in range(3):
            v = s[i, d] / 8.0
            for e in range(3):
                if e != d:
                    v *= 1.0 + s[i, e] * xi[e]
            dn[i, d] = v * 2.0 / h
    b = np.zeros((6, 24))
    for i in range(8):
        b[0, 3 * i], b[1, 3 * i + 1], b[2, 3 * i + 2] = dn[i]
        b[3, 3 * i], b[3, 3 * i + 1] = dn[i, 1], dn[i, 0]
        b[4, 3 * i + 1], b[4, 3 * i + 2] = dn[i, 2], dn[i, 1]
        b[5, 3 * i], b[5, 3 * i + 2] = dn[i, 2], dn[i, 0]
    return b


def _element(h: float) -> tuple[np.ndarray, np.ndarray]:
    lam = E_PLA * NU_PLA / ((1 + NU_PLA) * (1 - 2 * NU_PLA))
    mu = E_PLA / (2 * (1 + NU_PLA))
    d = np.zeros((6, 6))
    d[:3, :3] = lam
    d[np.arange(3), np.arange(3)] += 2 * mu
    d[3:, 3:] = np.eye(3) * mu
    g = 1.0 / math.sqrt(3.0)
    ke = sum(_bmat((a, b, c), h).T @ d @ _bmat((a, b, c), h) * (h / 2.0) ** 3
             for a in (-g, g) for b in (-g, g) for c in (-g, g))
    return ke, _bmat((0.0, 0.0, 0.0), h)


def _inside(polys: list, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    flag = np.zeros(x.shape, dtype=bool)
    for poly in polys:
        for (x0, y0), (x1, y1) in zip(poly, np.roll(poly, -1, axis=0)):
            cross = (y0 > y) != (y1 > y)
            if cross.any():
                flag ^= cross & (x < x0 + (y - y0) * (x1 - x0) / (y1 - y0 + 1e-300))
    return flag


class BeamModel:
    """+x の側の梁のまわりの要素。solve(where) は、where の節点に合わせて 1 N の内向き（-x）の力を掛けた変位。"""

    def __init__(self, cup: Manifold, p: Params, h: float = 0.2):
        self.p, self.h = p, h
        self.w, self.w_fl = p.ball_win_hw - p.ball_cup_gap, p.ball_win_hw + p.ball_flange
        self.z_flare, self.z_top = p.wall + 3.0, parts.ball_cup_flange_top_z(p)
        x_lo, x_hi = self.w - 2.6, self.w_fl + 1.0
        y_lo, y_hi = parts.FLEX_Y[0] - 3.0, parts.FLEX_Y[1] + parts.FLEX_TIP_CUT + 1.0
        z_hi = self.z_top + 0.7
        nx, ny, nz = (int(round((x_hi - x_lo) / h)), int(round((y_hi - y_lo) / h)), int(round(z_hi / h)))
        gx, gy = np.meshgrid(x_lo + (np.arange(nx) + 0.5) * h, y_lo + (np.arange(ny) + 0.5) * h, indexing="ij")
        local = cup ^ geom.box(x_lo - 1.0, x_hi + 1.0, y_lo - 1.0, y_hi + 1.0, -1.0, z_hi + 1.0)
        occ = np.zeros((nx, ny, nz), dtype=bool)
        for k in range(nz):
            polys = geom.polygons(local.slice((k + 0.5) * h))
            if polys:
                occ[:, :, k] = _inside(polys, gx, gy)
        cells = np.argwhere(occ)
        corner = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
        self._gid = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k
        ids = np.stack([self._gid(cells[:, 0] + c[0], cells[:, 1] + c[1], cells[:, 2] + c[2]) for c in corner], axis=1)
        used, conn = np.unique(ids, return_inverse=True)
        self.used = used
        conn = conn.reshape(ids.shape)
        i, j, k = used // ((ny + 1) * (nz + 1)), (used // (nz + 1)) % (ny + 1), used % (nz + 1)
        self.dofs = (conn[:, :, None] * 3 + np.arange(3)).reshape(len(cells), 24)
        self.ke, self.b_centre = _element(h)
        self.free = np.repeat(~((i == 0) | (j == 0) | (k == nz)), 3)
        self.x, self.y, self.z = x_lo + i * h, y_lo + j * h, k * h
        self.elements = len(cells)
        diag = np.zeros(len(used) * 3)
        np.add.at(diag, self.dofs, np.broadcast_to(np.diag(self.ke), self.dofs.shape))
        self._inv = np.where(self.free, 1.0 / np.where(diag > 0.0, diag, 1.0), 0.0)
        self.steps = 0

        # 爪の下の端（窓の縁より外へ出た所の、y = SNAP_Y[0] から LOW_BAND まで）
        self.lug_low = ((self.x > self.w + 0.05) & (self.y >= parts.SNAP_Y[0] - 1e-6)
                        & (self.y <= parts.SNAP_Y[0] + LOW_BAND + 1e-6) & (self.z <= parts.SNAP_Z[2] + 0.2))
        # 外すときに工具で押す所：梁の上端から TOOL_Y の、フレアの外面（z = TOOL_Z）
        self.tool = ((self.x >= self.edge(self.z) - 0.3) & (self.x <= self.edge(self.z) + 0.1)
                     & (self.y >= parts.FLEX_Y[1] - TOOL_Y) & (self.y <= parts.FLEX_Y[1] + 1e-6)
                     & (self.z >= TOOL_Z[0]) & (self.z <= TOOL_Z[1]))

        # スリットをはさむ面の節点の組（梁の側と、ボウルの壁の側）。行ごとに、要素の並びから空いた所を探す
        xc = x_lo + (np.arange(nx) + 0.5) * h
        rows = []
        r = parts.FLEX_SLOT / 2.0
        for jj in range(ny):
            yc = y_lo + (jj + 0.5) * h
            if not (parts.FLEX_Y[0] + r + 0.1 <= yc <= parts.FLEX_Y[1] - 0.1):
                continue
            for kk in range(nz):
                zc = (kk + 0.5) * h
                if not (0.1 <= zc <= self.z_top - 0.1):
                    continue
                centre = float(self.edge(zc)) - parts.FLEX_BEAM - parts.FLEX_SLOT / 2.0
                i0 = int(np.argmin(np.abs(xc - centre)))
                if occ[i0, jj, kk]:
                    continue
                lo, hi = i0, i0
                while lo > 0 and not occ[lo - 1, jj, kk]:
                    lo -= 1
                while hi < nx - 1 and not occ[hi + 1, jj, kk]:
                    hi += 1
                if lo == 0 or hi == nx - 1 or (hi - lo + 1) * h > parts.FLEX_SLOT + 2.5 * h:
                    continue
                wall = self._face(lo, jj, kk)
                beam = self._face(hi + 1, jj, kk)
                if wall is not None and beam is not None:
                    rows.append((wall, beam, yc, zc))
        self.rows = rows

    def edge(self, z):
        """カップの外面の x（ベゼル、フレア、フランジ）。"""
        z = np.asarray(z, dtype=float)
        t = np.clip((z - self.p.wall) / (self.z_flare - self.p.wall), 0.0, 1.0)
        return self.w + (self.w_fl - self.w) * t

    def _face(self, i: int, j: int, k: int) -> np.ndarray | None:
        gids = np.array([self._gid(i, j + dj, k + dk) for dj in (0, 1) for dk in (0, 1)])
        at = np.searchsorted(self.used, gids)
        ok = (at < len(self.used)) & (self.used[np.minimum(at, len(self.used) - 1)] == gids)
        return at[ok] if ok.any() else None

    def _stiff(self, u: np.ndarray) -> np.ndarray:
        out = np.zeros_like(u)
        np.add.at(out, self.dofs, u[self.dofs] @ self.ke.T)
        out[~self.free] = 0.0
        return out

    def solve(self, where: np.ndarray) -> np.ndarray:
        f = np.zeros(len(self.used) * 3)
        f[np.flatnonzero(where) * 3] = -1.0 / where.sum()        # 合わせて 1 N、内向き（-x）
        u, r = np.zeros_like(f), np.where(self.free, f, 0.0)
        zv = self._inv * r
        d = zv.copy()
        rz, r0 = r @ zv, math.sqrt(r @ r)
        steps = 0
        while steps < 30000 and math.sqrt(r @ r) > 1e-8 * r0:
            kd = self._stiff(d)
            a = rz / (d @ kd)
            u += a * d
            r -= a * kd
            zv = self._inv * r
            rz, rz_old = r @ zv, rz
            d = zv + (rz / rz_old) * d
            steps += 1
        self.steps += steps
        return u

    def moved(self, u: np.ndarray, where: np.ndarray) -> float:
        """where の節点が内へ動いた量の平均（mm）。"""
        return -float(u[np.flatnonzero(where) * 3].mean())

    def closure(self, u: np.ndarray) -> tuple[float, float, float]:
        """スリットが閉じる量（梁の面がボウルの壁の面へ寄る量）のいちばん大きい所：(量, y, z)。"""
        best = (-math.inf, 0.0, 0.0)
        for wall, beam, yc, zc in self.rows:
            c = float(u[wall * 3].mean() - u[beam * 3].mean())
            if c > best[0]:
                best = (c, yc, zc)
        return best

    def strain(self, u: np.ndarray) -> np.ndarray:
        """要素ごとの主ひずみの絶対値の最大。"""
        eps = u[self.dofs] @ self.b_centre.T
        tensor = np.zeros((len(eps), 3, 3))
        tensor[:, 0, 0], tensor[:, 1, 1], tensor[:, 2, 2] = eps[:, 0], eps[:, 1], eps[:, 2]
        tensor[:, 0, 1] = tensor[:, 1, 0] = eps[:, 3] / 2.0
        tensor[:, 1, 2] = tensor[:, 2, 1] = eps[:, 4] / 2.0
        tensor[:, 0, 2] = tensor[:, 2, 0] = eps[:, 5] / 2.0
        return np.abs(np.linalg.eigvalsh(tensor)).max(axis=1)


def snap_margins(cup: Manifold, p: Params, h: float = 0.2) -> dict:
    """爪の下の端を基準にした、押し込みと外すときの見積もり（どちらも片側、梁は線形弾性で、当たりは入れない）。

    insert：窓の縁が爪の下の端を押し、下の端が ball_snap 引っ込んだとき。横の力（N）、スリットの閉じ量の最大（mm）と
    その位置、主ひずみ（要素ごと）。
    tool：フレアの外面（TOOL_Z）の梁の上端寄りを押したとき。スリットのどこかが FLEX_SLOT 閉じるまでに爪の下の端が
    引っ込む量（mm）とそのときの力（N）、爪の下の端を ball_snap 引っ込めるのに要る力（N）とそのときの閉じ量（mm）。
    """
    model = BeamModel(cup, p, h)
    u = model.solve(model.lug_low)
    scale = p.ball_snap / model.moved(u, model.lug_low)
    close, cy, cz = model.closure(u)
    strain = model.strain(u * scale)
    v = model.solve(model.tool)
    low, tool_close = model.moved(v, model.lug_low), model.closure(v)[0]
    return {
        "insert": {"force": scale, "closure": close * scale, "at": (cy, cz), "strain": strain},
        "tool": {"low_at_close": parts.FLEX_SLOT * low / tool_close, "force_at_close": parts.FLEX_SLOT / tool_close,
                 "force_for_snap": p.ball_snap / low, "closure_for_snap": p.ball_snap * tool_close / low},
        "elements": model.elements, "steps": model.steps, "rows": len(model.rows),
    }
