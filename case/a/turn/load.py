"""Reduced Kirchhoff plate, unilateral foundations, small displacements in mm."""

import numpy as np
from scipy.optimize import minimize
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

from .geometry import A, t


def influence(E=1600.0, step=1):
    # Surface energy D/2 (wxx²+wyy²+2νwxxwyy+2(1−ν)wxy²).
    nx, ny = round(20 / step) + 1, round(56 / step) + 1
    indices = np.arange(nx * ny).reshape(nx, ny)
    xx, yy = np.meshgrid(
        np.linspace(t.lid_left, t.lid_right, nx),
        np.linspace(-28, 28, ny),
        indexing="ij",
    )
    nu = 0.34
    thickness = np.where(np.hypot(xx - A, yy) < 7.7, 1.25, 3.2)
    d = E * thickness**3 / (12 * (1 - nu**2)) * step**2
    rows, cols, values = [], [], []

    def add(i, j, seq):
        row = len(dofs)
        dofs.append((i, j))
        for u, v, c in seq:
            rows.append(row)
            cols.append(indices[i + u, j + v])
            values.append(c / step**2)

    dofs = []
    for i, j in np.ndindex(nx, ny):
        x = [(-1, 0, 1), (0, 0, -2), (1, 0, 1)] if 0 < i < nx - 1 else []
        y = [(0, -1, 1), (0, 0, -2), (0, 1, 1)] if 0 < j < ny - 1 else []
        add(i, j, x + [(u, v, nu * c) for u, v, c in y])
        add(i, j, [(u, v, (1 - nu**2) ** 0.5 * c) for u, v, c in y])
        k = np.sqrt(2 * (1 - nu))
        if i < nx - 1 and j < ny - 1:
            add(i, j, [(0, 0, k), (1, 0, -k), (0, 1, -k), (1, 1, k)])
    L = coo_matrix((values, (rows, cols)), shape=(len(dofs), nx * ny)).tocsr()
    K = (L.T @ L.multiply(d[tuple(np.array(dofs).T)][:, None])).tocsc()
    nodes = []
    for i in [0, nx - 1]:
        for j in range(ny):
            y = abs(yy[i, j])
            if (i == 0 and y >= 16) or (i and (10.2 < y < 12 or y >= 26)):
                nodes.append((indices[i, j], 1, 0.2, 250.0 * step))
            if i and 13 <= y <= 25:
                nodes.append((indices[i, j], -1, 0.35, 100.0 * step))
            if i == 0 and y <= 3:
                nodes.append((indices[i, j], -1, 0.65, 35.0 * step))
    loads = [indices[i, j] for i in (0, nx - 1) for j in (0, ny // 2, ny - 1)] + [
        indices[nx // 2, ny // 2]
    ]
    keep = np.unique([n[0] for n in nodes] + loads)
    rest = np.setdiff1d(indices.ravel(), keep)
    back = -splu(K[rest, :][:, rest]).solve(K[rest, :][:, keep].toarray())
    group = K[keep, :]
    S = group[:, keep].toarray() + group[:, rest] @ back
    idx, sign, gap, spring = map(np.array, zip(*nodes))
    contact = np.searchsorted(keep, idx)
    for n in loads:
        for F in (5.0, -5.0):
            ext = np.zeros(len(keep))
            ext[np.searchsorted(keep, n)] = F

            def energy(w, ext=ext):
                force = S @ w
                c = (sign * w[contact] - gap).clip(min=0)
                return 0.5 * w @ force - w @ ext + 0.5 * (
                    spring * c
                ) @ c, force - ext + np.bincount(
                    contact, weights=sign * spring * c, minlength=len(w)
                )

            q = minimize(
                energy,
                np.zeros(len(keep)),
                jac=True,
                method="L-BFGS-B",
                options={
                    "gtol": 1.0e-7,
                    "ftol": 1.0e-14,
                    "maxiter": 5000,
                    "maxcor": 60,
                },
            )
            w = np.zeros(nx * ny)
            w[keep] = q.x
            w[rest] = back @ q.x
            assert abs(q.jac).max() < 0.001, (q.message, abs(q.jac).max())
            reactions = spring * (sign * q.x[contact] - gap).clip(min=0)
            # Remaining minimum gap to a cell, including print error on the lid.
            dx = (abs(xx - 24.73) - 0.5).clip(min=0)
            top = (
                t.extra
                + t.holder_back
                - 0.5
                - t.cell_depth
                - t.axis_error
                - np.sqrt(np.maximum(0, 7.25**2 - dx**2))
                - 0.27
                - 0.10
            )
            remain = (top - t.lid_back - w.reshape(nx, ny)).min()
            yield [
                xx.flat[n],
                yy.flat[n],
                F,
                w[n],
                min(w),
                max(w),
                np.ptp(w.reshape(nx, ny)[0]),
                sum(reactions[(idx < ny) & (sign < 0)]),
                remain,
            ]


if __name__ == "__main__":
    for row in influence():
        print(*map(float, row))
