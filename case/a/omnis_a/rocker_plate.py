"""Bicubic Kirchhoff plate elements for the suspended #46 door (mm, N).

Each rectangular element has w, wx, wy, wxy at four corners. A flat shell
is used for the web, with locally increased bending thickness at the two
longitudinal webs. No credit for the parallel-axis shift at the steps,
the two latch eyes, or the fillet at the hinge. Supports are discrete;
this is not a simulation of FDM fracture or contact stress.
"""

import numpy as np
import shapely
from scipy.optimize import minimize
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

from . import rocker as r


def hermite(t, h):
    return np.array(
        [
            [1 - 3 * t * t + 2 * t**3, h * t * (1 - t) ** 2, 3 * t * t - 2 * t**3, h * t * t * (t - 1)],
            [(6 * t * t - 6 * t) / h, 1 - 4 * t + 3 * t * t, (6 * t - 6 * t * t) / h, 3 * t * t - 2 * t],
            [(12 * t - 6) / h**2, (6 * t - 4) / h, (6 - 12 * t) / h**2, (6 * t - 2) / h],
        ]
    )


def element(h, modulus, nu=0.34):
    points, weights = np.polynomial.legendre.leggauss(4)
    d = np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]]) * modulus / (12 * (1 - nu**2))
    k = np.zeros((16, 16))
    # tensor order -> node order
    order = np.arange(16).reshape(2, 2, 2, 2).transpose(0, 2, 1, 3).reshape(-1)
    for i, w in zip(points, weights, strict=True):
        a = hermite((i + 1) / 2, h)
        for j, v in zip(points, weights, strict=True):
            b = hermite((j + 1) / 2, h)
            B = np.array([np.kron(b[0], a[2]), np.kron(b[2], a[0]), 2 * np.kron(b[1], a[1])])[:, order]
            k += B.T @ d @ B * w * v * h * h / 4
    return k


def analyse(h=0.75, modulus=1200.0, stiff=True, *, fields=None, free_pin=False):
    outline = shapely.Polygon(r.profile().to_polygons()[0])
    ix, iy = np.meshgrid(np.arange(0, 38 / h), np.arange(-31 / h, 28 / h))
    cells = np.array([ix.ravel(), iy.ravel()]).T
    cells = cells[shapely.contains_xy(outline, *((cells + 0.5) * h).T)]
    nodes, indices = np.unique(
        (cells[:, None, :] + [[0, 0], [1, 0], [0, 1], [1, 1]]).reshape(-1, 2), axis=0, return_inverse=True
    )
    nodes *= h
    x, y = ((cells + 0.5) * h).T
    # Subtract .1 in Z and omit the outer .15 at rib boundaries.
    depth = np.full(len(x), r.ROCKER.skin - 0.10)
    if stiff:
        depth[(x > 31.45) & (x < 33.31) & (y > -27.45) & (y < 24.35)] = 3.24
        depth[(x > 29.97) & (x <= 31.45) & (y > -27.45) & (y < 24.35)] = 2.24
        depth[(x > 16.49) & (x < 18.55) & (y > -27.45) & (y < 24.35)] = 3.24
        depth[(x >= 18.55) & (x < 20.03) & (y > -27.45) & (y < 24.35)] = 2.24
        depth[(x > 13.03) & (x < 13.95) & (((y > -20.95) & (y < -6.55)) | ((y > 3.35) & (y < 18)))] = 5.0
    mat = element(h, modulus)
    ids = (4 * indices[:, None] + np.arange(4)).reshape(-1, 16)
    n = len(nodes) * 4
    k = coo_matrix(
        (
            (depth[:, None, None] ** 3 * mat).ravel(),
            (np.repeat(ids, 16, axis=1).ravel(), np.tile(ids, (1, 16)).ravel()),
        ),
        shape=(n, n),
    ).tocsc()

    def point(px, py):
        return np.argmin(np.linalg.norm(nodes - (px, py), axis=1))

    hinges = [point(r.AX, y) for y in (-25.8, 22.8)]
    corners = [(r.SIDE, -23.60), (r.SIDE, 19.35), (18.5, -30.12), (18.5, 26.98)]
    cases = (
        [("centre", (25.0, r.Y), 1)]
        + [("push" + str(i), p, 1) for i, p in enumerate(corners)]
        + [("pull" + str(i), p, -1) for i, p in enumerate(corners)]
    )
    base = [point(14.96, u) for u in np.linspace(-19.5, 16.3, 11)]
    base.extend(point(x, y) for x in (3.0, 7.0, 10.8) for y in (-19.96, 16.76))
    catches = [point(8.17, u) for u in r.LUGS]
    supports = base + catches
    # Condense at the contact nodes, retaining the two eye reactions,
    # unilateral stops and two hinge pins. Positive displacement is inward.
    fixed = 4 * np.array(hinges)
    hold = 4 * np.array(supports)
    free = np.setdiff1d(np.arange(n), np.r_[fixed, hold])
    f = np.zeros((n, len(cases)))
    for j, (_, p, d) in enumerate(cases):
        disk = np.linalg.norm(nodes - p, axis=1) <= 2.25
        f[0::4, j][disk] = 5 * d / disk.sum()
    fac = splu(k[free][:, free])
    links = k[free][:, hold]
    u = fac.solve(np.column_stack([links.toarray(), f[free]]))
    H = k[hold][:, hold].toarray() - links.T @ u[:, : len(hold)]
    q = f[hold] - links.T @ u[:, len(hold) :]
    # Solve end contact inequalities. A loaded seat cannot pull the web
    # down and an eye cannot push the web up. Use actual assembly
    # clearance limits in the active set for each load direction.
    sense = np.array([1.0] * len(base) + [-1.0] * len(catches))
    result = {}
    for j, (name, _, direction) in enumerate(cases):
        # Contact inequalities have distinct offsets. The hinge may
        # settle toward or away from the cell. Include 0.50 Z wear.
        axle = (0.66 if free_pin else 0.43) * direction
        limits = np.array([0.20] * len(base) + [-1.41] * len(catches)) - axle

        def energy(u, H=H, qj=q[:, j]):
            return (0.5 * u @ (H @ u) - u @ qj, H @ u - qj)

        trial = minimize(
            energy,
            limits,
            method="L-BFGS-B",
            jac=True,
            bounds=[(None, l) if sign > 0 else (l, None) for l, sign in zip(limits, sense, strict=True)],
            options={"ftol": 1e-14, "gtol": 1e-11, "maxiter": 2000},
        )
        active = np.abs(trial.x - limits) < 1e-5
        for _ in range(64):
            disp = limits.copy()
            disp[~active] = np.linalg.solve(
                H[~active][:, ~active], q[~active, j] - H[~active][:, active] @ disp[active]
            )
            forces = q[:, j] - H @ disp
            violation = np.where(active, -forces * sense, (disp - limits) * sense)
            if max(violation) < 1.0e-8:
                break
            active[np.argmax(violation)] ^= True
        else:
            raise ArithmeticError("Inconsistent unilateral reactions")
        field = np.zeros(n)
        field[hold] = disp
        field[free] = u[:, len(hold) + j] - u[:, : len(hold)] @ disp
        reaction = f[:, j] - k @ field
        defl = field[::4] + axle
        x, y = nodes.T
        dx = np.maximum(0, abs(x - r.X) - 0.75)
        inside = (dx <= 7.32) & (abs(y - r.Y) <= 26.25)
        top = np.full(len(x), r.ROCKER.skin + 0.10)
        if stiff:
            top[(x >= 18.1) & (x <= 20.33)] = 2.44
            top[(x >= 16.19) & (x <= 18.85)] = 3.44
            top[(x >= 29.67) & (x <= 31.90)] = 2.44
            top[(x >= 31.15) & (x <= 33.61)] = 3.44
        crown = r.TOP - 8.05 - 1.0 - np.sqrt(np.maximum(0, 7.32**2 - dx**2))
        gap = crown - top - defl
        loc = np.argmin(np.where(inside, gap, 100))
        if fields is not None:
            fields[name] = (nodes.copy(), np.column_stack((defl, field[1::4], field[2::4])))
        result[name] = {
            "min_mm": min(defl),
            "max_mm": max(defl),
            "critical_xy": list(nodes[loc]),
            "margin_mm": gap[loc],
            "eye_N": list(forces[-2:]),
            "hinges_N": list(reaction[fixed]),
            "balance_N": abs(sum(reaction[::4]) - direction * 5),
        }
    return {"nodes": len(nodes), "mesh_mm": h, "E_MPa": modulus, "ribs": stiff, "cases": result}


def deformed(door, sample):
    from scipy.spatial import cKDTree

    nodes, displacements = sample
    tree = cKDTree(nodes)

    def move(points):
        dist, near = tree.query(points[:, :2], k=4)
        weight = 1 / (dist**2 + 1.0e-8)
        field = (displacements[near] * weight[:, :, None]).sum(axis=1) / weight.sum(axis=1)[:, None]
        offset = points[:, 2] - r.ROCKER.skin / 2
        return points + np.column_stack((-offset * field[:, 1], -offset * field[:, 2], field[:, 0]))

    return door.refine_to_length(1.0).warp_batch(move)
