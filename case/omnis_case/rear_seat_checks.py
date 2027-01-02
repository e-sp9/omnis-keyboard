"""Recover rear datums and measure the inclined insertion path in the delivered geometry."""

import numpy as np
import shapely as sh
from scipy.optimize import root

from . import bezel as cad, ceramic_checks as cc
from .rear_seat import INSERT, LAND_X, LAND_Z
from .roof_audit import require


def frame(u):
    # +X is radially outward in each socket, +Y across its jaws.
    return np.array([np.sign(u[0]), 1.0, 1.0]), cad.C + 29 * u


def hard_stops(cup, u):
    sign, origin = frame(u)
    local = cup.translate(-origin).scale(sign)
    floor = [1.2, 0, -0.9]
    points = np.array(
        [floor, *[[LAND_X, s * np.sqrt(2.25 - LAND_Z**2 - LAND_X**2), LAND_Z] for s in (-1, 1)]]
    )
    for target in points:
        hits = local.ray_cast([0, 0, 0], 1.2 * target)
        require(hits and np.linalg.norm(hits[0].position - target) < 0.0001, "rear stop position")
    cc.check_load(u, points / 1.5)
    return origin


def bearing(stock, u, *, normals=False):
    """Solve the three sphere-offset equations on closed extrusion slabs."""
    groups = [[], [], []]
    for lo, hi, lines, r in stock:
        if hi < -1.6 or lo > 1.6:
            continue
        near = sh.distance(sh.Point(0, 0), lines) - r < 1.65
        for shape, width in zip(lines[near], r[near]):
            x, y = sh.get_coordinates(sh.shortest_line(sh.Point(0, 0), shape))[1]
            k = 0 if x > 0.92 else 1 if y < 0 else 2
            groups[k].append((lo, hi, shape, width))
    require(all(groups), "missing rear stop")
    groups = [tuple(map(np.asarray, zip(*group))) for group in groups]

    def points(q):
        hits = []
        for lo, hi, lines, r in groups:
            pt = sh.Point(q[:2])
            d = sh.distance(pt, lines)
            dz = np.clip(q[2], lo, hi) - q[2]
            i = np.argmin(np.hypot(d - r, dz))
            require(d[i] > r[i], "obstructed rear socket")
            vec = sh.get_coordinates(sh.shortest_line(pt, lines[i]))[1] - q[:2]
            hits.append(np.r_[vec * (1 - r[i] / d[i]), dz[i]])
        return np.asarray(hits)

    fit = root(lambda q: np.linalg.norm(points(q), axis=1) - 1.5, np.zeros(3))
    require(max(abs(fit.fun)) < 1.0e-7 and np.linalg.norm(fit.x) < 0.01, "printed rear position")
    cc.check_load(u, points(fit.x) / 1.5)
    travel = fit.x - np.linspace(0, 3, 301)[:, None] * INSERT
    probes = sh.points(travel[:, :2])
    for lo, hi, lines, r in stock:
        if hi < -3.6 or lo > 1.51:
            continue
        use = sh.distance(sh.Point(0, 0), lines) - r < 4.6
        if not use.any():
            continue
        dz = np.clip(travel[:, 2], lo, hi) - travel[:, 2]
        edge = (sh.distance(probes[:, None], lines[use]) - r[use]).min(axis=1)
        require(np.hypot(edge, dz).min() > 1.5 - 1e-6, "blocked inclined insertion")
    return (fit.x, points(fit.x) / 1.5) if normals else fit.x
