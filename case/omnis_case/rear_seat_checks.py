"""Recover rear datums and measure the inclined snap fit in the delivered geometry."""

import numpy as np
import shapely as sh
from scipy.optimize import root
from scipy.sparse.linalg import factorized

from . import bezel as cad, ceramic_checks as cc
from .rear_seat import H0, TIP, INSERT, LAND_X, LAND_Z
from .roof_audit import require
from .bricks import assemble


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
    pin = cad.cyl(cc.PIN_R, cc.PIN_Z, 10, (cc.PIN_START, 0))
    sweep = cad.M.batch_hull([pin, pin.translate(-cc.PIN_STROKE * INSERT)])
    require((local ^ sweep).is_empty(), "blocked rear removal pin")
    cc.check_load(u, points / 1.5)
    return origin


def bearing(stock, u):
    """Solve the three sphere-offset equations on closed extrusion slabs."""
    groups = [[], [], []]
    pin_end = np.array([cc.PIN_START, 0, cc.PIN_Z]) - cc.PIN_STROKE * INSERT
    for lo, hi, lines, r in stock:
        if hi > pin_end[2]:
            x = min(cc.PIN_START, pin_end[0] + (hi - pin_end[2]) / INSERT[2] * INSERT[0])
            tool = sh.LineString([(pin_end[0], 0), (x, 0)])
            require(np.all(sh.distance(tool, lines) - r >= cc.PIN_R), "blocked printed rear pin")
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
    return fit.x


def separate(parts, mid, sign):
    matches = [
        b
        for b in parts
        if 0.45 < b.area < 3 and 1.3 < sign * b.centroid.y < 2.7 and abs(b.centroid.x + mid * 0.84) < 1.0
    ]
    require(len(matches) == 1, f"missing or fused rear leaf at {mid}")
    return matches[0]


def motion(profile, center):
    """Nearest jaw contact while sliding along the inclined insertion axis."""
    s = np.linspace(0, 2, 401)
    path = center - s[:, None] * INSERT
    probes = sh.points(path[:, :2])
    distances = np.full(len(path), np.inf)
    contacts = np.zeros_like(path)
    for lo, hi, body in profile:
        if hi < -3:
            continue
        dz = np.clip(path[:, 2], lo, hi)
        d = np.hypot(sh.distance(probes, body), dz - path[:, 2])
        closer = d < distances
        if closer.any():
            contacts[closer, :2] = sh.get_coordinates(sh.shortest_line(probes[closer], body))[1::2]
            contacts[closer, 2] = dz[closer]
            distances[closer] = d[closer]
    opening = 1.5 - distances
    peak = opening.argmax()
    require(opening[peak] > opening[0] > 0.05 and opening[-1] < -0.05, "rear clip has play or no capture")
    return s, opening, contacts, (contacts - path) / distances[:, None]


def tensile(eps):
    strain = np.zeros((len(eps), 3, 3))
    strain[:, range(3), range(3)] = eps[:, :3]
    for j, (a, b) in enumerate(((0, 1), (1, 2), (2, 0))):
        strain[:, a, b] = strain[:, b, a] = eps[:, j + 3] / 2
    return np.linalg.eigvalsh(strain)[:, -1] * 100


def fem(profile, center, dx=0.10):
    # Voxelise the measured sections. The free length runs from the first
    # open slit to the last deposited layer of the jaw.
    origin = np.array([-1.0, 1.0, H0])
    ids = np.indices((int(7 / dx), int(2.5 / dx))).reshape(2, -1).T
    xy = ((ids + 0.5) * dx + origin[:2]).T
    vox = []
    for k, z in enumerate(np.arange(H0 + dx / 2, TIP, dx)):
        body = next(b for lo, hi, b in profile if lo <= z < hi)
        ij = ids[sh.contains_xy(body, *xy)]
        vox.extend(np.c_[ij, np.repeat(k, len(ij))])
    s, opening, contacts, normals = motion(profile, center)
    xyz, dofs, matrix, gradient = assemble(vox, origin, dx, 2260.0, 0.35)
    free = np.flatnonzero(np.repeat(xyz[:, 2] > H0 + 0.0001, 3))
    solve = factorized(matrix[free][:, free])
    strains = []
    forces = []
    peak = opening.argmax()
    # Loose fit bounds the seated pull. Tight fit bounds the strain
    # at seating, at the narrowest point, and on the approach bevel.
    for i in (0, peak, np.flatnonzero(opening > 0)[-1] // 2):
        patch = np.linalg.norm(xyz - contacts[i], axis=1) < 0.29
        require(patch.any(), "missing rear contact patch")
        load = np.zeros_like(xyz)
        load[patch] = normals[i] / patch.sum()
        unit = np.zeros(load.size)
        unit[free] = solve(load.ravel()[free])
        rate = unit @ load.ravel()
        forces.append(1 / rate)
        disp = unit * (opening[i] + 0.05) / rate
        strains.append(tensile(disp[dofs] @ gradient((0, 0, 0)).T).max())
    return forces, strains


def capture(profile, center, rate):
    s, opening, _, normals = motion(profile, center)
    peak = opening.argmax()
    pull = -2 * rate * np.maximum(opening - 0.05, 0) * (normals @ INSERT)
    require(pull[0] >= 0.12, f"weak rear capture {pull[0]:.5f} N")
    work = np.trapezoid(pull[: peak + 1], s[: peak + 1])
    require(work > 0.0001 * 5 * 9.81 * s[peak], "rear clip 5 g barrier")
    return dict(
        seated_N=pull[0],
        pull_N=pull.max(),
        preload_mm=opening[0] - 0.05,
        travel_mm=opening[peak] + 0.05,
        barrier_mJ=work,
    )


def profiles(cup, u, step=0.10):
    sign, o = frame(u)
    local = cup.translate(-o).scale(sign)
    result = [[], []]
    for z in np.arange(H0, TIP - 0.001, step):
        mid = z + step / 2
        parts = sh.get_parts(cad.g.planar_slice(local, mid))
        for s, profile in zip((-1, 1), result):
            shape = separate(parts, mid, s)
            profile.append((z, z + step, sh.transform(shape, lambda xy: xy * [1, s])))
    return result


def printed(stack, u, *, extrusion):
    """Use the same contact recovery on layer mid-sections and actual G-code."""
    from .ceramic_roads import support
    from .roof_audit import geometry

    signs, o = frame(u)
    stock = []
    leaves = [[], []]
    fractions = []
    previous = []
    for a, b, layer in stack:
        lo, hi = a - o[2], b - o[2]
        mid = (lo + hi) / 2
        if mid < H0 - 0.2 or lo > 2.0:
            continue
        if extrusion:
            xy = (np.array([r[:2] for r in layer]) * [-1, 1] - o[:2]) * signs[:2]
            near = sh.distance(sh.Point(0, 0), sh.linestrings(xy)) < 8
            local = [(a, b, *r[2:]) for (a, b), r, ok in zip(xy, layer, near) if ok]
            lines, width = geometry(local)
            if mid > H0:
                active = sh.distance(sh.Point(0, 0), lines) < 4.5
                if active.any():
                    fractions.append(support([r for r, ok in zip(local, active) if ok], previous))
            previous = local
            parts = sh.get_parts(sh.union_all(sh.buffer(lines, width, quad_segs=32)))
        else:
            section = sh.transform(layer, lambda xy: (xy * [-1, 1] - o[:2]) * signs[:2])
            parts = sh.get_parts(section)
        jaws = []
        if H0 < mid < TIP:
            for s, leaf in zip((-1, 1), leaves):
                body = separate(parts, mid, s)
                jaws.append(body)
                leaf.append((lo, hi, sh.transform(body, lambda xy: xy * [1, s])))
        if extrusion:
            rigid = np.ones(len(lines), dtype=bool)
            for body in jaws:
                rigid &= ~sh.intersects(lines, body)
            stock.append((lo, hi, lines[rigid], width[rigid]))
        else:
            pieces = [part for part in parts if part not in jaws]
            zones = [sh.box(0.92, -4, 4, 4), sh.box(-5, -4, 0.92, 0), sh.box(-5, 0, 0.92, 4)]
            rigid = np.array([q for zone in zones for q in sh.intersection(pieces, zone) if q.area > 0])
            if len(rigid):
                stock.append((lo, hi, rigid, np.zeros(len(rigid))))
    q = bearing(stock, u)
    responses = []
    if extrusion:
        for s, profile in zip((-1, 1), leaves):
            responses.append(response(profile, q * [1, s, 1]))
    return o + signs * q, responses, fractions


def response(profile, center):
    rates, strains = fem(profile, center)
    require(max(strains) < 0.85, f"rear principal strain {max(strains):.4f}%")
    return capture(profile, center, rates[0]) | dict(principal_pct=max(strains))
