"""Measure the ball-facing side of each deposited road and the rigid seating surfaces."""

import numpy as np
import shapely as sh
from scipy.optimize import root

from . import bezel as cad
from .bezel_checks import sphere
from .ceramic_checks import LIFT, RADII
from .roof_audit import geometry, require

# Additional allowances, beyond the commanded full line width. These are
# sensitivities, not measurements of excess flow or runout on a physical printer.
SEAM = .05
ECCENTRICITY = .20


def gaps(layers, bezel, positions=None):
    """Distance to closed layer slabs swept by round-ended beads, in print coordinates."""
    if positions is None:
        positions = [cad.C + sphere(r)[1] for r in RADII]
    centers = np.array(positions) * [-1, 1, 1]
    if bezel:
        centers[:, 2] += cad.HEIGHT
    probes = sh.points(centers[:, :2])
    last, rows = 0., []
    for z, roads in sorted(layers.items()):
        lines, widths = geometry(roads)
        edge = (sh.distance(probes[:, None], lines) - widths).min(axis=1)
        def bound(lift, extra):
            height = centers[:, 2] - lift
            return np.hypot(edge - extra, height - np.clip(height, last, z)) - RADII

        rows.append([bound(0, 0), bound(LIFT, 0), bound(LIFT, ECCENTRICITY + SEAM)])
        last = z
    native, raised, worst = np.min(rows, axis=0)
    return dict(seated_mm=native.tolist(), raised_mm=raised.tolist(), worst_mm=worst.tolist())


def section_properties(body):
    """Integrate area moments of each solid road union in its centroid frame."""
    body = sh.orient_polygons(body)
    q = np.array(body.centroid.coords)[0]
    moment = np.zeros((2, 2))
    for ring in (body.exterior, *body.interiors):
        xy = np.array(ring.coords) - q
        a, b = xy[:-1], xy[1:]
        det = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
        # Signed triangles (0,a,b). Retain product of inertia for the sloped jaw.
        moment += ((2 * a + b).T @ (a * det[:, None])
                   + (a + 2 * b).T @ (b * det[:, None])) / 24
    inverse = np.linalg.inv(moment)
    return inverse, (np.array(body.exterior.coords) - q) @ inverse


def column_stress(layers):
    """Worst bending stress per lateral newton before each column rejoins the shell.

    Follow the extruded cross sections downwards. A split still loads its
    common stem up to the taller tip. A merger ends the unsupported span of
    both stems. Ignore incidental overlaps under 5% of the smaller section
    when deciding whether a neighbouring stem braces the column.
    """
    from .roof_audit import ink

    above = []
    worst = None
    levels = sorted(layers)
    for lo, hi in reversed(list(zip([0.] + levels, levels))):
        bodies = sh.get_parts(ink(layers[hi]))
        tops = [hi] * len(bodies)
        for child, top in above:
            parents = [i for i, body in enumerate(bodies)
                       if body.intersection(child).area > .05 * min(body.area, child.area)]
            if len(parents) == 1:
                i, = parents
                tops[i] = max(tops[i], top)
        above = list(zip(bodies, tops))
        for body, top in above:
            # The largest dot product over all unit load directions is
            # the norm of the stress vector. Check every neck, even mid-span.
            _, fibers = section_properties(body)
            stress = (top - lo) * np.linalg.norm(fibers, axis=1).max()
            if worst is None or stress > worst["MPa_per_N"]:
                worst = dict(MPa_per_N=stress, area_mm2=body.area, height_mm=top - lo,
                             root_z_mm=lo, center_mm=body.centroid.coords[0])
    require(worst and worst["MPa_per_N"] <= 25, f"isolated cup column: {worst}")
    return worst


def bearing_center(stock):
    """Intersect three measured sphere offsets in local coordinates.

    Use the closed lower corner of each deposited layer, so a sagging or
    misplaced preceding road cannot hide behind a nominal CAD tangent.
    """
    floor = max((hi for lo, hi, lines, r in stock if np.any(sh.distance(sh.Point(0, 0), lines) <= r)),
                default=-np.inf)
    require(abs(floor + 1.5) < .0005, f"printed seat height {floor}")
    halves = [[], []]
    for lo, hi, lines, r in stock:
        dz = np.clip(0, lo, hi)
        if abs(dz) >= 1.5 - 1e-6:
            continue
        xy = sh.get_coordinates(sh.centroid(lines))
        for sign, half in zip((-1, 1), halves):
            for i in np.flatnonzero(sign * xy[:, 0] >= 0):
                half.append((lines[i], r[i], dz))
    require(all(halves), "missing printed stops")
    groups = [tuple(map(np.asarray, zip(*half))) for half in halves]

    def errors(q):
        return [min(sh.distance(sh.Point(*q), lines) - r - np.sqrt(2.25 - dz**2))
                for lines, r, dz in groups]

    fit = root(errors, np.zeros(2))
    require(max(abs(fit.fun)) < 1e-7 and np.linalg.norm(fit.x) < .01, "printed stop position")
    # Only the two moving arms may enter the swept volume on insertion.
    entry = sh.LineString([fit.x, fit.x - [0, 3]])
    for lines, r, dz in groups:
        clearance = sh.distance(entry, lines) - r - np.sqrt(2.25 - dz**2)
        require(clearance.min() >= -1e-6, "blocked printed insertion")
    contacts = [[0., 0., -1.]]
    for lines, r, dz in groups:
        pt = sh.Point(*fit.x)
        dist = sh.distance(pt, lines)
        i = (dist - r - np.sqrt(2.25 - dz**2)).argmin()
        v = sh.get_coordinates(sh.shortest_line(pt, lines[i]))[1] - fit.x
        contacts.append(np.r_[v * (1 - r[i] / dist[i]), dz[i]] / 1.5)
    return fit.x, np.array(contacts)


def support(current, below):
    """Fraction of each capsule's area supported by the preceding layer."""
    lines, r = geometry(current)
    lower, w = geometry(below)
    patches = sh.buffer(lines, r)
    land = sh.union_all(sh.buffer(lower, w))
    ratio = sh.area(sh.intersection(patches, land)) / sh.area(patches)
    require(ratio.min() >= .60, f"socket road support {ratio.min():.1%}")
    return ratio.min()
