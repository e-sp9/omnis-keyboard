"""Measure the ball-facing side of each deposited road and the two cantilevers per seat."""

import numpy as np
import shapely as sh
from scipy.optimize import root

from . import bezel as cad, ceramic as socket
from .bezel_checks import sphere
from .ceramic_checks import LIFT, RADII, focus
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


def leaf_points(z):
    """Interior points of every free leaf, including the independent trial uprights' root layer."""
    for u in cad.SEATS:
        rot, o = socket.frame(cad.C, u)
        dz = z - o[2]
        if -socket.LENGTH < dz < 1.12:
            for sign in (-1, 1):
                yield sh.Point(*((o + rot @ [sign * 2.3, socket.shift(dz, u), 0])[:2] * [-1, 1]))


def gauge_backbone(section, z):
    parts = list(sh.get_parts(section))
    for point in leaf_points(z):
        leaves = [i for i, body in enumerate(parts) if body.covers(point)]
        require(len(leaves) == 1 and 1.0 < parts[leaves[0]].area < 2.2, "missing or fused leaf")
        parts.pop(leaves[0])
    require(len(parts) == 1 and all(parts[0].covers(sh.Point(x, 6)) for x in (-29, 29)),
            "separate gauge roots")
    return len(parts)


def section_properties(body, normal):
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
    k = np.linalg.solve(moment, normal)
    strain = abs((np.array(body.exterior.coords) - q) @ k).max()
    return normal @ k, strain


def clip_response(profile, bias=0.):
    """Layer-wise Euler-Bernoulli elements in series. Input heights relative to seat centre."""
    # Use the tightest layer on the straight insertion path. Integrate moment
    # squared exactly to its mid-plane for unit horizontal force.
    a, b, throat, *_ = min((row for row in profile if row[1] > 0), key=lambda row: row[2])
    tip = (a + b) / 2
    compliance = peak = 0.
    for lo, hi, _, inverse_i, fiber in profile:
        if lo >= tip:
            break
        compliance += inverse_i * ((tip - lo)**3 - max(0., tip - hi)**3) / 3
        peak = max(peak, (tip - lo) * fiber)
    # Use closed layer slabs for the seated and lifting envelopes, too.
    travel = np.linspace(0, tip, 101)
    opening = np.max([
        np.sqrt(np.maximum(0, 1.5**2 - (travel - np.clip(travel, lo, hi))**2)) - edge
        for lo, hi, edge, *_ in profile
    ], axis=0) + bias
    require(0 < opening[0] < opening[-1] and tip > .2, "clip does not capture ball")
    # E in MPa. Peak insertion with mu=.35 and a conservative 0.60 lead-in slope.
    # Frictionless pull-out via dU/dz. Both leaves act on the ball.
    delta = opening.max()
    force = 5500 * delta / compliance
    energy = 2260 * opening**2 / compliance  # N mm = mJ for the pair
    pull = np.diff(energy) / np.diff(travel)
    return dict(throat_mm=throat, travel_mm=delta, preload_mm=opening[0],
                strain_pct=100 * peak * delta / compliance,
                insert_N=2 * force * (.60 + .35) / (1 - .60 * .35),
                pull_N=pull.max(), barrier_mJ=energy.max() - energy[0], exit_mm=tip)


def bearing_center(rot, origin, stock):
    """Solve contact with the printed floor and both sides of the V, excluding the flexible jaws."""
    pt = sh.Point(*(origin[:2] * [-1, 1]))
    floor = max((hi for lo, hi, lines, r in stock if np.any(sh.distance(pt, lines) <= r)),
                default=-np.inf)
    require(abs(floor + cad.SEAT_R) < .0005, f"printed seat height {floor}")
    halves = [[], []]
    for lo, hi, lines, r in stock:
        dz = np.clip(0, lo, hi)
        if abs(dz) >= cad.SEAT_R - 1e-6:
            continue
        radius = np.sqrt(cad.SEAT_R**2 - dz**2)
        local = (sh.get_coordinates(sh.centroid(lines)) * [-1, 1] - origin[:2]) @ rot[:2, :2]
        for sign, half in zip((-1, 1), halves):
            behind = (local[:, 1] > .95) & (sign * local[:, 0] > 0)
            if np.any(behind):
                half.append((lines[behind], r[behind] + radius))
    require(all(halves), "missing printed V")

    def errors(q):
        center = sh.Point(*(q * [-1, 1]))
        return [min((sh.distance(center, lines) - r).min() for lines, r in half) for half in halves]

    fit = root(errors, origin[:2])
    require(max(abs(fit.fun)) < 1e-7 and np.linalg.norm(fit.x - origin[:2]) < .01, "printed V")
    return np.r_[fit.x, origin[2] + floor + cad.SEAT_R]


def clips(layers):
    responses = []
    centers = []
    for u in cad.SEATS:
        rot, o = socket.frame(cad.C, u)
        profiles = [[], []]
        stock = []
        last = 0.
        for z, roads in sorted(layers.items()):
            lo, hi = last - o[2], z - o[2]
            last = z
            mid = (lo + hi) / 2
            if not -socket.LENGTH < mid < 1.12:
                continue
            lines, r = geometry(roads)
            pt = sh.Point(*(o[:2] * [-1, 1]))
            near = sh.distance(pt, lines) < 5.
            if hi >= -cad.SEAT_R - .2:
                stock.append((lo, hi, lines[near], r[near]))
            parts = sh.get_parts(sh.union_all(sh.buffer(lines[near], r[near], quad_segs=24)))
            for sign, profile in zip((-1, 1), profiles):
                q = o + rot @ [sign * 2.3, socket.shift(mid, u), 0]
                probe = sh.Point(*(q[:2] * [-1, 1]))
                found = [body for body in parts if body.covers(probe)]
                require(len(found) == 1 and 1 < found[0].area < 2.2, f"leaf discontinuity {z} {q}")
                body = found[0]
                angle = socket.CLIP_ANGLE
                n = rot @ [sign * np.cos(angle), -np.sin(angle), 0]
                profile.append((lo, hi, body.distance(pt), *section_properties(body, n[:2] * [-1, 1])))
        centers.append(bearing_center(rot, o, stock))
        for profile in profiles:
            require(abs(profile[0][0] + socket.LENGTH) < .11 and profile[-1][1] > 1, "short leaf")
            responses += [clip_response(profile, bias) for bias in (-.01, 0., .01)]
    bounds = {key: [min(r[key] for r in responses), max(r[key] for r in responses)] for key in responses[0]}
    # 0.10 g is an upper design mass for one ceramic ball. The 55 mm
    # trackball bears directly on the V and floor, not on the spring clips.
    require(bounds["insert_N"][1] < 5 and bounds["strain_pct"][1] < .65, str(bounds))
    shock = .0001 * 5 * 9.81
    require(bounds["pull_N"][0] > .02 + shock, str(bounds))
    require(bounds["barrier_mJ"][0] > shock * bounds["exit_mm"][1], str(bounds))
    return bounds, list(focus(np.array(centers), cad.p))
