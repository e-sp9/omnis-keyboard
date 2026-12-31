"""Measure the ball-facing side of each deposited road and the two cantilevers per seat."""

import numpy as np
import shapely as sh
from scipy.optimize import root

from . import bezel as cad, ceramic as socket
from .bezel_checks import sphere
from .ceramic_checks import (LIFT, PIN_R, PIN_START, PIN_STROKE, PIN_Z,
                             RADII, RIM_MIN, focus, check_load)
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
    from . import rear_seat
    for u in cad.SEATS:
        if abs(u[0])>.1:
            o=cad.C+29*u
            dz=z-o[2]
            if rear_seat.H0<dz<rear_seat.TIP:
                x,y=sh.Polygon(rear_seat.blade(dz).to_polygons()[0]).centroid.coords[0]
                for sign in (-1,1):
                    yield sh.Point(-o[0]-np.sign(u[0])*x,o[1]+sign*y)
            continue
        rot, o = socket.frame(cad.C, u)
        dz = z - o[2]
        if -socket.LENGTH < dz < .9:
            for sign in (-1, 1):
                yield sh.Point(*((o + rot @ [sign * 2, socket.shift(dz, u) - .45, 0])[:2] * [-1, 1]))


def gauge_backbone(section, z):
    parts = list(sh.get_parts(section))
    for point in leaf_points(z):
        leaves = [i for i, body in enumerate(parts) if body.covers(point)]
        require(len(leaves) == 1 and .85 < parts[leaves[0]].area < 3.6, "missing or fused leaf")
        parts.pop(leaves[0])
    require(len(parts) == 1 and all(parts[0].covers(sh.Point(x, 6)) for x in (-29, 29)),
            "separate gauge roots")
    return len(parts)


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


def loaded_clearance(profile, load, centers):
    """Propagate the worst seated load along the arm. Check both lift positions."""
    probes, radii = centers
    displacement = np.zeros(2)
    slope = np.zeros(2)
    gap = np.inf
    for lo, hi, body in profile:
        # Integrate curvature M/EI = -z F/EI up to this layer's far face.
        a, b = min(0, lo), min(0, hi)
        inverse, _ = section_properties(body)
        k = inverse @ load
        increment = (a*a - b*b) / 2
        displacement += (hi-lo)*slope + (hi * increment + (b**3 - a**3) / 3) * k
        slope += increment * k
        # Moving the jaw outward in X only increases the gap. Bound motion
        # towards the bowl with the largest inward Y deflection on this layer.
        xy = sh.distance(sh.points(probes[:, :2]), body) + min(0., displacement[1])
        dz = probes[:, 2] - np.clip(probes[:, 2], lo, hi)
        gap = min(gap, (np.hypot(xy, dz) - radii).min())
    return gap


def clip_response(profile, center=(0., 0.), spheres=None):
    """Linear cantilever, in the local XY frame. Integrate both bending axes.

    The ball travels in +Y, tangent to the rigid floor. Resolve the force
    normal to the nearest bead on the two cheeks, not along the print axis.
    Both tolerance extrema use the same measured sections. At each position
    force and strain are proportional to positive interference, so the loose
    end bounds retention and the tight end bounds insertion.
    """
    compliance = np.zeros((2, 2))
    fibers = []
    travel = np.linspace(0, 1.8, 361)
    probes = sh.points(np.column_stack([np.zeros_like(travel), -travel]) + center)
    opening = np.full_like(travel, -np.inf)
    normal = np.zeros((len(travel), 2))
    for lo, hi, body in profile:
        if lo < 0:
            inverse, section = section_properties(body)
            compliance += inverse * ((-lo)**3 - max(0., -hi)**3) / 3
            fibers.append(-lo * section)
        dz = np.clip(0., lo, hi)
        if abs(dz) >= 1.5:
            continue
        distance = sh.distance(probes, body)
        delta = np.sqrt(1.5**2 - dz**2) - distance
        active = delta > opening
        if active.any():
            lines = sh.shortest_line(probes[active], body)
            vectors = sh.get_coordinates(lines).reshape(-1, 2, 2)
            normal[active] = (vectors[:, 1] - vectors[:, 0]) / distance[active, None]
            opening[active] = delta[active]
    require(abs(profile[0][0] + socket.LENGTH) < .01 and profile[-1][1] > .8, "short leaf")
    peak = opening.argmax()
    require(opening[0] > .05 and opening[peak] > opening[0] and opening[-1] < -.05,
            "clip has play or no capture")
    # The rigid seat takes the inward force. Until the ball starts to move
    # both arms contribute. Twice the weaker arm is a lower bound at rest.
    def response(bias, mu):
        force = normal + mu * normal[:, ::-1] * [-1, 1]
        rate = np.sum((force @ compliance) * normal, axis=1)
        require(rate.min() > 0, "jammed clip")
        return force * (np.maximum(opening + bias, 0.) / rate)[:, None]

    loose = response(-.05, 0.)
    pull = -2 * 2260 * loose[:, 1]
    require(pull[0] >= .10, f"weak capture: {pull[0]:.4f} N")
    barrier = np.trapezoid(pull[:peak+1], travel[:peak+1])
    require(barrier > .0001 * 5 * 9.81 * travel[peak], "insufficient 5 g barrier")
    # Fiber extremes lie on the convex hull. The response at a fixed
    # position is linear-fractional in friction with a positive denominator.
    from scipy.spatial import ConvexHull
    limits = np.vstack(fibers)
    limits = limits[ConvexHull(limits).vertices]
    forces = np.vstack([response(.05, mu) for mu in (0., .35)])
    strain = 100 * abs(forces @ limits.T).max()
    require(strain <= .70, f"clip strain {strain:.4f}%")
    extra = {}
    if spheres is not None:
        gap = loaded_clearance(profile, response(.05, 0.)[0], spheres)
        require(gap >= RIM_MIN, f"deflected rim clearance {gap}")
        extra["loaded_gap_mm"] = gap
    return dict(**extra, throat_mm=1.5 - opening[peak], travel_mm=opening[peak] + .05,
                preload_mm=opening[0] - .05, strain_pct=strain,
                insert_N=2 * 5500 * forces[:, 1].max(), pull_N=pull.max(),
                seated_N=pull[0], barrier_mJ=barrier, exit_mm=travel[peak])


def solid_clips(cup):
    """Use cross sections of the shipped STL even without a slicer."""
    responses = []
    from . import rear_seat_checks as rear
    for u in cad.SEATS[:1]:
        rot, origin = socket.frame(cad.C, u)
        local = cad.g.move(cup, rot.T, -rot.T @ origin)
        profiles = [[], []]
        for lo in np.arange(-socket.LENGTH, .89, .2):
            mid = lo + .1
            sections = [sh.Polygon(p) for p in local.slice(mid).to_polygons()]
            for sign, profile in zip((-1, 1), profiles):
                pt = sh.Point(sign * 2, socket.shift(mid, u) - .45)
                found = [p for p in sections if p.area < 4 and p.covers(pt)]
                require(len(found) == 1, f"missing or fused clip at {mid}")
                leaf, = found
                profile.append((lo, lo + .2, sh.transform(leaf, lambda xy: xy * [sign, 1])))
        responses.extend(clip_response(p) for p in profiles)
    forks = [rear.response(profile, np.zeros(3)) for u in cad.SEATS[1:]
             for profile in rear.profiles(cup, u)]
    return bounds(responses) | {"rear": bounds(forks)}


def bounds(rows):
    return {k: [min(r[k] for r in rows), max(r[k] for r in rows)] for k in rows[0]}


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
        if hi > PIN_Z:
            slot = sh.LineString([(0, PIN_START), (0, PIN_START - PIN_STROKE)])
            require(np.all(sh.distance(slot, lines) - r >= PIN_R), "blocked printed pin")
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


def clips(layers):
    from . import rear_seat_checks as rear
    springs, centers, fractions = [], [], []
    for u in cad.SEATS[:1]:
        rot, o = socket.frame(cad.C, u)
        profiles = [[], []]
        stock = []
        last = 0.
        previous = []
        for z, roads in sorted(layers.items()):
            lo, hi = last - o[2], z - o[2]
            last = z
            mid = (lo + hi) / 2
            if not -socket.LENGTH - .3 < mid < 5.4:
                continue
            xy = (np.array([road[:2] for road in roads]) * [-1, 1] - o[:2]) @ rot[:2, :2]
            near = sh.distance(sh.Point(0, 0), sh.linestrings(xy)) < 6
            local = [(a, b, *road[2:]) for (a, b), road, ok in zip(xy, roads, near) if ok]
            lines, r = geometry(local)
            active = sh.distance(sh.Point(0, 0), lines) < 4.5
            if mid > -socket.LENGTH and active.any():
                fractions.append(support([road for road, ok in zip(local, active) if ok], previous))
            previous = local
            rigid = np.ones(len(lines), dtype=bool)
            if -socket.LENGTH < mid < .9:
                parts = sh.get_parts(sh.union_all(sh.buffer(lines, r, quad_segs=32)))
                for sign, profile in zip((-1, 1), profiles):
                    probe = sh.Point(sign * 2, socket.shift(mid, u) - .45)
                    found = [body for body in parts if body.covers(probe)]
                    require(len(found) == 1 and .70 < found[0].area < 3.6, f"leaf discontinuity {z} {u}")
                    body = found[0]
                    rigid &= ~sh.intersects(lines, body)
                    profile.append((lo, hi, sh.transform(body, lambda xy: xy * [sign, 1])))
            if hi >= -1.7:
                stock.append((lo, hi, lines[rigid], r[rigid]))
        xy, contacts = bearing_center(stock)
        check_load(u, contacts)
        centers.append(o + rot @ [*xy, 0])
        for sign, profile in zip((-1, 1), profiles):
            springs.append((profile, xy * [sign, 1], rot, o, sign))
    forks = []
    stack = [(a,b,layers[b]) for a,b in zip([0.] + sorted(layers),sorted(layers))]
    for u in cad.SEATS[1:]:
        center, rows, support_ratios = rear.printed(stack,u,extrusion=True)
        centers.append(center)
        forks.extend(rows)
        fractions.extend(support_ratios)
    positions = list(focus(np.array(centers), cad.p))
    responses = []
    for profile, xy, rot, origin, sign in springs:
        probes = [(pos - origin - [0, 0, h]) @ rot * [sign, 1, 1]
                  for _, pos, _, _ in positions for h in (0., LIFT)]
        responses.append(clip_response(profile, xy, (np.array(probes), np.repeat(RADII, 2))))
    return bounds(responses) | dict(min_support=min(fractions),rear=bounds(forks)), positions
