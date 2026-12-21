"""Measure the corner window in STL coordinates, using actual extrusion widths."""

import numpy as np
import shapely as sh


def require(ok, message):
    if not ok:
        raise ValueError(message)


def geometry(roads):
    return sh.linestrings([r[:2] for r in roads]), np.array([r[2] / 2 for r in roads])


def samples(roads, pitch):
    start, end = (np.array([r[k] for r in roads]) for k in (0, 1))
    lengths = np.linalg.norm(end - start, axis=1)
    n = np.maximum(1, np.ceil(lengths / pitch).astype(int))
    i = np.repeat(np.arange(len(n)), n)
    t = (np.arange(len(i)) - (n.cumsum() - n)[i] + 0.5) / n[i]
    return start[i] + (end - start)[i] * t[:, None], i, (lengths / n)[i]


def unsupported(points, radius, below):
    """True where no lower capsule reaches the sample's half-width."""
    lines, widths = geometry(below)
    probes = sh.points(points)
    i, j = sh.STRtree(lines).query(probes, predicate="dwithin", distance=radius + widths.max())
    dry = np.ones(len(points), dtype=bool)
    dry[i[sh.distance(probes[i], lines[j]) < radius[i] + widths[j]]] = False
    return dry


def crossings(group):
    sparse = [r for r in group if r[3] == "Sparse infill"]
    if not sparse:
        return 0
    lines, _ = geometry(sparse)
    i, j = sh.STRtree(lines).query(lines, predicate="crosses")
    return int(np.sum(i < j))


def bends(group, below):
    starts, ends = (np.array([r[k] for r in group]) for k in (0, 1))
    direction = ends - starts
    angles = np.arctan2(direction[:, 1], direction[:, 0])
    turn = np.cos(np.diff(angles)) < np.cos(np.radians(10))
    continuous = np.all(starts[1:] == ends[:-1], axis=1)
    wall = np.array(["wall" in r[3] for r in group[1:]], dtype=bool)
    i = np.flatnonzero(turn & continuous & wall)
    if not len(i):
        return 0
    radii = np.array([r[2] / 2 for r in group])
    return int(unsupported(ends[i], np.maximum(radii[i], radii[i + 1]), below).sum())


def walls(layers, web, *, tree=False):
    turns = cross = 0
    air = supported = 0.
    levels = sorted(layers)
    for prev, z in zip(levels, levels[1:]):
        if z < 45:
            continue
        group, below = layers[z], layers[prev]
        cross += crossings(group)
        interface = [r for h, lines in web.items() if .1999 <= prev - h <= .3201
                     for r in lines if r[3] == "Support interface"]
        contact = below + interface if tree else below
        turns += bends(group, contact)
        wedge = 58.56 <= z <= 59.04
        if not wedge and not 60 <= z <= 73:
            continue
        roads = [r for r in group if "wall" in r[3]]
        points, i, lengths = samples(roads, .01 if wedge else .05)
        if wedge:
            mask = (abs(abs(points[:, 0]) - 68.25) < 4) & (points[:, 1] > 1) & (points[:, 1] < 19)
            points, i, lengths = points[mask], i[mask], lengths[mask]
        radius = np.array([r[2] / 2 for r in roads])[i]
        dry = unsupported(points, radius, below if wedge else contact)
        if not wedge:
            air += lengths[dry].sum()
        elif dry.any():
            require(interface and not unsupported(points[dry], radius[dry], interface).any(),
                    f"Missing wedge interface at Z={z}")
            supported += lengths[dry].sum()
    require(not turns, f"Air bends: {turns}")
    require(not cross, f"Infill crossings: {cross}")
    require(not air, f"Unsupported wall at Z=60–73: {air:.4f} mm")
    require(supported > 0, "Wedge not measured")
    return dict(air_bends=turns, crossings=cross, unsupported_mm=air, wedge_mm=round(supported, 3))


def ink(roads):
    require(roads, "Missing extrusion")
    lines, radii = geometry(roads)
    return sh.union_all(sh.buffer(lines, radii, quad_segs=6))


def travel_audit(archive, offset, part, stl):
    """Count XY moves over the small roof in the printed half's local coordinates."""
    from functools import lru_cache
    from check import load_manifold
    from . import toolpaths

    model = load_manifold(stl / f"{part}.stl")[1]
    sign = 1 if part == "left_base" else -1
    if sign < 0:
        model = model.mirror((1, 0, 0))

    @lru_cache(None)
    def region(h):
        # Before joining, take the forward island. After joining, clip to
        # the original roof side of the diagonal through the free tip.
        section = sh.symmetric_difference_all([sh.Polygon(p) for p in model.slice(h - .06).to_polygons()])
        if h <= 73.44:
            roof = min(sh.get_parts(section), key=lambda p: p.bounds[1])
        else:
            roof = section & sh.Polygon([(40, -60), (90, -60), (90, -27), (60.4, -6.7), (40, -6.7)])
        return roof.buffer(.2)

    moves = []

    def collect(h, minutes, points):
        path = sh.LineString((np.asarray(points) - offset) * [sign, 1])
        if path.intersects(region(h)):
            moves.append((minutes, path.length))

    toolpaths._segments(archive, (), travel=collect)
    return travel_counts(moves)


def travel_counts(moves):
    return dict(flat_moves=len(moves), flat_3_to_9=sum(3 <= r <= 9 for r, _ in moves),
                flat_1mm=sum(length >= 1 for _, length in moves))


def check_travel(counts):
    require(not counts["flat_3_to_9"] and not counts["flat_1mm"], f"Unsafe roof travel: {counts}")


def wraps_tip(body, roads):
    """A single connected support must pass in front and reach up both sides."""
    rib = [r for r in body if all(66.5 < abs(x) < 70.5 and 3 < y < 18.5 for x, y in r[:2])]
    if not rib:
        return False
    left, tip, right, _ = ink(rib).bounds
    center = (left + right) / 2
    front = sh.LineString([(center, 0), (center, tip)])
    # Allow 0.1 mm at either side for variation in the printed rib edge.
    for part in sh.get_parts(ink(roads)):
        if part.intersects(front) and part.bounds[3] > tip:
            if (part.intersects(sh.box(left - 5, tip, left - .1, 19.17)) and
                    part.intersects(sh.box(right + .1, tip, right + 5, 19.17))):
                return True
    return False


def clearance(layers, web):
    """Check all overlapping Z intervals, including asynchronous support layers."""
    prev = 0
    gap = np.inf
    tips = []
    levels = sorted(layers)
    for z, roads in sorted(web.items()):
        lines, radii = geometry(roads)
        # The divider runs across X. A U around its end must reach its rear
        # face (Y=19.17). Check the full width, including first-layer growth.
        bounds = sh.bounds(lines)
        require(np.all(bounds[:, 3] + radii < 19.17), f"Web wraps rib at Z={z}")
        require(np.all((np.abs(bounds[:, [0, 2]]) >= 64) & (np.abs(bounds[:, [0, 2]]) <= 73))
                and np.all(bounds[:, 1] >= 1), "Support outside web")
        body = [road for bottom, top in zip([0] + levels, levels)
                if top > prev and bottom < z for road in layers[top]]
        require(body, f"Missing model near web at Z={z}")
        if wraps_tip(body, roads):
            tips.append(z)
        model, widths = geometry(body)
        # Only neighbours within 2 mm can set the local minimum of interest.
        i, j = sh.STRtree(model).query(lines, predicate="dwithin", distance=2 + radii + widths.max())
        if len(i):
            distance = sh.distance(lines[i], model[j]) - radii[i] - widths[j]
            gap = min(gap, distance.min())
            require(gap > 0, f"Web overlaps model at Z={z}: {gap:.4f} mm")
        prev = z
    require(np.isfinite(gap), "No adjacent web support")
    return dict(web_layers=len(web), web_max_z=max(web), web_gap_mm=round(float(gap), 4),
                web_overlap_mm2=0., rear_wrap_layers=0, tip_wrap_layers=len(tips), tip_wrap_z=tips)


def partition_wing(supports):
    """Extract only the new grid. Leave the old height bounds intact elsewhere."""
    wing, rest = {}, {}
    for h, roads in supports.items():
        for road in roads:
            local = all(59 <= abs(x) <= 73 and -29 <= y <= -7 for x, y in road[:2])
            (wing if local else rest).setdefault(h, []).append(road)
    return wing, rest


def extraction_gap(layers, wing):
    """Sweep every support bead straight down past all lower model layers."""
    # Repeated grid strokes only need to be swept from their highest occurrence.
    highest = {}
    for z, roads in sorted(wing.items()):
        for a, b, width, _ in roads:
            highest[(*sorted((tuple(a), tuple(b))), width)] = z
    lines, radii = geometry(list(highest))
    heights = np.array(list(highest.values()))
    tree = sh.STRtree(lines)
    bottom, gap = 0., np.inf
    for z, body in sorted(layers.items()):
        if bottom >= heights.max():
            break
        model, widths = geometry(body)
        i, j = tree.query(model, predicate="dwithin", distance=1 + widths + radii.max())
        below = heights[j] > bottom
        if below.any():
            i, j = i[below], j[below]
            gap = min(gap, (sh.distance(model[i], lines[j]) - widths[i] - radii[j]).min())
        bottom = z
    require(gap > 0, f"Blocked wing extraction: {gap:.4f} mm")
    return round(float(gap), 4)


def support_gap(layers, wing):
    levels = sorted(layers)
    previous, gap = 0., np.inf
    for z, roads in sorted(wing.items()):
        body = [r for lo, hi in zip([0.] + levels, levels) if hi > previous and lo < z
                for r in layers[hi]]
        lines, radii = geometry(roads)
        model, widths = geometry(body)
        i, j = sh.STRtree(model).query(lines, predicate="dwithin", distance=2 + radii + widths.max())
        if len(i):
            gap = min(gap, (sh.distance(lines[i], model[j]) - radii[i] - widths[j]).min())
        previous = z
    return float(gap)


def tree_travel(gcode, origin, layers):
    """Check flat moves against every model wall, including short connectors."""
    from .bezel_support import moves

    bed = min(layers)
    flat = cross = high = 0
    walls = {}
    for _, z, _, kind, _, _, start, end, args, command in moves(gcode):
        if args.get("E") or max(start[2], end[2]) > z + .001 or start[:2] == end[:2]:
            continue
        require(command in ("G0", "G1"), "Unexpected unlifted arc")
        path = sh.LineString(np.array([start[:2], end[:2]]) - origin)
        if path.length >= 1:
            flat += 1
            high += int(z != bed or kind != "Support")
        if z in layers:
            if z not in walls:
                walls[z] = sh.STRtree(sh.linestrings([r[:2] for r in layers[z] if "wall" in r[3]]))
            cross += len(walls[z].query(path, predicate="crosses"))
    require(not high and not cross, f"Unlifted travel: elevated or model {high}, wall crossings {cross}")
    return dict(bed_support_moves=flat, elevated_moves=high, wall_crossings=cross)


def wing_clearance(layers, wing):
    require(wing and min(wing) == .2 and max(wing) == 72.88, "Missing or high wing")
    area = ink(wing[.2]).area
    require(round(area, 2) == 256.30, f"Unexpected wing footprint: {area:.4f}")
    require(any(z >= 72.5 and r[3] == "Support interface" for z, roads in wing.items()
                for r in roads), "Wing interface too low")
    gap = support_gap(layers, wing)
    require(.15 <= gap < np.inf, f"Wing clearance {gap:.4f} mm")
    return dict(wing_area_mm2=round(area, 2), wing_layers=len(wing), wing_max_z=max(wing), wing_gap_mm=round(float(gap), 4),
                wing_overlap_mm2=0., extraction_gap_mm=extraction_gap(layers, wing))


def split(supports):
    web, rear = {}, {}
    high = [r for z, group in supports.items() if z > 60 for r in group]
    length = sum(np.linalg.norm(a - b) for a, b, *_ in high)
    require(not high, f"High support above 60 mm: {len(high)} segments, {length:.3f} mm")
    for h, group in supports.items():
        require(h <= 59.44, f"High support at Z={h}")
        for road in group:
            (web if road[0][1] < 30 else rear).setdefault(h, []).append(road)
    return web, rear


def coupon_match(body, coupon, dz, z_range, window, minimum=.99):
    """Fraction of the full part's wall length reproduced in the cropped part."""
    from scipy.spatial import cKDTree

    total = matched = 0.
    for z, roads in body.items():
        if not z_range[0] <= z <= z_range[1]:
            continue
        other = coupon[round(z - dz, 3)]
        points, i, length = samples(roads, .05)
        target, j, _ = samples(other, .05)
        mask = ((points >= window[:2]) & (points <= window[2:])).all(axis=1)
        if not mask.any():
            continue
        distance, idx = cKDTree(target).query(points[mask])
        same = np.array([roads[a][3] == other[b][3] and abs(roads[a][2] - other[b][2]) < .02
                         and abs(roads[a][4] - other[b][4]) < 1 for a, b in zip(i[mask], j[idx])])
        total += length[mask].sum()
        matched += length[mask][same & (distance < .05)].sum()
    require(total and matched / total >= minimum, f"Coupon wall match: {matched}/{total} mm")
    return round(100 * matched / total, 3)
