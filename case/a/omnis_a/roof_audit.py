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


def walls(layers, web):
    turns = cross = 0
    air = supported = 0.
    levels = sorted(layers)
    for prev, z in zip(levels, levels[1:]):
        if z < 45:
            continue
        group, below = layers[z], layers[prev]
        cross += crossings(group)
        turns += bends(group, below)
        wedge = 58.56 <= z <= 59.04
        if not wedge and not 60 <= z <= 73:
            continue
        roads = [r for r in group if "wall" in r[3]]
        points, i, lengths = samples(roads, .01 if wedge else .05)
        if wedge:
            mask = (abs(abs(points[:, 0]) - 68.25) < 4) & (points[:, 1] > 1) & (points[:, 1] < 19)
            points, i, lengths = points[mask], i[mask], lengths[mask]
        radius = np.array([r[2] / 2 for r in roads])[i]
        dry = unsupported(points, radius, below)
        if not wedge:
            air += lengths[dry].sum()
        elif dry.any():
            interface = [r for h, lines in web.items() if .1999 <= prev - h <= .3201
                         for r in lines if r[3] == "Support interface"]
            require(interface and not unsupported(points[dry], radius[dry], interface).any(),
                    f"Missing wedge interface at Z={z}")
            supported += lengths[dry].sum()
    require(not turns, f"Air bends: {turns}")
    require(not cross, f"Infill crossings: {cross}")
    require(not air, f"Unsupported wall at Z=60–73: {air:.4f} mm")
    require(supported > 0, "Wedge not measured")
    return dict(air_bends=turns, crossings=cross, unsupported_mm=air, wedge_mm=round(supported, 3))


def clearance(layers, web):
    """Check all overlapping Z intervals, including asynchronous support layers."""
    prev = 0
    gap = np.inf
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
                web_overlap_mm2=0., wrapped_layers=0)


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


def coupon_match(body, coupon, dz, z_range, window):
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
    require(total and matched / total >= .99, f"Coupon wall match: {matched}/{total} mm")
    return round(100 * matched / total, 3)
