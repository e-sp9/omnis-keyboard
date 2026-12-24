"""Follow deposited support from the bed to each branch on synchronous plates."""

from collections import defaultdict

import numpy as np
import shapely as sh

from . import roof_audit as roof, toolpaths


def caliper(polygon):
    """Minimum Feret diameter, including the bead radius."""
    hull = np.asarray(polygon.convex_hull.exterior.coords)
    normals = np.diff(hull, axis=0)[:, ::-1] * [-1, 1]
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    return float(np.ptp(hull @ normals.T, axis=0).min())


def paths(group):
    """Join consecutive segments without closing travel gaps or smoothing corners."""
    current = []
    feature = w = None
    for a, b, width, kind in group:
        if current and (kind != feature or width != w or np.linalg.norm(np.subtract(a, current[-1])) > 1e-6):
            yield sh.LineString(current), w, feature
            current = []
        if not current:
            current = [a]
            feature, w = kind, width
        current.append(b)
    if current:
        yield sh.LineString(current), w, feature


def pad_metrics(base, height, joint, bead):
    width = caliper(base)
    # A single tangency or a sliver smaller than a bead footprint cannot brace a post.
    connected = joint >= bead**2
    slender = height / width
    if slender > 5 or base.area < (height / 5)**2 or (slender > 4 and not connected):
        raise ValueError(f"Unbraced support: {height:g} mm on {base.area:.3f} mm² × {width:.3f} mm")
    return dict(area_mm2=round(base.area, 3), width_mm=round(width, 3),
                top_mm=height, slenderness=round(slender, 3), joint_mm2=round(joint, 4))


def stack(supports, levels, contact):
    """Every branch must lead through positive-area joints to a real first-layer pad."""
    bed = min(levels)
    roof.require(supports and min(supports) == bed, "Missing support pad")
    roof.require(supports.keys() <= set(levels), "Asynchronous support layers")
    previous = []
    minimum = {}
    max_gap = 0.
    for z in sorted(levels):
        if z > max(supports):
            break
        roads = supports.get(z)
        roof.require(roads, f"Missing support section at Z={z}")
        strokes = list(paths(roads))
        fills = defaultdict(list)
        for line, width, kind in strokes:
            fills[kind].append(line.buffer(width / 2, quad_segs=6))
        regions = {k: sh.union_all(v) for k, v in fills.items()}
        pieces = sh.get_parts(sh.union_all(list(regions.values())))
        if z == bed:
            bases = pieces
            tops = [bed] * len(bases)
            bead = max(r[2] for r in roads)
            previous = [(b, {i}) for i, b in enumerate(bases)]
            continue

        below = sh.union_all([p for p, _ in previous])
        current = []
        for piece in pieces:
            roots = set()
            for lower, ids in previous:
                if piece.intersects(lower) and (piece & lower).area >= .05 * bead**2:
                    roots.update(ids)
            roof.require(roots, f"Detached support section at Z={z}: {piece.bounds}")
            for i in roots:
                tops[i] = z
            current.append((piece, roots))

        for kind in ("Support", "Support interface"):
            if kind in regions:
                area = regions[kind]
                overlap = (area & below).area / area.area
                minimum[kind] = min(minimum.get(kind, 1.), overlap)
                roof.require(overlap >= .60, f"{kind} overlap at Z={z}: {overlap:.1%}")

        # Measure the longest unsupported stretch along each continuous interface,
        # including overhangs at either end. A corner must not reset the distance.
        footprint = {}
        for line, width, kind in strokes:
            if kind != "Support interface":
                continue
            if width not in footprint:
                footprint[width] = below.buffer(width / 2)
            unsupported = line - footprint[width]
            gap = max(sh.length(sh.get_parts(unsupported)), default=0.)
            max_gap = max(max_gap, float(gap))
            roof.require(gap <= 2 * width, f"Floating interface at Z={z}: {gap:.3f} mm")
        previous = current
    roof.require("Support interface" in minimum, "Missing support interface")
    return dict(pads=[pad_metrics(b, h, (contact & b).area, bead) for b, h in zip(bases, tops)],
                minimum_overlap=minimum, max_interface_gap_mm=round(max_gap, 4))


def overhang_gap(layers, supports):
    """Limit unsupported spans along walls, including the breakaway gap above interfaces."""
    heights = sorted(layers)
    longest = 0.
    for i, z in enumerate(heights[1:], 1):
        walls = [r for r in layers[z] if r[3] == "Overhang wall"]
        if not walls:
            continue
        # Same three-layer reach as tree_air. Only an interface can support a
        # wall across the air gap. A nearby trunk alone cannot catch the span.
        below = layers[heights[i - 1]] + [r for h in heights[max(i - 3, 0):i]
                                         for r in supports.get(h, ()) if r[3] == "Support interface"]
        points, index, lengths = roof.samples(walls, .05)
        radii = np.array([r[2] / 2 for r in walls])[index]
        dry = roof.unsupported(points, radii, below)
        # Count a continuous run across G-code segments, never across a travel.
        previous = -1
        worst = 0.
        gap = 0.
        for j, length, floating in zip(index, lengths, dry):
            a, _, width, _ = walls[j]
            if not floating or (j != previous and previous >= 0 and
                                np.linalg.norm(np.subtract(a, walls[previous][1])) > 1e-6):
                gap = 0.
            if floating:
                gap += length
                longest = max(longest, float(gap))
                worst = max(worst, gap / width)
            previous = j
        roof.require(worst <= 5, f"Floating overhang at Z={z}: {worst:.2f} bead widths")
    return round(longest, 4)


def inspect(archive, *, allow_no_support=False):
    """Check moves in print order, including travel inside a support island."""
    supports = defaultdict(list)
    layers = defaultdict(list)
    bed = None
    hits = []
    travel = []

    def collect(label, z, a, b, width, feature, feed):
        nonlocal bed
        if bed is None:
            bed = z
        road = (a, b, width, feature)
        if feature.startswith("Support"):
            supports[z].append(road)
        else:
            layers[z].append(road)

    def flat(z, minutes, points):
        if bed is not None and z > bed and supports.get(z):
            travel.append((z, len(supports[z]), sh.LineString(points)))

    toolpaths._segments(archive, (), collect=collect, travel=flat)
    for z, count, line in travel:
        if sh.crosses(line, roof.geometry(supports[z][:count])[0]).any():
            hits.append((z, round(line.length, 3)))
    roof.require(not hits, f"Unlifted support crossings: {len(hits)} moves, last {hits[-3:]}")
    if not supports:
        roof.require(allow_no_support and layers, "Missing support pad")
        import json
        settings = json.loads(archive.read("Metadata/project_settings.config"))
        roof.require(settings["enable_support"] == "0", "Missing support pad")
        return dict(support_crossings=0, pads=[], support_segments=0)
    result = stack(supports, layers, roof.ink(layers[bed]))
    return result | dict(support_crossings=len(hits), max_overhang_gap_mm=overhang_gap(layers, supports))
