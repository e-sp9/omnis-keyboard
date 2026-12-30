"""Follow deposited support from the bed to each branch on synchronous plates."""

from collections import defaultdict

import numpy as np
from scipy.spatial import Voronoi
import shapely as sh

from . import roof_audit as roof, toolpaths

# Wall limits. The release plates reach 7.10 mm (01a and 01b, Z=73.68), while the same case
# without its roof support spans 9.41 mm.
BRIDGE_MM = 8.
COUPON_BRIDGE_MM = 10.
CANTILEVER_WIDTHS = 2
OVERHANG_WIDTHS = 5
# Branch limits. The release plates reach a slenderness of 4.68, an area of (height / 8.3)²,
# a sideways reach of 2.33 widths and a transition 1.25 mm away from the layer below.
SLENDERNESS = 5
SIDE_REACH = 3
TRANSITION_MM = 1.5
# Moving a plate changes the last digits of its coordinates. That must not decide a check.
ROUNDING = 1e-6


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
    connected = joint + ROUNDING >= bead**2
    slender = height / width
    if (width + ROUNDING < height / 5 or base.area + ROUNDING < (height / 5)**2
            or (width + ROUNDING < height / 4 and not connected)):
        raise ValueError(f"Unbraced support: {height:g} mm on {base.area:.3f} mm² × {width:.3f} mm")
    return dict(area_mm2=round(base.area, 3), width_mm=round(width, 3),
                top_mm=height, slenderness=round(slender, 3), joint_mm2=round(joint, 4))


def reach(shape, base, pitch=.1):
    """Farthest distance from the base to the outline of the shape."""
    points = sh.points(sh.get_coordinates(sh.segmentize(shape, pitch)))
    return float(sh.distance(points, base).max(initial=0.))


def area_reach(shape, base):
    """Farthest distance from the base to any point of the shape, inside its outline too.

    The distance peaks on the outline or where three sides of the base are equally far away,
    as in the middle of a hollow frame. Those points are the Voronoi vertices of the base.
    """
    loose = shape - base
    if loose.is_empty:
        return 0.
    sides = np.unique(sh.get_coordinates(sh.segmentize(base.boundary, .1)), axis=0)
    peaks = sh.points(Voronoi(sides).vertices)
    sh.prepare(loose)
    peaks = peaks[sh.intersects(loose, peaks)]
    return max(reach(loose, base, .02), float(sh.distance(peaks, base).max(initial=0.)))


def branch_metrics(sections):
    """Check each cross-section above the bed against everything it carries.

    A section is [z, polygon, indices of the sections below, its own bead width], in print order.
    Height counts through every joint. Sideways reach stops where another branch shares the load.
    The outline of the load is enough: a hollow is never deeper than one branch width.
    """
    tops = [z for z, *_ in sections]
    carried = [None] * len(sections)
    worst = dict(slenderness=0., side_reach=0., min_width_mm=np.inf, min_area_mm2=np.inf)
    for i in range(len(sections) - 1, -1, -1):
        z, piece, below, bead = sections[i]
        load = piece if carried[i] is None else sh.union_all([carried[i], piece])
        for j in below:
            tops[j] = max(tops[j], tops[i])
            if len(below) == 1:
                carried[j] = load.convex_hull if carried[j] is None else (carried[j] | load).convex_hull
        height = tops[i] - z
        if not below or not height:
            continue
        width, area = caliper(piece), piece.area
        side = 0. if carried[i] is None else reach(carried[i], piece) / width
        if (width + ROUNDING < max(bead, height / SLENDERNESS)
                or area + ROUNDING < max(bead, height / 10)**2):
            raise ValueError(f"Slender support branch at Z={z}: {height:.2f} mm above "
                             f"{area:.3f} mm² × {width:.3f} mm")
        roof.require(side <= SIDE_REACH + ROUNDING, f"Cantilevered support branch at Z={z}: {side:.2f} widths")
        worst.update(slenderness=max(worst["slenderness"], height / width), side_reach=max(worst["side_reach"], side),
                     min_width_mm=min(worst["min_width_mm"], width), min_area_mm2=min(worst["min_area_mm2"], area))
    return {k: round(float(v), 3) for k, v in worst.items() if np.isfinite(v)}


def stack(supports, levels, contact):
    """Every branch must lead through positive-area joints to a real first-layer pad."""
    bed = min(levels)
    roof.require(supports and min(supports) == bed, "Missing support pad")
    roof.require(supports.keys() <= set(levels), "Asynchronous support layers")
    previous = []
    sections = []
    minimum = {}
    max_gap = transition = 0.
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
        # A wide bead in one branch says nothing about its neighbors.
        starts = sh.points([line.coords[0] for line, *_ in strokes])
        widths = np.array([w for _, w, _ in strokes])
        beads = [float(widths[sh.intersects(piece, starts)].max()) for piece in pieces]
        if z == bed:
            bases = pieces
            tops = [bed] * len(bases)
            previous = [(b, {i}, i) for i, b in enumerate(bases)]
            sections = [(z, b, (), bead) for b, bead in zip(bases, beads)]
            continue

        below = sh.union_all([p for p, *_ in previous])
        current = []
        for piece, bead in zip(pieces, beads):
            roots, joints = set(), []
            for lower, ids, node in previous:
                if piece.intersects(lower) and (piece & lower).area >= .05 * sections[node][3]**2:
                    roots.update(ids)
                    joints.append(node)
            roof.require(roots, f"Detached support section at Z={z}: {piece.bounds}")
            for i in roots:
                tops[i] = z
            current.append((piece, roots, len(sections)))
            sections.append((z, piece, joints, bead))

        for kind in ("Support", "Support interface"):
            if kind in regions:
                area = regions[kind]
                overlap = (area & below).area / area.area
                minimum[kind] = min(minimum.get(kind, 1.), overlap)
                roof.require(overlap >= .60, f"{kind} overlap at Z={z}: {overlap:.1%}")

        # Transitions may bridge between branches, so their overlap is not limited. Nothing
        # may lie far from the section below, whether it bridges, juts out or covers a hollow.
        if "Support transition" in regions:
            region = regions["Support transition"]
            out = area_reach(region, below)
            transition = max(transition, out)
            bare = (region - below.buffer(TRANSITION_MM, quad_segs=32)).area
            roof.require(bare <= ROUNDING and out <= TRANSITION_MM + ROUNDING,
                         f"Cantilevered support transition at Z={z}: {out:.3f} mm")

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
    return dict(pads=[pad_metrics(b, h, (contact & b).area, s[3]) for b, h, s in zip(bases, tops, sections)],
                branches=branch_metrics(sections), minimum_overlap=minimum,
                max_interface_gap_mm=round(max_gap, 4), max_transition_reach_mm=round(transition, 4))


def close_loops(walls):
    """Add the seam gap to each closed loop as one more segment.

    Return the walls in print order, the stroke of each segment, whether each stroke is closed
    and whether each segment is a seam gap, where nothing is extruded.
    A stroke follows the wall across G-code segments and feature changes, never across a travel.
    """
    start, end = (np.array([r[k] for r in walls]) for k in (0, 1))
    cuts = np.flatnonzero(np.linalg.norm(start[1:] - end[:-1], axis=1) > 1e-6) + 1
    out, stroke, closed, seam = [], [], [], []
    for k, (a, b) in enumerate(zip(np.r_[0, cuts], np.r_[cuts, len(walls)])):
        road = list(walls[a:b])
        width, kind = road[-1][2:]
        gap = np.linalg.norm(start[a] - end[b - 1])
        seam += [False] * len(road)
        closed.append(gap <= width / 2 and np.linalg.norm(end[a:b] - start[a:b], axis=1).sum() > 4 * width)
        if closed[-1] and gap:
            road.append((road[-1][1], road[0][0], width, kind))
            seam.append(True)
        out += road
        stroke += [k] * len(road)
    return out, np.array(stroke), closed, np.array(seam)


def wall_runs(walls, below):
    """Yield (span, cantilever, overhang, width) in mm for every unsupported stretch of wall.

    Only the geometry decides. A bridge is close to straight and rests at both ends on at least
    a quarter bead width of centreline, so three quarters with the rounded tip. Its cantilever
    is None. Anything else hangs, by the distance along the wall to the nearest rest. The seam
    gap of a closed loop counts toward the span, but only extruded wall can form a rest.
    """
    walls, stroke, loops, seam = close_loops(walls)
    points, index, lengths = roof.samples(walls, .05)
    extruded = np.where(seam[index], 0., lengths)
    widths = np.array([r[2] for r in walls])[index]
    dry = roof.unsupported(points, widths / 2, below)
    if not dry.any():
        return
    flagged = np.array([r[3] == "Overhang wall" for r in walls])[index]
    of = stroke[index]
    for k in np.unique(of[dry]):
        at = np.flatnonzero(of == k)
        closed = loops[k]
        # Start a closed loop on a supported point.
        if closed and not dry[at].all():
            at = np.roll(at, -int(np.flatnonzero(np.diff(np.r_[dry[at][-1], dry[at]].astype(int)) == -1)[0]))
        air = dry[at].copy()
        # A dab at the tip or in the middle of a span is no abutment.
        edges = np.flatnonzero(np.diff(np.r_[1, air.astype(int), 1]))
        for a, b in zip(edges[::2], edges[1::2]):
            if extruded[at[a:b]].sum() < widths[at[a:b]].min() / 4:
                air[a:b] = True
        if closed and air[0] and not air.all():
            turn = -int(np.flatnonzero(~air)[0])
            at, air = np.roll(at, turn), np.roll(air, turn)
        edges = np.flatnonzero(np.diff(np.r_[0, air.astype(int), 0]))
        for a, b in zip(edges[::2], edges[1::2]):
            run = at[a:b]
            whole = air.all()
            rests = int(a > 0 or closed and not whole) + int(b < len(at) or closed and not whole)
            length = lengths[run].sum()
            chord = np.linalg.norm(points[run[0]] - points[run[-1]]) + lengths[run[0]]
            hang = None if rests == 2 and chord >= .95 * length else length / max(rests, 1)
            yield float(length), hang, float(lengths[run][flagged[run]].sum()), float(widths[run].min())


def overhang_gap(layers, supports, *, coupon=False):
    """Limit unsupported walls of every type, including the breakaway gap above interfaces."""
    heights = sorted(layers)
    limit = COUPON_BRIDGE_MM if coupon else BRIDGE_MM
    longest = dict(max_bridge_mm=0., max_cantilever_mm=0., max_overhang_gap_mm=0.)
    for i, z in enumerate(heights[1:], 1):
        walls = [r for r in layers[z] if r[3].lower().endswith(" wall")]
        if not walls:
            continue
        # Same three-layer reach as tree_air. Only an interface can support a
        # wall across the air gap. A nearby trunk alone cannot catch the span.
        below = layers[heights[i - 1]] + [r for h in heights[max(i - 3, 0):i]
                                         for r in supports.get(h, ()) if r[3] == "Support interface"]
        for span, hang, overhang, width in wall_runs(walls, below):
            # Where the slicer sees an overhang, a supported plate must hold it even in a bridge.
            roof.require(coupon or overhang <= OVERHANG_WIDTHS * width,
                         f"Floating overhang at Z={z}: {overhang / width:.2f} bead widths")
            if hang is None:
                roof.require(span <= limit, f"Long wall bridge at Z={z}: {span:.3f} mm")
            else:
                roof.require(hang <= CANTILEVER_WIDTHS * width,
                             f"Cantilevered wall at Z={z}: {hang / width:.2f} bead widths")
            for key, value in (("max_bridge_mm", span if hang is None else 0.),
                               ("max_cantilever_mm", hang or 0.), ("max_overhang_gap_mm", overhang)):
                longest[key] = max(longest[key], float(value))
    return {k: round(v, 4) for k, v in longest.items()}


def inspect(archive, *, allow_no_support=False, walls=True, coupon=False, per_object=False):
    """Check moves in print order, including travel inside a support island.

    coupon admits a deliberate bridge in the roof test. walls=False skips plates whose bridges have
    their own audit in layer_audit.
    """
    supports = defaultdict(list)
    layers = defaultdict(list)
    objects = defaultdict(lambda: defaultdict(list))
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
            if per_object:
                objects[label][z].append(road)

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
        result = dict(support_crossings=0, pads=[], support_segments=0)
    else:
        result = stack(supports, layers, roof.ink(layers[bed])) | dict(support_crossings=len(hits))
    if per_object:
        # Neighbouring objects with different pitches do not deposit at
        # every Z. Use the preceding layer of the same object for support.
        roof.require(walls and objects and not supports, "Expected independent unsupported objects")
        gaps = [overhang_gap(group, {}, coupon=coupon) for group in objects.values()]
        return result | {k: max(g[k] for g in gaps) for k in gaps[0]}
    return result | (overhang_gap(layers, supports, coupon=coupon) if walls else {})
