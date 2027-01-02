"""Layer-to-layer contact at the print window and the bayonet.

Coordinates are millimetres in the STL frame. Angles are measured from +Z.
The input is BambuStudio extrusion, including the chord subdivisions used by
omnis_case.toolpaths, not slices through the CAD solid.
"""

import math
import re

import numpy as np
import shapely as sh

from omnis_case import roof_audit


def contact_width(points, normal, width, below):
    """Intersect each transverse section with the union of lower round-ended lines."""
    lines, radii = roof_audit.geometry(below)
    i, j = sh.STRtree(lines).query(
        sh.points(points), predicate="dwithin", distance=width / 2 + radii.max()
    )
    # In local coordinates the section is x=0. Each capsule intersects
    # it in one interval. Candidates for its ends lie on caps or sides.
    p, q = np.array([r[:2] for r in below])[j].transpose(1, 0, 2) - points[i]
    n = normal[i]
    t = n[:, ::-1] * [1, -1]
    x, y = (p * t).sum(1), (p * n).sum(1)
    u, v = (q * t).sum(1), (q * n).sum(1)
    r = radii[j]
    lo, hi = width[i] / 2, -width[i] / 2
    for a, b in ((x, y), (u, v)):
        offset = np.sqrt(np.maximum(0, r**2 - a**2))
        lo = np.where(abs(a) <= r, np.minimum(lo, b - offset), lo)
        hi = np.where(abs(a) <= r, np.maximum(hi, b + offset), hi)
    dx, dy = u - x, v - y
    scale = r / np.maximum(np.hypot(dx, dy), 1e-12)
    for sign in (-1, 1):
        f = (sign * scale * dy - x) / np.where(abs(dx) > 1e-12, dx, 1)
        hits = (f >= 0) & (f <= 1) & (abs(dx) > 1e-12)
        edge = y + sign * scale * dx + f * dy
        lo = np.where(hits, np.minimum(lo, edge), lo)
        hi = np.where(hits, np.maximum(hi, edge), hi)
    lo = np.maximum(lo, -width[i] / 2)
    hi = np.minimum(hi, width[i] / 2)
    # Sort disjoint samples into separate bins. Credit each part of the
    # width once even when multiple lower beads or rounded ends overlap.
    keep = hi > lo
    if not keep.any():
        return np.zeros_like(width)
    i, lo, hi = i[keep], lo[keep], hi[keep]
    order = np.lexsort((lo, i))
    i, lo, hi = i[order], lo[order], hi[order]
    shift = i * (width.max() + 1)
    done = np.maximum.accumulate(hi + shift)
    length = np.maximum(0, hi - np.maximum(lo, np.r_[-np.inf, done[:-1]] - shift))
    return np.bincount(i, length, minlength=len(points))


def layer(roads, below, threshold, runs):
    walls = [r for r in roads if r[3] in ("Outer wall", "Overhang wall")]
    if not walls:
        return 0.0, None
    xy, idx, ds = roof_audit.samples(walls, 0.10)
    a, b = np.array([r[:2] for r in walls]).transpose(1, 0, 2)
    normal = (b - a)[:, ::-1] * [1, -1]
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    w = np.array([r[2] for r in walls])[idx]
    ratio = contact_width(xy, normal[idx], w, below) / w
    # At a multi-perimeter ledge, audit the transverse bearing width of
    # the connected wall. A floating edge cannot borrow support through
    # a gap. Keep testing the outer road independently for dry runs.
    weak = np.flatnonzero(ratio < threshold - 1e-8)
    if len(weak):
        span = normal[idx[weak]] * 1.2
        cuts = sh.linestrings(np.stack([xy[weak]-span, xy[weak]+span], axis=1))
        section = sh.intersection(cuts, roof_audit.ink([r for r in roads if "wall" in r[3].lower()]))
        pieces, origin = sh.get_parts(section, return_index=True)
        attached = (sh.length(pieces) > 1e-8) & (sh.distance(pieces, sh.points(xy[weak][origin])) < 1e-7)
        pieces = pieces[attached]
        width = sh.length(pieces)
        projected = sh.length(sh.intersection(pieces, roof_audit.ink(below)))
        ratio[weak[origin[attached]]] = projected / width
    # An overhanging hairpin can double back on itself. Its maximum
    # unsupported reach is the diameter of the span, including endpoints.
    def reach(span):
        from scipy.spatial.distance import pdist
        p = np.vstack([xy[span] - ds[span,None] * (b-a)[idx[span]] /
                       np.linalg.norm((b-a)[idx[span]],axis=1)[:,None]/2,
                       xy[span] + ds[span,None] * (b-a)[idx[span]] /
                       np.linalg.norm((b-a)[idx[span]],axis=1)[:,None]/2])
        return pdist(p).max()
    longest = max(
        (reach(span) for span in runs(ratio < threshold - 1e-8, idx, a, b)),
        default=0.0,
    )
    return float(longest), float(ratio.min())


def inner_edge(roads, y=None):
    # Sample the bowl between two seats, or the straight inner face of
    # the positive-X cheek in the print frame, before it joins its mate.
    if y is None:
        v = np.array([math.cos(math.radians(-70)), math.sin(math.radians(-70))])
        origin, ray = sh.Point(0, 0), sh.LineString([v * 20, v * 31])
    else:
        origin, ray = sh.Point(0, y), sh.LineString([(0, y), (33, y)])
        if not roof_audit.unsupported(np.array([[0, y]]), np.zeros(1), roads)[0]:
            return None  # The two cheeks have already joined here.
    lines, radii = roof_audit.geometry(
        [r for r in roads if r[3] in ("Outer wall", "Overhang wall")]
    )
    ids = sh.intersects(lines, ray)
    if not ids.any():
        return None
    beads = sh.buffer(lines[ids], radii[ids], quad_segs=24)
    cuts = sh.intersection(beads, ray)
    k = np.argmin(sh.distance(origin, cuts))
    return sh.distance(origin, cuts[k]), cuts[k].length


def section(roads, below, dz, y=None):
    current = inner_edge(roads, y)
    previous = inner_edge(below, y)
    if not current or not previous:
        return {}
    edge, width = current
    advance = previous[0] - edge
    overlap = max(0, min(edge + width, sum(previous)) - max(previous[0], edge))
    return dict(
        **(
            {"radius_mm": edge, "curvature_per_mm": 1 / edge}
            if y is None
            else {"x_mm": edge, "y_mm": y, "curvature_per_mm": 0}
        ),
        width_mm=width,
        step_mm=advance,
        angle_deg=np.degrees(np.arctan(advance / dz)),
        overlap_mm=overlap,
        overlap_fraction=overlap / width,
    )


def moves(gcode):
    """A1 mini G90/M83 model paths. Ignore optional camera moves and wipes."""
    x = y = z = height = 0.0
    skip = wipe = False
    label = width = None
    feature = ""
    feed = None
    for index, line in enumerate(gcode.splitlines()):
        if line.startswith("; SKIPPABLE_"):
            skip = line.startswith("; SKIPPABLE_START")
        if skip:
            continue
        if line.startswith("; Z_HEIGHT:"):
            height = float(line.split()[-1])
        if line.startswith("; WIPE_"):
            wipe = line.startswith("; WIPE_START")
        if line.startswith("; FEATURE:"):
            feature = line.split(": ", 1)[-1]
        if line.startswith("; OBJECT_ID:"):
            label = int(line.split()[-1])
        if line.startswith("; LINE_WIDTH:"):
            width = float(line.split()[-1])
        if not height or not line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
            continue
        args = {
            s[0]: float(s[1:])
            for s in line.split(";")[0].split()[1:]
            if re.fullmatch(r"[XYZEIJF][-+.\d]+", s)
        }
        feed = args.get("F", feed)
        u, v, w = args.get("X", x), args.get("Y", y), args.get("Z", z)
        if feature != "Custom" and not wipe:
            yield index, height, label, feature, width, feed, (x, y, z), (
                u,
                v,
                w,
            ), args, line[:2]
        x, y, z = u, v, w


def arc_sweep(start, end, args, command):
    x, y, _ = start
    u, v, _ = end
    i, j = args.get("I", 0), args.get("J", 0)
    angle = math.atan2(v - y - j, u - x - i) - math.atan2(-j, -i)
    sign = 1 if command == "G3" else -1
    return sign * ((sign * angle) % math.tau or math.tau)


def travel_segments(gcode):
    for index, height, _, feature, _, feed, start, end, args, command in moves(gcode):
        x, y, z = start
        u, v, w = end
        if not args.get("E") and max(z, w) <= height + 0.001:
            length = math.hypot(u - x, v - y)
            if command in ("G2", "G3") and ("I" in args or "J" in args):
                length = abs(arc_sweep(start, end, args, command)) * math.hypot(
                    args.get("I", 0), args.get("J", 0)
                )
            if length > 0:
                yield index, height, length, feature, z, w, feed


def flat_travel(gcode):
    for _, height, length, *_ in travel_segments(gcode):
        yield height, length


def bridges(index, levels, layers, feeds):
    z = levels[index]
    spans = [
        (a, b, w, f)
        for (a, b, w, kind), f in zip(layers[z], feeds[z], strict=True)
        if kind == "Bridge" and np.linalg.norm(b - a) > 0.85
    ]
    if not spans:
        return {}
    area = roof_audit.ink(spans)
    crossing = []
    if index + 1 < len(levels):
        top = levels[index + 1]
        for (a, b, w, kind), f in zip(layers[top], feeds[top], strict=True):
            if area.distance(sh.LineString([a, b])) < w / 2:
                crossing.append((f, kind))
    return dict(
        bridge_count=len(spans),
        bridge_mm=max(np.linalg.norm(b - a) for a, b, _, _ in spans),
        bridge_speed=max(s[-1] for s in spans),
        over_bridge_speed=max((f for f, _ in crossing), default=0),
        over_bridge_fill_speed=max(
            (f for f, k in crossing if "infill" in k), default=0
        ),
        over_bridge_features=sorted({kind for _, kind in crossing}),
    )


def frame_roads(layers):
    """Probe the first roof layer across the facet at both corners and the centre."""
    from . import bezel

    ceiling = bezel.shell.channel_ceiling(bezel.p, bezel.LAY) - bezel.p.foot_h
    z = min(h for h in layers if h > ceiling)
    roads = [r for r in layers[z] if "wall" in r[3]]
    roof_audit.require(roads, f"Missing roof walls at Z={z}")
    lines, _ = roof_audit.geometry(roads)
    top = bezel.parts.ball_window_top(bezel.p)
    counts = []
    for x in (-bezel.WINDOW_TOP_HALF, 0, bezel.WINDOW_TOP_HALF):
        # Mirror the world frame into right_base.stl. Union shared endpoints
        # before counting so a subdivided road can never count twice.
        edge = bezel.O + bezel.R @ [x, top, 0]
        inner = edge + bezel.R[:, 2] * bezel.p.wall
        ray = sh.LineString(np.array([edge[:2], inner[:2]]) * [-1, 1])
        hits = sh.union_all(sh.intersection(lines[sh.intersects(lines, ray)], ray))
        counts.append(sum(p.geom_type == "Point" for p in sh.get_parts(hits)))
    roof_audit.require(min(counts) >= bezel.FRAME_ROADS, f"Thin window frame at Z={z}: {counts}")
    return dict(frame_z=z, frame_roads=counts)


def tree_web(trees):
    """The web grows diagonally from the window trunk, then forks at the rib."""
    # In print coordinates the left trunk is at positive X. Its broader pad
    # extends under the diagonal stem. Constrain the approach to the pad
    # projection and the fork to the same narrow rib channel on both sides.
    pad = roof_audit.ink(trees[min(trees)])
    left = pad.bounds[0] > 0
    rear = -np.inf
    top = 0
    for z, roads in trees.items():
        lines, radii = roof_audit.geometry(roads)
        bounds = sh.bounds(lines)
        rear = max(rear, (bounds[:, 3] + radii).max())
        roof_audit.require(rear < 19.17, f"Tree wraps rib at Z={z}")
        # Before it reaches the rib the branch crosses Y=1 from the trunk.
        # The Web enforcer spans Z=51.8..59.8. Check the whole fork there.
        web = bounds[bounds[:, 3] >= 1]
        if not len(web):
            continue
        top = max(top, z)
        roof_audit.require(z <= 59.44, f"High tree web at Z={z}")
        # Allow the stem 1 mm of lateral approach below the fork.
        near, far = (web[:, 0], web[:, 2]) if left else (-web[:, 2], -web[:, 0])
        limit = 64 if z >= 51.8 else (pad.bounds[0] if left else 63)
        roof_audit.require(np.all((far <= 73) & (near >= limit))
                           and (z < 51.8 or np.all(web[:, 1] >= 1)), f"Support outside web at Z={z}")
    roof_audit.require(top >= 59.2, "Missing tree web")
    return dict(web_max_z=top, web_rear_mm=round(float(rear), 3))


def tree_extraction(layers, supports):
    """Sweep each printed support layer past all lower body roads, after brim removal."""
    roads = [r for group in layers.values() for r in group]
    heights = np.repeat(list(layers), [len(group) for group in layers.values()])
    model, widths = roof_audit.geometry(roads)
    # Index short intervals so a long diagonal doesn't cover the entire
    # window in the spatial index. Test exact line distances afterwards.
    points, idx, lengths = roof_audit.samples(roads, 1.)
    tree = sh.STRtree(sh.points(points))
    reach = (widths[idx] + lengths / 2).max()
    blocked = {}
    for z, group in supports.items():
        lines, radii = roof_audit.geometry(group)
        boxes = sh.bounds(lines) + (radii + reach)[:, None] * [-1, -1, 1, 1]
        i, k = tree.query(sh.box(*boxes.T))
        j = idx[k]
        lower = heights[j] < z
        i, j = i[lower], j[lower]
        hit = sh.distance(lines[i], model[j]) < radii[i] + widths[j]
        if not hit.any():
            continue
        branch = roof_audit.ink([group[t] for t in np.unique(i[hit])])
        body = roof_audit.ink([roads[t] for t in np.unique(j[hit])])
        overlap = branch & body
        # Apply one numerical tolerance to the entire extraction path.
        area = overlap.area
        roof_audit.require(area <= .005,
                           f"Blocked tree extraction at Z={z}: {area:.6f} mm² {overlap.bounds}")
        blocked[z] = round(area, 6)
    return dict(tree_blocked_mm2=blocked)


def free_paths(roads, below):
    """Lengths of continuous support paths with no previous-layer contact anywhere."""
    a, b = np.array([r[:2] for r in roads]).transpose(1, 0, 2)
    kinds = np.array([r[3] for r in roads])
    breaks = (np.linalg.norm(a[1:] - b[:-1], axis=1) > 1e-6) | (kinds[1:] != kinds[:-1])
    starts = np.r_[0, np.flatnonzero(breaks) + 1]
    lines, radii = roof_audit.geometry(roads)
    anchored = np.zeros(len(lines), dtype=bool)
    if below:
        lower, widths = roof_audit.geometry(below)
        i, j = sh.STRtree(lower).query(lines, predicate="dwithin", distance=radii + widths.max())
        anchored[i[sh.distance(lines[i], lower[j]) < radii[i] + widths[j]]] = True
    free = ~np.logical_or.reduceat(anchored, starts)
    return np.add.reduceat(sh.length(lines), starts)[free]


def tree_air(layers, supports):
    """Synchronous layers. Allow the breakaway gap only for the model."""
    levels = sorted(layers)
    roof_audit.require(supports.keys() <= layers.keys(), "Asynchronous tree")
    air = 0.
    floating = []
    for n, z in enumerate(levels[1:], 1):
        prev = levels[n - 1]
        if z in supports:
            free = free_paths(supports[z], layers[prev] + supports.get(prev, []))
            floating.extend((z, float(length)) for length in free)
        roads = layers[z]
        points, i, ds = roof_audit.samples(roads, .1)
        radii = np.array([r[2] / 2 for r in roads])[i]
        below = layers[prev] + [r for h in levels[max(n - 3, 0):n] for r in supports.get(h, [])]
        air += ds[roof_audit.unsupported(points, radii, below)].sum()
    total = sum((length for _, length in floating), 0.)
    roof_audit.require(not floating, f"Free support: {len(floating)} paths, {total:.3f} mm at {floating[:3]}")
    # With 0.1 mm probes, the previous 01b had 25.99 mm at the same locations.
    # Allow for rounding while still catching the original floating roof (1,463 mm).
    roof_audit.require(air <= 27., f"Unsupported model extrusion: {air:.3f} mm")
    return dict(model_air_mm=round(float(air), 3), free_support_paths=len(floating), free_support_mm=total)
