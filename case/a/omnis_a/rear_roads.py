"""Inspect the edges of the actual perimeter and bridge roads in PCB coordinates."""

import numpy as np
from manifold3d import CrossSection, FillRule

from . import geom as g


def ink(lines, offset, window):
    from .toolpaths import _bead

    x0, y0, x1, y1 = window
    paths = []
    for a, b, w, kind in lines:
        if "support" in kind.lower():
            continue
        if (
            min(a[0], b[0]) > x1 + w
            or max(a[0], b[0]) < x0 - w
            or min(a[1], b[1]) > y1 + w
            or max(a[1], b[1]) < y0 - w
        ):
            continue
        paths.extend(_bead(a - offset, b - offset, w))
    return CrossSection(paths, FillRule.Positive)


def divider_clearance(roads, offset):
    """Find rings at each actual support Z and a common vertical cut between supports."""
    from .toolpaths import _bead

    # Probe inside the 2.52 mm divider, even where the USB opening narrows.
    probe = g.rect(6.91, 0.725, 0.05, 0.05)
    rings, intervals = [], []
    for h, group in roads.items():
        section = CrossSection([poly for a, b, w, _ in group
                                for poly in _bead(a - offset, b - offset, w)], FillRule.Positive)
        # Fill each exterior separately: a ring surrounds the probe even
        # though there is no support ink on the divider itself.
        if any((probe - CrossSection([loop], FillRule.Positive)).is_empty()
               for loop in section.to_polygons()):
            rings.append(h)
        for piece in section.decompose():
            lo, _, hi, _ = piece.bounds()
            intervals.append((lo, hi))

    # Project all layers onto X, including the first-layer expansion. A free
    # interval across the divider rules out joins between different heights.
    edge, gap = 4.85, 0.0
    for lo, hi in sorted(intervals + [(8.17, 8.17)]):
        gap = max(gap, min(lo, 8.17) - edge)
        edge = max(edge, hi)
    return rings, gap


def limits(layers, rect):
    occupied = [(z, (layer ^ rect).bounds()) for z, layer in layers.items() if not (layer ^ rect).is_empty()]
    if not occupied:
        raise ValueError("背面の測定位置に造形線がありません")
    return occupied


def require(test, what):
    if not test:
        raise ValueError("背面の造形線 " + what)


def floating_islands(lines, step, count=None):
    """Check whole components, so a bridge landing at either end is supported."""
    from scipy.spatial import cKDTree
    from .toolpaths import _bead

    def footprint(roads):
        return CrossSection([poly for a, b, w, _ in roads for poly in _bead(a, b, w)], FillRule.Positive)

    unsupported = []
    previous = lower = None
    if step is None:
        levels = sorted(lines)  # Variable profile already checked against the G-code.
    else:
        levels = [round(k * step, 3) for k in range(1, (count or round(max(lines) / step)) + 1)]
    for z in levels:
        roads = [road for road in lines.get(z, ())
                 if road[3] not in ("Skirt", "Brim") and "support" not in road[3].lower()]
        require(roads, f"Z={z} に造形線がありません")
        a, b, widths, _ = zip(*roads)
        starts, ends = np.asarray(a), np.asarray(b)
        points = np.vstack((starts, ends))
        radii = np.tile(widths, 2) / 2
        layer = None
        if previous is not None:
            # Fast positive proof: each continuous run has at least one
            # endpoint disc overlapping an endpoint disc one layer down.
            dist, idx = tree.query(points)
            hits = (dist < radii + last_radii[idx]).reshape(2, -1).any(axis=0)
            breaks = np.flatnonzero(np.any(starts[1:] != ends[:-1], axis=1)) + 1
            if not np.logical_or.reduceat(hits, np.r_[0, breaks]).all():
                # Include mid-segment contacts and adjacent paths before
                # rejecting a run. Do not dilate or bridge gaps in the ink.
                layer = footprint(roads)
                if lower is None:
                    lower = footprint(previous)
                for island in layer.decompose():
                    if (island ^ lower).is_empty():
                        unsupported.append((z, island.bounds()))
        previous, lower = roads, layer
        tree, last_radii = cKDTree(points), radii
    return unsupported


def adhesion(lines, step):
    unsupported = floating_islands(lines, step)
    require(not unsupported, f"孤立浮遊島 {unsupported[:5]}")
    return {"floating_islands": len(unsupported), "adhesion_layers": len(lines) if step is None else round(max(lines) / step)}


def silver_ribs(lines, name, p):
    """Check the three single beads until the USB roof joins the divider."""
    x, y, z = p.rear_origin
    x = -x if name == "right_base" else x
    end = round((z - p.foot_h + 6.65) / p.layer)
    ratios, gaps = [], []
    contact = None
    for h in (0.2, 0.4):
        footprint = ink(lines[h], np.array([x, y]), (x - 9, y - 2, x + 21, y + 3))
        patch = footprint ^ g.rect(6.05, 0.6, 29.66, 3.4)
        connected = any(piece.bounds()[0] < -8.6 and piece.bounds()[2] > 20.7 and piece.area() > 72
                        for piece in patch.decompose())
        require(connected, f"{name} Z={h} 底板のつなぎが途切れています")
        require(patch.area() >= 72, f"{name} Z={h} 底板の面積 {patch.area()}")
        if h == 0.2:
            contact = patch.area()
    for k in range(3, end + 1):
        h = round(k * p.layer, 3)
        # The USB opening narrows above the board tab. Leave 0.22 at
        # free ends for rounded tips and stop at the shell junctions.
        edge = 5.65 if h - p.layer / 2 < z - p.foot_h + 2.2 else 4.85
        for lo, hi in ((edge + 0.22, 7.95), (-8.6, -edge - 0.22), (18.05, 20.7)):
            label = f"{name} Z={h} X={lo:.2f}〜{hi:.2f}"
            intervals = []
            for a, b, width, kind in lines.get(h, ()):
                if "support" in kind.lower() or min(a[0], b[0]) >= x + hi or max(a[0], b[0]) <= x + lo:
                    continue
                if min(a[1], b[1]) > y + 1.12 + width / 2 or max(a[1], b[1]) < y + 0.33 - width / 2:
                    continue
                require(kind in ("Outer wall", "Overhang wall") and abs(a[1] - b[1]) < 0.001,
                        f"{label} 外周以外の線")
                gap = min(min(a[1], b[1]) - y - 0.33, y + 1.12 - max(a[1], b[1])) - width / 2
                require(gap > 0 and abs(width - 0.43) < 0.001 and abs(a[1] - y - 0.725) < 0.001,
                        f"{label} 溝の余裕 {gap:.4f} mm、線幅 {width:.4f} mm")
                gaps.append(gap)
                intervals.append((max(lo, min(a[0], b[0]) - x), min(hi, max(a[0], b[0]) - x), width))
            # Collinear beads. Count butt joints once, even if the slicer
            # splits a continuous path into many short overhang segments.
            cursor, area = lo, 0
            for start, stop, width in sorted(intervals):
                require(abs(start - cursor) < 0.001, f"{label} 単線の途切れまたは重複")
                area += (stop - start) * width
                cursor = stop
            require(abs(hi - cursor) < 0.001, f"{label} 単線の欠落")
            ratios.append(area / ((hi - lo) * 0.43))
    require(max(ratios) <= 1.25, "銀ケースの二重押出")
    return {"tab_contact_mm2": contact, "rib_layers": end - 2, "rib_ratio": max(ratios), "rib_gap_mm": min(gaps)}


def classic_control(lines, name, p):
    """Classic drops the first-layer neck, then prints two overlapping beads."""
    x, y, _ = p.rear_origin
    x = -x if name == "right_base" else x
    window = (x + 6, y, x + 7.8, y + 1.4)
    missing = ink(lines[0.2], np.array([x, y]), window) ^ g.rect(6.91, 0.725, 1.8, 0.1)
    require(missing.is_empty(), f"{name} Classic の初層欠落を検出できません")
    passes = sum(min(a[0], b[0]) < x + 6.91 < max(a[0], b[0]) and abs(a[1] - y - 0.725) < 0.05
                 for a, b, _, kind in lines[0.4] if kind == "Outer wall")
    require(passes >= 2, f"{name} Classic の二重押出を検出できません")
    return int(passes)


def slider(lines, step):
    from .toolpaths import _walls

    # Printed upside down. The printed Y axis points into the keyboard.
    layers = {z: ink(paths, np.zeros(2), (-5, -3, 5, 5)) for z, paths in lines.items() if z <= 5 and paths}
    gaps, first, walls = [], [], []
    for sign in (-1, 1):
        arm = limits(layers, g.rect(sign * 1.25, 3.1, 2.5, 1.5))
        require(len(arm) >= 6, "フォークの欠落")
        for z, box in arm:
            (first if z == step else gaps).append((box[0] if sign > 0 else -box[2]) - 0.75)
            walls.append(_walls(lines[z], (0, 3.1), (sign * 2.6, 3.1)))
    thumb = limits(layers, g.rect(0, -1.53, 1.6, 0.04))
    # Maximum X extent of the printed thumb inside the 1 mm throat.
    tongue = limits(layers, g.rect(0, -1.1, 4, 1))
    apron = limits(layers, g.rect(3, 0.4, 0.5, 2))
    require(len(first) == 2 and min(first) >= 0.15, "フォーク初層の逃げ")
    require(min(gaps) >= 0.10 and max(gaps) <= 0.13, f"フォーク {min(gaps):.3f}〜{max(gaps):.3f}")
    require(min(walls) >= 2, "フォークの外周不足")
    face = limits(layers, g.rect(0, -1.1, 2.1, 2.2))
    vertices = []
    for k, shape in layers.items():
        for path in (shape ^ g.rect(0, -1.29, 4, 2.22)).to_polygons():
            vertices.extend((x, -y, 6.85 - k + h) for x, y in path for h in (0, step))
    return {
        "thumb_vertices": np.round(vertices, 6).tolist(),
        "ramp": [(round(6.85 - z + step, 4), round(-box[1], 4)) for z, box in face],
        "fork_first_mm": min(first),
        "fork_min_mm": min(gaps),
        "fork_max_mm": max(gaps),
        "fork_perimeters": min(walls),
        "thumb_left": max(-box[0] for _, box in tongue),
        "thumb_right": max(box[2] for _, box in tongue),
        "thumb_bottom": 6.85 - max(z for z, _ in thumb),
        "thumb_top": 6.85 - min(z for z, _ in thumb) + step,
        "skirt_bottom": 6.85 - max(z for z, _ in apron),
        "skirt_front": -min(box[1] for _, box in apron),
        "switch_body_mm": 1.3 - max(box[3] for _, box in apron),
    }


def overlap(paths, offset, sign, inner=4.8, outer=6.65):
    """Area of extruded strips / union, clipped to one 0.48 mm return.

    Butt joints avoid counting the end of every G-code segment twice.
    """
    region = g.rect(sign * (outer + inner) / 2, 1.36, outer - inner, 0.48)
    strips = []
    for a, b, w, kind in paths:
        if (
            "support" in kind.lower()
            or min(a[1], b[1]) > offset[1] + 1.6 + w
            or max(a[1], b[1]) < offset[1] + 1.12 - w
            or min(a[0], b[0]) > offset[0] + sign * 5.725 + 0.925 + w
            or max(a[0], b[0]) < offset[0] + sign * 5.725 - 0.925 - w
        ):
            continue
        a, b = a - offset, b - offset
        dx, dy = b - a
        length = np.hypot(dx, dy)
        if length > 1e-9:
            n = np.array([-dy, dx]) * w / (2 * length)
            strips.append(g.section([a - n, b - n, b + n, a + n]) ^ region)
    union = CrossSection([path for strip in strips for path in strip.to_polygons()], FillRule.Positive)
    require(union.area() > 0, "リブ裏の壁が欠損")
    return sum(strip.area() for strip in strips), union.area()


def bridge(lines, feeds, name, p):
    """First crossing of the recess over the switch, in assembled coordinates."""
    x, y, z = p.rear_origin
    if name == "right_base":
        x = -x
    z -= p.foot_h
    for h in sorted(lines):
        if not 6.3 < h - z < 9:
            continue
        speeds = []
        for (a, b, width, kind), speed in zip(lines[h], feeds[h], strict=True):
            if "support" in kind.lower():
                continue
            if (min(a[0], b[0]) < x + 17.5 and max(a[0], b[0]) > x + 8.5
                    and min(a[1], b[1]) < y + 2.4 and max(a[1], b[1]) > y):
                speeds.append(speed)
        if speeds:
            layer = ink(lines[h], np.array([x, y]), (x + 8.5, y, x + 17.5, y + 2.4))
            require((g.rect(13, 1.4, 9, 0.2) - layer).area() < 1e-5, "銀ケースの橋が不連続")
            require(min(speeds) > 0 and max(speeds) <= 60, f"橋の速度 {max(speeds):.1f} mm/s")
            return {"bridge_bottom": h - p.layer - z, "bridge_max_mm_s": max(speeds)}
    raise ValueError("銀ケースの橋がありません")


def counterbore_walls(lines, name, p):
    from .toolpaths import _walls

    sign = 1 if name == "left_foot" else -1
    # Probe both the curved finger recess and the straight edge of the lug pocket.
    # A perimeter seam can straddle the ray. Include the rounded end caps
    # well inside their 0.21 mm radius and merge hits on the same perimeter.
    walls = min(
        _walls(lines[z], (sign * 28.5, 38.5), (sign * x, y), end_radius=0.08)
        for z in (1.4, 1.6, 1.8, 2.0, 2.2, 2.4, 2.6)
        for x, y in ((24.43, p.aa_xy[1] + 34.2), (28.5, p.aa_xy[1] + 34.5))
    )
    require(walls >= 2, "底ねじ横の外周不足")
    return walls


def bezel(lines, name, p, *, classic=False):
    x, y, z = p.rear_origin
    if name == "rear_fit_test":
        x, y, z = 0, 0, 6.16
    elif name == "right_foot":
        x = -x
    layers = {
        round(height - z, 3): ink(roads, np.array([x, y]), (x - 17, y - 7, x + 19, y + 2.5))
        for height, roads in lines.items()
        if -0.5 < height - z < 8.5
    }
    # Detect rounding differences between the printed seat and its 0.20 mm
    # pins, even when the CAD datum is between layers.
    heights = []
    for u, v in p.rear_locators:
        widths = [(k, (layer ^ g.rect(u, v, 4, 4)).area()) for k, layer in layers.items()]
        seat = max(k for k, area in widths if area > 12)
        pin = max(k for k, area in widths if 1.6 < area < 2.3)
        require(abs(pin - seat - 0.2) < 0.001, "位置決めピンの高さ")
        heights.append(seat)
    require(abs(heights[0] - heights[1]) < 0.001, "基板座面の段差")
    seat = heights[0]

    def edges(u, w):
        throat = limits(layers, g.rect(u, 1.52, w, 0.08))
        bottom = max(k for k, _ in throat if k < 3)
        top = min(k for k, _ in throat if k > 3.8) - p.layer
        require(not any(bottom < k < top for k, _ in throat), "開口を横切る造形線")
        return bottom, top

    floor, roof = edges(0, 5.4)
    # Check the entire straight wall and the two thinner returns behind
    # the silver ribs. Count only wall roads, never the gap infill.
    counts, widths, ratios = [], [], []
    totals = {-1: np.zeros(2), 1: np.zeros(2)}
    # Require continuous coverage of both outer skins over the full width.
    # Allow 0.01 mm for G-code coordinate rounding on each edge.
    sill = g.rect(0, 0.81, 9.6, 0.40) + g.rect(0, 1.39, 9.6, 0.40)
    returns = g.rect(-6.4, 1.36, 3, 0.08) + g.rect(6.4, 1.36, 3, 0.08)
    for k, layer in layers.items():
        if -0.3 < k < 5.3:
            require((returns - layer).area() < 1e-5, f"リブ裏の壁が欠損 Z={k}")
        if 0.9 < k < 5.3:
            for sign in (-1, 1):
                paths = lines[round(k + z, 3)]
                totals[sign] += overlap(paths, np.array([x, y]), sign)
                # The lower return is cut back around the PCB. Only the
                # straight part inside the rounded recess is 0.48 mm thick.
                inner = 5.83 if k - p.layer / 2 < 2.02 else 4.8
                outer = 4.25 + np.sqrt(2.4**2 - max(0, abs(k - p.layer / 2 - 3.24) - 1.25) ** 2)
                if outer > inner:
                    deposited, covered = overlap(paths, np.array([x, y]), sign, inner, outer)
                    ratio = deposited / covered
                    ratios.append(ratio)
                    if not classic:
                        require(ratio <= 1.25, f"リブ裏の重複押出 Z={k} 比率 {ratio:.3f}")
        if not -0.3 < k < 1.3:
            continue
        require((sill - layer).area() < 1e-5, f"USB 下壁が欠損 Z={k}")
        roads = [
            (a, b, w)
            for a, b, w, kind in lines[round(k + z, 3)]
            if "wall" in kind.lower() and min(a[1], b[1]) <= y + 1.6 and max(a[1], b[1]) >= y + 0.6
        ]
        for u in x + np.linspace(-4.8, 4.8, 49):
            crossed = [
                w
                for a, b, w in roads
                if min(a[0], b[0]) <= u < max(a[0], b[0])
                and 0.6 <= a[1] - y + (b[1] - a[1]) * (u - a[0]) / (b[0] - a[0]) <= 1.6
            ]
            counts.append(len(crossed))
            widths.append(sum(crossed))
    means = [area / union for area, union in totals.values()]
    if not classic:
        require(max(means) <= 1.25, f"リブ裏の重複押出 {means}")
    require(len(counts) == 8 * 49 and min(counts) >= 2 and min(widths) >= 0.8, "USB 下壁の外周不足")
    require(
        min(seat + 1.61 - floor, roof - seat - 4.87) >= 0.32,
        f"USB 上下 {roof - seat - 4.87:.3f} / {seat + 1.61 - floor:.3f}",
    )
    slit = limits(layers, g.rect(p.switch_x, 1.52, 3.9, 0.08))
    low = max(k for k, _ in slit if k < 4.2)
    high = min(k for k, _ in slit if k >= 4.2) - p.layer
    # Keep each layer separate so the fillet below the thumb cannot
    # shorten the measured stroke. The sloping roof is checked separately.
    stops = []
    for k, layer in layers.items():
        if low < k <= high:
            left = layer ^ g.rect(p.switch_x - 1.5, 1.1, 3, 1)
            right = layer ^ g.rect(p.switch_x + 1.5, 1.1, 3, 1)
            require(not left.is_empty() and not right.is_empty(), "スリット端の欠損")
            stops.append(
                (k, round(p.switch_x - left.bounds()[2], 4), round(right.bounds()[0] - p.switch_x, 4))
            )
    rail = limits(layers, g.rect(13, 0, 6, 0.1))
    passage = min(k for k, _ in rail if k > 1) - p.layer - pin - p.pcb_t
    require(passage >= 0.15, f"ピン上の通過余裕 {passage:.3f}")
    guide = limits({k: v for k, v in layers.items() if 2.3 < k < 6.4}, g.rect(p.switch_x + 3.1, 0.75, 0.8, 2))
    from .rear_checks import BEARINGS

    pads, floors, caps = [], [], []
    for u in np.ravel(BEARINGS):
        pad = limits(layers, g.rect(u, 0.6, 0.04, 1.2))
        pads.append(max(box[1] for k, box in pad if 3.6 < k < 4.6))
        lip = limits(layers, g.rect(u, -0.1, 0.04, 0.04))
        floors.append(max(k for k, _ in lip if k < 4))
        caps.append(min(k for k, _ in lip if k > 4) - p.layer)
    band = limits(layers, g.rect(13, 0.625, 9, 0.63))
    band_top = max(k for k, _ in band)
    for u in np.ravel(BEARINGS):
        lip = limits(layers, g.rect(u, -0.1, 0.04, 0.04))
        require(sum(1 for k, _ in lip if k > 4) >= 3, "上ガイドの厚さ不足")
    # For every roof layer take the innermost road across the full swept
    # width. Compare its bottom to the highest overlapping thumb layer.
    roof_lines = limits({k: v for k, v in layers.items() if 5.24 < k < 6.5}, g.rect(p.switch_x, 1, 4, 2))
    return {
        "ramp": [(round(k - p.layer, 4), round(box[1], 4)) for k, box in roof_lines],
        **({"web_walls": counterbore_walls(lines, name, p)} if name.endswith("_foot") else {}),
        "band_top": band_top,
        "return_peak": max(ratios),
        "return_left": means[0],
        "return_right": means[1],
        "sill_walls": min(counts),
        "sill_width_mm": min(widths),
        "passage_mm": passage,
        "pin_height_mm": pin - seat,
        "seat_offset_mm": seat,
        "usb_upper_mm": roof - seat - 4.87,
        "usb_lower_mm": seat + 1.61 - floor,
        "slit_floor": low,
        "slit_roof": high,
        "stops": stops,
        "guide_floor": max(k for k, _ in rail if k < 4),
        "guide_cap": min(caps),
        "guide_height": max(caps) - min(floors),
        "guide_front": max(pads),
        "guide_back": min(box[1] for _, box in guide),
    }


def inspect(lines, name, p, *, feeds=None):
    if name.endswith("_base"):
        result = bridge(lines, feeds, name, p) | silver_ribs(lines, name, p)
    elif name == "rear_switch_slider":
        result = slider(lines, p.layer)
    elif name in ("left_foot", "right_foot", "rear_fit_test"):
        result = bezel(lines, name, p)
    else:
        return {}
    return {
        key: value if key in ("ramp", "stops", "thumb_vertices") else round(float(value), 4)
        for key, value in result.items()
    }


def guide(name, host, moving):
    gaps = {
        "chamfer": min(
            base - top for base, inner in host["ramp"] for top, outer in moving["ramp"] if outer > inner
        ),
        "upper": host["slit_roof"] - moving["thumb_top"],
        "lower": moving["thumb_bottom"] - host["slit_floor"],
        "cap": host["guide_cap"] - 6.85,
        "rail": moving["skirt_bottom"] - host["guide_floor"],
        "front": host["guide_back"] - moving["skirt_front"],
        "back": moving["switch_body_mm"],
    }
    require(
        min(gaps.values()) >= 0.1599 and gaps["upper"] >= 0.30 and gaps["chamfer"] > 0.15,
        f"{name} ガイド {gaps}",
    )
    from .rear_checks import (
        effective_stem_push,
        stroke_ok,
        tilted_push,
        tolerance_margin,
    )

    # Bound both directions using the narrowest throat and widest thumb.
    # Use both extrema of the measured play to check under- and over-travel.
    occupied = [(left, right) for k, left, right in host["stops"] if k > moving["thumb_bottom"]]
    require(bool(occupied), "スリット端の造形線")
    for i, side in enumerate(("left", "right")):
        travel = min(row[i] for row in occupied) - moving["thumb_" + side]
        low = effective_stem_push(travel, moving["fork_max_mm"])
        high = effective_stem_push(travel, moving["fork_min_mm"])
        margin = tolerance_margin(travel)
        require(
            stroke_ok(low) and stroke_ok(high) and margin > 0, f"{name} 有効押し込み {low:.4f}〜{high:.4f}"
        )
        gaps[side + "_travel"] = travel
        gaps[side + "_push"] = low
        gaps[side + "_margin"] = margin
    tilted = tilted_push(
        min(min(row) for row in occupied),
        moving["thumb_vertices"],
        host["guide_front"] - moving["skirt_front"] + gaps["back"],
        host["guide_height"] - (6.85 - moving["skirt_bottom"]),
    )
    require(tilted["tilted_push"] >= 1.05, f"{name} 傾き時の有効押し込み {tilted}")
    gaps.update(tilted)
    return {k: round(float(v), 4) for k, v in gaps.items()}


def band_gap(base, host):
    gap = round(base["bridge_bottom"] - host["band_top"], 4)
    require(gap >= 0.20, f"上ガイドと橋のすき間 {gap:.3f} mm")
    return gap


def audit(results):
    for side in ("left", "right"):
        base = results[side + "_base.stl"]
        host = results[side + "_foot.stl"]
        gap = host["bridge_gap_mm"] = band_gap(base, host)
        print(
            f"{side} 上ガイドと橋のすき間 {gap:.3f} mm、橋の最高速度 {base['bridge_max_mm_s']:.1f} mm/s、"
            f"底ねじ横の外周 {host['web_walls']:.0f}本"
        )
    moving = results["rear_switch_slider.stl"]
    for name in ("left_foot.stl", "right_foot.stl", "rear_fit_test.stl"):
        host = results[name]
        gaps = host["guide_mm"] = guide(name, host, moving)
        print(
            f"{name} 有効押し込み {gaps['left_push']:.4f}/{gaps['right_push']:.4f} mm、"
            f"公差込み余裕 {gaps['left_margin']:.4f}/{gaps['right_margin']:.4f} mm"
        )
        print(
            f"{name} ヨー {gaps['yaw_deg']:.3f}°、ロール {gaps['roll_deg']:.3f}°、"
            f"同時に傾けた押し込み下限 {gaps['tilted_push']:.4f} mm、"
            f"リブ裏の面積比 左右 {host['return_left']:.4f}/{host['return_right']:.4f}、薄壁最大 {host['return_peak']:.4f}"
        )
        print(
            f"{name} 下壁 {host['sill_walls']:.0f}本 {host['sill_width_mm']:.3f} mm、"
            f"ピン通過 {host['passage_mm']:.3f} mm、USB 上下 {host['usb_upper_mm']:.3f}/{host['usb_lower_mm']:.3f} mm、"
            f"つまみ上下 {gaps['upper']:.3f}/{gaps['lower']:.3f} mm、"
            f"ガイド下・前・後 {gaps['rail']:.3f}/{gaps['front']:.3f}/{gaps['back']:.3f} mm、"
            f"面取り {gaps['chamfer']:.3f} mm、フォーク片側 {moving['fork_min_mm']:.3f}〜{moving['fork_max_mm']:.3f} mm"
        )


def boundaries(p, coupon, slider_lines, moving, base_lines, feeds):
    """Perturb individual deposited roads, leaving the source archives intact."""

    def rejects(label, expected, action):
        try:
            action()
        except ValueError as error:
            if expected not in str(error):
                raise
            print(f"{label}  検出")
        else:
            raise ValueError(f"境界試験で見逃し {label}")

    base = bridge(base_lines, feeds, "left_base", p)
    # Keep both lower layers intact and add a disconnected island high
    # above them. A check restricted to the second layer would miss this.
    stray = (np.array([150, 0]), np.array([151, 0]), 0.42, "Overhang wall")
    detached = coupon | {10.4: [*coupon[10.4], stray]}
    rejects("上層に孤立した外周を追加", "孤立浮遊島 [(10.4,", lambda: adhesion(detached, p.layer))
    band = (np.array([9, 0.65]), np.array([17, 0.65]), 0.42, "Outer wall")
    height = round(6.16 + base["bridge_bottom"], 3)
    raised = coupon | {height: [*coupon[height], band]}
    rejects("上ガイドを橋まで延長", "上ガイドと橋", lambda: band_gap(base, bezel(raised, "rear_fit_test", p)))
    fast = {h: [200.0] * len(row) for h, row in feeds.items()}
    rejects("橋の初層を高速化", "橋の速度", lambda: bridge(base_lines, fast, "left_base", p))

    # The coupon has the same layer phase as the full feet. Add a spurious
    # road a layer below each roof, or one layer above the lower guide.
    for label, z, u, v, message in (
        ("USB-C天井の垂れ", 11.4, 0, 1.52, "USB"),
        ("スリット天井の垂れ", 10.4, p.switch_x, 1.52, "ガイド"),
        ("ピン上の段差", 8.2, p.switch_x, 0, "ピン上"),
        ("ガイドの盛り上がり", 8.6, p.switch_x, 0, "ガイド"),
    ):
        road = (np.array([u - 1, v]), np.array([u + 1, v]), 0.42, "Bridge")
        changed = coupon | {z: [*coupon[z], road]}
        rejects(
            label, message, lambda lines=changed: guide("試験片", bezel(lines, "rear_fit_test", p), moving)
        )

    duplicate = (np.array([4.8, 1.36]), np.array([6.65, 1.36]), 0.45, "Outer wall")
    changed = coupon | {9.8: [*coupon[9.8], duplicate]}
    rejects("リブ裏に二重押出", "重複押出", lambda: bezel(changed, "rear_fit_test", p))
    host = bezel(coupon, "rear_fit_test", p)
    for key in ("guide_front", "guide_height"):
        rejects(
            "ガイドの遊びを拡大 " + key,
            "傾き時",
            lambda k=key: guide("試験片", host | {k: host[k] + 0.5}, moving),
        )

    edge = p.switch_x + 2.36
    wall = (np.array([edge, 0.8]), np.array([edge, 1.4]), 0.42, "Outer wall")
    changed = coupon | {10.0: [*coupon[10.0], wall]}
    rejects(
        "スリット端の押出線を内側へ",
        "有効押し込み",
        lambda: guide("試験片", bezel(changed, "rear_fit_test", p), moving),
    )

    for u, v, message in [(0, 0.81, "USB 下壁"), (5.8, 1.36, "リブ裏")]:
        height = 6.8 if not u else 9.8
        paths = [
            (a, b, w, kind)
            for a, b, w, kind in coupon[height]
            if min(a[0], b[0]) > u or max(a[0], b[0]) < u or abs(a[1] - v) > 0.25
        ]
        changed = coupon | {height: paths}
        rejects(message + "の欠損", message, lambda lines=changed: bezel(lines, "rear_fit_test", p))

    # Translate the right fork wall on just one layer, both in and out.
    for delta in (-0.06, 0.08):
        paths = []
        for a, b, w, kind in slider_lines[0.8]:
            if 0.9 < min(a[0], b[0]) and max(a[0], b[0]) < 1.2 and max(a[1], b[1]) > 3.8:
                a, b = a + [delta, 0], b + [delta, 0]
            paths.append((a, b, w, kind))
        changed = slider_lines | {0.8: paths}
        rejects(
            f"フォーク内壁を{delta:+.2f} mm移動", "フォーク", lambda lines=changed: slider(lines, p.layer)
        )


def archives(folder, p):
    """Replay the six coupled road checks from saved BambuStudio archives."""
    import zipfile

    from .toolpaths import _segments

    results = {}
    for name in ("left_base", "right_base", "left_foot", "right_foot", "rear_fit_test", "rear_switch_slider"):
        feeds = {} if name.endswith("_base") else None
        with zipfile.ZipFile(folder / (name + ".3mf")) as archive:
            layers, _ = _segments(archive, {round(i * p.layer, 3) for i in range(1, 85)}, feeds=feeds)
        results[name + ".stl"] = inspect(layers, name, p, feeds=feeds)
        if name == "left_base":
            base_lines, base_feeds = layers, feeds
        elif name == "rear_fit_test":
            coupon = layers
        elif name == "rear_switch_slider":
            slider_lines = layers
    audit(results)
    boundaries(p, coupon, slider_lines, results["rear_switch_slider.stl"], base_lines, base_feeds)
    return results


if __name__ == "__main__":
    import argparse
    from pathlib import Path

    from .params import DEFAULT

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    archives(parser.parse_args().folder, DEFAULT)
