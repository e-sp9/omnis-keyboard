"""Inspect actual print-layer contours, including narrow webs on the same outer boundary."""

from itertools import combinations

import numpy as np

from . import geom



def nearest_segments(a, b, c, d):
    """Closest points on two disjoint sets of polygonal boundary segments."""

    def project(points, starts, ends):
        delta = ends - starts
        t = np.einsum("ijk,jk->ij", points[:, None] - starts, delta)
        t /= np.maximum(np.einsum("ij,ij->i", delta, delta), 1e-18)
        feet = starts + np.clip(t, 0, 1)[:, :, None] * delta
        dist = ((points[:, None] - feet) ** 2).sum(axis=2)
        i, j = np.unravel_index(dist.argmin(), dist.shape)
        return np.sqrt(dist[i, j]), points[i], feet[i, j]

    candidates = [project(a, c, d), project(b, c, d)]
    for pt in (c, d):
        length, v, u = project(pt, a, b)
        candidates.append((length, u, v))
    return min(candidates, key=lambda item: item[0])


def open_web(loop, limit=0.84):
    """Opposing edges of a single contour, with material between their inward normals.

    Local corners share an edge. Exclude them by measuring arclength along
    the contour as well as the straight distance across its material.
    """
    a = loop
    b = np.roll(a, -1, axis=0)
    edges = b - a
    lengths = np.linalg.norm(edges, axis=1)
    unit = edges / np.maximum(1e-12, lengths[:, None])
    normal = np.column_stack((-unit[:, 1], unit[:, 0]))
    chain = np.r_[0, np.cumsum(lengths)]
    result = np.inf
    for t in (0.0, 0.5, 1.0):
        points = a + t * edges
        ray = points[:, None] - a
        along = np.clip(np.einsum("ijk,jk->ij", ray, unit), 0, lengths)
        cross = along[:, :, None] * unit - ray
        gap = np.linalg.norm(cross, axis=2)
        separation = abs((chain[:-1] + t * lengths)[:, None] - (chain[:-1] + along))
        far = np.minimum(separation, chain[-1] - separation) > 3 * limit
        into = np.einsum("ijk,ik->ij", cross, normal)
        back = -np.einsum("ijk,jk->ij", cross, normal)
        valid = far & (into > 0.90 * gap) & (back > 0.90 * gap) & (gap > 1e-6)
        if np.any(valid):
            result = min(result, gap[valid].min())
    return result


def layer_webs(shape, p):
    """Measure hole-to-boundary and hole-to-hole webs inside each material island."""
    rows, open_widths = [], []
    lost_area = missing = 0
    for z in np.arange(p.layer / 2, shape.bounding_box()[5], p.layer):
        sec = shape.slice(z)
        opened = geom.grow(geom.grow(sec, -0.42), 0.42)
        removed = (sec - opened).simplify(0.002).decompose()
        lost_area = max(lost_area, max((a.area() for a in removed), default=0))
        for island in sec.decompose():
            missing += int(geom.grow(island, -0.42).is_empty())
            loops = island.simplify(0.0002).to_polygons()
            for loop in loops:
                open_widths.append((open_web(loop), z))
            for a, b in combinations(loops, 2):
                length, u, v = nearest_segments(
                    a, np.roll(a, -1, axis=0), b, np.roll(b, -1, axis=0)
                )
                rows.append((length, z))
    return rows, missing, lost_area, min(open_widths)


def inspect(rep, shape, p, module):
    label = "モジュール" if module else "押さえ"
    webs, missing, area, (neck, neck_z) = layer_webs(shape, p)
    rep.expect(missing == 0 and area <= 0.05, f"{label}の全層に幅0.84 mm未満の細片")
    rep.add(
        f"- {label}全層の0.84 mm開閉差は最大 {area:.3f} mm²、消失した独立片 {missing} 個。"
    )
    rep.add(
        f"- {label}の同じ輪郭で向かい合う縁の最小くびれ {neck:.3f} mm（z={neck_z:.1f} mm）。"
    )
    rep.expect(
        neck >= 0.80 - 1e-4,
        f"{label}の開いた切欠き間の幅 {neck:.3f} mm",
    )
    if webs:
        width, z = min(webs)
        rep.add(
            f"- {label}の穴と外周・穴同士の最短距離 {width:.3f} mm（z={z:.1f} mm）。"
        )
        rep.expect(
            width >= 0.80 - 1e-4, f"{label}の穴間・穴外周のくびれ {width:.3f} mm"
        )
    else:
        rep.add(f"- {label}の各断面に閉じた穴はなく、全輪郭を開閉差で検査した。")


def bezel_width(section, p, z):
    """Measure connected material between entire openings, including the diagonal shoulders."""
    import shapely as sh
    from .params import HEIGHT

    label = f"八角枠 z={z:.3f}"
    if z > HEIGHT:
        # This flat surround has four integral tongues in place of a raised collar.
        # Intersect every section with a continuous 1 mm core at the beam centre.
        # The upper tongue is a fifth island. Gauge both of its legs beside the key window.
        from . import control_frame, upper_lock
        y = upper_lock.TONGUE_Y[0] - .5
        tongue = [a for a in sh.get_parts(section) if a.centroid.y > y]
        if not tongue or min(a.buffer(-.45).area for a in tongue) <= 0:
            raise ValueError(f"{label} 舌の肉厚")
        arms = [a for a in sh.get_parts(section) if a not in tongue]
        if not arms and z > HEIGHT + control_frame.latch_sections(p)[0].bounding_box()[5] + 1e-6:
            return min(2 * a.buffer(0).area / a.convex_hull.length for a in tongue)
        if len(arms) != 4:
            raise ValueError(f"{label} 爪の分断")
        widths = []
        for sign, sites in ((-1, p.rear_latch_y), (1, p.latch_y)):
            for y in sites:
                x = sign * (p.latch_land + p.latch_clearance + p.latch_t / 2)
                arm, = [a for a in arms if a.covers(sh.Point(x, y))]
                # Include the nose moving inward over the last few layers.
                band = arm.intersection(sh.box(-35, y - .95, 35, y + .95))
                width = band.area / 1.9
                if width < 1 or not sh.Polygon(arm.exterior).covers(sh.box(x-.5, y-.95, x+.5, y+.95)):
                    raise ValueError(f"{label} 爪の肉厚")
                widths.append(width)
        return min(widths)
    if section.geom_type != "Polygon":
        raise ValueError(f"{label} 外周の分断")
    holes = [sh.Polygon(r) for r in section.interiors if sh.Polygon(r).area > 12]
    points = [(k[2], k[3]) for k in p.corner_keys] + [(p.dial_x, p.dial_y)]
    windows = [h for pt in points for h in holes if h.contains(sh.Point(pt))]
    if len(set(windows)) != 5 or len(holes) != 5:
        raise ValueError(f"{label} 窓の分断")
    # Measure both bars against all other openings, and all five against the perimeter.
    spans = [h.distance(section.exterior) for h in holes]
    spans += [a.distance(b) for a in windows[2:4] for b in holes if a != b]
    if min(spans) < 1.0:
        raise ValueError(f"{label} 肉厚 {min(spans):.4f} mm")
    return min(spans)


def bezel_layers(frame, p):
    """Check both sides of every STL level as well as the interiors of the slabs."""
    z = np.unique(np.round(frame.to_mesh64().vert_properties[:, 2], 5))
    samples = [(a + (b-a)*t) for a, b in zip(z, z[1:]) if b-a > .0001 for t in (.001, .5, .999)]
    return min(bezel_width(geom.planar_slice(frame, h), p, h) for h in samples)
