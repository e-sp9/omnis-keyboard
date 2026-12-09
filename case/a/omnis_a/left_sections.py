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


def dial_offset(p):
    """Dial centre on the facet relative to the A-5.4 datum (0, 25.43) the windows below were drawn for."""
    return p.dial_x, p.dial_y - p.dial_register_drop - 25.43


def brow_neck(section, sign, p):
    """Cross from the octagon roof diagonal to the upper corner of the dial cutout."""
    ox, oy = dial_offset(p)
    if sign < 0:
        section = section.mirror((1, 0))
    # The bezel is symmetric about x = 0; the dial need not be.
    ox *= sign
    polys = section.simplify(0.001).to_polygons()
    if not polys:
        return None
    a = np.vstack(polys)
    b = np.vstack([np.roll(poly, -1, axis=0) for poly in polys])
    region = (np.maximum(a[:, 0], b[:, 0]) > 7 + ox) & (np.minimum(a[:, 0], b[:, 0]) < 14 + ox)
    region &= (np.maximum(a[:, 1], b[:, 1]) > 24 + oy) & (
        np.minimum(a[:, 1], b[:, 1]) < 31.3 + oy
    )
    a, b = a[region], b[region]
    dx, dy = (b - a).T
    roof = (dx < 0) & (abs(dy + 0.98 * dx) < 0.015 * abs(dx))
    roof &= abs(a @ [0.98, 1] - 38.3) < 2
    cut = (
        ~roof
        & (np.maximum(a[:, 1], b[:, 1]) > 25 + oy)
        & (np.minimum(a[:, 1], b[:, 1]) < 30 + oy)
    )
    if not roof.any() or not cut.any():
        return None
    length, u, v = nearest_segments(a[roof], b[roof], a[cut], b[cut])
    return length, u * [sign, 1], v * [sign, 1]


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


def layer_webs(shape, p, module):
    """Measure hole-to-boundary and hole-to-hole webs inside each material island."""
    rows, brow, open_widths = [], [], []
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
                mid = (u + v) / 2
                dx, dy = dial_offset(p)
                at_brow = (
                    module
                    and z < p.brow_depth
                    and 7 < abs(mid[0] - dx) < 14
                    and 25 + dy < mid[1] < 30 + dy
                )
                rows.append((length, z, at_brow))
        if module and z < p.brow_depth:
            brow.append((z, [brow_neck(sec, sign, p) for sign in (-1, 1)]))
    return rows, brow, missing, lost_area, min(open_widths)


def inspect(rep, shape, p, module):
    label = "モジュール" if module else "押さえ"
    rows, brow, missing, area, (neck, neck_z) = layer_webs(shape, p, module)
    webs = [entry for entry in rows if not entry[2]]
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
        width, z, _ = min(webs)
        rep.add(
            f"- {label}の穴と外周・穴同士の最短距離 {width:.3f} mm（z={z:.1f} mm、上端帯は別測定）。"
        )
        rep.expect(
            width >= 0.80 - 1e-4, f"{label}の穴間・穴外周のくびれ {width:.3f} mm"
        )
    else:
        rep.add(f"- {label}の各断面に閉じた穴はなく、全輪郭を開閉差で検査した。")
    if not module:
        return
    complete = len(brow) == round(p.brow_depth / p.layer) and all(
        all(n is not None for n in ns) for _, ns in brow
    )
    rep.expect(complete, "上端帯の左右が全層で開口と外周につながる")
    if not complete:
        measured = [(n[0], z) for z, ns in brow for n in ns if n is not None]
        if measured:
            width, z = min(measured)
            rep.add(f"- 現存層の最小くびれ {width:.3f} mm（z={z:.1f} mm）。")
            rep.expect(width >= 0.70, "開口上角のくびれ不足")
        return
    widths = np.array([min(n[0] for n in ns) for _, ns in brow])
    height = np.array([z for z, _ in brow])
    weakest = widths.argmin()
    rep.expect(widths.min() >= 0.70, f"ベゼル上角の最小くびれ {widths.min():.3f} mm")
    # Credit at most two 0.375 mm roads per joint, share the centred load equally
    # between both joints, and apply a 1.5 notch factor. Take the shortest root
    # lever datum across both joints and all layers for both applied loads.
    roads = np.minimum(widths, 0.75)
    neutral = np.average(height, weights=roads)
    inertia = np.sum(roads * p.layer * ((height - neutral) ** 2 + p.layer**2 / 12))
    modulus = inertia / max(neutral, p.brow_depth - neutral)
    root = min(min(n[1][1], n[2][1]) for _, ns in brow for n in ns)
    cap = shape.slice(p.layer / 2) ^ geom.rect(0, (root + 40) / 2, 60, 40 - root)
    upper = max(poly[:, 1].max() for poly in cap.to_polygons())
    # Polygon centroid with signed contributions from holes.
    ay = area_sum = 0.0
    for poly in cap.to_polygons():
        nxt = np.roll(poly, -1, axis=0)
        cross = poly[:, 0] * nxt[:, 1] - nxt[:, 0] * poly[:, 1]
        ay += ((poly[:, 1] + nxt[:, 1]) * cross).sum()
        area_sum += cross.sum()
    centre = ay / (3 * area_sum)
    stresses = [
        1.5 * f * (y - root) / (2 * modulus) for f, y in ((5, centre), (2, upper))
    ]
    rep.add(
        f"- ベゼル上端帯は裏リブを含む {len(brow)} 層。最薄 {widths.min():.3f} mm（z={height[weakest]:.1f} mm）、断面係数 {modulus:.3f} mm³。左右均等、片側の有効幅は最大0.75 mm、切欠き係数1.5で、図心5 N／上端2 Nの曲げ応力 {stresses[0]:.2f}／{stresses[1]:.2f} MPa。仮定強度50 MPaに対する安全率 {50 / max(stresses):.2f}。"
    )
    rep.expect(max(stresses) <= 50 / 3, "ベゼル帯の曲げ安全率3以上")
