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
    parallel = (normal @ normal.T < -.9999) & (lengths[:, None] > .05) & (lengths > .05)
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
        # A short rectangular rib can return to its root before the
        # arclength threshold. Opposed parallel flanks cannot be a mitre.
        valid |= parallel & (into > .9999 * gap) & (back > .9999 * gap) & (gap > 1e-6)
        if np.any(valid):
            result = min(result, gap[valid].min())
    return result


def mitre_limit(p, z, u, v):
    """Only the diagonal joining the lower switch entrance gets a tapered limit."""
    from .left_corner import clicks

    key = clicks(p)[1]
    depth = z - p.corner_sink
    if not 0 < depth < .4:
        return .80
    half = p.hole / 2 + .56 * (1 - depth / .6)
    corner = [key.u + half, key.v - half]
    a, b = sorted((u, v), key=lambda pt: pt[0])
    if np.linalg.norm(a - corner) < .001 and abs(sum(b - a)) < .001:
        return .26 if depth < .2 else .55
    return .80


def layer_webs(shape, p, module=False):
    """Measure hole-to-boundary and hole-to-hole webs inside each material island."""
    rows, open_widths = [], []
    lost_area = missing = 0
    for z in np.arange(p.layer / 2, shape.bounding_box()[5], p.layer):
        sec = shape.slice(z)
        # The module has 0.80 mm webs at the voice shoulder and router
        # fillets. Apply the same opening everywhere, including every tip.
        radius = .40 if module else .42
        opened = geom.grow(geom.grow(sec, -radius), radius)
        removed = (sec - opened).simplify(0.002)
        removed = removed.decompose()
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
                limit = mitre_limit(p, z, u, v) if module else .80
                rows.append((length, z, limit))
    return rows, missing, lost_area, min(open_widths)


def inspect(rep, shape, p, module):
    label = "モジュール" if module else "押さえ"
    webs, missing, area, (neck, neck_z) = layer_webs(shape, p, module)
    gauge = .80 if module else .84
    rep.expect(missing == 0 and area <= 0.05, f"{label}の全層に幅{gauge:.2f} mm未満の細片")
    rep.add(f"- {label}全層で{gauge:.2f} mm開閉差は最大 {area:.3f} mm²、消失した独立片 {missing} 個。")
    rep.add(
        f"- {label}の同じ輪郭で向かい合う縁の最小くびれ {neck:.3f} mm（z={neck_z:.1f} mm）。"
    )
    rep.expect(
        neck >= 0.80 - 1e-4,
        f"{label}の開いた切欠き間の幅 {neck:.3f} mm",
    )
    for width, z, limit in webs:
        rep.expect(width >= limit - 1e-4, f"{label}の穴間・穴外周のくびれ {width:.3f} mm（z={z:.1f} mm）")
        if limit < .80:
            rep.add(f"- クリック窓の面取りを閉じる層（z={z:.1f} mm）の最短距離 {width:.3f} mm。")
    if module:
        tapers = [z for _, z, limit in webs if limit < .80]
        rep.expect(len(tapers) == 2 and np.allclose(tapers, p.corner_sink + np.array([.1, .3])),
                   "クリック窓の面取りを閉じる2層が欠けている")
    straight = [(w, z) for w, z, limit in webs if limit == .80]
    if straight:
        width, z = min(straight)
        rep.add(f"- {label}の通常部の穴と外周・穴同士の最短距離 {width:.3f} mm（z={z:.1f} mm）。")
    elif not webs:
        rep.add(f"- {label}の各断面に閉じた穴はなく、全輪郭を開閉差で検査した。")
