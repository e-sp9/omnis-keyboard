"""Read the deposited roads of one cap (print frame, mm) and measure what the prototype needs.

layers: {z: [(a, b, width, feature, feed)]} as returned by slicer.roads for one object.
Beads are round-capped strips of the road width (shapely buffers), unioned per layer.
"""

from __future__ import annotations

import math
from collections import Counter

import numpy as np
import shapely
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

import common  # noqa: F401
from omnis_a import rear_roads

BODY = ("Skirt", "Brim")


def bead(a, b, w):
    a, b = tuple(map(float, a)), tuple(map(float, b))
    if a == b:
        return Point(a).buffer(w / 2, quad_segs=6)
    return LineString([a, b]).buffer(w / 2, quad_segs=6)


def ink(roads, window=None, features=None):
    geoms = []
    for a, b, w, kind, *_ in roads:
        if features is not None and kind not in features:
            continue
        if window is not None:
            x0, y0, x1, y1 = window
            if max(a[0], b[0]) < x0 - w or min(a[0], b[0]) > x1 + w or max(a[1], b[1]) < y0 - w or min(a[1], b[1]) > y1 + w:
                continue
        geoms.append(bead(a, b, w))
    if not geoms:
        return Polygon()
    u = unary_union(geoms)
    return u if window is None else u.intersection(box(*window))


def levels(layers) -> list[float]:
    return sorted(layers)


def layer_heights(layers) -> dict[float, float]:
    zs = levels(layers)
    return {z: (z - (zs[i - 1] if i else 0.0)) for i, z in enumerate(zs)}


def features(layers) -> dict[str, float]:
    out = Counter()
    for roads in layers.values():
        for a, b, w, kind, *_ in roads:
            out[kind] += float(np.linalg.norm(np.asarray(b) - np.asarray(a)))
    return dict(out)


def floating(layers) -> list:
    """Islands that do not touch the layer below (rear_roads.floating_islands, whole components)."""
    lines = {z: [(np.asarray(a), np.asarray(b), w, kind) for a, b, w, kind, *_ in roads]
             for z, roads in layers.items()}
    return rear_roads.floating_islands(lines, None)


# ---- cross socket ------------------------------------------------------------------------------------

def socket(layers, axis, z_lo: float, z_hi: float, slot=(4.15, 1.32), post_d=5.2, line=None) -> dict:
    """Clear cross hole and post wall per layer, from the beads (not the STL).

    With ``line`` = ((x1, y1, z1), (x2, y2, z2)) the stem axis may lean (tilted caps printed top-down): each
    layer is measured around its own axis point, and the clear tunnel that a straight cross can pass is the
    intersection of the fully open layers shifted back onto the axis."""
    cx0, cy0 = axis
    a_len, a_w = slot
    rows = []
    shapes = []
    for z in levels(layers):
        if not (z_lo + 1e-6 < z <= z_hi + 1e-6):
            continue
        if line is None:
            cx, cy = cx0, cy0
        else:
            (x1, y1, z1), (x2, y2, z2) = line
            zm = z - layer_heights(layers)[z] / 2
            t = (zm - z1) / (z2 - z1)
            cx, cy = x1 + t * (x2 - x1), y1 + t * (y2 - y1)
        win = (cx - post_d / 2 - 1.0, cy - post_d / 2 - 1.0, cx + post_d / 2 + 1.0, cy + post_d / 2 + 1.0)
        u = ink(layers[z], win)
        polys = list(u.geoms) if hasattr(u, "geoms") else [u]
        ring = None
        for p in polys:
            if p.is_empty:
                continue
            for hole in p.interiors:
                hp = Polygon(hole)
                if hp.contains(Point(cx, cy)):
                    ring, cross = p, hp
        if ring is None:
            rows.append(dict(z=z, closed=False))
            continue
        # arm widths at +-1.4 from the axis, arm lengths through the axis
        def extent(line):
            seg = cross.intersection(line)
            if seg.is_empty:
                return 0.0
            xs = np.asarray(seg.bounds)
            return float(max(xs[2] - xs[0], xs[3] - xs[1]))
        widths = []
        for d in (-1.4, 1.4):
            widths.append(extent(LineString([(cx + d, cy - 2), (cx + d, cy + 2)])))
            widths.append(extent(LineString([(cx - 2, cy + d), (cx + 2, cy + d)])))
        lx = extent(LineString([(cx - 3, cy), (cx + 3, cy)]))
        ly = extent(LineString([(cx, cy - 3), (cx, cy + 3)]))
        outer = Polygon(ring.exterior)
        # wall: distance from the cross hole to the outside of the post ring (only where the ring stands
        # free inside the cavity; when it is fused to the roof the outside is far away)
        free = outer.area < math.pi * (post_d / 2 + 0.8) ** 2
        wall = float(cross.exterior.distance(outer.exterior)) if free else None
        n_parts = len([p for p in polys if not p.is_empty and p.area > 0.05])
        rows.append(dict(z=z, closed=True, arm_widths=widths, len_x=lx, len_y=ly, free_ring=free, wall=wall,
                         parts=n_parts))
        from shapely import affinity
        shapes.append((z, affinity.translate(cross, -cx, -cy), min(lx, ly)))
    closed = [r for r in rows if r["closed"]]
    out = dict(layers=len(rows), closed_layers=len(closed))
    if closed:
        ws = [w for r in closed for w in r["arm_widths"]]
        out.update(arm_width_min=min(ws), arm_width_max=max(ws), arm_width_mean=float(np.mean(ws)),
                   len_min=min(min(r["len_x"], r["len_y"]) for r in closed),
                   len_max=max(max(r["len_x"], r["len_y"]) for r in closed),
                   wall_min=min((r["wall"] for r in closed if r["wall"] is not None), default=None),
                   z_first=closed[0]["z"], z_last=closed[-1]["z"])
        full = [c for _z, c, ln in shapes if ln >= 0.98 * a_len]
        if full:
            tunnel = full[0]
            for c in full[1:]:
                tunnel = tunnel.intersection(c)
            def ext(line):
                seg = tunnel.intersection(line)
                if seg.is_empty:
                    return 0.0
                xs = np.asarray(seg.bounds)
                return float(max(xs[2] - xs[0], xs[3] - xs[1]))
            tw = [ext(LineString([(d, -2), (d, 2)])) for d in (-1.4, 1.4)] + \
                 [ext(LineString([(-2, d), (2, d)])) for d in (-1.4, 1.4)]
            out.update(full_layers=len(full), tunnel_width_min=min(tw), tunnel_width_max=max(tw),
                       tunnel_len_x=ext(LineString([(-3, 0), (3, 0)])), tunnel_len_y=ext(LineString([(0, -3), (0, 3)])))
    out["rows"] = rows
    return out


# ---- homing ------------------------------------------------------------------------------------------

def bump(layers, centre, z_surface: float, footprint: Polygon) -> dict:
    """Layers that print a raised bar or dot above the top surface, and their size."""
    area = footprint.buffer(0.3)
    win = area.bounds
    rows = []
    for z in levels(layers):
        if z <= z_surface + 0.03:
            continue
        u = ink(layers[z], win).intersection(area)
        if u.is_empty or u.area < 0.02:
            continue
        x0, y0, x1, y1 = u.bounds
        parts = len(u.geoms) if hasattr(u, "geoms") else 1
        rows.append(dict(z=z, size_x=x1 - x0, size_y=y1 - y0, area=u.area, parts=parts))
    out = dict(layers=len(rows), rows=rows)
    if rows:
        out.update(height=rows[-1]["z"] - z_surface, base_x=rows[0]["size_x"], base_y=rows[0]["size_y"],
                   top_x=rows[-1]["size_x"], top_y=rows[-1]["size_y"], continuous=all(r["parts"] == 1 for r in rows))
    return out


def dimple(layers, centre, d: float, z_from: float, z_to: float) -> dict:
    """Empty disc in the layers between z_from and z_to (print frame) around centre."""
    cx, cy = centre
    win = (cx - d, cy - d, cx + d, cy + d)
    disc = Point(cx, cy).buffer(d / 2 + 0.4)
    rows = []
    for z in levels(layers):
        if not (z_from - 1e-6 <= z <= z_to + 1e-6):
            continue
        u = ink(layers[z], win)
        empty = disc.difference(u)
        holes = [g for g in (empty.geoms if hasattr(empty, "geoms") else [empty])
                 if not g.is_empty and g.distance(Point(cx, cy)) < 0.3]
        if holes:
            h = max(holes, key=lambda g: g.area)
            # exclude the ring outside the design disc (disc is 0.4 larger)
            h = h.intersection(Point(cx, cy).buffer(d / 2 + 0.2))
            rows.append(dict(z=z, hole_d=2 * math.sqrt(h.area / math.pi), hole_area=h.area))
        else:
            rows.append(dict(z=z, hole_d=0.0, hole_area=0.0))
    open_rows = [r for r in rows if r["hole_d"] > 0.3]
    return dict(rows=rows, open_layers=len(open_rows),
                depth=(max(r["z"] for r in open_rows) - min(r["z"] for r in open_rows) + layer_of(layers, open_rows))
                if open_rows else 0.0,
                d_max=max((r["hole_d"] for r in open_rows), default=0.0),
                d_min=min((r["hole_d"] for r in open_rows), default=0.0))


def layer_of(layers, rows) -> float:
    hs = layer_heights(layers)
    return hs[min(r["z"] for r in rows)]


# ---- engraved ID -------------------------------------------------------------------------------------

def engraving(layers, glyph_boxes_print: list[Polygon], z: float) -> dict:
    """Share of every glyph segment left without ink in the engraved layer, and the ink right around it."""
    if z not in layers:
        z = min(layers, key=lambda q: abs(q - z))
    allg = unary_union(glyph_boxes_print)
    x0, y0, x1, y1 = allg.bounds
    u = ink(layers[z], (x0 - 1, y0 - 1, x1 + 1, y1 + 1))
    per = []
    for g in glyph_boxes_print:
        core = g.buffer(-0.1)
        per.append(float(core.difference(u).area / core.area) if core.area > 0 else 0.0)
    ring = allg.buffer(0.8).difference(allg.buffer(0.25))
    around = float(ring.intersection(u).area / ring.area)
    return dict(z=z, empty_min=min(per), empty_mean=float(np.mean(per)), ink_around=around, segments=len(per))


# ---- top surface (dish) --------------------------------------------------------------------------------

def terraces(layers, region: Polygon, kinds=("Top surface", "Ironing")) -> dict:
    """Layers whose top surface shows inside the dish region, with the band widths along x through y = 0."""
    rows = []
    for z in levels(layers):
        u = ink(layers[z], region.bounds, features=kinds).intersection(region)
        if u.is_empty or u.area < 0.05:
            continue
        line = u.intersection(LineString([(region.bounds[0], 0.0), (region.bounds[2], 0.0)]))
        spans = []
        for g in (line.geoms if hasattr(line, "geoms") else [line]):
            if not g.is_empty:
                spans.append(g.length)
        rows.append(dict(z=z, area=u.area, band_width_on_axis=float(sum(spans))))
    return dict(rows=rows, count=len(rows))


# ---- outer edge (top-down caps) ------------------------------------------------------------------------

def edge_steps(layers, upto: float) -> dict:
    """Outward step of the outer outline from one layer to the next (overhang per layer) up to z = upto."""
    prev = None
    worst = 0.0
    rows = []
    for z in levels(layers):
        if z > upto + 1e-6:
            break
        u = ink(layers[z])
        outline = Polygon(max((u.geoms if hasattr(u, "geoms") else [u]), key=lambda g: g.area).exterior)
        if prev is not None:
            pts = np.asarray(outline.exterior.coords)
            outside = [Point(p).distance(prev) for p in pts[:: max(1, len(pts) // 400)]]
            step = float(max(outside))
            worst = max(worst, step)
            rows.append(dict(z=z, step=step))
        prev = outline
    return dict(max_step=worst, rows=rows)


def bridges(layers) -> dict:
    out = []
    for z, roads in layers.items():
        for a, b, w, kind, *_ in roads:
            if kind == "Bridge":
                out.append((z, float(np.linalg.norm(np.asarray(b) - np.asarray(a)))))
    if not out:
        return dict(count=0)
    zs = sorted({z for z, _ in out})
    return dict(count=len(out), max_len=max(l for _, l in out), z=zs)
