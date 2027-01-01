"""Read the power marks in PCB coordinates, with +X pointing away from USB."""

import numpy as np
import shapely as sh

from . import geom, rear, rear_roads


def require(ok, message):
    if not ok:
        raise ValueError("Power indicator: " + message)


def polygon(section):
    out = sh.Polygon()
    for ring in section.to_polygons():
        out = out.symmetric_difference(sh.Polygon(ring))
    return out


def contours(gaps, p, *, bed, sliced):
    # Measure inter-road pores separately from the three intentional grooves.
    parts = sorted(sh.get_parts(gaps), key=lambda q: -q.area)
    count = 3 if bed else 2
    pore = max((q.area for q in parts[count:]), default=0.)
    require(pore < (.10 if sliced else .0005), f"extra gap {pore:.4f} mm²")
    marks = sorted(parts[:count], key=lambda q: q.bounds[0])
    require([len(q.interiors) for q in marks] == [1] + [0] * (count - 1), "missing O counter or contour")
    island = (sh.Polygon(marks[0].interiors[0]) - gaps).area
    require(island >= (2.2 if bed else 1.0), f"O island {island:.3f} mm²")
    if bed:
        targets = [q.buffer(-.06) for q in rear.legend()]  # midpoint of 45° taper
        arrow = marks[2]
        x0, _, x1, _ = arrow.bounds
        require(arrow.centroid.x < x0 + .4 * (x1 - x0) and x0 > 0, "arrow must point to +X")
    else:
        targets = sorted(sh.get_parts(polygon(rear.signs(p))), key=lambda q: q.bounds[0])
        require(marks[0].bounds[2] < p.switch_x < marks[1].bounds[0], "reversed I/O")
    overlap = min((a & b).area / (a | b).area for a, b in zip(marks, targets, strict=True))
    require(overlap > (.92 if sliced else .98), f"contour overlap {overlap:.4f}")
    return dict(island_mm2=island, overlap=overlap, largest_pore_mm2=pore)


def geometry(body, part, p):
    """Require intact stock behind both marks, including the spaces between strokes."""
    x, y = rear.legend_center(p, part)
    local = body.translate(tuple(-v for v in rear.origin(p, part)))
    wall = geom.box(9, 15.7, .60, 2.40, -1.8, .88) - local
    floor = geom.box(x-5.2, x+5.2, y-1.7, y+1.7, 0, 1.58) - body
    require(not wall.is_empty() and abs(wall.bounding_box()[1] - 1.98) < 1e-5, "rear depth or backing")
    require(not floor.is_empty() and abs(floor.bounding_box()[5] - .20) < 1e-5, "bed depth or backing")
    expected = rear.along_y(rear.signs(p), 1.98, 2.4)
    require(abs((wall - expected).volume()) + abs((expected - wall).volume()) < .0005, "rear profile")
    top = contours(geom.planar_slice(wall.rotate((-90, 0, 0)), -2.2), p, bed=False, sliced=False)
    bottom = contours(geom.planar_slice(floor.translate((-x, -y, 0)), .1), p, bed=True, sliced=False)
    return top, bottom


def shoulder(section):
    # Sample both shoulders beyond the finger recess, in assembly coordinates.
    tips = [(section ^ geom.rect(x, 1.95, .08, 1.1)).bounds()[3] for x in (-.48, .48)]
    require(np.allclose(tips, [1.83, 2.25], atol=.025), f"shoulders OFF/ON {tips}")


def no_seam(roads, center, bounds):
    x0, y0, x1, y1 = bounds
    prev = None
    for a, b, width, kind in roads:
        wall = kind in ("Outer wall", "Overhang wall")
        if wall and not np.array_equal(prev, a):
            x, y = a - center
            r = width / 2
            require(not (x0-r < x < x1+r and y0-r < y < y1+r), f"outer seam at {x:.3f},{y:.3f}")
        prev = b if wall else None


def roads(layers, part, p):
    if part == "rear_switch_slider":
        for z in (2.4, 2.6, 2.8, 3., 3.2, 3.4, 3.6):
            paths = layers.get(z, ())
            no_seam(paths, np.zeros(2), (-1, -2.25, 1, -1.83))
            if z >= 2.8:
                shoulder(rear_roads.ink(paths, np.zeros(2), (-2, -3, 2, -1)).mirror((0, 1)))
        return {}
    ox, oy, oz = rear.origin(p, part)
    x, y = rear.legend_center(p, part)
    require(bool(layers.get(.2)), "first layer missing")
    no_seam(layers[.2], (x, y), (-5.1, -1.7, 5.1, 1.7))
    ink = rear_roads.ink(layers[.2], np.array([x, y]), (x-7, y-3, x+7, y+3))
    floor = contours(sh.box(-6.1, -2.325, 6.1, 2.325) - polygon(ink), p, bed=True, sliced=True)
    # At 0.175 mm inside the face the bead edges describe each horizontal
    # row of the sign. Check the I floor independently on all thirteen rows.
    strips = []
    for i in range(13):
        bottom = round(-1.76 + .2 * i, 2)
        paths = layers.get(round(oz + bottom + .2, 3), ())
        no_seam(paths, (ox, oy), (9.2, 1.98, 15.46, 2.4))
        ink = polygon(rear_roads.ink(paths, np.array([ox, oy]), (ox+8, oy+1, ox+17, oy+3)))
        stroke = sh.LineString([(15, 1.5), (15, 2.4)]) & ink
        require(abs(stroke.bounds[3] - 1.971) < .03, "I depth")
        gaps = sh.LineString([(8.8, 2.225), (16, 2.225)]) - ink
        strips.extend(sh.box(q.bounds[0], bottom, q.bounds[2], round(bottom + .2, 2))
                      for q in sh.get_parts(gaps) if q.length > 0)
    wall = contours(sh.union_all(strips), p, bed=False, sliced=True)
    return dict(bed_mark=floor, rear_mark=wall)
