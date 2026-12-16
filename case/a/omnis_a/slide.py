"""Bottom access in holder coordinates. Y points to the positive contact.
Keep the old assembly datum to avoid moving even one silver part.
"""

from manifold3d import Manifold

from . import geom as g

FOOT_GRAMS = {"left": 59.90, "right": 78.35}
DROP = 3.8
STROKE = 4.0
SEAT = 4.6
RAILS = (-24.6, 16.6)
PINS = (-15.3, 13.0)
GRIP = (-12, -9, -6, -3, 0, 3)
FACE = 1.1  # pressed into the track
REST = 0.6  # gravity seat


def pair(m):
    return m + m.mirror((1, 0, 0))


def ramp(points, a, b):
    """XZ section between two Y stations."""
    return g.prism(g.section(points), -b, -a).rotate((90, 0, 0))


def land(x0, x1, y0, y1, top, edge=0.3):
    def outline(d):
        return g.rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 - 2 * d, y1 - y0 - 2 * d)

    return g.loft(outline(edge), 0, outline(0), edge) + g.prism(outline(0), edge, top)


def lid():
    slab = land(-10.4, 10.4, -26.4, 27.3, 1.4)
    for v in GRIP:
        slab -= g.box(-5.5, 5.5, v - 0.55, v + 0.55, -1, 0.4)
    # Keep both slots outside the continuous shield. Bridge them at each
    # end below the fixed guard, never over the cell or a contact.
    slab += land(-15.4, 15.4, -25.0, -21.6, 1.4)
    slab += land(-15.4, 15.4, 16.4, 19.6, 1.4)
    arm = land(13.6, 15.4, -23, 14.8, 2.8)
    tooth = land(13.6, 16.55, 13.2, 14.8, 2.8)
    fillet = g.box(12.4, 13.7, -21.8, -20.5, 0.3, 1.4)
    fillet -= Manifold.cylinder(3, 1.2, 1.2, 48).translate((12.4, -20.5, 0))
    slab += pair(arm + tooth + fillet)
    for y in RAILS:
        ear = ramp([(13.6, 0.6), (15.4, 0.6), (16.6, 1.8), (16.6, 2.8), (13.6, 2.8)], y, y + 2.8)
        slab += pair(ear)
    return g.weld(slab)


def pocket():
    # Continuous rim at 2.6 mm. The sliding plate closes its inner edge
    # to a sub-millimetre seam. The upper lip at +Y bridges the nose.
    main = ramp([(-10.8, -1), (10.8, -1), (10.8, 2.6), (8.88, 4.52), (-8.88, 4.52), (-10.8, 2.6)], -26.8, 26.8)
    main += g.box(-8.88, 8.88, -26.8, 26.8, 4.5, 4.7)
    main += g.box(-9.8, 9.8, -8.0, -1.0, 1, 9.4)
    main += g.prism(g.rect(0, 2.45, 21.6, 58.5), -1, 2.6)
    main += g.box(-11.2, 11.2, 26.7, 31.7, -1, 2.6)
    main += g.box(-11.55, 11.55, 28.65, 31.7, -1, 2.6)
    end = g.box(10.3, 15.8, -25.4, -17.1, -1, 2.6)
    end += g.box(10.3, 15.8, 16.0, 24, -1, 2.6)
    arm = g.box(12.1, 15.8, -23.4, 19.9, -1, 4.0)
    # Thumb and index finger pinch the recessed sides near the + end.
    arm += g.box(14.0, 19.2, 3.0, 12.4, -1, 4.0)
    arm += g.box(14.2, 17.0, 12.1, 15.2, -1, 4.0)
    for y in RAILS:
        groove = ramp([(12.1, 0), (17.0, 0), (17.0, 4.0), (12.1, 4.0)], y - 0.4, y + STROKE + 3.2)
        for slope in (-0.2, 0.2):
            # z >= x - 14.2 + slope * (Y - centre) - .28
            groove = groove.trim_by_plane((-1, -slope, 1), (-14.48 - slope * (y + 1.4)) / 2.04**0.5)
        arm += groove
        arm += g.box(12.1, 17.0, y + STROKE - 0.4, y + STROKE + 3.2, -1, 4.0)
    # Chamfer edges touching the print bed. Keep the full partition on long spans.
    void = main + pair(end + arm)
    edge = void.slice(0.001)
    for polygon in edge.to_polygons():
        for a, b in zip(polygon, list(polygon[1:]) + [polygon[0]]):
            x0, y0 = map(min, zip(a, b))
            x1, y1 = map(max, zip(a, b))
            if y1 - y0 < 0.001 and x1 - x0 > 0.1:
                y = y0
                void += g.loft(
                    g.rect((x0 + x1) / 2, y, x1 - x0 + 0.40, 0.6),
                    0,
                    g.rect((x0 + x1) / 2, y, x1 - x0, 0.002),
                    0.30,
                )
            if x1 - x0 < 0.001 and y1 - y0 > 0.1:
                # On the thin centre partition keep a full first layer.
                if abs(x0) < 12.2 and abs(x0) > 10.6 and y1 - y0 > 20:
                    continue
                void += g.loft(
                    g.rect(x0, (y0 + y1) / 2, 0.60, y1 - y0 + 0.4),
                    0,
                    g.rect(x0, (y0 + y1) / 2, 0.002, y1 - y0),
                    0.30,
                )
    return void


def poles():
    minus = g.box(-2.4, 2.4, -29.9, -28.7, -1, 0.6)
    plus = g.box(-2.4, 2.4, 33.6, 34.8, -1, 0.6) + g.box(-0.6, 0.6, 32.1, 36.3, -1, 0.6)
    return minus + plus


def cutout(p):
    w, length = p.aa_size
    body = g.prism(g.rect(0, 0, w + 2 * p.aa_play, length + 2 * p.aa_play), SEAT, 40)
    # A separately printed sill under the holder closes the 21.6 mm
    # span without bridging it. Both ends sit on the same two ledges.
    sill = g.box(-12.8, 12.8, 26.7, 29.8, 2.6, 40)
    back = ramp([(29.78, 2.5), (31.7, 2.5), (31.7, 2.6), (29.78, 4.52)], -10.8, 10.8).rotate((0, 0, 90))
    return body + pocket() + poles() + sill + back


def sill():
    bar = land(-12.6, 12.6, -1.25, 1.53, 2.0, 0.2)
    return bar + pair(g.box(5.6, 8.3, 0.73, 1.53, 1.9, 8.4))


def threshold(p):
    return sill().translate((p.aa_xy[0], p.aa_xy[1] + 28.15, p.aa_floor - 2.0))


def coupon(p):
    window = cutout(p)
    frame = g.grow(window.slice(0.01), 1.6)
    frame += g.rect(0, 1.0, 25.0, 64.0)
    frame += g.rect(0, 28, 29.0, 7.2)
    for y in RAILS:
        frame += g.rect(0, y + 3.4, 37.2, 11.2)
    return g.weld(g.prism(frame, 0, 5.6) - window)


def keeper():
    # Place on the back of the box and push toward +X. Only the side
    # wedges presses into the socket, leaving a handle for withdrawal.
    profile = g.section(
        [
            (6.9, -5.8),
            (8.3, -5.8),
            (8.9, -6.04),
            (9.22, -6.04),
            (9.68, -5.8),
            (9.68, 5.8),
            (9.22, 6.04),
            (8.9, 6.04),
            (8.3, 5.8),
            (6.9, 5.8),
        ]
    )
    bevel = ramp([(2, 0), (9.7, 0), (9.7, 3.38), (9.48, 3.6), (2, 3.6)], -7, 7)
    slot = g.box(8.5, 10, -1, 1, -1, 4)
    return (g.prism(profile, 0, 3.6) ^ bevel) - slot


def pin(p, v):
    return keeper().translate((p.aa_xy[0], p.aa_xy[1] + v, p.aa_floor + p.aa_height))


def anchors(p, m):
    top = p.aa_floor + p.aa_height
    x, y = p.aa_xy
    for v in PINS:
        m += g.box(x + 8.88, x + 10.62, y + v - 7.1, y + v + 7.1, 3, top + 5.6)
        for a, b in ((-6, -0.8), (0.8, 6)):
            socket = ramp([(8.7, -0.001), (9.76, -0.001), (9.76, 3.4), (9.56, 3.6), (8.7, 3.6)], a, b)
            m -= socket.translate((x, y + v, top))
    return m


def mounted(p, gauge):
    return gauge.mirror((0, 0, 1)).translate((*p.aa_xy, p.aa_floor + p.aa_height))


def base(p, lay, m):
    from . import shell, fasteners as b

    x, y = p.aa_xy
    # Retain the head seats and the original M2x6 screws. Only lengthen
    # the driver wells, not the grip or the blind insert holes.
    outline = shell.foot_outline(p, lay)
    m += g.prism(outline, -DROP, 0.2)
    m -= b.repeated(b.shaft(p.m2_head_d, -DROP - 1, 1.0), p.base_screws)
    m -= shell.pad_pockets(p, lay).translate((0, 0, -DROP))
    m = anchors(p, m)
    return g.weld(m - cutout(p).translate((x, y, -DROP)))


def datum(layers, name):
    if name.endswith("_foot"):
        return {round(z - DROP, 3): lines for z, lines in layers.items()}
    return layers


def cell(p, d, length):
    return (
        Manifold.cylinder(length, d / 2, d / 2, 96, True)
        .rotate((90, 0, 0))
        .translate((*p.aa_xy, p.aa_floor + p.aa_height - 1.2 - d / 2))
    )


def cell_path(p, d, length):
    x, y = p.aa_xy
    m = cell(p, d, length)
    fingers = pair(g.box(7.25, 9.5, -7.5, -1.5, -24, 9.1)).translate((x, y, -DROP))
    return Manifold.batch_hull([m, m.translate((0, 0, -26))]) + fingers
