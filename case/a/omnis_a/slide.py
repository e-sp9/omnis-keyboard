"""Bottom access in holder coordinates. Y points to the positive contact.
Keep the old assembly datum to avoid moving even one silver part.
"""

from manifold3d import Manifold

from . import geom as g

DROP = 11.2
STROKE = 4.0
SEAT = 5.8
RAILS = (-22.0, 18.6)
STAKE_Y = (-18.0, 12.0)
FACE = 1.2  # pressed into the track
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
    # Flat outside down. Separate the flexures from the load-carrying rails.
    slab = land(-11.6, 11.6, -26.4, 22.0, 2.4) + land(-10.0, 10.0, 21.0, 26.4, 1.2)
    for y in (-12.0, -9.0, -6.0, -3.0, 0.0, 3.0):
        slab -= g.box(-5.5, 5.5, y - 0.55, y + 0.55, -1, 0.6)
    # Round the slot roots. The outer arms are pinched before sliding.
    slot = g.box(7.3, 9.7, -16.0, 17.7, -1, 5)
    slot += Manifold.cylinder(6, 1.2, 1.2, 48).translate((8.5, -16.0, -1))
    slot += g.box(8.0, 14.0, 16.7, 17.7, -1, 5)
    slab -= pair(slot)
    arm = g.box(9.7, 11.6, -18.5, 16.7, 0.3, 3.4)
    tooth = land(10.0, 12.8, 14.0, 16.7, 3.4)
    slab += pair(arm + tooth)
    for y in RAILS:
        ear = ramp([(9.6, 0.8), (11.6, 0.8), (13.2, 2.4), (13.2, 3.6), (9.6, 3.6)], y, y + 2.8)
        slab += pair(ear)
    return g.weld(slab)


def pocket():
    # Entrance draft and a 45 degree ceiling. The short end stops under
    # the holder are printed continuously from the two end walls.
    main = ramp(
        [
            (-12.4, -1),
            (12.4, -1),
            (12.4, 0),
            (12.0, 0.4),
            (12.0, 4.6),
            (8.88, 7.72),
            (-8.88, 7.72),
            (-12.0, 4.6),
            (-12.0, 0.4),
            (-12.4, 0),
        ],
        -28,
        32,
    )
    ends = ramp(
        [
            (-27.2, -1),
            (31.2, -1),
            (31.2, 0),
            (30.8, 0.4),
            (30.8, 2.4),
            (26.8, 6.4),
            (26.8, 8.0),
            (-26.8, 8.0),
            (-26.8, 0.4),
            (-27.2, 0),
        ],
        -15,
        15,
    ).rotate((0, 0, 90))
    # Keep the upper pad pocket clear of the entering nose.
    main ^= ends
    main -= pair(g.box(10.6, 14.0, 26.5, 33.0, -2, 9))
    extra = g.box(11, 13.3, 13.6, 17.1, -1, 4.7)
    extra += ramp([(8, 4.6), (13.3, 4.6), (8, 9.9)], 13.6, 17.1)
    # Thumb wells and the deeper cut-outs beside the factory holder notch.
    for y0, y1, w, z in ((0.2, 12.0, 16.4, 3.8), (-13.0, -1.0, 15.6, 9.8)):
        extra += ramp([(8, -1), (w, -1), (w, z), (8, z + w - 8)], y0, y1)
    for y in RAILS:
        # The 2.8 mm ear bears on a ramp. After 4 mm it can leave axially.
        # Shallow V along Y centres each ear by gravity. Both ends bear
        # at REST. A normal push to FACE clears the rise during opening.
        groove = ramp([(9.0, 0), (13.6, 0), (13.6, 4.8), (9.0, 9.4)], y - 0.4, y + STROKE + 3.2)
        for slope in (-0.2, 0.2):
            # z >= x - 10.2 + slope * (Y - centre) - 0.28
            groove = groove.trim_by_plane((-1, -slope, 1), (-10.48 - slope * (y + 1.4)) / 2.04**0.5)
        extra += groove
        extra += ramp(
            [(10, -1), (14, -1), (14, 0), (13.6, 0.4), (13.6, 4.6), (10, 4.6)],
            y + STROKE - 0.4,
            y + STROKE + 3.2,
        )
    return main + pair(extra)


def poles():
    minus = g.box(-2.4, 2.4, -30.5, -29.3, -1, 0.6)
    plus = g.box(-2.4, 2.4, 33.0, 34.2, -1, 0.6) + g.box(-0.6, 0.6, 31.5, 35.7, -1, 0.6)
    return minus + plus


def cutout(p):
    w, length = p.aa_size
    body = g.prism(g.rect(0, 0, w + 2 * p.aa_play, length + 2 * p.aa_play), SEAT, 40)
    return body + pocket() + poles()


def coupon(p):
    window = cutout(p)
    frame = g.grow(window.slice(0.01), 1.6)
    frame += g.rect(0, 1.0, 24.0, 64.0)
    for y in RAILS:
        frame += g.rect(0, y + 3.4, 30.4, 11.2)
    return g.weld(g.prism(frame, 0, 6.8) - window)


def mounted(p, gauge):
    return gauge.mirror((0, 0, 1)).translate((*p.aa_xy, p.aa_floor + p.aa_height))


def base(p, lay, m):
    from . import shell, fasteners as b

    x, y = p.aa_xy
    # Retain the head seats and the original M2x6 screws. Only lengthen
    # the driver wells, not the grip or the blind insert holes.
    outline = shell.foot_outline(p, lay)
    sole = g.grow(outline, 4.0, True)
    m += g.prism(sole, -DROP, -5.0) + g.loft(sole, -5.0, outline, -1.0) + g.prism(outline, -1.0, 0.2)
    m -= b.repeated(b.shaft(p.m2_head_d, -DROP - 1, 1.0), p.base_screws)
    front = y - p.aa_size[1] / 2
    # Space under the inverted tab, and behind the bend at the lower eye.
    tab, reach, height = p.minus_tab
    m -= g.box(
        x - tab / 2 - 0.98,
        x + tab / 2 + 0.98,
        front - reach - 0.90,
        front + 0.95,
        p.aa_floor + p.aa_height - height - 0.4,
        2.0,
    )
    m -= shell.pad_pockets(p, lay).translate((0, 0, -DROP))
    for v in STAKE_Y:
        # Thermally form inward over the empty holder at first assembly.
        tab = g.box(8.88, 10.25, v - 4.0, v + 4.0, 5.0, p.aa_floor + p.aa_height + 5.0)
        m += pair(tab).translate((x, y, 0))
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
    fingers = pair(g.box(7.25, 15.0, -12.5, -1.5, -24, 9.5)).translate((x, y, -DROP))
    return Manifold.batch_hull([m, m.translate((0, 0, -26))]) + fingers
