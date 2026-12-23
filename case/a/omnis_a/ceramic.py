"""Open-backed snap seats. Local +Y points out of the bowl, +Z away from the bed."""

import numpy as np
from . import geom as g
from .params import SEAT_R

LENGTH = 7.7
V_ANGLE = np.radians(30)
CLIP_ANGLE = np.radians(20)
THROAT = 1.42
CREST = 0.40
HALF = 3.68


def frame(center, direction):
    y = g.unit([*direction[:2], 0])
    z = np.array([0., 0., 1.])
    return np.column_stack([np.cross(y, z), y, z]), center + 29 * direction


def shift(z, direction):
    return max(-z - .65, 0) * (.245 if abs(direction[0]) > .1 else .035)


def socket(cup, center, direction, throat=THROAT):
    """Rigid V + horizontal floor locate the ball independently of spring travel."""
    rot, origin = frame(center, direction)
    outer = np.linalg.norm(origin[:2])
    side = abs(direction[0]) > 0.1
    # Follow the bowl on the way down so that the shank clears the large ball.

    def offset(z):
        return shift(z, direction)

    def band(a, b, y, end, low, high):
        def section(z):
            return g.rect((a + b) / 2, (y + end) / 2 + offset(z), b - a, end - y)
        return g.loft(section(low), low, section(high), high)

    def finger(z, normal):
        # The sloped cheek directs the reaction into the V. A reverse taper
        # above the equator biases the ball down against the floor.
        def inner(y):
            return (normal + y * np.sin(CLIP_ANGLE)) / np.cos(CLIP_ANGLE)
        return g.section([(inner(-.84), -.84), (2.92, -.84),
                          (2.92, .34), (inner(.34), .34)]).translate((0, offset(z)))

    path = [(-LENGTH - .1, 1.55), (-.65, 1.55), (-.12, 1.55),
            (CREST, throat), (1.12, 1.72)]
    leaf = g.union_all(g.loft(finger(a, u), a, finger(b, v), b)
                       for (a, u), (b, v) in zip(path, path[1:]))
    w = 5.2
    top = (26.375 if side else 20.6) - origin[2]
    # Grow from solid layers behind the front flange, within the rear cavity.
    def pad(r0, r1):
        return g.rect(0, (r0 + r1) / 2 - outer, 2 * w, r1 - r0)
    low = (10.0 if side else 5.5) - origin[2]
    full = -LENGTH - .2 if side else -5.8
    # A thicker central back widens the Arachne roads into the bearing seat.
    back = outer + (3.95 if side else 2.868)
    footprint = pad(28.1, back)
    boss = g.loft(pad(28.1, 30.5 if side else 29.2), low, footprint, full)
    boss += g.prism(footprint, full, top)
    # Slots are through-open towards both the bowl and the loading face.
    slot = band(-HALF, HALF, -10, .95, -LENGTH, -.65)
    slot += g.box(-HALF, HALF, -10, .95, -.65, 15)
    slot += g.box(-HALF, HALF, -10, 8, top, 15)
    # Flatten the inside corners of the split above the clips.
    end = (27.1 if side else 27.6) - outer
    slot += g.loft(g.rect(0, end - 3, 7.35, 6), .7, g.rect(0, end - 3, 8.7, 6), 1.8)
    slot += g.box(-4.35, 4.35, end - 6, end, 1.8, 15)
    apex = SEAT_R / np.cos(V_ANGLE)
    stop = g.section([(0, apex), (-4, apex - 4 * np.tan(V_ANGLE)),
                      (-4, -3), (4, -3), (4, apex - 4 * np.tan(V_ANGLE))])
    slot += g.prism(stop, -SEAT_R, 15)
    floor = band(-.77, .77, -.51, 1.2, -LENGTH - .1, -SEAT_R)
    return ((cup + g.move(boss, rot, origin)) - g.move(slot, rot, origin)
            + g.move(leaf + leaf.mirror((1, 0, 0)) + floor, rot, origin))


def coupon():
    """Three central sockets at production layer phase, loose to tight from the clipped corner."""
    from .bezel import C, SEATS

    base = g.box(-18, 18, -32.4, -26.3, 6.8, 8.4)
    base -= g.box(-2, 2, -2, 2, 6, 9).rotate((0, 0, 45)).translate((-18, -26.3, 0))
    blank = g.box(-5.2, 5.2, -31.8, -27.9, 6.8, 17.8)
    for x, bias in [(-12, .03), (0, 0), (12, -.03)]:
        piece = socket(blank, C, SEATS[0], THROAT + bias)
        piece ^= g.box(-6, 6, -33, -26, 6.8, 17.8)
        base += piece.translate((x, 0, 0))
    return g.weld(base.translate((0, 29, -6.8)))
