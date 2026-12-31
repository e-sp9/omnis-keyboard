"""Bowl-loaded sockets. +Y points towards the back of a seat, +Z away from the bed."""

import numpy as np
from . import geom as g
from .params import SEAT_R

LENGTH = 9.7
THROAT = 1.335
HALF = 4.08
STOP_Z = 1.1
STOP_R = np.sqrt(SEAT_R**2 - STOP_Z**2)
SINE = .521
COSINE = np.sqrt(1 - SINE**2)


def frame(center, direction):
    y = g.unit([*direction[:2], 0])
    z = np.array([0., 0., 1.])
    return np.column_stack([np.cross(y, z), y, z]), center + 29 * direction


def shift(z, direction):
    return min(7., max(-z - .65, 0)) * (.238 if abs(direction[0]) > .1 else .035)


def outer_edge(z):
    # Widen the narrow neck above the shank without moving the throat.
    return 2.54 - .092 * z + .06 * np.clip((z + 3.05) / 1.4, 0, 1)


def socket(cup, center, direction, bias=0.):
    rot, origin = frame(center, direction)
    outer = np.linalg.norm(origin[:2])
    side = abs(direction[0]) > 0.1

    def loft(section, stations):
        return g.union_all(g.loft(section(a), a, section(b), b)
                           for a, b in zip(stations, stations[1:]))

    # Stand two springs on separate feet. Leave the lower web thick at the root.
    def depth(z):
        return .31 + .76 * np.clip((-z - 1.65) / 2., 0, 1) + shift(z, direction)

    def finger(z):
        y = shift(z, direction) - .91
        back = depth(z) - .44
        edge = outer_edge(z)
        throat = THROAT + bias * np.clip(z + 1.65, 0, 1)
        return g.section([(throat + .23, y), (edge, y), (edge, back),
                          (throat + .065, back), (throat, back - .19), (throat, y + .40)])

    stations = [-LENGTH, -7.65, -3.65, -3.05, -1.65, -.65, .9]
    leaf = loft(finger, stations)
    w = 5.2
    top = (26.375 if side else 20.6) - origin[2]

    def pad(r0, r1):
        return g.rect(0, (r0 + r1) / 2 - outer, 2 * w, r1 - r0)
    low = (8.5 if side else 3.8) - origin[2]
    full = (12.2 if side else 7.0) - origin[2]
    back = outer + (3.95 if side else 2.868)
    footprint = pad(28.1, back)
    boss = g.loft(pad(28.1, 30.5 if side else 30.15), low, footprint, full)
    boss += g.prism(footprint, full, top)

    def opening(z):
        return g.rect(0, depth(z) - 5, 2 * HALF, 10)
    slot = loft(opening, stations + [15.])
    slot += g.box(-HALF, HALF, -10, 8, top, 15)
    end = (27.1 if side else 27.6) - outer
    slot += g.loft(g.rect(0, end - 3, 2 * HALF - .01, 6), .7, g.rect(0, end - 3, 8.7, 6), 1.8)
    slot += g.box(-4.35, 4.35, end - 6, end, 1.8, 15)

    # Both horizontal cuts are tangent to the ball at STOP_Z, where a
    # ramp meets a vertical land. The preceding layer must clear the
    # wider circle at z=.9, including the whole height of its bead.
    def wedge(z):
        r = STOP_R + np.interp(z, [.3, .8, 1., STOP_Z], [.55, .33, .185, 0.])

        def x(y):
            return (r - y * SINE) / COSINE
        return g.section([(-x(-1), -1), (x(-1), -1), (x(1.8), 1.8), (-x(1.8), 1.8)])

    slot += loft(wedge, [-SEAT_R, .3, .8, 1., STOP_Z, 15.])
    slot += g.box(-.4, .4, 0, 1.8, .5, 15)

    def web(z):
        return g.rect(0, .42 + shift(z, direction), 1.58, 1.62)
    floor = loft(web, [-LENGTH - .05, -7.65, -SEAT_R])
    return ((cup + g.move(boss, rot, origin)) - g.move(slot, rot, origin)
            + g.move(leaf + leaf.mirror((1, 0, 0)) + floor, rot, origin))


def coupon():
    """Three central sockets at production layer phase, loose to tight from the clipped corner."""
    from .bezel import C, SEATS

    base = g.box(-18, 18, -32.4, -26.3, 4.8, 6.4)
    base -= g.box(-2, 2, -2, 2, 4, 7).rotate((0, 0, 45)).translate((-18, -26.3, 0))
    blank = g.box(-5.2, 5.2, -31.8, -27.9, 4.8, 18.4)
    for x, bias in [(-12, .05), (0, 0), (12, -.05)]:
        piece = socket(blank, C, SEATS[0], bias)
        piece ^= g.box(-6, 6, -33, -26, 4.8, 18.4)
        base += piece.translate((x, 0, 0))
    return g.weld(base.translate((0, 29, -4.8)))
