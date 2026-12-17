from functools import lru_cache
from math import cos, radians, sin

import numpy as np
from manifold3d import Manifold as M
from omnis_a import geom as g

import iris as i
from foundation import AY as Y
from foundation import B

A = 14.68
P = 5.7
Z = 2.86
TIP = 35.65


def yr(l, h, t):
    return sorted([Y + t * l, Y + t * h])


def axle(x, z, r, l, h, t):
    a, b = yr(l, h, t)
    return M.cylinder(b - a, r, r, 72).rotate((-90, 0, 0)).translate((x, a, z))


def band(x, x2, d, z, h):
    return B(x, x2, Y - d, Y + d, z, h)


@lru_cache(None)
def key():
    # lay with outer face on bed. Central window 14.8 by 19
    a = band(9.9, 18.85, 9.5, Z, Z + 1.2) + band(13.7, 18.85, 17.25, Z, Z + 1.2)
    a += band(33.55, TIP, 9.85, Z, Z + 1.2)
    for t in [-1, 1]:
        a += B(17, TIP, *yr(9.5, 10.48, t), Z, Z + 0.6)
        a += B(17, 30.95, *yr(10, 14.1, t), Z, Z + 0.6)
        for l, h, d in [
            (18.5, 22.35, 0.6),
            (18.5, 21.6, 0.8),
            (18.5, 20.55, 1.2),
            (26.55, 30.95, 0.6),
            (27.3, 30.95, 0.8),
            (28.35, 30.95, 1.2),
        ]:
            a += B(l, h, *yr(9.5, 14.1, t), Z, Z + d)
        a += B(28.35, 34.6, *yr(9.5, 10.48, t), Z, Z + 1.2)
        a += B(13.73, 15.63, *yr(10.25, 11.85, t), Z, P)
        a += axle(A, P, 0.95, 10.25, 11.85, t)
        a -= B(15.48, 17.78, *yr(11.98, 16.17, t), 2, 5.5)
        a -= B(14.88, 15.6, *yr(11.98, 16.17, t), 2, 4.2) - axle(14.88, 3.46, 0.60, 11.9, 16.2, t)
    return g.weld(a)


@lru_cache(None)
def station(side):
    st, fr, tr, d, r = i.original(side)
    # broad open saddles, no enclosed pin joint
    for t in [-1, 1]:
        st -= B(11.55, 18, *yr(10.05, 17.55, t), 2, 6.01)
        tr += B(13.6, 16.62, *yr(10.26, 11.91, t), 6, 10.55)
        tr -= axle(A, P - 0.16, 1.115, 10.1, 12.02, t)
    st -= band(31, 36.05, 10.6, 2, 4.06)
    st -= band(31, 32.15, 11.96, 2, 3.7)
    # printed end ledge, step back before the jaw clearance
    st += g.loft(g.rect(36.80, Y, 1.04, 15), 2.40, g.rect(36.50, Y, 1.56, 15), 4.06)
    st += band(35.40, 37.15, 7.5, 4.06, 5.50)
    return g.weld(st), fr, g.weld(tr), d, r


def pose(a, dx=0, dz=0):
    return key().translate((-A, 0, -P)).rotate((0, a, 0)).translate((A + dx, 0, P + dz))


def vec(a, x, z, dx=0, dz=0):
    c = cos(radians(a))
    s = sin(radians(a))
    return np.array([A + dx + (x - A) * c + (z - P) * s, P + dz - (x - A) * s + (z - P) * c])


def finger(x, z, r=7, w=18, y=0):
    return M.sphere(1, 56).scale((r, w * 0.5, r)).translate((x, Y + y, z))


def press(a, r=7, w=18, x=10.3):
    t = radians(a)
    z = P + ((A - x) * sin(t) - (r + P - Z)) / cos(t)
    return finger(x, z, r, w), (x, z), (A - x - (r + P - Z) * sin(t)) / cos(t)
