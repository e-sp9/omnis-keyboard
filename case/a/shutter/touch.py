from math import asin, cos, degrees, radians, sin, sqrt

import numpy as np

from grip import TIP, Z, finger, press, vec
from strap import at, stage


def press_at(a, r=7, w=18):
    # choose the lowest of the handle or film contact constraints
    x = 10.42
    t = radians(a)
    z = press(a, r, w, x)[1][1]
    xf, zf = vec(a, 13.45, 2.795)
    if x + r * sin(t) > xf:
        z -= 0.065 / cos(t)
    else:
        z = min(z, zf - sqrt(max(0, r * r - (xf - x) ** 2)))
    return finger(x, z, r, w), np.array([x, z])


def pad(c, r, w):
    return finger(*c, r, w)


def turnhands(p, r=7, w=18):
    a, dx, dz = p
    x, z = vec(a, TIP, Z + 1.2, dx, dz)
    # roll under the lip, move to inner end, then into the hole
    if a <= 45:
        q = min(radians(90 - a), asin(min(1, (-r - 0.40 - z) / r)))
        v = np.array([x, z]) + r * at(q)
    elif a <= 64:
        a0, x0, z0 = stage(45)
        y0, h0 = vec(a0, TIP, Z + 1.2, x0, z0)
        start = min(45, degrees(asin(min(1, (-r - 0.40 - h0) / r))))
        v = np.array([x, z]) + r * at(radians(min(90 - a, start + 2 * (a - 45))))
    elif a <= 75:
        v = vec(a, np.interp(a, [64, 75], [TIP, 33.55]), Z + 1.2 + r, dx, dz)
    else:
        v = vec(a, 33.55, Z + 1.2, dx, dz) + r * at(radians(90 - a + (a - 75) * 6))
    if a <= 31:
        u = press_at(a, r, w)[1]
    elif a <= 66:
        u = vec(a, np.interp(a, [31, 66], [15.68, 30]), 2.78 - r, dx, dz)
    else:
        u = vec(a, np.interp(a, [66, 90], [30, 34.4]), Z - r - max(0, a - 79) * 0.5, dx, dz)
    return pad(u, r, w), pad(v, r, w), u, v
