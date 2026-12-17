from functools import lru_cache
from math import cos, radians, sin

import iris as i
from foundation import AX as X
from grip import band, finger
from mount import fixed


@lru_cache(None)
def obstacles(side):
    s, f, t, d, k = fixed(side)
    return (s + f + t + k + i.pose(d, i.a)) ^ band(2, 48, 32, -5, 24)


def catch(h, side, r=7, w=18, rad=7.25, shift=0, ang=(12, 28), ex=0):
    return [
        finger(
            X + sg * ((r + rad) * cos(radians(a)) + ex),
            18.44 - rad - h - (r + rad) * sin(radians(a)) - ex * 0.83,
            r,
            w,
            shift,
        )
        for sg, a in zip([-1, 1], ang)
    ]
