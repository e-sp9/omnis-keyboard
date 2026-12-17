from functools import lru_cache
from math import asin, sqrt

import numpy as np

import foundation as b
import foundation as hands
import grip
import strap
from iris import R, leaf, prism, root, strip
from mount import fixed
from scan import tails, terms, up

L = R - root
H = 19.6 - root


# uniform section on the straight length; distal paddle rigid
def prim(s):
    u = np.clip(s, 0, H)
    return u * u * (3 * L - u) / 6 + (s - u) * u * (2 * L - u) / 2


cf = prim(L)


@lru_cache(None)
def pieces(side):
    c = fixed(side)[3]
    clip = prism(leaf.buffer(0.19) & strip(root, 34, -8, 8), -0.5, 2.5)
    arm = c ^ clip
    return c - clip, arm.refine_to_length(1.0)


def pack(side):
    return [
        grip.key(),
        strap.legs((0, 0, 0), 0),
        *[up(o, 0.60) for o in (b.cell(), hands.opened(), terms(), tails(side))],
    ]


alpha = asin((sqrt(7.05**2 - 6.21**2) - 0.25) / 7.05)
