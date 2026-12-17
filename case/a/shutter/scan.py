from pathlib import Path

import numpy as np

import foundation as b
import leads
from foundation import AX, B
from play import sign
from shape_base import AY

X, Y = AX, AY
m = b


def tails(side):
    return m.g.union_all([m.fixtures.cable_tube(w, 1.70) for w in leads.tails(side)])


def terms(l=57):
    z = (l - 57) / 2
    pos = (leads.terminals() ^ B(18, 32, 20, 40, 4, 21)).translate((0, z, 0))
    neg = (leads.terminals() ^ B(18, 32, -40, -20, 4, 21)).translate((0, -z, 0))
    # both incl. legacy conservative broad lug bodies
    return pos + neg + m.lugs(l)


def up(o, d):
    return o.translate((0, 0, d))


def rows(side):
    return np.loadtxt(Path(__file__).parent / "inputs" / (side + "-reachable.csv"), delimiter=",")[
        :, 1:13
    ]


def d_shape(w=17, l=57, h=14):
    o = m.box(w, l, h)
    for i in sign:
        # Apparent end radius, not dimensioned. Keep side wall and floor.
        cut = B(
            X - w / 2 - 1,
            X + w / 2 + 1,
            *sorted((Y + i * l / 2, Y + i * (l / 2 - 2))),
            19.3 - h - 0.1,
            19.3 - h + 4,
        )
        rr = m.M.batch_hull(
            [
                m.M.cylinder(4, 4, 4, 96)
                .rotate((-90, 0, 0))
                .translate((X + s * (w / 2 - 4), Y + i * (l / 2 - 1) - 2, 19.3 - h + 4))
                for s in sign
            ]
        )
        o -= cut - rr
    return o
