"""Back installation and lead transition, without constraining the terminal to the wire exit."""

from itertools import product

import numpy as np

from .cell import holder, lead, lug
from .check import overlap
from .geometry import B, assembly, cam, frame, host, p, saddle


def installed(side):
    q = host(side)
    for what, m in [
        ("carrier", holder() + lug(False) + lug(True)),
        ("saddle", saddle()),
        ("cam", cam()),
    ]:
        print(
            side,
            what,
            max((overlap(q, m.translate((0, 0, z))), z) for z in np.arange(0, 21, 0.5)),
        )
    for neg in (False, True):
        line = lead(side, neg) ^ B(10, 38, -35, 35, 5, 13.2)
        env = line.minkowski_sum(B(-0.65, 0.65, -1.15, 1.15, -0.95, 0.95))
        print(
            "free lead",
            side,
            neg,
            overlap(env, q),
            env.min_gap(frame(assembly.base_world(p, side)), 12),
        )
        print(
            "seated clip",
            side,
            neg,
            max(
                (overlap(q, lead(side, neg, shift=d, local=True)), d)
                for d in product((-0.5, 0.5), (-1.0, 1.0), (-0.85, 0.85))
            ),
        )


if __name__ == "__main__":
    for side in ("left", "right"):
        installed(side)
