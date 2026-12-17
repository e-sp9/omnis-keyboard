"""Tolerance and failure controls, deliberately separate from nominal kinematics."""

from itertools import product

import numpy as np
from manifold3d import Manifold

from .cell import cell, holder, lug, pull, shells, tape
from .check import angles, overlap
from .geometry import B, cam, host, knob, lid, lift, saddle, spin


def extremes(side):
    m = host(side)
    o = shells()
    print(
        side,
        "seat nominal/max/adapted",
        overlap(m, holder()),
        overlap(m, o),
        overlap(host(side, 8.6), o),
    )
    # Independent placement and surface errors. This seat *cannot* accept
    # every low Z extreme without contact. Do not clip the distribution.
    worst = (0.0, ())
    for dx, dy, dz in product((-0.65, 0.65), (-0.65, 0.65), (-0.6, 0.6)):
        v = overlap(m, o.translate((dx, dy, dz)))
        worst = max(worst, (v, (dx, dy, dz)))
    print("worst case", worst)
    for neg in (False, True):
        guard = lug(neg).minkowski_sum(B(-0.65, 0.65, -1.15, 1.15, -0.95, 0.95))
        print("wrapped lug", neg, overlap(m, guard), guard.min_gap(m, 5))
    # Convex envelope, including the flat overlap of the extraction ribbon.
    # Inflate in fixed axes after rotation (axis float covers local seating).
    capsule = Manifold.batch_hull([cell(), tape()])
    expanded = capsule.minkowski_sum(B(-0.65, 0.65, -0.65, 0.65, -0.95, 0.95))
    fixed = (
        (m ^ B(10, 40, -31, 31, -1, 20)) + spin(cam(), 72) + spin(knob(), 72) + saddle()
    )
    path = [(d, 0, 0) for d in np.linspace(0, 0.55, 12)]
    path += [(0.55, a, 0) for a in np.arange(0.25, 18.1, 0.25)]
    path += [(0.55, 18, u) for u in np.arange(0.25, 22.1, 0.25)]
    print(
        "expanded cell vs external",
        max((overlap(fixed, pull(expanded, *pose)), pose) for pose in path),
    )
    candidates = [(0.55, 6, 0), (0.55, 10, 0), (0.55, 16, 0), (0.55, 18, 2)]
    print(
        "real corner cases",
        max(
            (overlap(fixed, pull(cell() + tape(), *pose).translate(xyz)), pose, xyz)
            for xyz in product((-0.65, 0.65), (-0.65, 0.65), (-0.95, 0.95))
            for pose in candidates
        ),
    )
    print(
        "swept cam under cell",
        min(spin(cam(), a).min_gap(expanded, 10) for a in range(73)),
    )
    print("near-cell lid", lid().min_gap(expanded, 10))
    # Negative witness: face held at residual overlap by backlash at the flats.
    for lag in (0, 3, 6):
        print(
            "phase lag",
            lag,
            max(
                (
                    overlap(spin(knob(), a - lag), lift(lid(), angles(a))),
                    a,
                )
                for a in np.arange(54, 72.01, 0.25)
            ),
        )


if __name__ == "__main__":
    for side in ("left", "right"):
        extremes(side)
