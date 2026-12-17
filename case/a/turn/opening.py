"""Separate purchased-holder limitations from obstacles added by the enclosure."""

from itertools import product

import numpy as np
from manifold3d import Manifold

from .cell import BACK, Z, antenna, barrel, cell, holder, lead, pull, tape
from .check import overlap, ties
from .geometry import B, X, assembly, cam, frame, host, knob, p, saddle, spin, t


def jaw(side, control=False):
    # Inflate the entire inferred 18 mm lip by 1 mm on either side, and
    # include print and installation errors before testing either flank.
    body = host(side)
    if control:
        body += B(34.38, 37, -10.2, 10.2, 6.8, 12.4)
    obstacles = {
        "base": body,
        "cam": spin(cam(), 72) + spin(knob(), 72) + saddle(),
        "case": frame(assembly.base_world(p, side)),
        "ties": ties(),
        "leads": lead(side, False) + lead(side, True),
    }
    for sign in (-1, 1):

        def zone(delta, sign=sign):
            outer = 17.5 / 2 + 0.65 + delta
            x0, x1 = sorted((X + sign * 5.2, X + sign * outer))
            return B(x0, x1, -10.65, 10.65, BACK - 13.5 - 0.6, BACK - 7.6 + 0.6)

        target = zone(2.35)
        probe = zone(5.5)
        hits = {}
        for name, m in obstacles.items():
            v = overlap(target, m)
            if v > 1e-5:
                hits[name] = v
        wall = (body ^ probe).bounding_box()
        room = min(
            (wall[0 if sign > 0 else 3] - X) * sign - 17.5 / 2 - 0.65,
            t.jaw_half_width - 17.5 / 2 - 0.65,
        )
        yield sign, room, hits, antenna(side).min_gap(target, 20)


def envelopes():
    # Avoid adding fictitious material between the bands and the ends of the can.
    pieces = [
        barrel(X, Z, 7.25, -25.1, 24.4),
        barrel(X, Z, 2.75, 24.4, 25.4),
        B(X - 3, X + 3, -16, 16, Z - 7.52, Z - 7.36),
    ]
    for y in (-15, 15):
        pieces.append(barrel(X, Z, 7.39, y - 2, y + 2))
    return [o.minkowski_sum(B(-0.65, 0.65, -0.65, 0.65, -0.95, 0.95)) for o in pieces]


def opening(side):
    m = host(side) ^ B(10, 40, -31, 31, -1, 22)
    fixed = m + spin(cam(), 72) + spin(knob(), 72) + saddle()
    raw = cell() + tape()
    tolerance = B(-0.65, 0.65, -0.65, 0.65, -0.95, 0.95)
    hull = Manifold.batch_hull([cell(), tape()]).minkowski_sum(tolerance)
    # Exact translational extrusion of the convex assembly envelope.
    path = (hull + hull.translate((0, 0, -22))).hull()
    print(side, "straight external", overlap(path, fixed), path.min_gap(fixed, 4))
    parts = envelopes()
    straight = [(o + o.translate((0, 0, -22))).hull() for o in parts]
    print(
        "separate straight",
        max(overlap(o, fixed) for o in straight),
        min(o.min_gap(fixed, 4) for o in straight),
    )
    for length, end in ((57, 2), (56, 2.2)):
        box = holder(length=length, end=end)
        print(
            side,
            "straight inside",
            length,
            max(
                (overlap(raw.translate((0, 0, -z)), box), z)
                for z in np.arange(0, 22.1, 0.25)
            ),
        )
    # Reverse the lift for insertion: introduce the negative end first.
    for shift in (0.0, 0.55):
        poses = [(shift, 18, u) for u in np.arange(22, -0.01, -0.25)]
        poses += [(shift, a, 0) for a in np.arange(18, -0.01, -0.25)]
        poses += [(d, 0, 0) for d in np.linspace(shift, 0, 12)]
        print(
            side,
            "negative first",
            shift,
            "external",
            max((overlap(pull(hull, *pose), fixed), pose) for pose in poses),
        )
        print(
            side,
            "separate negative first",
            shift,
            max(
                (overlap(pull(o, *pose), fixed), pose) for pose in poses for o in parts
            ),
        )
        for length, end in ((57, 2), (56, 2.2)):
            box = holder(length=length, end=end)
            print(
                side,
                "inside",
                length,
                shift,
                max((overlap(pull(raw, *pose), box), pose) for pose in poses),
            )
    # With no positive restraint on the holder, translation can exceed ±0.5.
    print(
        side,
        "loose extremes",
        max(
            (overlap(o.translate((dx, dy, 0)), fixed), dx, dy)
            for o in parts
            for dx, dy in product((-0.775, 0.775), (-1.25, 1.25))
        ),
    )
    # Peak extension predicted from a 10.4 mm mouth inferred from a print.
    print(
        "lip",
        max(
            np.sqrt(max(0, 7.25**2 - (Z - z - (BACK - 13)) ** 2)) - 5.2
            for z in np.arange(0, 10, 0.01)
        ),
    )


if __name__ == "__main__":
    for side in ("left", "right"):
        print(side, "jaw", list(jaw(side)), "old stop", list(jaw(side, True)))
        opening(side)
