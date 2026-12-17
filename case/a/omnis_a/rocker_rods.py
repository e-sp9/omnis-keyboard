"""Straight-probe counterexamples for the loaded, worn door.

An open path for a sphere in rocker_checks is only a necessary condition.
Follow up with explicit straight cylinders. A finite search may falsify a
design, never certify that all insertion paths are blocked.
"""

from itertools import product

import numpy as np
from manifold3d import Manifold

from . import geom as g
from . import rocker as r
from . import rocker_plate as plate
from .rocker_checks import wear


def rod(start, end, radius):
    d = np.asarray(end) - start
    length = np.linalg.norm(d)
    w = d / length
    u = np.cross(w, (0, 1, 0))
    if np.linalg.norm(u) < 1.0e-7:
        u = np.cross(w, (0, 0, 1))
    u /= np.linalg.norm(u)
    # Circumscribe the requested diameter for a positive witness.
    return Manifold.cylinder(length, radius / np.cos(np.pi / 32), radius / np.cos(np.pi / 32), 32).transform(
        np.column_stack([u, np.cross(w, u), w, start])
    )


def straight(foot, door, key, stroke=0.0):
    obstacles = [foot, door, key, r.guide()]
    targets = [
        ("cross", r.cross_pin(), [(5.9, y, 5.95) for y in (-21.9, -19.0, -16.0, 13.0, 15.0, 17.5)]),
        (
            "spring",
            r.spring(stroke),
            [(x, r.CY + y, 3.24) for x in (3.9, 4.8, 5.2, 7.0, 12.0) for y in (-0.65, 0, 0.65)],
        ),
        ("pin", r.pin(), [(r.AX, y, r.AZ) for y in (-31.0, -29.8, -26.0, 23.0, 25.0, 27.0)]),
        (
            "cell",
            r.cell(),
            [
                (x, y, z)
                for x, z in ((20.0, 5.8), (25.0, 3.5), (30.0, 5.8))
                for y in (r.Y - 24.0, r.Y, r.Y + 24.0)
            ],
        ),
    ]
    # Each extreme cell in world coordinates includes the folded tape.
    # Use one broad target because a hit anywhere in it is a rejection.
    tape = r.cylinder(r.X, r.Y, r.TOP - 8.05, 50.5, 7.32)
    target = tape.minkowski_sum(g.box(-0.75, 0.75, -1.0, 1.0, -1.0, 0.5))
    targets.append(
        (
            "shifted",
            target,
            [
                (x, y, z)
                for x, z in ((19.25, 4.55), (24.25, 2.50), (25.75, 2.50), (30.75, 4.55))
                for y in (r.Y - 26.0, r.Y, r.Y + 26.0)
            ],
        )
    )
    # Insulated terminal gauges and lead exits.
    from .rocker_checks import envelope

    gauges = envelope()
    for name in ("plus", "minus"):
        shape = gauges[name]
        lo = np.array(shape.bounding_box()[:3])
        hi = np.array(shape.bounding_box()[3:])
        targets.append(
            (name, shape, [tuple(lo + (hi - lo) * np.array([u, 0.5, 0.025])) for u in (0.08, 0.5, 0.92)])
        )
    hits = {}
    for label, target, ends in targets:
        paths = 0
        witnesses = {}
        for end in ends:
            x, y, _ = end
            starts = [
                (-2.0, y + t, h)
                for h, t in product(np.arange(-2.0, 4.5, 0.5), (-12, -8, -6, -4, -2, 0, 2, 4, 6, 8, 12))
            ]
            starts += [
                (x + t, -35.0 if y < 0 else 32.0, h)
                for h, t in product(np.arange(-4.0, 3.0, 0.5), (-12, -8, -6, -4, -2, 0, 2, 4, 6, 8, 12))
            ]
            starts += [
                (x + t, k, -5.0)
                for t, k in product((-8.0, -4.0, 0.0, 4.0, 8.0), (-31.0, -29.9, 26.9, 28.0, r.Y))
            ]
            for start in starts:
                paths += 1
                if any(m.ray_cast(start, end) for m in obstacles):
                    continue
                for radius in (0.5, 0.35):
                    if str(radius) in witnesses:
                        continue
                    path = rod(np.array(start), end, radius)
                    if (
                        not any(abs((path ^ m).volume()) > 1.0e-6 for m in obstacles)
                        and abs((path ^ target).volume()) > 1.0e-6
                    ):
                        witnesses[str(radius)] = {"start": start, "end": end}
        hits[label] = {"rays": paths, "witnesses": witnesses}
    return hits


def inspect(foot, door):
    samples = {}
    plate.analyse(0.50, fields=samples)
    damaged = wear(r.lock(), 0.50).translate((0.30, 0, -0.20))
    results = {}
    for name in ("centre", "pull0", "pull1", "pull2", "pull3", "jam", "control"):
        moved = (
            plate.deformed(door, samples[name])
            if name in samples
            else (r.spin(door, 5.0) if name == "jam" else door - g.box(23.0, 27.0, -3.0, 2.0, -1.0, 7.0))
        )
        key = r.lock(r.KEY) if name == "jam" else damaged
        results[name] = straight(foot, moved, key, r.KEY if name == "jam" else 0.0)
    return results
