"""COMF 3211W-0320 alternative gauges; no vendor drawing reproduced.

The supplier links a different suffix. Preserve collisions and unconnected
terminals as counterexamples. Neither the internal floor nor assembled lug
location can be inferred from the solder lug blank.
"""

import json
from itertools import product
from pathlib import Path

import numpy as np

from . import assembly
from . import geom as g
from . import rocker as r
from . import rocker_checks as check

X, Y, TOP = r.X, r.Y, r.TOP


def ends(length, registered):
    negative = Y - (28.5 if registered else length / 2)
    return negative, negative + length


def cell_and_strip():
    # E91NA0426 maximum length/diameters and minimum positive step.
    z = TOP - 8.05
    body = r.cylinder(X, Y - 0.50, z, 49.50, 7.25)
    tip = r.cylinder(X, Y + 24.745, z, 1.01, 2.75)
    return body + tip + r.cylinder(X, Y, z, 8.0, 7.32)


def extraction(length, wall, registered, poses, aperture):
    neg, pos = ends(length, registered)
    shell = r.stepped_shell(length, 17.0, 14.0, wall, registered=registered)
    # Adverse interpretation of B, two 1.5-wide stops extending 2
    # behind the inside of the end wall. Vertical reach is unknown.
    b = g.union_all(
        g.box(X + x, X + x + 1.50, pos - wall - 2.0, pos - wall, TOP - 11.05, TOP - 5.05)
        for x in (-4.0, 2.50)
    )
    # The optimistic compressed spring cannot be thinner than one wire
    # unless the coil is recessed into the wall. No rivet height assumed.
    spring = r.cylinder(X, neg + wall + 0.30, TOP - 8.05, 0.60, 3.5)
    dy = pos - wall - 1.0 - 25.25 - Y
    result = {
        "length": length,
        "wall": wall,
        "negative_datum": registered,
        "cell_offset_y": dy,
        "free_without_B": length - 2 * wall - 50.5 - 0.60 - 0.90,
        "free_with_B": length - 2 * wall - 50.5 - 0.60 - 0.90 - 1.0,
    }
    placed = [obj.translate((0, dy, 0)) for obj in poses]
    for name, ob in (("case", aperture), ("shell", shell), ("B", b), ("spring", spring)):
        result[name] = max((abs((obj ^ ob).volume()), i) for i, obj in enumerate(placed))
    return result


def lugs(neg, pos, tilt):
    # Isolated 9 mm blank. Centre-to-tip length 6.5, not axial reach.
    # .25 insulation all around, .4 stock and 1.35 standoff assumed.
    def one(s, y):
        disk = r.cylinder(0, 0, 0, 0.90, 2.75)
        neck = g.box(-1.5, 1.5, -0.45, 0.45, 0, 6.75)
        return (disk + neck).rotate((tilt, 0, 0)).translate((X, y + s * 1.35, TOP - 5.0))

    return one(-1, neg), one(1, pos)


def evaluate():
    guide = r.guide()
    base = r.foot(r.DEFAULT, "left")
    anchors = (r.datum_yz() + r.datum_x()).decompose()
    free = base - g.weld(r.datum_yz() + r.datum_x()) + guide
    rigid = base + guide
    rows = []
    for length, w, h, reg in product((56.0, 58.0), (16.5, 17.5), (13.5, 14.5), (False, True)):
        box = r.stepped_shell(length, w, h, 1.8, 12.5, 7.6, reg)
        rows.append(
            {
                "size": [length, w, h],
                "negative_datum": reg,
                "free_mm3": abs((box ^ free).volume()),
                "seat_mm3": abs((box ^ rigid).volume()),
                "gaps": [o.min_gap(box, 3) for o in anchors],
            }
        )
    cell = cell_and_strip()
    set_poses = [r.draw_cell(cell, p) for p in r.extraction()]
    wide = g.box(-0.30, 0.30, -0.30, 0.30, -0.20, 0.20)
    region = g.box(14.0, 36.0, -32.0, 30.0, -39.0, 19.0)
    aperture = ((base + guide + r.spin(r.door(), r.OPEN)) ^ region).minkowski_sum(wide)
    travel = [
        extraction(n, t, reg, set_poses, aperture)
        for n, t, reg in product((56.0, 57.0, 58.0), (1.8, 2.0, 2.2), (False, True))
    ]
    # Differential contact error, not a free 3 degree rotation of
    # the entire holder through the four support pads.
    slopes = np.degrees(np.arctan([0.20 / 54.0, 0.20 / 12.4, 0.30 / abs(r.TIES[1] - r.TIES[0])]))
    angles = [
        (0.0, 0.0, 0.0),
        *product(*[(-a, a) for a in slopes[:2]], (0.0,)),
        (0.0, 0.0, -slopes[2]),
        (0.0, 0.0, slopes[2]),
    ]
    tipped = []
    for length, reg, angle in product((56.0, 58.0), (False, True), angles):
        box = r.stepped_shell(length, 17.5, 14.5, 2.2, 12.5, 7.6, reg)
        pivot = np.array((X, Y, TOP - 14))
        turned = box.translate(-pivot).rotate(angle).translate(pivot)
        tipped.append(
            {
                "length": length,
                "negative_datum": reg,
                "rotation": angle,
                "overlap_mm3": abs((turned ^ free).volume()),
                "over_datums_mm3": abs((turned ^ rigid).volume()),
            }
        )
    spread = {}
    for clearance in (0.0, 0.30, 0.5, 1.0):
        grip = r.stepped_shell(58, 17.5, 14.5) ^ g.box(14, 36, Y - 7.0, Y + 7.0, 0, 19.5)
        pressure = (
            grip.minkowski_sum(g.box(-clearance, clearance, -0.15, 0.15, -0.10, 0.10)) if clearance else grip
        )
        spread[clearance] = abs((pressure ^ rigid).volume())
    # Wear plus a journal moving independently of the retracted key.
    lock = check.wear(r.lock(), 0.50).translate((0.30, 0, -0.2))
    old = lock
    for y in r.LUGS:
        old -= g.box(7.0, 8.40, y - 2.4, y + 2.4, 1.0, 4.2)
    rocking = []
    for dx in (0.0, -0.23, -0.30, -0.38, -0.46):
        moving = [r.spin(r.door(), i / 8.0).translate((dx, 0, 0)) for i in range(97)]
        rocking.append(
            {
                "offset": dx,
                "old_peak_mm3": max(abs((lid ^ old).volume()) for lid in moving),
                "peak_mm3": max(abs((lid ^ lock).volume()) for lid in moving),
            }
        )
    results = {"mounts": rows, "cells": travel, "tilts": tipped, "spread_mm3": spread, "eccentric": rocking}
    for side in assembly.SIDES:
        lay = assembly.layout(r.DEFAULT, side)
        ant = check.antenna(lay)
        leads = [r.lead(lay, k)[0] for k in (True, False)]
        foot = r.foot(r.DEFAULT, side)
        rows = []
        for length, reg, tilt in product((56.0, 57.0, 58.0), (False, True), (-3.0, 0.0, 3.0)):
            parts = lugs(*ends(length, reg), tilt)
            a, b = parts
            offset = g.box(-0.65, 0.65, -0.65, 0.65, -0.60, 0.60)
            rows.append(
                {
                    "length": length,
                    "negative_datum": reg,
                    "lug_tilt": tilt,
                    "U5_mm": min(obj.minkowski_sum(offset).min_gap(ant, 30) for obj in parts),
                    "seated_U5_mm": min(
                        obj.minkowski_sum(g.box(-0.15, 0.15, -0.15, 0.15, -0.1, 0.10)).min_gap(ant, 30)
                        for obj in parts
                    ),
                    "jacket_gap_mm": [v.min_gap(w, 12) for v, w in zip(parts, leads, strict=True)],
                    "plastic_mm3": abs(((a + b) ^ foot).volume()),
                    "pressure_mm3": max(abs((v.minkowski_sum(offset) ^ foot).volume()) for v in parts),
                }
            )
        results[side] = rows
    return results


if __name__ == "__main__":
    import sys

    report = Path(sys.argv[1])
    folder = report.parent / "stl"
    data = {"fingerprint": r.identify(folder, r.load(folder)), **evaluate()}
    report.write_text(json.dumps(data, indent=2) + "\n")
