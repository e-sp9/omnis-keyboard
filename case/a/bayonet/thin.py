"""Secondary packaging experiment, preserving both swept sidewalls and load-bearing area."""

import json

import numpy as np
import shapely as sh

from build import write_stl

from .audit import volume
from .model import (
    ADD,
    AX,
    AY,
    B,
    P,
    X,
    Y,
    assembly,
    cell,
    cutout,
    disk,
    flexure,
    g,
    mirror,
    place,
    ring,
    shell,
    sling,
    tray,
)
from .produce import OUT


def space():
    # Test both handed trajectories against both chamber outlines and the weight floors.
    records = []
    for side in assembly.SIDES:
        lay = assembly.layout(P, side)
        bays = [sh.box(x0, y0, x1, y1) for x0, x1, y0, y1 in shell.weight_bays(P, lay)]
        keep = bays + [
            sh.box(AX - 9.50, AY - 29.75, AX + 9.50, AY + 29.75),
            sh.box(AX - 10.35, AY - 11.6, AX + 9.50, AY + 11.6),
        ]
        keep.extend(sh.Point(x, y).buffer(3.85) for x, y in P.base_screws)
        keep.append(sh.box(40.2, Y - 4.8, 63.65, Y + 4.8))
        for radius in (23.05, 24.05, 25.05, 26.05, 27.05, 29.45):
            a = np.deg2rad(np.arange(3600) / 10)
            v = np.stack([np.cos(a), np.sin(a)], axis=1)
            lines = sh.linestrings(np.stack([radius * v, 32.15 * v], axis=1) + [X, Y])
            free = ~sh.intersects(lines, sh.union_all(keep).buffer(0.84))
            spans = [
                [float(min(k) / 10), float(max(k) / 10)]
                for k in np.split(np.where(free)[0], np.where(np.diff(np.where(free)[0]) > 1)[0] + 1)
                if len(k) > 1
            ]
            records.append([side, radius, spans])
    return records


def pack(side, d, blank):
    shift = d - ADD
    slab = blank.translate((0, 0, shift)) ^ B(-10, 120, -60, 60, 3.6, 70)
    cavity = place(cutout() + flexure(True), side)
    beam = place(flexure(), side)
    return g.weld(slab - cavity + beam), cavity


def evaluate(side):
    blank = tray(side, cut=False)
    cover = disk()
    s = assembly.layout(P, side)
    results = {}
    for d in [5.0, 6.0, 7.0, 7.8, 8.0, 8.2, 8.4]:
        shift = d - ADD
        carrier, groove = pack(side, d, blank)
        low = place(cover, side, 0, 1.2)
        cell0 = cell().translate((0, 0, shift))
        tab = sling().translate((0, 0, shift))
        floors = [B(a, b, u, v, d, d + 1.4) for a, b, u, v in shell.weight_bays(P, s)]
        hits = [volume(x, groove) for x in floors]
        clear = []
        for x in floors:
            q = groove ^ B(*[x.bounding_box()[k] for k in (0, 3, 1, 4)], 0, 20)
            clear.append(None if q.is_empty() else d + 1.4 - q.bounding_box()[5])
        tests = dict(
            floor_cut=hits,
            floor_remaining=clear,
            cell_pressed=volume(low, cell0),
            band_pressed=volume(low, tab),
            closed=volume(place(cover, side), cell0 + tab),
        )
        if d == 8.2:
            write_stl(cover.translate((0, 0, -0.6)), OUT / "thin" / "B8_cap.stl")
            write_stl(
                mirror(carrier, side).translate((0, 0, -3.6)), OUT / "thin" / (side + "_B8_carrier.stl")
            )
            lower = ring(side).translate((0, 0, shift)) ^ B(-10, 120, -60, 60, 0, 70)
            outer = ring(side) ^ B(-10, 120, -60, 60, 0, 3.6)
            lower = (lower ^ B(-10, 120, -60, 60, 3.6, 70)) + outer
            write_stl(mirror(g.weld(lower), side), OUT / "thin" / (side + "_B8_frame.stl"))
            fixed = carrier - place(B(5.8, 28.99, -4.4, 4.4, 3.58, 4.81), side)
            tests["path_max"] = max(
                volume(fixed + lower, place(cover, side, t, min(1.2, -3 + (40 - t) * 0.19)))
                for t in np.arange(0, 40.1, 0.5)
            )
            tests["bearing"] = ((place(cover, side).slice(5.001)) ^ carrier.slice(4.999)).area()
            tests["joint"] = volume(lower, carrier)
        results[d] = tests
    return results


if __name__ == "__main__":
    result = {"angles": space()}
    for side in assembly.SIDES:
        result[side] = evaluate(side)
        print(side, result[side], flush=True)
    (OUT / "thin.json").write_text(json.dumps(result, indent=2))
