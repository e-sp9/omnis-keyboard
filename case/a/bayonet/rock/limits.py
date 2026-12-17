"""Finite open-well probe search, tolerance budgets and sensitivity of retention."""

from math import acos, asin, degrees, sqrt

import numpy as np
import shapely as sh

from omnis_a import battery

from . import model as m
from .audit import fixed, volume, write
from .service import metal


def windows():
    release = m.EXIT - 0.36
    ri = min(r + m.LEG + c for _, r, _, c in m.TRACKS)
    records = []
    for change in [0, 0.30, 0.35]:
        for e in [0, 0.1, 0.2, 0.44, 0.75]:

            def delta(r, error=change + e):
                return degrees(asin(error / r))

            a, b, c = delta(ri), delta(m.TRACKS[1][1]), delta(m.PIN)
            records.append(
                {
                    "change": change,
                    "eccentric": e,
                    "first": release - a,
                    "last": release + a,
                    "crest_max": m.STOP / 2 + c,
                    "stop_min": m.STOP - b,
                    "after_crest": release - a - m.STOP / 2 - c,
                    "exit_window": m.STOP - b - release - a,
                    "radial": min(q[-1] for q in m.TRACKS) - change - e,
                    "seam": m.SEAM - change - e,
                }
            )
    return records


def sections(block):
    # A disk of radius .49 is contained in the polygonal .50 mm shaft.
    result = []
    for h in np.arange(0.01, 29, 0.48):
        s = block.slice(h).offset(0.49)
        if not s.is_empty():
            q = sh.symmetric_difference_all(
                [sh.Polygon(p) for p in s.to_polygons() if len(p) >= 3]
            )
            sh.prepare(q)
            result.append((h, q))
    return result


def rays(goal, block, levels):
    mesh = goal.to_mesh()
    p = np.array(mesh.vert_properties[:, :3], dtype=float)
    p = np.vstack([p, p[mesh.tri_verts].mean(axis=1)])
    p = p[(p[:, 2] < 29) & (p[:, 2] > 1) & (p[:, 0] < 78)]
    p = np.unique(p, axis=0)
    if not len(p):
        return {"rays": 0}
    rng = np.random.default_rng(672)
    p = p[rng.choice(len(p), min(1800, len(p)), replace=False)]
    d = np.deg2rad(np.arange(0, 360, 15))
    slopes = np.vstack(
        [
            np.zeros(2),
            *[
                np.c_[np.cos(d), np.sin(d)] * t
                for t in [0.25, 0.5, 0.75, 1, 1.5, 2, 3, 4]
            ],
        ]
    )
    target = np.repeat(p, len(slopes), axis=0)
    slope = np.tile(slopes, (len(p), 1))
    start = target[:, :2] - slope * target[:, 2:3]
    select = np.linalg.norm(start - [m.X, m.Y], axis=1) < m.R
    ids = np.flatnonzero(select)
    for z, polygon in levels:
        active = ids[target[ids, 2] > z]
        xy = start[active] + z * slope[active]
        select[active[sh.contains_xy(polygon, *xy.T)]] = False
        ids = np.flatnonzero(select)
        if not len(ids):
            break
    # Confirm positives in 3D, including a control that actually hits the metal.
    examples = []
    n = 0
    for i in ids:
        a, b = np.r_[start[i] - slope[i] * 2, -2.0], target[i]
        rod = m.M.batch_hull([m.M.sphere(0.5, 32).translate(q) for q in (a, b)])
        n += 1
        if volume(rod, block) < 1e-7 and volume(rod, goal) > 1e-6:
            examples.append([a.tolist(), b.tolist(), volume(rod, goal)])
            if len(examples) == 3:
                break
    return {"rays": len(target), "candidates": len(ids), "tested": n, "hits": examples}


def probe(side):
    st, fr, tr, _, plate = fixed(side)
    case = st + fr + tr + plate
    layout = m.assembly.layout(m.P, side)
    wires = m.g.union_all(battery.lead(m.P, layout, 0, neg)[0] for neg in [True, False])
    h = m.assembly.half(m.P, side, knurl=False)
    goals = {
        "lugs": m.lugs(),
        "leads": wires.translate((0, 0, m.ADD)),
        "weight": m.g.union_all(metal(side)),
    }
    for k in ["switch_pins", "sockets", "main_pcb"]:
        goals[k] = h[k].translate((0, 0, m.ADD))
    report = {}
    for name, off in [
        ("centre", (0, 0, 0)),
        ("offset", (0.3, 0.3, 0)),
        ("opposite", (-0.3, -0.3, 0)),
        ("diagonal", (-0.3, 0.3, 0)),
        ("other", (0.3, -0.3, 0)),
    ]:
        block = case + m.box().translate(off)
        levels = sections(block)
        report[name] = {}
        for k, v in goals.items():
            if k == "lugs":
                v = v.translate(off)
            report[name][k] = rays(v, block, levels)
            print(side, name, k, report[name][k], flush=True)
    return report


if __name__ == "__main__":
    r = {
        "windows": windows(),
        "head_area": [
            [q, 2 * (q * q * acos(1.70 / q) - 1.70 * sqrt(q * q - 1.70**2))]
            for q in [1.9, 2, 2.1]
        ],
    }
    for side in m.assembly.SIDES:
        r[side] = probe(side)
        write("limits", r)
