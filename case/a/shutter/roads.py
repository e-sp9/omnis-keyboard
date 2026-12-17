import zipfile
from collections import Counter
from math import pi
from unittest.mock import patch

import numpy as np
from manifold3d import CrossSection as C
from omnis_a import analysis as an
from omnis_a import assembly, rear_roads
from omnis_a import toolpaths as roads
from omnis_a.params import DEFAULT as P

from foundation import ADD, AX, AY, BACK, LIP, PLANE, WEIGHTS


def chains(paths):
    # Adjacent extruded segments only. Preserve turns and feature boundaries
    # inside a continuous bridge. Count neighbouring wall anchors separately.
    stats = {}
    for z, rows in paths.items():
        if z <= 0.2:
            continue
        groups = []
        for i, (a, b, w, kind) in enumerate(rows):
            if kind not in ("Bridge", "Overhang wall"):
                continue
            if groups and i == groups[-1][-1] + 1 and np.linalg.norm(rows[i - 1][1] - a) < 1e-5:
                groups[-1].append(i)
            else:
                groups.append([i])
        if not groups:
            continue
        prior = rear_roads.ink(paths[round(z - 0.2, 2)], np.zeros(2), (-200, -200, 200, 200))
        counts = [0, 0, 0, 0, 0]
        for group in groups:
            i, j = group[0], group[-1]
            if sum(np.linalg.norm(rows[h][0] - rows[h][1]) for h in group) < 1:
                continue
            loose = 0
            for idx, point, nxt in [(i, 0, i - 1), (j, 1, j + 1)]:
                p = rows[idx][point]
                if (C.circle(rows[idx][2] / 2, 24).translate(p) ^ prior).is_empty():
                    loose += 1
                    if 0 <= nxt < len(rows) and np.linalg.norm(p - rows[nxt][1 - point]) < 1e-5:
                        counts[3] += 1
            counts[0] += 1
            counts[1] += loose
            counts[2] += int(loose == 2)
            counts[4] += int(np.linalg.norm(rows[i][0] - rows[j][1]) < 1e-5)
        if counts[0]:
            stats[z] = counts
    return stats


def centre(paths):
    moment = np.zeros(3)
    mass = 0.0
    for z, seq in paths.items():
        a, b, w, _ = zip(*seq)
        v = np.linalg.norm(np.array(a) - b, axis=1) * (np.asarray(w) - 0.2 * (1 - pi / 4))
        moment[:2] += v @ ((np.array(a) + b) / 2)
        moment[2] += v.sum() * (z - 0.1)
        mass += v.sum()
    return moment / mass


def roadset(path):
    with zipfile.ZipFile(path) as z:
        return roads._segments(z, None)[0]


def per_layer(lines, shape):
    result = []
    for h, current in sorted(lines.items()):
        previous = round(h - 0.2, 2)
        pair = {previous: lines.get(previous, []), h: current}
        r = roads.unsupported_walls(pair, shape=shape)
        tags = Counter(v[-1] for v in current)
        result.append(
            [
                h,
                len(current),
                tags["Outer wall"],
                tags["Inner wall"],
                tags["Bridge"],
                tags["Overhang wall"],
                r["unbraced_wall_mm"],
                r["unsupported_wall_xy"],
                r["unsupported_wall_feature"],
                r["floating_vertical_void_mm"],
            ]
        )
    return result


def support(paths, name):
    out = {}
    heights = [
        z
        for z, lines in paths.items()
        if z > 0.2 and any(k in ("Bridge", "Overhang wall") for *_, k in lines)
    ]
    for z in heights:
        prev = rear_roads.ink(paths[round(z - 0.2, 2)], np.zeros(2), (-200, -200, 200, 200))
        segs = []
        for a, b, width, kind in paths[z]:
            if kind not in ("Bridge", "Overhang wall") or np.linalg.norm(b - a) < 1:
                continue
            end = C.circle(width / 2, 24)
            segs.append([int((end.translate(p) ^ prev).is_empty()) for p in [a, b]])
        out[z] = {
            "straight": len(segs),
            "ends_without_direct_ink": sum(map(sum, segs)),
            "free_both": sum(sum(k) == 2 for k in segs),
        }
    return out


def stability(side, records):
    total, cg = an.mass_and_cg(P, side)
    old = assembly.half(P, side, knurl=False)["foot"]
    oc, volume = an.centroid(old)
    old_mass = volume * (
        an.PLA * an.RIGHT_FILL["foot"]
        if side == "right"
        else an.LEFT_PRINT_MASSES["left_foot"][0] / an.LEFT_PRINT_MASSES["left_foot"][1]
    )
    mass = total - old_mass
    moment = cg * total - oc * old_mass

    for before, after in zip(P.cells(side), WEIGHTS.cells(side)):
        moment[0] += (after[0] - before[0]) * before[3] * P.weight_unit_g
    dummy = assembly.half(P, side, knurl=False)["battery"]
    base, vol = an.centroid(dummy)
    gauge = vol * (
        an.PLA * an.RIGHT_FILL["battery"]
        if side == "right"
        else an.LEFT_PRINT_MASSES["right_aa_mock"][0] / an.LEFT_PRINT_MASSES["right_aa_mock"][1]
    )
    moment += gauge * (np.array([AX, AY, BACK + 0.60 - 7]) - base)
    for n, offset in [
        (side + "_stator", (0, 0, PLANE)),
        (side + "_carrier", (0, 0, ADD)),
        (side + "_frame", (0, 0, -LIP)),
        (side + "_door", (0, 0, 2)),
        ("handle", (0, 0, 2.86)),
        ("retainer", (0, 0, ADD + BACK)),
    ]:
        part = records[n]
        w = part["grams"]
        pos = np.array(part["centroid"])
        if n == "retainer":
            pos[1] *= -1
            pos[2] = 1.6 - pos[2]
        if n.startswith("right"):
            pos[0] *= -1
        if n.endswith("_door"):
            pos[2] *= -1
            pos[1] *= -1
        moment += w * (pos + np.array(offset) - [0, 0, ADD])
        mass += w
    result = {}
    poly, lift = an.support_polygon(P, assembly.layout(P, side), "centres")
    for grams in [0, 23, 31]:
        mc = (moment + grams * np.array([AX, AY, BACK + 0.60 - 8.71])) / (mass + grams)
        with (
            patch.object(an, "mass_and_cg", return_value=(mass + grams, mc)),
            patch.object(an, "support_polygon", return_value=(poly, lift + ADD + LIP)),
        ):
            q = an.stability(P, side, "centres", "box")
        result[grams] = [
            float(mass + grams),
            min(q.tip_force, key=q.tip_force.get),
            min(q.tip_force.values()),
            mc.tolist(),
            gauge,
        ]
    return result
