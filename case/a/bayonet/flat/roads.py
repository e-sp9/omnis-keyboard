"""Bambu Studio road positions and moments. Include warnings and failing checks."""

import json
import zipfile
from unittest.mock import patch

import numpy as np
from manifold3d import CrossSection as C

from omnis_a import analysis as an
from omnis_a import pad_checks, rear_roads
from omnis_a import toolpaths as roads

from ..roads import centre
from .audit import solid
from .model import ADD, ANGLES, AUX, AX, AY, PLANE, H, P, X, Y, assembly, g
from .produce import GCODE, OUT, stamp


def measures(name, paths):
    info = {}
    if name.endswith("frame"):
        side = name.split("_")[0]
        try:
            info["pad_ends"] = pad_checks.bridge_ends(paths, side + "_foot", P)
        except ValueError as e:
            info["pad_failure"] = str(e)
        s = 1 if side == "left" else -1
        info["web_walls"] = [
            roads._walls(paths[z], (s * 0.45, Y), (s * 1.71, Y)) for z in [0.2, 0.4, 0.6, 0.8, 2]
        ]
        c = np.array([X, Y])
        q = np.array([41, 36.45]) - c
        u = q / np.linalg.norm(q)
        info["web_pad6"] = [
            roads._walls(paths[z], (c + 33 * u) * [s, 1], (c + 34.08 * u) * [s, 1])
            for z in [0.2, 0.4, 0.6]
        ]
    if name in ("cap", "coupon"):
        legs = []
        for angle in ANGLES + (AUX,) if name == "cap" else [0]:
            v = g.rot_z(angle)[:2, 0]
            ctr = np.array([0, 0] if name == "cap" else [20, 0])
            for a, b in [
                (26.8 if angle == AUX else 23.4, 28.05 if angle == AUX else 24.7),
                (30.5, 31.8),
            ]:
                legs.append(
                    min(
                        roads._walls(paths[z], ctr + a * v, ctr + b * v)
                        for z in np.arange(20, 43, 2) / 10
                    )
                )
        info["legs"] = legs
    if name.endswith("carrier"):
        sign = 1 if name.startswith("left") else -1
        info["post_walls"] = [
            roads._walls(paths[17.6], (a * sign, 30), (b * sign, 30))
            for a, b in [(28.1, 29.3), (31.2, 32.4)]
        ]
        info["spring"] = [
            [
                roads._walls(paths[z], ((X + a) * sign, Y + y * sign), ((X + b) * sign, Y + y * sign))
                for z in [0.2, 0.4, 0.6, 0.8]
            ]
            for y in (-18, 18)
            for a, b in [(-32.7, -30.3), (-29.8, -27.4)]
        ]
        info["tongues"] = []
        for angle in ANGLES + (AUX,):
            v = g.rot_z(angle)[:2, 0] * sign
            c = np.array([X, Y]) * [sign, 1]
            info["tongues"].append(
                [
                    roads._walls(paths[z], c + (28.3 if angle == AUX else 24.9) * v, c + 30.3 * v)
                    for z in [0.2, 0.8, 1.4]
                ]
            )
    return info


def support(paths, name):
    out = {}
    heights = (
        [4.4]
        if name == "cap"
        else [4.4, 4.6]
        if name == "coupon"
        else [0.8, 9.2, 9.4]
        if name.endswith("frame")
        else [2.6, 4.6, 5.8, 6.6, 7.4, 7.6, 18.8]
        if name.endswith("carrier")
        else []
    )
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
    for n, offset in [
        (side + "_carrier", (0, 0, PLANE)),
        (side + "_frame", (0, 0, 0)),
        ("cap", (X, Y, H)),
        ("retainer", (0, 0, ADD + 13.8)),
    ]:
        part = records[n]
        w = part["grams"]
        pos = np.array(part["centroid"])
        if n == "retainer":
            pos[1] *= -1
            pos[2] = 1.4 - pos[2]
        if n.startswith("right"):
            pos[0] *= -1
        if n == "cap" and side == "right":
            pos[1] *= -1
        moment += w * (pos + np.array(offset) - [0, 0, ADD])
        mass += w
    result = {}
    poly, lift = an.support_polygon(P, assembly.layout(P, side), "centres")
    for grams in [0, 23, 31]:
        mc = (moment + grams * np.array([AX, AY, 6])) / (mass + grams)
        with (
            patch.object(an, "mass_and_cg", return_value=(mass + grams, mc)),
            patch.object(an, "support_polygon", return_value=(poly, lift + ADD)),
        ):
            q = an.stability(P, side, "centres", "box")
        result[grams] = [
            float(mass + grams),
            min(q.tip_force, key=q.tip_force.get),
            min(q.tip_force.values()),
        ]
    return result


if __name__ == "__main__":
    data = json.loads((OUT / "estimate.json").read_text())
    assert data["fingerprint"] == stamp()
    for n, k in data.items():
        if n == "fingerprint":
            continue
        with zipfile.ZipFile(GCODE / (n + ".3mf")) as z:
            ll, _ = roads._segments(z, None)
        k["centroid"] = centre(ll).tolist()
        k["contact_mm2"] = rear_roads.ink(ll[0.2], np.zeros(2), (-200, -200, 200, 200)).area()
        k["roads"] = measures(n, ll)
        k["direct_support"] = support(ll, n)
        k["chains"] = chains(ll)
        k["bridges"] = roads.unsupported_walls(ll, shape=solid(n))
        print(
            n,
            k["roads"],
            np.sum(list(k["chains"].values()), axis=0),
            k["bridges"]["unbraced_wall_mm"],
            flush=True,
        )
        (OUT / "roads.json").write_text(json.dumps(data, indent=2, ensure_ascii=False))
    data["tipping"] = {side: stability(side, data) for side in assembly.SIDES}
    print(data["tipping"])
    (OUT / "roads.json").write_text(json.dumps(data, indent=2, ensure_ascii=False))
