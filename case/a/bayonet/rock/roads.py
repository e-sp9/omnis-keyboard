"""Bambu Studio road positions and moments. Include warnings and failing checks."""

import json
import zipfile
from unittest.mock import patch

import numpy as np
from manifold3d import CrossSection as C
from omnis_a import analysis as an
from omnis_a import pad_checks, rear_roads
from omnis_a import toolpaths as roads

from ..flat.roads import chains
from ..roads import centre
from .audit import solid
from .model import ADD, AX, AY, BACK, LEG, LIP, PLANE, TRACKS, H, P, X, Y, assembly, g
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
            roads._walls(paths[z], (s * 0.45, Y), (s * 1.71, Y))
            for z in [0.2, 0.4, 0.6, 0.8, 2]
        ]
        c = np.array([X, Y])
        q = np.array([41, 36.45]) - c
        u = q / np.linalg.norm(q)
        info["web_pad6"] = [
            roads._walls(paths[z], (c + 33 * u) * [s, 1], (c + 34.08 * u) * [s, 1])
            for z in [0.2, 0.4, 0.6]
        ]
    if name == "cap":
        info["legs"] = []
        for a, ri, ro, _ in TRACKS:
            v = g.rot_z(a)[:2, 0]
            for r in [ri, ro - LEG]:
                info["legs"].append(
                    min(
                        roads._walls(paths[z], v * (r - 0.06), v * (r + LEG + 0.06))
                        for z in np.arange(14, 33, 2) / 10
                    )
                )
    if name.endswith("stator"):
        s = 1 if name.startswith("left") else -1
        c = np.array([X * s, Y])
        info["leaf"] = [
            min(
                roads._walls(paths[z], c + [s * x, i * 32.6], c + [s * x, i * 34.2])
                for z in np.arange(2, 25, 2) / 10
            )
            for x in [7, 12, 17]
            for i in (-1, 1)
        ]
        info["lands"] = []
        for a, ri, ro, d in TRACKS:
            v = g.rot_z(a)[:2, 0] * s
            info["lands"].append(
                min(
                    roads._walls(
                        paths[z],
                        c + v * (ri + LEG + d - 0.12),
                        c + v * (ro - LEG - d + 0.12),
                    )
                    for z in np.arange(2, 13, 2) / 10
                )
            )
    return info


def support(paths, name):
    out = {}
    heights = [
        z
        for z, lines in paths.items()
        if z > 0.2 and any(k in ("Bridge", "Overhang wall") for *_, k in lines)
    ]
    for z in heights:
        prev = rear_roads.ink(
            paths[round(z - 0.2, 2)], np.zeros(2), (-200, -200, 200, 200)
        )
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
    from .model import WEIGHTS

    for before, after in zip(P.cells(side), WEIGHTS.cells(side)):
        moment[0] += (after[0] - before[0]) * before[3] * P.weight_unit_g
    dummy = assembly.half(P, side, knurl=False)["battery"]
    base, vol = an.centroid(dummy)
    gauge = vol * (
        an.PLA * an.RIGHT_FILL["battery"]
        if side == "right"
        else an.LEFT_PRINT_MASSES["right_aa_mock"][0]
        / an.LEFT_PRINT_MASSES["right_aa_mock"][1]
    )
    moment += gauge * (np.array([AX, AY, BACK - 7]) - base)
    for n, offset in [
        (side + "_stator", (0, 0, PLANE)),
        (side + "_carrier", (0, 0, ADD)),
        (side + "_frame", (0, 0, -LIP)),
        ("cap", (X, Y, H)),
        ("retainer", (0, 0, ADD + BACK)),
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
        mc = (moment + grams * np.array([AX, AY, BACK - 8.71])) / (mass + grams)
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


if __name__ == "__main__":
    data = json.loads((OUT / "estimate.json").read_text())
    assert data["fingerprint"] == stamp()
    for n, k in data.items():
        if n == "fingerprint":
            continue
        with zipfile.ZipFile(GCODE / (n + ".3mf")) as z:
            ll, _ = roads._segments(z, None)
        k["layers"] = len(ll)
        k["empty"] = [
            int(i) for i in range(1, round(max(ll) * 5) + 1) if not ll.get(i / 5)
        ]
        k["centroid"] = centre(ll).tolist()
        k["contact_mm2"] = rear_roads.ink(
            ll[0.2], np.zeros(2), (-200, -200, 200, 200)
        ).area()
        first = rear_roads.ink(ll[0.2], np.zeros(2), (-200, -200, 200, 200))
        shape = solid(n)
        k["first_islands"] = [c.area() for c in first.decompose()]
        k["dry_feet"] = [
            q.area() for q in shape.slice(0.1).decompose() if (q ^ first).is_empty()
        ]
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
