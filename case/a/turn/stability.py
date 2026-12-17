"""Substitute the measured mass and path centroid into the production moment calculation."""

import json
import zipfile
from unittest.mock import patch

import numpy as np

from omnis_a import analysis as a
from omnis_a import assembly, toolpaths

from .estimate import WORK
from .geometry import Y, p, pieces, t


def centre(path, side):
    with zipfile.ZipFile(path) as z:
        layers, _ = toolpaths._segments(z, None)
    points = np.array(
        [
            [*(u + v), np.linalg.norm(v - u) * (w - 0.2 * (1 - np.pi / 4))]
            for roads in layers.values()
            for u, v, w, k in roads
        ]
    )
    return np.average(points[:, :2] / 2, weights=points[:, 2], axis=0) * [
        -1 if side == "right" else 1,
        1,
    ] + [0, Y]


def forces(side, grams, xy, accessories=True):
    mass, c = a.mass_and_cg(p, side)
    poly, lift = a.support_polygon(p, assembly.layout(p, side), "centres")
    old, v = a.centroid(assembly.foot_world(p, side))
    m = v * (
        a.PLA * a.RIGHT_FILL["foot"]
        if side == "right"
        else a.LEFT_PRINT_MASSES["left_foot"][0] / a.LEFT_PRINT_MASSES["left_foot"][1]
    )
    # Count no extra mass for terminals, cord, shims, cell or screws.
    report = json.loads((WORK / "report.json").read_text())["parts"]
    components = [
        (report[side + "_" + k]["grams"], a.centroid(m)[0] + [0, Y, 0])
        for k, m in pieces(side).items()
        if k != "foot" and accessories
    ]
    g = sum(mass for mass, _ in components)
    total = mass - m + grams + g
    pos = (
        c * mass
        - old * m
        + grams * np.r_[xy, 0]
        + sum(val * r for val, r in components)
    ) / total
    with (
        patch.object(a, "mass_and_cg", return_value=(total, pos)),
        patch.object(a, "support_polygon", return_value=(poly, lift + t.extra)),
    ):
        return total, *[
            min(a.stability(p, side, "centres", spot).tip_force.values())
            for spot in ("box", "centre")
        ]


if __name__ == "__main__":
    for side in ("left", "right"):
        name = side + "_foot"
        xy = centre(WORK / (name + ".3mf"), side)
        m = json.loads((WORK / "report.json").read_text())["parts"][name]["grams"]
        print(side, m, xy, forces(side, m, xy), forces(side, m, xy, False), flush=True)
