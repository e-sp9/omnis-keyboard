"""Controls on the final STL, including full-toolpath centre of mass at reduced fill."""

import json
import zipfile

import numpy as np
from manifold3d import CrossSection as C

import estimate

from .audit import pose, rigid, volume
from .loads import screen
from .model import AX, AY, PLANE, STOP, M, P, X, Y, cell, place, sling
from .produce import GCODE, OUT, STL, stamp
from .roads import centre, chains, roads, stability
from .service import opened
from .spring import flex


def infill(percent):
    folder = OUT / f"fill{percent}"
    folder.mkdir(exist_ok=True)
    cfg = {k: GCODE / (k + ".json") for k in ["machine", "process", "filament"]}
    profile = json.loads(cfg["process"].read_text())
    profile.update(wall_loops="5", sparse_infill_density=str(percent) + "%")
    cfg["process"] = folder / "process.json"
    cfg["process"].write_text(json.dumps(profile))
    rec = estimate.slice_stl(STL / "right_carrier.stl", folder, cfg, P)
    with zipfile.ZipFile(folder / "right_carrier.3mf") as z:
        paths, _ = roads._segments(z, None)
        rec.update(centroid=centre(paths).tolist(), chains=chains(paths))
    parts = json.loads((OUT / "roads.json").read_text())
    parts["right_carrier"] = rec
    rec["tipping"] = stability("right", parts)
    return rec


def conditions(side):
    carrier, frame, plate, _, fixed, cap = rigid(side)
    plane = fixed.slice(PLANE + 0.001)
    pins = place(flex(5.4), side)
    supports = []
    for t in np.linspace(0, STOP, 113):
        cover = place(pose(cap, t, 1), side)
        flat = cover.slice(PLANE - 0.001) - cover.slice(PLANE + 0.001)
        land = flat ^ plane
        # A pocket under the disk does not count as a compressive bearing.
        pads = []
        for x0, y0 in [(-21, 20), (-21, -20), (16, 12), (16, -12)]:
            pads.append((land ^ C.circle(3, 48).translate((X + x0, Y + y0))).area())
        supports.append([float(t), land.area(), *pads, volume(cover, pins)])
    fingers = M.sphere(6, 64).translate((39, AY, 4.015 - 6)) + M.sphere(6, 64).translate(
        (39, AY, 4.12 + 6)
    )
    pivot = np.array([AX - 7.28, AY, 4.09])
    path = []
    for d in np.arange(0, 7.26, 0.25):
        f = fingers.translate(-pivot).rotate((0, 90, 0)).translate(pivot - [0, 0, 2 * d])
        pack = cell().translate((0, 0, -d)) + sling(d, 90)
        path.append([float(d), volume(f, frame + plate + carrier + opened() + pack)])
    return {
        "no_short": screen(side, 8, 1.0, loss=(1, 1, 0), inverted=True),
        "flat_turn": supports,
        "raised_fingers": path,
    }


if __name__ == "__main__":
    result = {"fingerprint": stamp()}
    for pct in [15, 20, 24]:
        result[pct] = infill(pct)
        print(pct, result[pct]["tipping"], flush=True)
    for side in ("left", "right"):
        result[side] = conditions(side)
        q = result[side]
        print(
            side,
            q["no_short"]["at_shoulders"],
            np.min(q["flat_turn"], axis=0),
            np.max(q["flat_turn"], axis=0),
            np.max(q["raised_fingers"], axis=0),
            flush=True,
        )
    (OUT / "sensitivity.json").write_text(json.dumps(result, indent=2, ensure_ascii=False))
