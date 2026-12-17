"""Sweep the head and shaft through all layers, subtracting half the road width."""

import zipfile

import numpy as np

from omnis_a.toolpaths import _segments

from . import model as m
from .audit import write
from .produce import GCODE


def check(name):
    with zipfile.ZipFile(GCODE / (name + ".3mf")) as archive:
        paths, _ = _segments(archive, None)
    flip = -1 if name.startswith("right") else 1
    out = []
    for h, v in sorted(paths.items()):
        if name.endswith("carrier") and h > 5.6:
            continue
        a, b, w, _ = zip(*v, strict=True)
        a = np.array(a)
        delta = np.array(b) - a
        lw = np.array(w)
        values = []
        for x, y in m.P.base_screws:
            d = a - [flip * x, y]
            t = np.clip(
                -np.sum(d * delta, axis=1)
                / np.maximum(1e-16, np.sum(delta**2, axis=1)),
                0,
                1,
            )
            values.append(
                float(np.min(np.linalg.norm(d + delta * t[:, None], axis=1) - lw / 2))
            )
        out.append([h, *values])
    return out


if __name__ == "__main__":
    result = {}
    for side in m.assembly.SIDES:
        for part in ["frame", "stator", "carrier"]:
            key = side + "_" + part
            result[key] = check(key)
            d = np.array(result[key])
            print(key, np.min(d[:, 1:], axis=0), np.min(d[d[:, 0] <= 8.8, 1:], axis=0))
    write("bores", result)
