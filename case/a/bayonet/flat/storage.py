"""Closed storage and gravity sensitivity. No fitted aging constant."""

import json
import zipfile

import numpy as np

from omnis_a import toolpaths as roads

from .model import AY, X, Y
from .produce import GCODE, OUT, stamp


def scan(side):
    sign = 1 if side == "left" else -1
    with zipfile.ZipFile(GCODE / (side + "_carrier.3mf")) as z:
        paths, _ = roads._segments(z, None)

    def count(x1, y1, x2, y2, heights):
        return [roads._walls(paths[z], (x1 * sign, y1), (x2 * sign, y2)) for z in heights]

    result = {"short": count(X + 25, Y - 1.9, X + 25, Y + 1.9, [0.2, 0.4, 0.6, 0.8])}
    result["guides"] = [
        count(32.60, AY + d, 33.60, AY + d, [1.2, 1.4, 1.6, 1.8, 2.0, 2.2, 2.4]) for d in (16, -16)
    ]
    result["weight_web"] = count(34.35, 7, 35.45, 7, [5, 6, 7, 8])
    # Scale both springs, or retain the small spring after the two main ones relax.
    samples = json.loads((OUT / "contact.json").read_text())[side]
    results = []
    for main, small in [(1, 1), (0.75, 0.75), (0.5, 0.5), (0.25, 0.25), (0.1, 0.1), (0.1, 1), (0, 0)]:

        def force(p, main=main, small=small):
            return main * p["force"] + small * p["short_force"]

        f = np.array(
            [
                p["force"] * main * 57.84 + p["short_force"] * small * 15.7 - 0.00763 * 9.81 * 32.7
                for p in samples
            ]
        )
        low = next((i for i, v in enumerate(f) if v <= 0), len(samples) - 1)
        u, v = max(0, low - 1), low
        s = f[u] / (f[u] - f[v]) if u != v else 0
        rim = (1 - s) * samples[u]["rim"] + s * samples[v]["rim"]
        support = 0.00763 * 9.81 - (1 - s) * force(samples[u]) - s * force(samples[v])
        results.append([main, small, float(rim), float(support), bool(support >= 0 and low > 0)])
    result["rise"] = results
    return result


if __name__ == "__main__":
    rec = {"fingerprint": stamp()}
    for side in ("left", "right"):
        rec[side] = scan(side)
        print(side, rec[side])
    (OUT / "storage.json").write_text(json.dumps(rec, indent=2))
