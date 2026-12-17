"""Report actual dimensions and path checks. A baseline failure stays a failure."""

import csv
import json
import zipfile
from hashlib import sha256

import numpy as np
from omnis_a import toolpaths as tp

import roads
from make import OUT, stamp
from projects import K, paths
from shape_base import AY


def result():
    manifest = json.loads((OUT / "build.json").read_text())
    records = {n: json.loads((OUT / (n + "-print.json")).read_text()) for n in manifest}
    with (OUT / "measurements.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            "part grams seconds layers supports first_patches dry failed peak_mm peak_z loose_start both_loose direct_end_loss direct_both stl_sha256 project_sha256".split()
        )
        for n, r in records.items():
            assert sha256((K / (n + ".3mf")).read_bytes()).hexdigest() == r["project"]
            loose = np.sum(list(r["chains"].values()), axis=0) if r["chains"] else [0] * 5
            straight = [
                sum(v[k] for v in r["direct"].values())
                for k in ("ends_without_direct_ink", "free_both")
            ]
            row = [
                n,
                r["grams"],
                r["seconds"],
                len(r["layers"]),
                r["support"],
                len(r["first"]),
                len(r["dry"]),
                r["failed"],
                r["walls"]["unbraced_wall_mm"],
                r["walls"]["unsupported_wall_z"],
                *loose[1:3],
                *straight,
            ]
            w.writerow([*row, manifest[n]["sha256"], r["project"]])
            print(*row)
    for side in ["left", "right"]:
        print("stability", side, roads.stability(side, records))
        names = [k for k in records if k.startswith(side)] + ["retainer", "handle"]
        print(side, *[sum(records[k][q] for k in names) for q in ("grams", "seconds")])
        for n in names:
            with zipfile.ZipFile(OUT / "slice" / n / "check.3mf") as f:
                ll, _, _ = paths(f, n)
            s = 1 if side == "left" else -1
            if n.endswith("carrier"):
                for k, u, v, zs in [
                    ("bearing", (11.8, AY + 11.2), (15.32, AY + 11.2), np.arange(1, 23) / 5),
                    ("guide", (14, -34), (15.22, -34), np.arange(1, 76) / 5),
                    ("wing", (35.7, AY + 21), (37.2, AY + 21), np.arange(1, 76) / 5),
                ]:
                    print(
                        n,
                        k,
                        min(
                            tp._walls(ll[z], np.multiply([s, 1], u), np.multiply([s, 1], v)) for z in zs
                        ),
                    )
            if n.endswith("stator"):
                for k, u, v, lo, hi in [
                    ("bar", (32.15, AY + 14), (33.72, AY + 14), 19, 37),
                    ("post", (15.28, AY + 21), (16.8, AY + 21), 20, 47),
                    ("high", (32.1, AY + 18), (33.7, AY + 18), 20, 47),
                ]:
                    print(
                        n,
                        k,
                        min(
                            tp._walls(ll[z], np.multiply([s, 1], u), np.multiply([s, 1], v))
                            for z in np.arange(lo, hi + 1) / 5
                        ),
                    )
            if n.endswith("door"):
                print(n, [(k, records[n][k]) for k in ("rim", "arm", "tooth")])
            if n.endswith("frame"):
                print(n, records[n]["pads"])


if __name__ == "__main__":
    print(stamp())
    result()
