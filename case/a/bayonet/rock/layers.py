"""Apply the unmodified wall scan to each pair of adjacent G-code layers."""

import json
import zipfile
from collections import Counter
from hashlib import sha256

from check import load_manifold

from .audit import solid, write
from .model import B
from .produce import GCODE, OUT
from .roads import roads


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


def compare(side, paths, carrier):
    original = OUT.parent / "main" / f"{side}_foot.stl"
    old = load_manifold(original)[1]
    ref = roadset(OUT.parent / "estimate" / f"{side}_foot.3mf")
    # The origin in right print coordinates is -50, not 50.
    x = 50 if side == "left" else -50
    cut = B(x - 10, x + 22, 41.9, 45.0, 5.6, 16.6)
    a, b = old ^ cut, carrier ^ cut
    rows = []
    for z in sorted(set(ref) | set(paths)):
        if not (5.8 <= z <= 16.6):
            continue
        err = (a.slice(z - 0.1) - b.slice(z - 0.1)).area() + (
            b.slice(z - 0.1) - a.slice(z - 0.1)
        ).area()

        def check(layer, shape, z=z):
            def near(s):
                return [
                    v
                    for v in layer.get(s, [])
                    if x - 11 < v[0][0] < x + 23 and 41.4 < v[0][1] < 45.5
                ]

            p = round(z - 0.2, 2)
            span = roads.unsupported_walls({p: layer[p], z: near(z)}, shape=shape)
            return [
                len(near(z)),
                span["unbraced_wall_mm"],
                span["unsupported_wall_xy"],
                span["unsupported_wall_feature"],
            ]

        rows.append([z, err, check(ref, old), check(paths, carrier)])
    return {
        "sha256": sha256(original.read_bytes()).hexdigest(),
        "stl_delta_mm3": [(a - b).volume(), (b - a).volume()],
        "all": roads.unsupported_walls(ref, shape=old),
        "windows": rows,
    }


if __name__ == "__main__":
    data = {}
    for name in json.loads((OUT / "build.json").read_text()):
        shape = solid(name)
        paths = roadset(GCODE / (name + ".3mf"))
        record = {"layers": per_layer(paths, shape)}
        if name.endswith("carrier"):
            record["main"] = compare(name.split("_")[0], paths, shape)
        data[name] = record
        print(name, [r for r in record["layers"] if r[6]], flush=True)
        write("layers", data)
