"""Generate comparison solids only, in the designated external directory."""

import json
import os
from dataclasses import asdict
from hashlib import sha256
from pathlib import Path

import numpy as np
from build import write_stl
from manifold3d import Manifold as M
from omnis_a import analysis
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P
from shapely import union_all
from shapely.geometry import Point

import foundation as b
from foundation import B, mirror
from iris import TOP, Z1, blade, frame, parts, prism
from shape_base import a, turn

OUT = Path(os.environ["OMNIS_SCRATCH"]).resolve() / "shutter"
assert not OUT.is_relative_to(Path(analysis.__file__).resolve().parents[3])
STL = OUT / "stl"


def models():
    for side in ["left", "right"]:
        st, fr, tr, cap, p = parts(side)
        for name, o, h in [("frame", fr, -0.2), ("carrier", tr, 6), ("stator", st, 2.4)]:
            yield side + "_" + name, mirror(o.translate((0, 0, -h)), side)
        yield side + "_door", mirror(cap.translate((0, 0, -Z1)).rotate((180, 0, 0)), side)
    yield "retainer", p.translate((0, 0, -TOP)).rotate((180, 0, 0))
    import grip

    yield "handle", grip.key().translate((0, 0, -grip.Z))
    i, j = P.base_screws[0]
    yield "post", (frame().translate((-i, -j, 0.2)) ^ M.cylinder(12, 5, 5, 120).translate((0, 0, -1)))
    # Crop retains the pivot, both stops, foot bosses and full contact lands.
    swept = (
        union_all([turn(blade, t) for t in np.linspace(0, a, 90)]).convex_hull.buffer(5).simplify(0.08)
    )
    for pt in [*b.shell.pad_centres(P, b.assembly.layout(P, "left")), *P.base_screws]:
        if swept.distance(Point(*pt)) < 7:
            swept = swept.union(Point(*pt).buffer(7.1))
    clip = prism(swept, -1, 12)
    for n, o, h in [("outer", frame(), -0.2), ("inner", parts("left")[0], 2.4)]:
        if n == "inner":
            # Retain 9 layers of the real race, including its stepped relief.
            o = o ^ B(-200, 200, -200, 200, 2.3, 4.2)
        yield "test_" + n, g.weld((o ^ clip).translate((0, 0, -h)))


def build():
    manifest = {}
    for name, s in models():
        path = STL / (name + ".stl")
        mesh = write_stl(s, path)
        rec = {
            "sha256": sha256(path.read_bytes()).hexdigest(),
            "components": mesh.body_count,
            "size": mesh.extents.tolist(),
            "cc": mesh.volume / 1000,
            "angles": asdict(analysis.overhang(mesh)),
        }
        manifest[name] = rec
        print(name, rec, flush=True)
    (OUT / "build.json").write_text(json.dumps(manifest, indent=2))


def stamp():
    manifest = json.loads((OUT / "build.json").read_text())
    for n, r in manifest.items():
        assert r["sha256"] == sha256((STL / (n + ".stl")).read_bytes()).hexdigest()
    return sha256("".join(manifest[k]["sha256"] for k in sorted(manifest)).encode()).hexdigest()[:12]


if __name__ == "__main__":
    build()
    print("ID", stamp())
