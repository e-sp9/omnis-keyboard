"""Run in case/a as python -m turn.build. Release STL lives under OMNIS_SCRATCH."""

import json
from dataclasses import asdict
from pathlib import Path

import build
from omnis_a import manifest, workdir

from .geometry import B, bed, p, pieces, t

OUT = workdir.scratch("turn")
HERE = Path(__file__).resolve().parent


def fingerprint():
    spec = json.loads((OUT / "build.json").read_text())
    assert spec["turn"] == asdict(t) and spec["main"] == manifest.values_of(p)
    for name, sha in spec["parts"].items():
        assert manifest.digest(OUT / name) == sha, name
    return manifest.digest(OUT / "build.json")[:12]


def main():
    spec = {"turn": asdict(t), "main": manifest.values_of(p), "parts": {}}
    for side in ("left", "right"):
        items = pieces(side)
        items["coupon"] = items["foot"] ^ B(0.5, 39.5, -31, 31, 0, 6.4)
        for name, m in items.items():
            path = OUT / f"{side}_{name}.stl"
            assert m.volume() > 0 and len(m.decompose()) == 1, name
            mesh = build.write_stl(bed(m, name, side), path)
            assert mesh.body_count == 1
            spec["parts"][path.name] = manifest.digest(path)
            print(path.name, mesh.extents, mesh.volume)
    (OUT / "build.json").write_text(json.dumps(spec, indent=1))
    print(fingerprint())


if __name__ == "__main__":
    main()
