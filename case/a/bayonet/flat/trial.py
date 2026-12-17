"""One long-term retention station, cropped from the left half. No weight or cell."""

import json
import xml.etree.ElementTree as ET
import zipfile
from hashlib import sha256

import estimate
from build import write_stl

from .audit import rigid
from .model import PLANE, B, H, P, X, Y, g
from .produce import GCODE, OUT
from .roads import chains, roads


def make():
    tray, ring, _, _, _, cap = rigid("left")
    crop = B(-34, -19, -34, 34, 0, 11.8)
    tray = (tray.translate((-X, -Y, 0)) ^ crop).translate((0, 0, -PLANE))
    ring = (ring.translate((-X, -Y, 0)) ^ crop).translate((20, 0, 0))
    shoe = (cap ^ B(-34, -18, -22, 22, 0, 11)).translate((40, 0, -H))
    return g.weld(tray + ring + shoe)


if __name__ == "__main__":
    folder = OUT / "longterm"
    folder.mkdir(exist_ok=True)
    source = folder / "hold.stl"
    mesh = write_stl(make(), source)
    print(mesh.body_count, mesh.extents, flush=True)
    cfg = {k: GCODE / (k + ".json") for k in ["machine", "process", "filament"]}
    profile = json.loads(cfg["process"].read_text())
    profile.update(wall_loops="5", sparse_infill_density="15%")
    cfg["process"] = folder / "process.json"
    cfg["process"].write_text(json.dumps(profile))
    info = estimate.slice_stl(source, folder, cfg, P)
    with zipfile.ZipFile(folder / "hold.3mf") as z:
        paths, _ = roads._segments(z, None)
        details = {
            e.get("key"): e.get("value")
            for e in ET.fromstring(z.read("Metadata/slice_info.config")).iter()
            if e.get("key")
        }
        info.update(
            seconds=int(details["prediction"]), grams=float(details["weight"]), chains=chains(paths)
        )
    info.update(
        components=mesh.body_count,
        extents=mesh.extents.tolist(),
        sha256=sha256(source.read_bytes()).hexdigest(),
        support=roads.unsupported_walls(paths, shape=make()),
    )
    print(info)
    (OUT / "hold.json").write_text(json.dumps(info, indent=2, ensure_ascii=False))
