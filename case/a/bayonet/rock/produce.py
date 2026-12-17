"""python -m bayonet.rock.produce from case/a. Rebuild independently of the release set."""

import json
import sys
import zipfile
from dataclasses import asdict
from hashlib import sha256

import estimate
from build import write_stl
from omnis_a import analysis, workdir

from . import model as m

OUT = workdir.scratch("B10")
STL = OUT / "stl"
GCODE = OUT / "slice"


def models():
    yield "cap", m.disk().translate((0, 0, -m.H))
    yield (
        "retainer",
        m.retainer().translate((0, 0, -m.ADD - m.BACK - 1.4)).rotate((180, 0, 0)),
    )
    for side in ("left", "right"):
        yield side + "_frame", m.mirror(m.ring(side), side).translate((0, 0, m.LIP))
        yield side + "_carrier", m.mirror(m.tray(side), side).translate((0, 0, -m.ADD))
        yield (
            side + "_stator",
            m.mirror(m.stator(side), side).translate((0, 0, -m.PLANE)),
        )
    yield "coupon", coupon()
    yield "roundtrip", trial()


def coupon():
    window = m.B(16, 29, -7, 13, 0, 6)
    seat = window - m.rotate(m.channel(0), -m.TRACKS[0][0])
    shoe = (
        m.arch(*m.TRACKS[0][1:3]) + m.drum(0, 0, m.R - m.SEAM, m.H, m.SKIN)
    ) ^ window
    return (seat ^ m.B(10, 30, -8, 14, m.PLANE, m.ADD)).translate(
        (0, 0, -m.PLANE)
    ) + shoe.translate((19, 0, -m.H))


def trial():
    clip = m.B(0.4, 72, -40.3, 42, -m.LIP, m.ADD)
    rim = (m.ring("left") ^ clip).translate((-76, 0, m.LIP))
    seat = (m.stator("left") ^ clip).translate((0, 0, -m.PLANE))
    return rim + seat + m.disk().translate((-22, 79, -m.H))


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
    return sha256(
        "".join(manifest[k]["sha256"] for k in sorted(manifest)).encode()
    ).hexdigest()[:12]


def slices():
    GCODE.mkdir(exist_ok=True)
    config = {}
    for k, n in [
        ("machine", estimate.MACHINE),
        ("process", estimate.PROCESS),
        ("filament", estimate.FILAMENT),
    ]:
        profile = estimate.resolve(k, n)
        if k == "process":
            profile.update(
                enable_support="0",
                wall_generator="arachne",
                wall_loops="5",
                xy_contour_compensation="-0.009",
            )
        config[k] = GCODE / (k + ".json")
        config[k].write_text(json.dumps(profile))
    data = {"fingerprint": stamp()}
    for n in [
        "coupon",
        "roundtrip",
        "left_stator",
        "right_stator",
        "cap",
        "left_frame",
        "right_frame",
        "retainer",
        "left_carrier",
        "right_carrier",
    ]:
        profile = json.loads(config["process"].read_text())
        profile["wall_loops"] = (
            "2"
            if n in ("cap", "coupon", "roundtrip") or n.endswith(("frame", "stator"))
            else "5"
        )
        profile["sparse_infill_density"] = "15%"
        if n.endswith("stator"):
            profile["wall_loops"] = "3"
        config["process"].write_text(json.dumps(profile))
        result = estimate.slice_stl(STL / (n + ".stl"), GCODE, config, m.P)
        if "error" in result and (GCODE / (n + ".3mf")).exists():
            import xml.etree.ElementTree as ET

            with zipfile.ZipFile(GCODE / (n + ".3mf")) as z:
                tree = ET.fromstring(z.read("Metadata/slice_info.config"))
                info = {
                    node.get("key"): node.get("value")
                    for node in tree.iter()
                    if node.get("key")
                }
                result.update(
                    seconds=int(info["prediction"]), grams=float(info["weight"])
                )
        print(n, result, flush=True)
        data[n] = result
        (OUT / "estimate.json").write_text(json.dumps(data, indent=2))


if __name__ == "__main__":
    if "slice" not in sys.argv:
        build()
    if "build" not in sys.argv:
        slices()
