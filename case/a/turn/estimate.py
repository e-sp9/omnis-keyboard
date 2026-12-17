"""Plate replay and local checks of actual A1 mini toolpaths, without printer I/O."""

import json
import sys
import zipfile
from collections import defaultdict
from xml.etree import ElementTree as ET

import numpy as np

import build_3mf
import estimate
from omnis_a import pad_checks, rear_roads, toolpaths, workdir

from .build import OUT, fingerprint
from .geometry import Y, p

WORK = workdir.scratch("turn-slice")


def bridges(layers):
    bad, count = [], 0
    for z, roads in sorted(layers.items()):
        previous = layers.get(round(z - 0.2, 3), [])
        if not any(r[3] == "Bridge" for r in roads):
            continue
        if previous:
            a0, b0, w0, _ = zip(*previous)
            start = np.asarray(a0)
            delta = np.asarray(b0) - start
            dd = np.maximum((delta**2).sum(axis=1), 1.0e-16)
        for a, b, width, kind in roads:
            if kind != "Bridge" or np.linalg.norm(b - a) < 1:
                continue
            for pt in (a, b):
                count += 1
                if previous:
                    q = pt - start
                    along = ((q * delta).sum(axis=1) / dd).clip(0, 1)
                    d2 = ((q - along[:, None] * delta) ** 2).sum(axis=1)
                    if np.any(d2 < ((np.asarray(w0) + width) / 2) ** 2):
                        continue
                bad.append((z, *pt.tolist()))
    return count, bad


def audit(layers, name, support=0):
    island = rear_roads.floating_islands(layers, 0.2)
    count, bad = bridges(layers)
    data = {
        "support_lines": support,
        "first_mm2": rear_roads.ink(
            layers[0.2], np.zeros(2), (-200, -200, 200, 200)
        ).area(),
        "layers": len(layers),
        "islands": island,
        "bridge_ends": count,
        "unsupported": bad,
    }
    side, part = name.split("_")
    sign = 1 if side == "left" else -1
    if part == "spring":
        data["spring_perimeters"] = min(
            toolpaths._walls(layers[z], (sign * 6.4, 7.55), (sign * 6.4, 9.22), 0.1)
            for z in layers
            if z <= 1.2
        )
    if part == "foot":
        normal = {
            z: [(a + [0, Y], b + [0, Y], w, k) for a, b, w, k in lines]
            for z, lines in layers.items()
            if z <= 0.8
        }
        data["pads"] = pad_checks.bridge_ends(normal, name, p)
    return data


def read(z, name, p, stl):
    layers, support = toolpaths._segments(z, None)
    return audit(layers, name, support)


def preset():
    WORK.mkdir(parents=True, exist_ok=True)
    settings = {}
    for k, n in [
        ("machine", estimate.MACHINE),
        ("process", estimate.PROCESS),
        ("filament", estimate.FILAMENT),
    ]:
        data = estimate.resolve(k, n)
        if k == "process":
            data["enable_support"] = "0"
        settings[k] = WORK / (k + ".json")
        settings[k].write_text(json.dumps(data))
    return settings


def coupon():
    items = [
        ("left_" + name, x, y)
        for name, x, y in [
            ("coupon", 63, 90),
            ("lid", 102, 90),
            ("saddle", 130, 66),
            ("cam", 130, 96),
            ("knob", 130, 120),
            ("spring", 130, 138),
        ]
    ]
    name = "turn_black_fit"
    build_3mf.generate(WORK, OUT, name, items, OUT)
    project = OUT / (name + ".3mf")
    offsets = build_3mf.check_project(project, items)
    sliced = build_3mf.slice_project(project, WORK / "replay")
    with zipfile.ZipFile(sliced) as z:
        plate = ET.fromstring(z.read("Metadata/slice_info.config")).find("plate")
        meta = build_3mf.metadata(plate)
        objects = {}
        for obj, (part, _, _), offset in zip(
            plate.findall("object"), items, offsets, strict=True
        ):
            assert obj.get("name") == part + ".stl"
            objects[int(obj.get("identify_id"))] = (
                part,
                np.array(offset),
                defaultdict(list),
            )

        def collect(label, level, a, b, w, kind, feed):
            _part, origin, layers = objects[label]
            layers[level].append((a - origin, b - origin, w, kind))

        _, support = toolpaths._segments(z, (), collect=collect)
        results = {part: audit(layers, part) for part, _, layers in objects.values()}
    warn = json.loads((sliced.parent / "result.json").read_text())["sliced_plates"][0][
        "warning_message"
    ]
    return {
        "grams": float(meta["weight"]),
        "seconds": int(meta["prediction"]),
        "parts": results,
        "warning": warn,
        "support": support,
    }


def main():
    settings = preset()
    report = {"fingerprint": fingerprint(), "parts": {}}
    print(report["fingerprint"])
    for path in sorted(OUT.glob("*.stl")):
        if len(sys.argv) > 1 and path.stem not in sys.argv[1:]:
            continue
        settings = preset()
        if path.stem.endswith("_foot"):
            process = json.loads(settings["process"].read_text())
            process.update(
                sparse_infill_density="45%" if path.stem == "right_foot" else "15%",
                sparse_infill_pattern="crosshatch",
            )
            settings["process"].write_text(json.dumps(process))
        if path.stem == "right_coupon":
            process = json.loads(settings["process"].read_text())
            process.update(
                sparse_infill_density="98%", sparse_infill_pattern="rectilinear"
            )
            settings["process"].write_text(json.dumps(process))
        r = estimate.slice_stl(path, WORK, settings, p, inspector=read)
        report["parts"][path.stem] = r
        print(path.stem, str(r)[:600], flush=True)
    if len(sys.argv) == 1:
        preset()
        report["plate"] = coupon()
        print(report["plate"])
        (WORK / "report.json").write_text(json.dumps(report, indent=1))
        if (
            any(
                o.get("error")
                or o.get("islands")
                or o.get("unsupported")
                or o.get("spring_perimeters", 2) < 2
                for o in [*report["parts"].values(), *report["plate"]["parts"].values()]
            )
            or report["plate"]["warning"]
            or report["plate"]["support"]
        ):
            raise SystemExit("Turn: unresolved print checks, see report.json")


if __name__ == "__main__":
    main()
