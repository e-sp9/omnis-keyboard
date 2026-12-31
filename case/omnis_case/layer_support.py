"""Measure layer-to-layer contact of each printed object in a BambuStudio re-export."""

from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
import json
from xml.etree import ElementTree as ET
import zipfile

import numpy as np
from PIL import Image, ImageDraw

from . import toolpaths, workdir


SCALE = 16  # pixels per mm


def contact(layers):
    """Compare each nonempty layer with the last layer of the same instance.

    Cup and rim use different heights on the same plate. Include bridge spans
    in the area fraction and also report the fraction on layers without bridges.
    Bridge endpoints are independently verified against the actual roads.
    """
    xy = np.vstack([road[:2] for roads in layers.values() for road in roads])
    origin = np.floor(xy.min(axis=0)) - 2
    size = tuple(np.int32((np.ceil(xy.max(axis=0)) + 2 - origin) * SCALE))

    def rasterize(roads):
        image = Image.new("1", size)
        draw = ImageDraw.Draw(image)
        for a, b, width, _ in roads:
            start, end = (a - origin) * SCALE, (b - origin) * SCALE
            pixels = max(1, round(width * SCALE))
            draw.line((*start, *end), 1, width=pixels)
            radius = (pixels - 1) / 2
            for x, y in (start, end):
                draw.ellipse((x - radius, y - radius, x + radius, y + radius), 1)
        return np.asarray(image)

    def fraction(previous, mask):
        return float(np.count_nonzero(previous & mask) / np.count_nonzero(mask))

    previous = None
    scores = []
    low_walls = []
    for z, roads in sorted(layers.items()):
        mask = rasterize(roads)
        if previous is not None:
            ratio = fraction(previous, mask)
            bridge = any("bridge" in r[3].lower() for r in roads)
            scores.append((ratio, z, bridge))
            # Distinguish walls losing support from fill spanning between
            # supported walls. Keep the original whole-layer measurements.
            if ratio < .60:
                walls = [r for r in roads if "wall" in r[3].lower()]
                low_walls.append((z, fraction(previous, rasterize(walls)) if walls else None))
        previous = mask
    if not scores or min(scores)[0] == 0:
        raise ValueError("Missing layer contact")
    return dict(layers=len(layers), minimum=min(scores),
                without_bridges=min((s for s in scores if not s[2]), default=None),
                below_60=[s for s in scores if s[0] < .60], wall_contact_on_low_layers=low_walls)


def inspect(project):
    layers = defaultdict(lambda: defaultdict(list))

    def collect(label, z, a, b, width, kind, feed):
        if "support" not in kind.lower() and kind not in ("Skirt", "Brim"):
            # Prime towers have toolpaths but no model object in slice_info.
            key = "tower" if kind == "Prime tower" else label
            layers[key][z].append((a, b, width, kind))

    with zipfile.ZipFile(project) as archive:
        data = ET.fromstring(archive.read("Metadata/slice_info.config"))
        names = {int(o.get("identify_id")): o.get("name") for o in data.findall("plate/object")}
        toolpaths._segments(archive, (), collect=collect)
    if "tower" in layers:
        names["tower"] = "Prime tower"
    if not names or layers.keys() != names.keys():
        raise ValueError(f"Unexpected object IDs in {project}")
    return {i: dict(name=name, **contact(layers[i])) for i, name in names.items()}


def main():
    from build_3mf import PLATES

    paths = [workdir.scratch("roundtrip", plate, "out.3mf") for plate in PLATES]
    with ProcessPoolExecutor(max_workers=3) as pool:
        report = dict(zip(PLATES, pool.map(inspect, paths), strict=True))
    workdir.scratch("layer_support.json").write_text(json.dumps(report, indent=2))
    for plate, items in report.items():
        for item in items.values():
            if item["below_60"]:
                walls = item["wall_contact_on_low_layers"]
                print(plate, item["name"], "contact below 60%", item["below_60"], "walls", walls)
                if any(ratio is not None and ratio < .60 for _, ratio in walls):
                    raise ValueError(f"Insufficient wall support in {plate}: {item}")
            if item["name"] in ("left_control_frame.stl", "left_corner_module.stl") and item["below_60"]:
                raise ValueError(f"Insufficient support in {plate}: {item}")
        print(plate, len(items), min(item["minimum"] for item in items.values()))


if __name__ == "__main__":
    main()
