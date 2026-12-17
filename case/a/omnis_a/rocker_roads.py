"""Inspect actual bead widths and support immediately below the magnet bridges and pins.

    python -m omnis_a.rocker_roads "$OMNIS_SCRATCH/print12"
"""

import json
from pathlib import Path
import sys
import zipfile

from manifold3d import CrossSection
import numpy as np

from . import door, geom, rear_roads, toolpaths
from .params import DEFAULT


def bridge(layers, bounds, side, base, p):
    x0, x1, y0, y1, z0, z1 = bounds
    if side < 0:
        x0, x1 = -x1, -x0
    c = np.array([(x0+x1)/2, (y0+y1)/2])
    window = (x0-2, y0-2, x1+2, y1+2)
    roof = round(z1+p.foot_extra+(.2 if not base else 1.6), 3)
    before = rear_roads.ink(layers[round(roof-p.layer, 3)], c, window)
    after = rear_roads.ink(layers[roof], c, window)
    target = geom.rect(0, 0, x1-x0-.02, y1-y0-.02)
    # The slicer may place the bridge start beyond the short wall.
    ends = missing = 0
    for a, b, w, kind in layers[roof]:
        if kind != "Bridge" or np.linalg.norm(a-b) < 1:
            continue
        m = (a+b)/2
        if not (x0 < m[0] < x1 and y0 < m[1] < y1):
            continue
        for point in (a, b):
            ends += 1
            end = CrossSection.circle(w/2, 32).translate(point-c)
            missing += int((end ^ before).is_empty())
    residual = target-after
    for dz in (.2, .4):
        residual -= rear_roads.ink(layers[round(roof+dz,3)], c, window)
    # The wall facing the other magnet must remain at least two lines thick.
    facing = x1 if base == (side == 1) else x0
    normal = 1 if facing == x1 else -1
    counts = [toolpaths._walls(layers[round(z+p.foot_extra, 3)],
                               (facing-.1*normal,c[1]), (facing+1.15*normal,c[1]), .08)
              for z in np.arange(z0+p.layer, z1+.001, p.layer)]
    return dict(roof_z=roof, ends=ends, missing=missing, layers=len(counts), min_walls=min(counts),
                hole_before_mm2=round((target-before).area(), 5), hole_after_mm2=round((target-after).area(), 5),
                hole_3_layers_mm2=round(residual.area(), 5))


def inspect(folder, name, p=DEFAULT):
    with zipfile.ZipFile(folder / (name+".3mf")) as archive:
        layers, support = toolpaths._segments(archive, None)
    first = rear_roads.ink(layers[p.layer], np.zeros(2), (-120, -65, 120, 65))
    result = dict(name=name, contact_mm2=round(first.area(), 2), patches=len(first.decompose()),
                  support=support, layers=len(layers))
    if name == "battery_strap":
        return result
    base = name != "battery_door"
    side = -1 if name == "right_foot" else 1
    boxes = door.magnet_boxes(p, door.MAGNET_FIT)["base" if base else "lid"]
    result["bridges"] = [bridge(layers, bounds, side, base, p) for bounds in boxes]
    if base:
        f = door.frame(p)
        x = side*f.xh
        pins = {}
        for y, direction in ((f.y0-f.gap,1), (f.y1+f.gap,-1)):
            for u in (.1, .36, .52, .7, .9):
                v = y+direction*u
                pins.setdefault(str(u), []).append([
                    toolpaths._walls(layers[z], (x-1.3,v), (x+1.3,v), .08)
                    for z in (1., 1.2, 1.4, 1.6, 1.8, 2.)])
        result["pin_sections"] = pins
    return result


def main(folder):
    failures = []
    for name in ("left_foot", "right_foot", "door_fit_test", "battery_door", "battery_strap"):
        record = inspect(Path(folder), name)
        print(json.dumps(record))
        if record["patches"] != 1 or record["support"] or not record["contact_mm2"]:
            failures.append(name + " contact")
        for b in record.get("bridges", ()):
            if b["missing"] or not b["ends"] or b["hole_after_mm2"] > .01 or b["min_walls"] < 2:
                failures.append(name + " roof")
        if "pin_sections" in record:
            # Two roads through the central layers at 0.70 mm from the wall.
            if min(v for pin in record["pin_sections"]["0.7"] for v in pin[2:4]) < 2:
                failures.append(name + " pin")
    if failures:
        raise SystemExit(", ".join(failures))


if __name__ == "__main__":
    main(sys.argv[1])
