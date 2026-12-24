"""Corrupt the distributed keycap project without changing its geometry or settings."""

from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import pytest

import build_3mf as bs
import cap_seams
from omnis_case import cap_roads, cap_stand, keycaps

NAME = "06_keycaps"
PROJECT = bs.PROJECTS / f"{NAME}.3mf"


def test_release_paint():
    bs.check_project(PROJECT, bs.PLATES[NAME])


@pytest.mark.parametrize("defect", ["missing", "reversed", "one_on_top", "on_stand"])
def test_bad_paint(tmp_path, defect):
    with ZipFile(PROJECT) as archive:
        entries = {path: archive.read(path) for path in archive.namelist()}
    component = ET.fromstring(entries[bs.MODEL]).find(".//{*}component")
    path = component.get(bs.P_PATH).lstrip("/")
    model = ET.fromstring(entries[path])
    triangles = model.find(".//{*}triangles")
    if defect == "missing":
        for t in triangles:
            t.attrib.pop("paint_seam", None)
    elif defect == "reversed":
        for t in triangles:
            if value := t.get("paint_seam"):
                t.set("paint_seam", {"4": "8", "8": "4"}[value])
    else:
        # Independent landmarks: a patch of the dish and the underside of the pad.
        kind = keycaps.KINDS[bs.PLATES[NAME][0][0]]
        points = np.array([[float(v.get(k)) for k in "xyz"] for v in model.find(".//{*}vertices")])
        points += np.fromstring(component.get("transform"), sep=" ")[9:]
        centres = points[[[int(t.get(k)) for k in ("v1", "v2", "v3")] for t in triangles]].mean(1)
        if defect == "one_on_top":
            local = cap_roads.to_key((kind, 0, 0), centres)
            target = [4, 0, keycaps.height(kind, 4., 0.)]
            triangle = triangles[np.linalg.norm(local - target, axis=1).argmin()]
            assert triangle.get("paint_seam") == "8"
        else:
            triangle = triangles[centres[:, 1].argmax()]
            assert triangle.get("paint_seam") is None
        triangle.set("paint_seam", "4")
    entries[path] = bs.xml(model)
    damaged = tmp_path / PROJECT.name
    bs.write_project(damaged, entries)
    with pytest.raises(ValueError, match="paint_seam"):
        bs.check_project(damaged, bs.PLATES[NAME])


def test_dish_loop_is_rejected():
    item = ("c1", 90, 90)
    # Construct a closed perimeter from the actual section through the dish.
    mid = 8.0
    section = cap_stand.outline(cap_roads.key_solid(item), mid).buffer(-0.25)
    ring = max(section.geoms, key=lambda p: p.area) if hasattr(section, "geoms") else section
    xy = list(ring.exterior.coords)[:-1]
    start = min(range(len(xy)), key=lambda i: xy[i][1])
    xy = xy[start:] + xy[:start] + [xy[start]]
    roads = [(a, b, 0.5, "Outer wall", 30.) for a, b in zip(xy, xy[1:])]
    layers = {mid - 0.04: [], mid + 0.04: roads}
    with pytest.raises(ValueError, match="exterior seams"):
        cap_seams.check_seams(layers, item)
