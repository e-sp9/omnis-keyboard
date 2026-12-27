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
    assert sum(cap_seams.FRONT_LIMIT.get(keycaps.KINDS[part], 0)
               for part, _, _ in bs.PLATES[NAME]) == 8


@pytest.mark.parametrize("defect", ["missing", "reversed", "one_on_top", "on_stand"])
@pytest.mark.parametrize("index", [0, -1, -6], ids=["1u", "voice", "macro"])
def test_bad_paint(tmp_path, defect, index):
    with ZipFile(PROJECT) as archive:
        entries = {path: archive.read(path) for path in archive.namelist()}
    component = ET.fromstring(entries[bs.MODEL]).findall(".//{*}component")[index]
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
        kind = keycaps.KINDS[bs.PLATES[NAME][index][0]]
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


def loop(points, width=0.5):
    return [(a, b, width, "Outer wall", 30.) for a, b in zip(points, points[1:] + points[:1])]


def layer(mid, roads):
    return {mid - 0.04: [], mid + 0.04: roads}


@pytest.mark.parametrize("name", ["c1", "thumb_sub", "thumb_main"])
def test_side_wall_is_rejected(name):
    x = keycaps.WIDTH[name] / 2 - 0.37
    roads = loop([(x, -6.5), (x, -6.3), (x - 0.1, -6.3)])
    with pytest.raises(ValueError, match="exterior seams"):
        cap_seams.check_seams(layer(8., roads), (name, 0, 0))


@pytest.mark.parametrize("name, points, width, limit", [
    # At Z15.40 the first bead is closer to the cavity than the outer face.
    ("thumb_sub", [(-7.698, -6.164), (-7.678, -6.134), (-7.658, -6.105)], 0.653028, 1),
    # The main thumb also has a zero-area return stroke at the other corner.
    ("thumb_main", [(9.801, -6.507), (9.834, -6.438), (9.868, -6.370), (9.834, -6.438)], 0.59937, 2),
])
def test_front_corner_counts_toward_limit(name, points, width, limit, monkeypatch):
    item = (name, 0, 0)
    roads = loop(points, width)
    seams = cap_seams.check_seams(layer(15.36, roads), item)
    assert len(seams["exposed"]) == 1
    assert not seams["covered"]
    monkeypatch.setattr(cap_seams, "outer_seams", lambda layers, item: seams)
    seams["exposed"] *= limit
    cap_seams.check_seams({}, item)
    seams["exposed"].append(seams["exposed"][0])
    with pytest.raises(ValueError, match="exterior seams"):
        cap_seams.check_seams({}, item)


def test_front_corner_above_height_limit_is_rejected(monkeypatch):
    name = "thumb_sub"
    item = (name, 0, 0)
    x = keycaps.WIDTH[name] / 2 - keycaps.CORNER / 2
    y = -keycaps.depth(name) / 2 + keycaps.CORNER / 2
    hem = keycaps.hem(name)
    seams = {"exposed": [(x, y, hem + 0.60)], "hem": [], "covered": []}
    monkeypatch.setattr(cap_seams, "outer_seams", lambda layers, item: seams)

    cap_seams.check_seams({}, item)
    seams["exposed"] = [(x, y, hem + 0.70)]
    with pytest.raises(ValueError, match="exterior seams"):
        cap_seams.check_seams({}, item)


@pytest.mark.parametrize("later_width, covered", [(0.52, True), (0.48, False)])
def test_return_stroke_needs_full_start_coverage(later_width, covered):
    item = ("c1", 0, 0)
    roads = loop([(7.84, -6.5), (7.86, -6.3)])
    roads.append(((7.84, -7.), (7.84, -6.), later_width, "Inner wall", 30.))
    layers = layer(8., roads)
    seams = cap_seams.outer_seams(layers, item)
    assert len(seams["covered"]) == int(covered)
    assert len(seams["exposed"]) == int(not covered)
    if covered:
        cap_seams.check_seams(layers, item)
    else:
        with pytest.raises(ValueError, match="exterior seams"):
            cap_seams.check_seams(layers, item)


@pytest.mark.parametrize("name, start, limit", [
    ("thumb_sub", (7.988, -5.197), 3),
    ("c1", (7.988, -5.197), 3),
])
def test_hem_limit(name, start, limit):
    item = (name, 0, 0)
    roads = loop([start, (start[0] - 0.1, start[1] - 0.1)])
    layers = {7.96: []}
    for i in range(limit):
        layers[8.04 + i * 0.08] = roads
    assert len(cap_seams.check_seams(layers, item)["hem"]) == limit
    layers[8.04 + limit * 0.08] = roads
    with pytest.raises(ValueError, match="exterior seams"):
        cap_seams.check_seams(layers, item)
