"""Fault injection for the removable bearing and its production plate."""

from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import pytest
import shapely as sh

import build_3mf as bs
from omnis_case import journal_roads as jr


def fixture():
    """Two flat guide rails, a collar and a pin, including the root and tip relief."""
    def road(a, b):
        return np.array(a), np.array(b), .4, "Outer wall"

    layers = {}
    for i in range(1, 14):
        inset = .3 if i == 1 else 0
        r = {10: 1.88, 11: 2.02, 12: 2.02, 13: 1.92}.get(i, 3.25)
        if i <= 7:
            layers[i / 5] = [road((1.1+inset, -11), (4.9, -11)), road((7.6, -11), (13-inset, -11))]
            if i > 3:
                layers[i / 5].append(road((4.9, -11), (7.6, -11)))
        else:
            layers[i / 5] = [road((6.8, -11-r+.2), (6.8, -11+r-.2))]
    return layers


def test_deposited_pin_rejects_seam_and_early_stop():
    def measure(layers, x=6.60):
        return jr.measure(layers, (.4, sh.box(x, -18, 7, -4)), [2.13]*4, .2, .2)

    good = fixture()
    result = measure(good)
    assert result["torque_mNm"] == pytest.approx(.7575)
    with pytest.raises(ValueError, match="軸受溝"):
        measure(good, 6.43)
    with pytest.raises(ValueError, match="スラスト"):
        measure(good | {2.: good[1.8]})
    a, b, width, kind = good[2.2][0]
    with pytest.raises(ValueError, match="固定軸径"):
        measure(good | {2.2: good[2.2] + [(b, b+[0, .10], width, kind)]})
    with pytest.raises(ValueError, match="プレート間"):
        jr.compare(result, result | {"diameter_mm": 4.08})


def test_journal_cannot_share_a_cap_plate():
    for pair in (bs.corner_key_items(), [("keycap_voice", 77, 90)]):
        with pytest.raises(ValueError, match="Mixed cap"):
            bs.walls(pair + [(jr.PIN, 110, 90)])


def test_production_journal_corrupt_preset(tmp_path):
    project = bs.PROJECTS / "04c_small_parts.3mf"
    with ZipFile(project) as z:
        entries = {name: z.read(name) for name in z.namelist()}
    config = ET.fromstring(entries[bs.CONFIG])
    journal, = [obj for obj in config.findall("object") if bs.metadata(obj)["name"] == jr.PIN + ".stl"]
    journal.find("metadata[@key='outer_wall_line_width']").set("value", "0.5")
    entries[bs.CONFIG] = bs.xml(config)
    project = tmp_path / project.name
    bs.write_project(project, entries)
    with pytest.raises(ValueError, match="Object settings: left_wheel_journal"):
        bs.check_project(project, bs.PLATES[project.stem])
