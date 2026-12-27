"""Fault injection for the removable bearing and the separate two-object plate."""

from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import pytest
import shapely as sh

import build_3mf as bs
import estimate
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


def test_companion_profile_is_scoped_to_the_pair():
    pair = bs.voice_journal_items()
    assert bs.object_settings(jr.PIN, bs.walls(pair)) == bs.object_settings(jr.PIN, bs.walls(bs.PLATES["04c_small_parts"]))
    with pytest.raises(ValueError, match="Mixed cap"):
        bs.walls(pair + [pair[-1]])


@pytest.mark.skipif(not (estimate.APP.exists() and estimate.PRESETS.exists()), reason="A1 mini presets required")
def test_pair_round_trip_and_corrupt_preset(tmp_path, monkeypatch):
    monkeypatch.setenv("OMNIS_SCRATCH", str(tmp_path))
    project = tmp_path / "pair.3mf"
    bs.voice_journal(project, bs.PROJECTS, bs.STL, bs.DEFAULT, False)
    with ZipFile(project) as z:
        entries = {name: z.read(name) for name in z.namelist()}
    config = ET.fromstring(entries[bs.CONFIG])
    voice, journal = config.findall("object")
    assert bs.metadata(voice)["name"] == "keycap_voice.stl"
    journal.find("metadata[@key='outer_wall_line_width']").set("value", "0.5")
    entries[bs.CONFIG] = bs.xml(config)
    bs.write_project(project, entries)
    with pytest.raises(ValueError, match="Object settings: left_wheel_journal"):
        bs.check_project(project, bs.voice_journal_items())
