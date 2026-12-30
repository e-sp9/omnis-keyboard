"""Negative controls for the delivered left module, bezel and upper case."""

from pathlib import Path

import numpy as np
import pytest

import build
import shapely as sh
import check
from omnis_case import (
    cap_roads, geom, left_sections, satellite_checks,
    satellite_roads,
)
from omnis_case.params import DEFAULT as P


def solid(name):
    return check.load_manifold(Path(__file__).parent / "stl" / f"{name}.stl")[1]


def test_window_web_at_intermediate_height():
    frame = solid("left_control_frame")
    assert left_sections.bezel_layers(frame, P) == pytest.approx(.82755, abs=.001)
    # Remove material on the shared rail only within a single 0.08 mm layer.
    for x in (-10, 10):
        notch = geom.box(x - .4, x + .4, 12.45, 13.03, .68, .76)
        with pytest.raises(ValueError, match="肉厚"):
            left_sections.bezel_layers(frame - notch, P)
    with pytest.raises(ValueError, match="分断"):
        left_sections.bezel_layers(frame - geom.box(-11, -9, 12., 14.5, 1.2, 1.3), P)


def test_return_beads():
    frame = solid("left_control_frame")
    section = geom.planar_slice(frame, 2.)
    left_sections.bezel_width(section, P, 2.)
    x = -P.latch_land - P.latch_clearance - P.latch_t / 2
    y = P.rear_latch_y[0]
    # One 0.48 mm road in place of the full-width tongue.
    band = sh.box(x-3, y-1, x+3, y+1)
    line = (np.array([x, y-1.2]), np.array([x, y+1.2]), .48, "Outer wall")
    from omnis_case import roof_audit
    with pytest.raises(ValueError, match="肉厚"):
        left_sections.bezel_width((section - band) | roof_audit.ink([line]), P, 2.)
    with pytest.raises(ValueError, match="分断"):
        left_sections.bezel_width(section - band, P, 2.)
    with pytest.raises(ValueError, match="欠層"):
        satellite_roads.bezel_webs({.20: [line]}, P)


def test_voice_pad_margins():
    cap_roads.voice_clearance(.177, .312, .906)
    for gaps in ((.080, .312, .906), (.177, .128, .906), (.177, .312, 1.448)):
        with pytest.raises(ValueError, match="voice clearance"):
            cap_roads.voice_clearance(*gaps)


def test_macro_socket_land():
    board = tuple((-24.85 if x == -24.98 else x, y) for x, y in P.corner_board)
    rep = check.Report()
    satellite_checks.check_edges(rep, P.with_(corner_board=board))
    assert any("ランドから外形" in message for message in rep.failures)


@pytest.mark.parametrize("rib", [
    (9.0, 9.25, 27.1, 28.6, 0, 1.6),
    (-10.95, -10.70, 6.90, 7.15, 5.45, 13.2),
    (-10.95, -10.70, 10.37, 10.62, 5.45, 13.2),
    (-16.8, -16.55, -10., -9., 0., 3.2),
    (-16.8, -16.55, 2.0, 3.0, 0., 3.2),
])
def test_thin_ribs(rib):
    module = solid("left_corner_module")
    fin = geom.box(*rib)
    assert (fin - module).volume() > .001
    rep = check.Report()
    left_sections.inspect(rep, module + fin, P, True)
    assert rep.failures


def test_overhangs(monkeypatch):
    def failures(name, shape):
        monkeypatch.setattr(check, "PRINTED", [name])
        rep = check.Report()
        check.printing(rep, {name: build.to_trimesh(shape)}, {name: name})
        return " ".join(rep.failures)

    module = solid("left_corner_module")
    assert not failures("left_corner_module", module)
    ceiling = module - geom.box(22, 27, -9, -3, -1, 3.5)
    assert "コーナー座の張り出し" in failures("left_corner_module", ceiling)
    frame = solid("left_control_frame")
    assert not failures("left_control_frame", frame)
    ledge = frame + geom.box(-4., 4., -12, -10, .4, 1)
    assert "ドラム窓" in failures("left_control_frame", ledge)
