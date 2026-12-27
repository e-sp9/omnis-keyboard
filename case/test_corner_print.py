"""Negative controls for the delivered left module, bezel and upper case."""

from pathlib import Path

import numpy as np
import pytest

import build
import check
from omnis_case import (
    assembly, cap_roads, geom, left_checks, left_sections, satellite_checks,
    satellite_roads, shell,
)
from omnis_case.params import DEFAULT as P, HEIGHT


def solid(name):
    return check.load_manifold(Path(__file__).parent / "stl" / f"{name}.stl")[1]


def test_voice_return_includes_all_layers():
    module = solid("left_corner_module")
    cap = solid("keycap_voice")

    def failures(frame):
        rep = check.Report()
        left_checks.voice_fit(rep, P, cap, frame.translate((0, 0, -HEIGHT - P.control_rise)), module)
        return " ".join(rep.failures)

    frame = solid("left_control_frame")
    assert not failures(frame)
    # Reproduce the previous roof, including its slope, only on the insertion ring.
    x = P.corner_keys[2][2]
    arch = geom.section([(x - 222, -55), (x + 222, -55), (x + .68, 32.02), (x - .68, 32.02)])
    cut = geom.rect(0, 0, 90, 90) - geom.grow(arch, -.20)
    assert "肉厚" in failures(frame - geom.prism(cut, 1.44, 3.4))
    assert "分断" in failures(frame - geom.box(-1, 1, 28, 34, 3.2, 3.4))


def test_return_beads():
    def line(y):
        return np.array([-12, y]), np.array([14, y]), .45, "Outer wall"

    layers = {i / 5: [line(30), line(30.4)] for i in range(8, 18)}
    assert satellite_roads.voice_return(layers, P) == 2
    layers[3.4] = [line(30)]
    with pytest.raises(ValueError, match="造形線 1 本"):
        satellite_roads.voice_return(layers, P)
    layers[3.4] = [line(30), line(31)]
    with pytest.raises(ValueError, match="分断"):
        satellite_roads.voice_return(layers, P)


def test_voice_pad_margins():
    cap_roads.voice_clearance(.177, .312, .906)
    for gaps in ((.080, .312, .906), (.177, .128, .906), (.177, .312, 1.448)):
        with pytest.raises(ValueError, match="voice clearance"):
            cap_roads.voice_clearance(*gaps)


def test_narrow_encoder_tongue():
    board = tuple((x, 6.76 if y == 7.15 else y) for x, y in P.corner_board)
    rep = check.Report()
    satellite_checks.check_edges(rep, P.with_(corner_board=board))
    assert any("首幅" in message for message in rep.failures)


@pytest.mark.parametrize("rib", [
    (9.0, 9.25, 27.1, 28.6, 0, 1.6),
    (-10.95, -10.70, 6.90, 7.15, 5.45, 13.2),
    (-10.95, -10.70, 10.37, 10.62, 5.45, 13.2),
    (7.54, 7.79, 28.74, 28.99, 5.45, 13.2),
    (19.80, 20.05, -23.90, -23.10, 2.9, 3.6),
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
    ceiling = module - geom.box(-28, -20, -9, -3, -1, 3.5)
    assert "コーナー座の張り出し" in failures("left_corner_module", ceiling)
    frame = solid("left_control_frame")
    assert not failures("left_control_frame", frame)
    ledge = frame + geom.box(26.5, 28.2, -6, -2, .4, 1)
    assert "ドラム窓" in failures("left_control_frame", ledge)
    base = solid("left_base")
    assert not failures("left_base", base)
    r, o = shell.ball_cup_frame(P, assembly.layout(P, "left"))
    cut = geom.move(geom.box(-5, 5, 31, 33, -2, 0), r, o)
    assert "左の窓上部" in failures("left_base", base - cut.translate((0, 0, -P.foot_h)))
