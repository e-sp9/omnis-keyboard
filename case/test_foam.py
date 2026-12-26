"""Faults in the STL, the *printed* contours, and point contacts with keep-outs."""

from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import shapely as sh
from shapely.affinity import translate

import check
import foam_fem
from omnis_case import assembly, fasteners, foam, foam_checks as audit, geom, plate, plate_audit, shell
from omnis_case.params import DEFAULT as P

STL = Path(__file__).parent / "stl"


@pytest.mark.parametrize("side", assembly.SIDES)
def test_plate_and_sheets(side):
    lay = assembly.layout(P, side)
    _, mesh = check.load_manifold(STL / f"{side}_plate.stl")
    audit.check_plate(P, lay, mesh)
    for kind, area, height in (("plate", 116.32, .8), ("floor", 240., 3.)):
        path = foam.FOLDER / f"{side}_{kind}.svg"
        assert path.read_bytes() == foam.sheet(side, kind)
        region = foam.read(side, kind)
        assert region.area == pytest.approx(area)
        piece = foam.installed(P, lay, kind, region)
        assert piece.volume() == pytest.approx(height * area)
        assert audit.clearance(piece, {"RF": audit.antenna(P, lay), "motion": audit.battery_sweep()}) == 0


@pytest.mark.parametrize("fault", ["too deep", "boss", "missing", "locator", "thin roof"])
def test_reject_milled_plate(fault):
    lay = assembly.layout(P, "left")
    _, mesh = check.load_manifold(STL / "left_plate.stl")
    if fault == "missing":
        mesh += geom.prism(plate.pockets(), 0, 1)
    elif fault == "too deep":
        mesh -= geom.prism(plate.pockets(), -.1, .85)
    elif fault == "thin roof":
        mesh -= geom.prism(plate.pockets(), 1.3, 8)
    else:
        u, v = (P.plate_screws if fault == "boss" else P.plate_locators)[0]
        mesh -= geom.prism(geom.rect(u, v, 5, 5), -.1, .1)
    with pytest.raises(ValueError, match="outside pockets|missing pocket|added material"):
        audit.check_plate(P, lay, mesh)


def test_reject_one_corner_on_margin_or_beyond():
    safe = sh.box(0, 0, 10, 10)
    for x in (9.75, 10., 10.01):
        with pytest.raises(ValueError, match="Cut edge"):
            audit.fits(sh.Polygon([(1, 2), (x, 3), (2, 4)]), safe, .25)


def test_svg_readback_rejects_one_shifted_cut(tmp_path):
    path = tmp_path / "left_plate.svg"
    tree = ET.parse(foam.FOLDER / path.name)
    poly = tree.find("{*}g[@id='cut']/{*}polygon")
    coords = poly.get("points").split()
    x, y = map(float, coords[0].split(","))
    coords[0] = f"{x+1},{y}"
    poly.set("points", " ".join(coords))
    tree.write(path)
    safe = geom.planar_slice(geom.prism(plate.pockets(), 0, 1), .5)
    with pytest.raises(ValueError, match="Cut edge"):
        audit.fits(foam.read("left", "plate", tmp_path), safe, .30)


@pytest.mark.parametrize("name", ["RF", "switch_lower", "screw", "motion"])
def test_reject_shifted_piece(name):
    lay = assembly.layout(P, "left")
    if name == "motion":
        piece = foam.installed(P, lay, "floor", translate(foam.read("left", "floor"), -71, 0))
        obstacle = audit.battery_sweep()
    else:
        region = foam.read("left", "plate")
        if name == "RF":
            moved = translate(region, 0, -7)
            obstacle = audit.antenna(P, lay)
        elif name == "switch_lower":
            moved = translate(region, -7.5, 17.1)
            obstacle = assembly.half(P, "left", knurl=False)[name]
        else:
            moved = translate(region, -9.8, 3.)
            obstacle = fasteners.shaft(2., -3., 0., P.plate_screws[0])
            obstacle = shell.to_world(P, lay, obstacle)
        piece = foam.installed(P, lay, "plate", moved)
    with pytest.raises(ValueError, match=name + " interference"):
        audit.clearance(piece, {name: obstacle})


def test_reject_zero_volume_vertex_contact():
    cube = geom.box(0, 1, 0, 1, 0, 1)
    with pytest.raises(ValueError, match="clearance"):
        audit.clearance(cube, {"corner": cube.translate((1, 1, 1))})


def test_reject_missing_roof_layer():
    with pytest.raises(ValueError, match="Missing pocket layer"):
        plate_audit.roofs({.2: [], .4: [], .6: [], .8: [], 1.2: []}, "left_plate", P)


def test_plate_element_rigid_tilt_and_constant_curvature():
    h, e, nu = .5, 3000., .35
    x, y = foam_fem.CORNERS.T * (h/2)
    bend, shear = foam_fem.matrices(h, e, nu)
    one = np.ones(4)
    tilt = np.column_stack((one + 2*x - y, 2*one, -one)).ravel()
    assert np.allclose((bend + shear) @ tilt, 0.)
    cylinder = np.column_stack((x**2/2, x, 0*x)).ravel()
    assert np.allclose(shear @ cylinder, 0.)
    assert cylinder @ bend @ cylinder == pytest.approx(h**2 * e / (12 * (1 - nu**2)))


def test_pressure_and_supported_key_response():
    lay = assembly.layout(P, "left")
    deck = plate.plate(P, lay)
    model = foam_fem.Model(deck, .5, 3000., .35)
    loads = [(pad, pad.area*.013) for pad in foam.read("left", "plate").geoms]
    assert sum(force for _, force in loads) == pytest.approx(1.51216)
    assert 0 < abs(model.load(loads)).max() < .001
    supported = foam_fem.Model(deck, .5, 3000., .35, seat=True)
    for _, peak in foam_fem.key_deflection(supported, lay.keys, True).values():
        assert 0 < peak < P.sw_clip - P.clip_t


def test_reject_missing_red_contour(tmp_path):
    path = tmp_path / "right_plate.svg"
    tree = ET.parse(foam.FOLDER / path.name)
    cut = tree.find("{*}g[@id='cut']")
    cut.remove(cut[0])
    tree.write(path)
    with pytest.raises(ValueError, match="Invalid cut"):
        foam.read("right", "plate", tmp_path)


def test_ribbon_overlap_and_missing_end():
    ring = np.array([[0, 1, 1], [2, 1, 1], [2, 1, 0], [0, 1, 0]])
    ribbon = audit.cable(np.stack((ring, ring - [0, 1, 0])))
    assert ribbon.volume() == pytest.approx(2.)
    with pytest.raises(ValueError, match="FFC interference"):
        audit.clearance(geom.box(1, 3, 0, 1, 0, 1), {"FFC": ribbon})
    with pytest.raises(ValueError, match="cross sections"):
        audit.cable(ring[None])


def test_latch_motion_excludes_rigid_tilt():
    lay = assembly.layout(P, "left")
    deck = foam_fem.Model(plate.plate(P, lay), .5, 3000., .35, seat=True)
    key = lay.keys[0]
    loads = dict(foam_fem.key_loads(key))
    rigid = deck.xy @ [0.003, -0.002] + .7
    assert foam_fem.latch_distortion(deck, loads, rigid) == pytest.approx(0.)
    for name, (_, peak) in foam_fem.key_deflection(deck, lay.keys, False).items():
        if "distortion" in name:
            assert 0 < peak < P.sw_clip - P.clip_t
