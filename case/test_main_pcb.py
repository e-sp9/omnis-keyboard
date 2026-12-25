import pytest
from shapely import Polygon

from check import Report, locator_clearance, main_pcb_clearance
from omnis_case import assembly, fasteners, fixtures, geom, pcb, shell
from omnis_case.params import DEFAULT


@pytest.mark.parametrize("side", assembly.SIDES)
def test_locator_to_socket_lands(side):
    report = Report()
    locator_clearance(report, DEFAULT, assembly.layout(DEFAULT, side))
    assert DEFAULT.dowel_d + 2 * DEFAULT.key_pcb_gap == pytest.approx(1.682)
    assert not report.failures


def test_old_locator_is_too_close_to_turned_q():
    p = DEFAULT.with_(plate_locators=((-10.35, 15.25), DEFAULT.plate_locators[1]))
    report = Report()
    locator_clearance(report, p, assembly.layout(p, "left"))
    assert any("c0r2 のランドまで 0.177 mm" in error for error in report.failures)


@pytest.mark.parametrize("side", assembly.SIDES)
def test_fit_centres_clear_board_edges_holes_and_seats(side):
    p = DEFAULT
    lay = assembly.layout(p, side)
    bottom = fixtures.main_datum(p) - p.pcb_t
    # Keep all internal cuts, including the four holes of each handed switch.
    board = geom.planar_slice(fixtures.main_board(p, lay), bottom + p.pcb_t / 2)
    r, o = shell.frame(p, lay)
    supports = fasteners.supports(p, lay, relief=p.pcb_relief)
    seats = geom.planar_slice(geom.move(supports, r.T, -r.T @ o), bottom - p.pcb_relief - .0001)
    assert len(seats.geoms) == len(p.supports(side))
    bodies = pcb.snapshot(side)["bodies"]
    if side == "right":
        assert {"D18", "C11", "R36"} <= pcb.FIT_CENTRES[side].keys()
    for ref in pcb.FIT_CENTRES[side]:
        u, v, w, d, _, angle = bodies[ref]
        body = Polygon(geom.rect_corners(u, v, w, d, angle))
        assert board.contains_properly(body), ref
        assert body.distance(seats) >= .30, ref
        if side == "right" and ref == "D18":
            # Even the complete courtyard clears the diagonal by the copper margin.
            assert body.distance(board.exterior) >= .50


@pytest.mark.parametrize("side", ("left", "right"))
def test_main_pcb_requires_relief(side):
    p = DEFAULT
    lay = assembly.layout(p, side)
    board = shell.to_world(p, lay, fixtures.main_board(p, lay))
    report = Report()
    main_pcb_clearance(report, p, lay, assembly.base_world(p, side), board)
    assert not report.failures

    # Keep the same board and inspection datum, restoring only the old pad tops.
    old = assembly.base_world(p.with_(pcb_relief=0), side)
    report = Report()
    main_pcb_clearance(report, p, lay, old, board)
    assert any("1.76 mm" in failure and "干渉 0.000" not in failure for failure in report.failures)
