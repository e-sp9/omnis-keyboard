"""Mutate delivered geometry in memory, never the release files."""

from functools import cache

import numpy as np
import pytest
import shapely as sh

import check
import corner_fit as fit
import print_fit as pf
from omnis_case import bezel, ceramic, geom as g, left_corner as corner
from omnis_case.params import DEFAULT as P


@cache
def solid(name):
    return check.load_manifold(check.HERE / "stl" / (name + ".stl"))[1]


def layers(m):
    return list(pf.layers(m, .2, .2))


def journal():
    return solid(pf.PIN).translate((0, 0, -corner.JOURNAL_BED)).rotate((0, -90, 0))


def test_release():
    report = check.Report()
    radial = pf.inspect(report, P, solid)
    fit.inspect(report, P, solid, radial)
    assert not report.failures
    assert .08 < radial < .14


def test_variable_layers():
    schedules = pf.schedules()
    for key, a, b in [(pf.bs.BEZEL, .2, .28), ("right_ball_cup", 19.6, 19.68),
                      ("right_ball_bezel", 1.2, 1.45), ("right_ball_bezel", 1.45, 1.6)]:
        assert any(lo == a and hi == b for lo, hi, _ in pf.layers(solid(key), *schedules[key]))


def test_positive_cad_gap_turns_into_preload():
    # The flange ends 0.05 short of the drum but its last occupied
    # mid-section at 2.1 fills to 2.2. At 0.2 pitch the overlap is 0.04.
    _, origin = corner.dial_frame(P)
    flange = g.prism(g.rect(6.8, -8.2, .3, .3), 1.6, 2.11)
    pin = solid(pf.PIN) + flange
    wheel = solid(pf.WHEEL)
    assembled = g.move(corner.dial_print(P, wheel), *corner.dial_frame(P))
    assert (corner.JOURNAL_BED - 2.11) - (origin[0] + P.dial_t) == pytest.approx(.05)
    assert assembled.min_gap(journal() + flange.translate((0, 0, -corner.JOURNAL_BED))
                             .rotate((0, -90, 0)), 1) == pytest.approx(.05, abs=1e-5)
    with pytest.raises(ValueError, match="軸方向の接触 -0.0400"):
        pf.bearing(P, layers(pin), layers(wheel))


@pytest.mark.parametrize("fault", ["square", "wall", "floor", "bezel"])
def test_slide(fault):
    pin, module, frame = map(solid, [pf.PIN, pf.MODULE, pf.bs.BEZEL])
    if fault == "square":
        pin += g.prism(pin.slice(.41), 0, .41)
    if fault == "wall":
        module += g.box(6.48, 6.8, -12, -11.9, 5, 5.2)
    if fault == "floor":
        module += g.box(4.1, 6.6, -17.6, -4.4, .3, .8)
    if fault == "bezel":
        frame += g.box(5, 6, -11, -10, 1.5, 3)
    with pytest.raises(ValueError, match="面取り" if fault == "square" else "軸受溝"):
        pf.slide(layers(pin), layers(module), layers(frame))


@pytest.mark.parametrize("fault", ["middle", "one_end", "vertex"])
def test_rotating_contact(fault):
    # A single local defect on the inner surface, between sampled rays.
    wheel = solid(pf.WHEEL)
    if fault == "middle":
        wheel += g.box(-.1, .1, -.1, 2.3, .2, .4)
    if fault == "one_end":
        wheel += g.box(-.08, .08, 2.0, 2.3, .4, .6)
    if fault == "vertex":
        tooth = g.section([(2.02, 0), (2.3, -.1), (2.3, .1)]).rotate(17.3)
        wheel += g.prism(tooth, .2, .4)
    with pytest.raises(ValueError, match="接触|径方向"):
        pf.bearing(P, layers(solid(pf.PIN)), layers(wheel))


def test_lip_vertex_contacts_only_at_layer_corner():
    shape = sh.Polygon([(1, 0), (2, -1), (2, 1)])
    # The sphere meets a single vertex at z=0.2, not the mid-plane.
    center = np.array([0., 0., .95])
    assert np.hypot(1, .95 - .1) > 1.25
    with pytest.raises(ValueError, match="球のすき間 0.0000"):
        pf.sphere_gap([pf.Slab(.1, .2, shape)], center, 1.25)


def test_shifted_support_floor():
    u = bezel.SEATS[0]
    bump = g.move(g.box(-.5, .5, -.3, .4, -1.7, -1.3), *ceramic.frame(bezel.C, u))
    cup = solid("right_ball_cup") + bump.mirror((1, 0, 0))
    with pytest.raises(ValueError, match="printed seat height"):
        pf.support(layers(cup), u)


def test_wall_only_hits_expanded_gauge():
    module = solid(pf.MODULE)
    x = module.ray_cast((24, -10, 6), (30, -10, 6))[0].position[0]
    wall = module + g.box(x - .12, x + .1, -11, -9, 5.4, 7.3)
    nominal = fit.board(P, fit.outline(P, 0), 1.76)
    large = fit.board(P, fit.outline(P, .2), 1.76)
    fit.clear("04a", nominal, wall)
    fit.clear("04a", large, module)
    with pytest.raises(ValueError, match="04a の干渉"):
        fit.clear("04a", large, wall)


@pytest.mark.parametrize("z", [4.9, 7.6])
def test_shrunk_tongue_loses_one_stop(z):
    cut = g.box(6.26, 7, -11.3, -11.2, z - .15, z + .15)
    damaged = journal() - cut
    fit.capture(fit.board(P, fit.outline(P, 0), 1.44), damaged, P.corner_datum)
    small = fit.board(P, fit.outline(P, -.2), 1.44)
    fit.capture(small, journal(), P.corner_datum)
    with pytest.raises(ValueError, match="抜け止め"):
        fit.capture(small, damaged, P.corner_datum)


@pytest.mark.parametrize("feature", ["dowel", "boss", "seat"])
def test_missing_board_support(feature):
    profile = fit.outline(P, -.2)
    card = fit.board(P, profile, 1.44)
    if feature == "seat":
        k = corner.keys(P)[0]
        cut = g.prism(g.rect(k.u, k.v, 17, 17), 5.2, 5.5)
    else:
        q = P.corner_locators[1] if feature == "dowel" else P.corner_screws[0]
        cut = g.prism(g.rect(*q, 7, 7), 5.4, 14)
    with pytest.raises(ValueError, match={"seat": "座面", "dowel": "位置決め", "boss": "ネジ座"}[feature]):
        fit.seats(P, solid(pf.MODULE) - cut, card, profile, solid("left_corner_bridge"))


@pytest.mark.parametrize("fault", ["thick", "loose", "seat"])
def test_encoder_clamp(fault):
    module = solid(pf.MODULE)
    saddle = corner.saddle_seat(P, solid("left_encoder_retainer"))
    if fault == "thick":
        # Clear through 1.62, obstruct only the 1.76 structural limit.
        module += g.box(-5.6, -5.3, -12, -10, 3.5, 4.4)
    if fault == "loose":
        module -= g.box(-7.4, -5.5, 3.05, 3.55, 3.8, 5.3)
    if fault == "seat":
        saddle -= g.box(-8, -7, -3, 4, 17, 24)
    frame = solid(pf.bs.BEZEL).translate((0, 0, -bezel.HEIGHT))
    with pytest.raises(ValueError, match={"thick": "1.76", "loose": "軸心", "seat": "ネジ座"}[fault]):
        fit.guides(P, module, frame, saddle, .087)


def test_obstacle_reached_only_by_tilted_rim():
    wheel = g.move(corner.dial_print(P, solid(pf.WHEEL)), *corner.dial_frame(P))
    ledge = g.box(4.78, 5.28, 3.3, 3.5, 5, 5.3)
    assert fit.satellite_checks.tilted_rim(0, 0).min_gap(ledge, 1) > .50
    with pytest.raises(ValueError, match="傾き 0.000"):
        fit.motion(P, wheel, [ledge])


def test_hook_only_hits_thick_card():
    hook = g.box(12, 13, 7, 8, 7.04, 8)
    profile = fit.outline(P, .20)
    fit.clear("04b", fit.board(P, profile, 1.60), hook)
    with pytest.raises(ValueError, match="04b の干渉"):
        fit.clear("04b", fit.board(P, profile, 1.76), hook)


def test_locked_lip_after_lift():
    face = solid("right_ball_bezel")
    ridge = bezel.arc(24.80, 26, 87, 93, -.2, .2)
    face += ridge.mirror((1, 0, 0)).translate((0, 0, bezel.HEIGHT))
    schedules = pf.schedules()
    cup = list(pf.layers(solid("right_ball_cup"), *schedules["right_ball_cup"]))
    with pytest.raises(ValueError, match="球のすき間"):
        pf.trackball(P, cup, list(pf.layers(face, *schedules["right_ball_bezel"])))


def test_corner_board_motion_at_drill_limits():
    # Before the switches are fitted, the journal follows the board tongue
    # inside the slide. Cover the four translation and two rotation limits.
    from omnis_case import fasteners, rear_checks

    small, large = 1.84, 7.00
    shift, yaw = fit.board_play(P, small, large)
    z = P.corner_datum
    card = fit.board(P, fit.outline(P, 0), max(fit.THICKNESS))
    for diameter, centres in ((small, P.corner_locators), (large, P.corner_screws)):
        for q in centres:
            card -= fasteners.shaft(diameter, z - 1, z + 2, q)
    frame = solid(pf.bs.BEZEL).translate((0, 0, -bezel.HEIGHT))
    route = rear_checks.travel(solid(pf.MODULE) + frame, 2, -32, 0)
    wheel = g.move(corner.dial_print(P, solid(pf.WHEEL)), *corner.dial_frame(P))
    pin = journal()
    middle = np.r_[np.mean(P.corner_locators, axis=0), 0.]
    band = sh.box(5, -13, 7, -9)

    def tip(m):
        return (g.planar_slice(m, z + .1) & band).bounds[0]

    for sign in (-1, 1):
        rotated = card.translate(-middle).rotate((0, 0, sign * np.degrees(yaw))).translate(middle)
        sockets = corner.sockets(P)
        for moved, plugs in (
            (rotated, sockets.translate(-middle).rotate((0, 0, sign * np.degrees(yaw))).translate(middle)),
            (card.translate((sign * shift, 0, 0)), sockets.translate((sign * shift, 0, 0))),
            (card.translate((0, sign * shift, 0)), sockets.translate((0, sign * shift, 0))),
        ):
            fit.clear("04L ソケット挿入", plugs, route)
            follow = np.clip(tip(moved) - tip(card), -fit.SLIDE, .04)
            bearing = pin.translate((follow, 0, 0))
            fit.clear("04L 挿入", moved, route)
            fit.clear("04L ドラム", moved, wheel)
            fit.clear("04L 軸受", moved, bearing)
            fit.clear("軸受挿入", bearing, route)
            fit.clear("軸受とドラム", bearing, wheel)
            # The edge of the tongue is oblique under yaw. Inscribe a
            # continuous .25 x 4 strip inside both sides of the notch.
            common = g.planar_slice(moved, z + .1) & band
            for level in (z - .5, z + 2.2):
                common &= g.planar_slice(bearing, level)
            end = common.bounds[2]
            assert (sh.box(end - .25, -13, end, -9) - common).area < 1e-5
