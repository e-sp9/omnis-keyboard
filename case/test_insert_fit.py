"""Defective solids and tolerance stacks must fail the production checks."""

from dataclasses import replace
from pathlib import Path

import pytest

import check
from omnis_case import assembly, battery, battery_checks, fasteners, fixtures, geom, joint_checks, shell
from omnis_case import fixture_checks, left_checks, manifest
from omnis_case.params import DEFAULT as P


@pytest.fixture
def boss():
    j = fasteners.joints(P, assembly.layout(P, "left"))[0]
    host = fasteners.shaft(6.4, -8, 0) - joint_checks.cutter(P, j)
    assert not joint_checks.fit_errors(host, P, j, j.depth, j.grip)[0]
    assert joint_checks.wall_thickness(host, P, j) > 1.25
    return j, host


def test_missing_relief(boss):
    j, host = boss
    ring = fasteners.shaft(4, -.7, 0) - fasteners.shaft(P.insert_hole_d, -1, .1)
    assert "圧入リリーフ" in joint_checks.fit_errors(host + ring, P, j, j.depth, j.grip)[0]


def test_insufficient_reservoir(boss):
    j, host = boss
    assert "樹脂逃げ容積" in joint_checks.fit_errors(host, P, j, 3.5, j.grip)[0]


@pytest.mark.parametrize("length", [5, 12])
def test_short_engagement_or_bottoming(boss, length):
    j, host = boss
    bad = replace(j, length=length)
    assert "ネジ長" in joint_checks.fit_errors(host, P, bad, j.depth, j.grip)[0]


def test_thin_outer_wall(boss):
    j, host = boss
    nick = geom.box(2.74, 4, -.1, .1, -3, -2)
    assert joint_checks.wall_thickness(host - nick, P, j) < 1.25


@pytest.fixture
def battery_joint():
    site = battery.BOLTS[0]
    base, roof = battery.coupon(), battery.roof()
    assert not battery_checks.screw_fit(base, roof, site)[0]
    return base, roof, site


def test_unguided_pilot(battery_joint):
    base, roof, site = battery_joint
    x, y, _ = site
    ring = fasteners.shaft(2.5, 4, 4.55, (x, y)) - fasteners.shaft(1.78, 3, 5, (x, y))
    assert "直締め下穴・導入" in battery_checks.screw_fit(base + ring, roof, site)[0]


def test_oversize_pilot(battery_joint):
    base, roof, site = battery_joint
    hole = fasteners.shaft(1.95, 1.2, 4.2, site[:2])
    assert "直締め下穴・導入" in battery_checks.screw_fit(base - hole, roof, site)[0]


def test_thin_floor(battery_joint):
    base, roof, site = battery_joint
    x, y, _ = site
    recess = fasteners.shaft(.8, -1, .5, (x + 1.3, y))
    assert "底面残肉" in battery_checks.screw_fit(base - recess, roof, site)[0]


def test_short_pilot(battery_joint):
    base, roof, site = battery_joint
    plug = fasteners.shaft(2, 1, 1.65, site[:2])
    assert "電池受け底付き" in battery_checks.screw_fit(base + plug, roof, site)[0]


def test_short_thread_in_straight_pilot(battery_joint):
    base, roof, (x, y, z) = battery_joint
    raised = fasteners.shaft(4, z - .1, z + .10, (x, y))
    raised -= fasteners.shaft(2.4, z - 1, z + 1, (x, y))
    errors, _, _, length = battery_checks.screw_fit(base, roof + raised, (x, y, z + .10))
    assert length == pytest.approx(2.10)
    assert errors == ["直締めかかり不足"]


@pytest.mark.parametrize("side,nominal", [("right", .616), ("left", .468)])
def test_b2_clearance_before_contact(side, nominal):
    lay = assembly.layout(P, side)
    board = shell.to_world(P, lay, fixtures.main_board(P, lay))
    thick = battery_checks.thick_board(P, lay, board)
    plate = shell.to_world(P, lay, assembly.plate_deck(P, side))
    x, y, z = battery.BOLTS[1]
    ok, (gap, _) = battery_checks.head_clearance((x, y, z), thick, plate)
    assert ok and gap == pytest.approx(nominal, abs=.001)
    # The edge around the locator moved forward by 0.40 mm. Straddle the
    # 0.10 mm limit at that edge while keeping the head clear of the plate.
    ok, (gap, _) = battery_checks.head_clearance((x, y - 1.50, z), thick, plate)
    assert ok and .10 < gap < .12
    ok, (gap, plate_gap) = battery_checks.head_clearance((x, y - 1.55, z), thick, plate)
    assert not ok and 0 < gap < .10 < plate_gap


def test_plate_clearance_before_contact():
    site = battery.BOLTS[0]
    x, y, z = site
    plate = geom.box(x - 2, x + 2, y - 2, y + 2, z + 2.15, z + 3)
    ok, (gap, plate_gap) = battery_checks.head_clearance(site, plate.translate((0, 0, 1)), plate)
    assert not ok and 0 < plate_gap < .10 < gap


def test_complete_insert_threads():
    expected = {"底面": 2.30, "コーナー基板": 1.94, "上部かんぬき": 1.90, "押さえ": 2.30, "ファセット": 2.00}
    lengths = {}
    for side in assembly.SIDES:
        for i, j in enumerate(fasteners.joints(P, assembly.layout(P, side)), 1):
            host = fasteners.shaft(8, -8, 0) - joint_checks.cutter(P, j)
            errors, length, _ = joint_checks.fit_errors(host, P, j, j.depth, j.grip)
            assert "ネジ長" not in errors
            assert length == pytest.approx(expected.get(j.group, 2.60))
            lengths[side, i] = length
    assert len(lengths) == 33
    assert {site for site, length in lengths.items() if length < 2.05} == {("left", i) for i in (12, 13, 14, 19, 20)}


@pytest.mark.parametrize("side,pose,count", [("left", left_checks.pose, 20), ("right", fixture_checks.pose_parts, 13)])
def test_production_insert_walls_and_engagement(side, pose, count):
    stl = Path(__file__).parent / "stl"
    _, p, files = manifest.load_intact_set(stl)
    assert (p.insert_hole_d, p.insert_mouth_d, p.insert_length, p.insert_od) == (3.22, 3.74, 3.0, 3.5)
    half = pose(p, stl, files, check.load_manifold)
    joints = fasteners.joints(p, assembly.layout(p, side))
    assert len(joints) == count
    for j in joints:
        errors, (_, floor, wall, skin, _, engagement, _) = joint_checks.measure(p, j, half)
        assert not errors, (j, errors)
        assert wall >= 1.260 - 1e-5 and min(floor, skin) >= 1.200 - 1e-5
        assert 1.90 - 1e-5 <= engagement <= 2.60 + 1e-5


@pytest.mark.parametrize("grip, passes", [(3.50, True), (3.51, False)])
def test_incomplete_screw_tip_at_limit(boss, grip, passes):
    j, host = boss
    errors, length, _ = joint_checks.fit_errors(host, P, replace(j, grip=grip), j.depth, grip)
    assert length == pytest.approx(1.80 - (grip - 3.50))
    assert ("ネジ長" not in errors) == passes
