"""Defective solids and tolerance stacks must fail the production checks."""

from dataclasses import replace

import pytest

from omnis_case import assembly, battery, battery_checks, fasteners, geom, joint_checks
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
