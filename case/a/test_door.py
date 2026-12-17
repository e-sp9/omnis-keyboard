"""Regression tests on the pin, release path and conductor probe of the exported prototype."""

from pathlib import Path
import unittest

import numpy as np

import check
from omnis_a import door, door_checks as audit, shell
from omnis_a.params import DEFAULT as P


class Rocker(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stl = Path(__file__).parent / "stl"
        cls.lid = door.from_print(P, check.load_manifold(stl/"battery_door.stl")[1])
        cls.feet = [shell.foot_from_print(P, check.load_manifold(stl/f"{side}_foot.stl")[1], side)
                    for side in ("left", "right")]

    def test_pin_and_stop(self):
        for foot in self.feet:
            for angle, shift, lift in ((0, 0, 0), (14, 0, 0), (14, 1.39, 0), (14, 1.39, 11)):
                m = door.tilt(P, self.lid, angle, shift, lift)
                self.assertLess(abs((m ^ foot).volume()), audit.ZERO)
            for angle, shift in ((0, 1.39), (24, 0)):
                self.assertGreater((door.tilt(P, self.lid, angle, shift) ^ foot).volume(), .01)

    def test_sealed_voids(self):
        for key, part in [("lid", self.lid), *(("base", m) for m in self.feet)]:
            inner = [x for x in part.decompose() if x.volume() < 0]
            self.assertEqual(len(inner), 2)
            self.assertLess(abs((part ^ door.magnets(P)[key]).volume()), audit.ZERO)
            voids = door._magnet_voids(P, key, P.foot_h)
            self.assertAlmostEqual(-sum(x.volume() for x in inner), voids.volume(), places=3)

    def test_field_and_polarity(self):
        size = (10., 5., 1.)
        pull = audit.magnet_force(size, size, (0., 0., 4.), 1.17, 1.17)
        opposite = audit.magnet_force(size, size, (0., 0., 4.), 1.17, -1.17)
        np.testing.assert_allclose(pull, -opposite, atol=1e-9)
        self.assertLess(pull[2], 0)
        low, high = audit.magnetic_range(P)
        self.assertLess(low[1], audit.latch(P)["torque"])
        self.assertLess(audit.latch(P)["torque"], high[1])
        self.assertLess(high[1], 5 * P.door_hinge)

    def test_antenna_threshold(self):
        self.assertEqual(audit.ANTENNA_LIMIT, 6.524)
        for side in ("left", "right"):
            zone = audit.antenna_zone(P, side)
            self.assertGreater(zone.min_gap(door.holder(P), 20), 6.524)
            self.assertLess(zone.min_gap(door.holder(P).translate((0, -.5, 1)), 20), 6.524)

    def test_ribbon_and_probe(self):
        ribbon = door.ribbon(P)
        self.assertLess((ribbon ^ door.cell(P, 14.5, 50.5, .15)).volume(), audit.ZERO)
        for foot in self.feet:
            hits = audit.rod_examples(P, foot, self.lid)
            self.assertLess(hits["block"], audit.ZERO)
            self.assertGreater(hits["closed"], .5)
            self.assertGreater(hits["plus"], .5)
