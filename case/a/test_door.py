"""Checks using the two exported black bases and the shared cover, including failures."""

from pathlib import Path
import unittest

import check
from omnis_a import door, door_checks as audit, door_fem, rocker_limits, shell
from omnis_a.params import DEFAULT as P


class Rocker(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stl = Path(__file__).parent / "stl"
        cls.lid = door.from_print(P, check.load_manifold(stl / "battery_door.stl")[1])
        cls.feet = [shell.foot_from_print(P, check.load_manifold(stl / f"{side}_foot.stl")[1], side)
                    for side in ("left", "right")]

    def test_lock_release_and_stop(self):
        for foot in self.feet:
            for angle, lift in ((0, 0), (3, 0), (6.2, 0), (8, 0), (15, 0), (15, 4), (15, 13)):
                m = door.moving(P, self.lid, angle, lift)
                self.assertLess(abs((m ^ foot).volume()), 1e-7)
            for angle, lift in ((0, 1.8), (6, 0), (22, 0)):
                self.assertGreater((door.tilt(P, self.lid, angle, lift) ^ foot).volume(), .01)

    def test_no_internal_voids(self):
        for part in (self.lid, *self.feet):
            self.assertEqual(len(part.decompose()), 1)

    def test_loaded_cam_limits(self):
        self.assertEqual(door.cam_contact(P, 0)[0], 0)
        self.assertEqual(door.cam_contact(P, 15)[0], 0)
        calc = door_fem.effort(P)["cases"]
        self.assertGreater(calc["nominal"]["cell_N"], 5)
        self.assertLess(calc["nominal"]["end_N"], 5)
        self.assertEqual(calc["loose"]["torque_Nmm"], 0)
        self.assertGreater(calc["tight"]["MPa"], 35)

    def test_mechanical_seat(self):
        for foot in self.feet:
            result = audit.seat_tests(P, foot)
            self.assertLess(result["nominal"], 1e-7)
            self.assertGreater(min(result["axis_blocks"]), 0.)
            self.assertGreater(result["wrong_box"], 0.)

    def test_antenna_threshold(self):
        self.assertEqual(audit.ANTENNA_LIMIT, 6.524)
        for side in ("left", "right"):
            zone = audit.antenna_zone(P, side)
            self.assertGreater(zone.min_gap(door.holder(P), 20), 6.524)
            self.assertLess(zone.min_gap(door.holder(P).translate((0, -.5, 1)), 20), 6.524)

    def test_ribbon_and_probe(self):
        ribbon = door.ribbon(P)
        cell = door.cell(P, 14.5, 50.5, P.door_ribbon)
        self.assertLess((ribbon ^ cell).volume(), audit.ZERO)
        for foot in self.feet:
            hits = audit.rod_examples(P, foot, self.lid)
            self.assertLess(hits["block"], audit.ZERO)
            self.assertGreater(hits["closed"], .5)
            self.assertGreater(hits["plus"], .5)
            path = audit.cell_path(P, foot, cell + ribbon)
            self.assertGreater(path["button_clear"], 2.)
            self.assertLess(max(path[k] for k in ("frame", "holder", "free_frame")), 1e-7)

    def test_negative_controls(self):
        old = rocker_limits.PREVIOUS
        self.assertLess(old["cone_roads_at_0_70_mm"], 2)
        self.assertLess(old["magnet_max_Nmm"], old["required_Nmm"])
        self.assertGreater(old["loose_cell_mm3"], 10)
        self.assertLess(old["right_tip_N"], 4)
        self.assertLess(old["loose_antenna_mm"], audit.ANTENNA_LIMIT)
