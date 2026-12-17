"""Regression and negative controls for the optional hinged kit."""

import json
import unittest
from pathlib import Path

from omnis_a import assembly
from omnis_a import geom as g
from omnis_a import rocker as r
from omnis_a import rocker_audit as audit
from omnis_a import rocker_checks as check
from omnis_a.params import DEFAULT as p

ROOT = Path(__file__).parent / "rocker"


class TestRocker(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.kit = r.parts_in_place(ROOT / "stl")
        cls.door = cls.kit["turn_lid"]

    def test_matching_parts(self):
        for k, m in r.make(p).items():
            obj = self.kit[k]
            self.assertEqual(len(obj.decompose()), 1)
            self.assertLess(abs((obj - m).volume()) + abs((m - obj).volume()), 0.0005)
        for name in ("slice", "loads", "check"):
            doc = json.loads((ROOT / (name + ".json")).read_text())
            self.assertEqual(doc["fingerprint"], r.identify(ROOT / "stl", self.kit))

    def test_axis_and_stops(self):
        for side in assembly.SIDES:
            foot = r.foot(p, side)
            self.assertLess(abs((foot ^ r.pin()).volume()), 1e-5)
            self.assertGreater((foot ^ r.pin().translate((0.4, 0, 0))).volume(), 1)
            for a in (0, 5, 10, 30, 45, 60, 90):
                lid = r.spin(self.door, a)
                self.assertLess(abs((foot ^ lid).volume()), 1e-5)
                self.assertLess(abs((r.guard() ^ lid).volume()), 1e-5)
            self.assertTrue(94 < check.contact(foot, self.door) < 96)
            self.assertLess(check.contact(foot, self.door, closing=True), 1.0)
            self.assertGreater((foot ^ r.spin(self.door, 98)).volume(), 0.01)
            self.assertGreater((foot ^ r.spin(self.door, -2)).volume(), 0.01)

    def test_closed_probe_and_damage(self):
        hole = g.box(20, 23, -2, 2, -1, 5)
        foot = self.kit["turn_left_foot"]
        self.assertLess(check.probe(foot, self.door, 0.1), 1e-6)
        self.assertGreater(check.probe(foot, self.door - hole), 1.0)

    def test_nominal_contact_and_boot(self):
        self.assertLess(abs((self.door ^ r.brake()).volume()), 1e-5)
        self.assertGreater((r.spin(self.door, 25) ^ r.brake()).volume(), 1.0)
        self.assertLess(abs((r.spin(self.door, 75) ^ r.brake()).volume()), 1e-5)
        self.assertGreater(audit.brake(0)["open_Nmm"], audit.brake(0.1)["open_Nmm"])

    def test_insulated_exits(self):
        for side in assembly.SIDES:
            lay = assembly.layout(p, side)
            for polarity in (True, False):
                wire, _, _ = r.lead(lay, polarity)
                self.assertEqual(len(wire.decompose()), 1)
                self.assertLess(wire.min_gap(r.holder(), 1), 1e-5)
                self.assertGreater(wire.min_gap(check.antenna(lay), 20), 6.524)
        self.assertLess(r.pin_seal().min_gap(r.pin(), 1), 1e-5)

    def test_antenna_rejects_misplacement(self):
        for side in assembly.SIDES:
            ant = check.antenna(assembly.layout(p, side))
            tab = check.envelope()["minus"]
            self.assertGreaterEqual(ant.min_gap(tab, 12), 6.524)
            self.assertLess(ant.min_gap(tab.translate((0, -0.1, 0)), 12), 6.524)

    def test_cell_access(self):
        self.assertLess((r.cell() ^ r.holder()).volume(), 1e-5)
        self.assertLess((r.ribbon() ^ r.holder()).volume(), 1e-5)
        for side in assembly.SIDES:
            fixed = r.foot(p, side) + r.spin(self.door, 90)
            for h in (0, 3, 7, 12, 20):
                self.assertLess((r.cell().translate((0, 0, -h)) ^ fixed).volume(), 1e-5)
