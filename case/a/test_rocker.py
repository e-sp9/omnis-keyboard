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


class TestR5Failures(unittest.TestCase):
    def test_original_rejections(self):
        old = json.loads((ROOT / "r5.json").read_text())
        self.assertEqual(old["fingerprint"], "685b85cb5860")
        for side in assembly.SIDES:
            row = old[side]
            self.assertLess(row["box_shift_05"]["minus"], 6.524)
            for k in ("shifted_case_hit", "shifted_crown_hit", "shifted_sweep_hit", "thicker_floor_hit"):
                v = row[k]
                self.assertGreater(v[0] if isinstance(v, list) else v, 1e-5)
            self.assertGreater(min(q["travel_mm"] for q in old["load"]), row["crown_gap"])
            self.assertLess(old["brake"][0]["edge_14deg_N"], 5)
            self.assertLess(old["brake"][1]["finger_14deg_N"], 5)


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
            released = foot + r.lock(r.KEY) + r.liner().translate((0, 0, r.KEY))
            self.assertTrue(94 < check.contact(released, self.door) < 96)
            self.assertLess(check.contact(foot, self.door, closing=True), 1.0)
            self.assertGreater((released ^ r.spin(self.door, 98)).volume(), 0.01)
            self.assertGreater((foot ^ r.spin(self.door, -2)).volume(), 0.01)

    def test_closed_probe_and_damage(self):
        hole = g.box(20, 23, -2, 2, -1, 5)
        foot = self.kit["turn_left_foot"]
        self.assertLess(check.probe(foot, self.door, 0.1), 1e-6)
        self.assertGreater(check.probe(foot, self.door - hole), 1.0)

        self.assertFalse(check.oblique(foot, self.door))
        self.assertTrue(check.oblique(foot, self.door - hole))

    def test_foot_interlock(self):
        key = r.lock() + r.liner()
        self.assertLess(abs((self.door ^ key).volume()), 1e-5)
        self.assertGreater((r.spin(self.door, 22) ^ key.translate((0.57, 0, 0.2))).volume(), 1.0)
        for a in range(91):
            self.assertLess(abs((r.spin(self.door, a) ^ key.translate((0, 0, r.KEY))).volume()), 1e-5)
        self.assertGreater(min(row["force_N"] for row in audit.spring()["loads"]), 5.0)
        self.assertGreater((key.translate((-0.2, 0, 0)) ^ self.door).volume(), 0.8)
        foot = self.kit["turn_left_foot"]
        for wear, unsafe in ((0, False), (0.2, False), (0.5, True)):
            a = check.locking_angle(self.door, key.translate((0.07 + wear, 0, 0)))
            self.assertEqual(check.oblique(foot, r.spin(self.door, a)), unsafe)

    def test_finger_contact_at_14_degrees(self):
        finger = check.finger(self.kit["turn_left_foot"], 8)
        self.assertTrue(1.5 < finger["lever_mm"] < 1.8)
        self.assertGreater(finger["pad_gap"], 0.2)

    def test_centre_load(self):
        gaps = {row["lift_mm"]: row["gap_mm"] for row in audit.stack()}
        self.assertLess(gaps[5.6], 0)
        self.assertTrue(0 < gaps[5.8] < 0.2)
        self.assertGreater(gaps[r.D], 0.3)
        self.assertGreater(audit.centre_load(10)["travel_mm"], audit.centre_load(48)["travel_mm"])

    def test_datum_contacts(self):
        fixtures = r.shims().decompose() + r.mounts().decompose()
        self.assertEqual(len(fixtures), 14)
        for part in fixtures:
            for target in (r.holder(), self.kit["turn_left_foot"]):
                self.assertLess(part.min_gap(target, 1), 1e-4)
                self.assertLess(abs((part ^ target).volume()), 1e-5)

    def test_original_rejection_limits_on_new_kit(self):
        results = json.loads((ROOT / "check.json").read_text())
        for side in assembly.SIDES:
            row = results[side]
            for name in (
                "shifted_case_hit",
                "shifted_crown_hit",
                "shifted_sweep_hit",
                "thicker_floor_hit",
                "combined_sweep_hit",
                "spring_hit",
                "socket_hit",
            ):
                value = row[name]
                self.assertLess(value[0] if isinstance(value, list) else value, 1e-5)
            self.assertGreaterEqual(row["worst_antenna"], 6.524)
            self.assertGreater(min(row["tip"].values()), 4)
            self.assertGreater(row["centre_margin"], 0)
            self.assertGreaterEqual(row["desk"], 1.60)
            self.assertIn(side + "_unfitted", results["failed"])
            self.assertIn(side + "_oblique", results["failed"])

    def test_widening_the_unfitted_gap_alone_is_unsafe(self):
        # Offset .18 to just take the tight side of the .20 print stack,
        # then check the opposite print extreme plus runout on a new part.
        key = (r.lock() + r.liner()).translate((0.18, 0, 0))
        self.assertLess(abs((key.translate((-0.20, 0, 0)) ^ self.door).volume()), 1e-5)
        angle = check.locking_angle(self.door, key.translate((0.27, 0, 0)))
        self.assertGreater(angle, 7.5)
        self.assertTrue(check.oblique(self.kit["turn_left_foot"], r.spin(self.door, angle)))

    def test_longer_tooth_hits_the_shifted_box(self):
        tooth = g.box(10, 11.85, -23.7, -18.6, 2, 9.2)
        gauge = check.envelope()["box"].minkowski_sum(g.box(-0.57, 0.57, -0.57, 0.57, -0.60, 0.60))
        self.assertGreater((r.spin(tooth, 68) ^ gauge).volume(), 18)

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
            tab = check.envelope()["minus"].minkowski_sum(g.box(-0.47, 0.47, -0.47, 0.47, -0.50, 0.50))
            self.assertGreaterEqual(ant.min_gap(tab, 12), 6.524)
            self.assertLess(ant.min_gap(tab.translate((0, 0, 0.1)), 12), 6.524)

    def test_cell_access(self):
        self.assertLess((r.cell() ^ r.holder()).volume(), 1e-5)
        self.assertLess((r.ribbon() ^ r.holder()).volume(), 1e-5)
        for side in assembly.SIDES:
            fixed = r.foot(p, side) + r.spin(self.door, 90)
            poses = list(r.extraction())
            self.assertEqual(len(poses), 151)
            self.assertEqual(tuple(poses[25]), (0.9, 0, 0))
            self.assertEqual(tuple(poses[50]), (0.9, 3.5, 0))
            dressed = r.cell() + r.ribbon()
            for pose in poses[::5]:
                cell = r.draw_cell(dressed, pose)
                self.assertLess(abs((cell ^ (fixed + r.holder())).volume()), 1e-5)
            pushed = r.draw_cell(dressed, (2.5, 0, 0))
            self.assertGreater((pushed ^ r.holder()).volume(), 1.0)
