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

    def test_r6_sticking_and_probe(self):
        old = json.loads((ROOT / "r6.json").read_text())
        self.assertEqual(old["fingerprint"], "5b6deada61ce")
        for side in assembly.SIDES:
            self.assertIn(side + "_oblique", old["failed"])
            self.assertIn(side + "_unfitted", old["failed"])
            self.assertTrue(old[side]["probe_path"][-1])
            self.assertGreater(old[side]["raw_gate_interference"], 0.86)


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
            released = foot + r.guide() + r.lock(r.KEY)
            for a in (0, 5, 10, 30, 45, 60, 90, 96):
                lid = r.spin(self.door, a)
                self.assertLess(abs((released ^ lid).volume()), 1e-5)
            self.assertTrue(101 < check.contact(released, self.door) < 104)
            self.assertLess(check.contact(released, self.door, closing=True), 0.01)
            self.assertGreater((released ^ r.spin(self.door, 106)).volume(), 0.01)
            self.assertGreater((released ^ r.spin(self.door, -2)).volume(), 0.01)
            self.assertGreater((foot ^ r.pin().translate((0.4, 0, 0))).volume(), 1)
            for pin in r.pin().decompose():
                direction = 1 if pin.bounding_box()[1] < 0 else -1
                for d in (0, 0.5, 4, 8, 12, 17):
                    moved = pin.translate((0, d * direction, 0))
                    self.assertLess(abs((moved ^ (foot + self.door)).volume()), 1e-5)
                self.assertGreater((pin.translate((0, -direction, 0)) ^ foot).volume(), 0.1)

    def test_closed_probe_and_damage(self):
        hole = g.box(20, 23, -2, 2, -1, 5)
        foot = self.kit["turn_left_foot"]
        self.assertLess(check.probe(foot, self.door, 0.1), 1e-6)
        self.assertGreater(check.probe(foot, self.door - hole), 1.0)
        parts = (r.guide(), r.lock(r.SEAT), r.keeper())
        self.assertFalse(check.oblique(foot, self.door, parts))
        self.assertTrue(check.oblique(foot, self.door - hole, parts))

    def test_oversize_button_slot_opens_path_to_springs(self):
        key = check.wear(r.lock(), 0.5).translate((check.cam_position(0.5, 0.2, -0.2) + 0.2, 0, -0.2))
        oversized = (
            r.guide()
            - g.box(-1, 14.10, -15.51, 13.51, 9.89, 10.12)
            - g.box(1.98, 7.78, -17.22, 15.22, 9.89, 10.12)
        )
        self.assertTrue(check.oblique(self.kit["turn_left_foot"], self.door, (oversized, key, r.keeper())))

    def test_return_and_wear(self):
        trials = check.cam_test(self.door, r.lock())
        self.assertEqual(len(trials), 12)
        for trial in trials:
            self.assertGreater(trial["bearing"], 0.34)
            self.assertGreater(trial["blocked"], 0.04)
            self.assertLess(trial["impact"], 1e-5)
            self.assertTrue(0.07 < trial["seat"] < r.KEY - 0.2)
        self.assertLess(check.cam_position(0.7, 0.2, -0.2), 0)
        self.assertGreater((self.door ^ r.lock()).volume(), 1)
        self.assertGreater(audit.forces()["margin_N"], 0)
        self.assertLess(audit.forces()["margin_N"], 1.0)
        self.assertTrue(all(q["solid_gap_mm"] > 0 for q in audit.spring()["loads"]))

    def test_lift_window(self):
        mass = json.loads((ROOT / "slice.json").read_text())["parts"]["turn_lid"]["grams"]
        rows = {q["angle"]: q for q in audit.pickup(mass)["poses"]}
        self.assertGreater(rows[8]["return_intersection_mm3"], 0.8)
        for a in (9, 10, 11):
            self.assertLess(rows[a]["return_intersection_mm3"], 1e-5)
            self.assertGreater(rows[a]["remaining_moment_Nmm"], 0.7)
        self.assertLess(rows[12]["remaining_moment_Nmm"], 0)

    def test_shallow_finger_access(self):
        self.assertGreater(check.finger(6)["compression"], 1.3)
        self.assertLess(check.finger(10)["reach"], check.finger(6)["reach"])

    def test_centre_load(self):
        gaps = {row["lift_mm"]: row["gap_mm"] for row in audit.stack()}
        self.assertLess(gaps[5.2], 0)
        self.assertTrue(0 < gaps[r.D] < 0.05)
        self.assertGreater(audit.centre_load(10)["travel_mm"], audit.centre_load(48)["travel_mm"])

    def test_datum_contacts(self):
        fixtures = r.datum_x().decompose() + r.datum_yz().decompose()
        self.assertEqual(len(fixtures), 7)
        for part in fixtures:
            self.assertLess(part.min_gap(r.holder(), 1), 1e-4)
            self.assertLess(abs((part ^ r.holder()).volume()), 1e-5)
        for pad in r.bedding().decompose():
            for target in (r.holder(), self.kit["turn_left_foot"]):
                self.assertLess(pad.min_gap(target, 1), 1e-4)
                self.assertLess(abs((pad ^ target).volume()), 1e-5)

    def test_actual_model_and_deliberate_failures(self):
        results = json.loads((ROOT / "check.json").read_text())
        self.assertEqual(results["failed"], [])
        for side in assembly.SIDES:
            row = results[side]
            for name, value in row.items():
                if name.endswith("_hit") or name == "sweep":
                    self.assertLess(value[0] if isinstance(value, list) else value, 1e-5, name)
            self.assertGreaterEqual(row["worst_antenna"], 6.524)
            self.assertGreater(min(row["tip"].values()), 4)
            self.assertGreater(row["centre_margin"], 0)
            self.assertGreaterEqual(row["desk"], 1.60)
            self.assertFalse(any(row["probe_path"]))
            self.assertTrue(row["stuck_probe"])
            self.assertGreater(row["forced_05_mm3"], 1)
            self.assertGreater(row["too_early"], 15)

    def test_lighter_fill(self):
        data = json.loads((ROOT / "slice.json").read_text())
        grams = {k: row["grams"] for k, row in data["parts"].items()}
        grams["turn_right_foot"] = 78.31
        self.assertLess(check.tipping("right", r.foot(p, "right"), self.door, grams)["centres_box"], 4.0)

    def test_insulated_exits(self):
        for side in assembly.SIDES:
            lay = assembly.layout(p, side)
            for polarity in (True, False):
                wire, _, _ = r.lead(lay, polarity)
                self.assertEqual(len(wire.decompose()), 1)
                self.assertLess(wire.min_gap(r.holder(), 1), 1e-5)
                self.assertGreater(wire.min_gap(check.antenna(lay), 20), 6.524)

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
            fixed = r.foot(p, side) + r.spin(self.door, r.OPEN)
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
