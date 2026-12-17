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
        for name in ("slice", "loads", "check", "holder"):
            doc = json.loads((ROOT / (name + ".json")).read_text())
            self.assertEqual(doc["fingerprint"], r.identify(ROOT / "stl", self.kit))

    def test_r7_rejected(self):
        old = json.loads((ROOT / "r7.json").read_text())
        self.assertEqual(old["fingerprint"], "e20dcaf5cfc9")
        self.assertGreater(min(old["release_N"]), 13)
        self.assertLess(old["crown_wall"], 0.5)
        for side in assembly.SIDES:
            self.assertTrue(old[side]["stuck_probe"])
            self.assertLess(old[side]["centre_margin"], 0.05)
            self.assertGreater(old[side]["fingers"][0]["compression"], 1.3)

    def test_axis_and_stops(self):
        for side in assembly.SIDES:
            foot = r.foot(p, side)
            released = foot + r.guide() + r.lock(r.KEY)
            for a in (0, 5, 10, 30, 45, 60, 90, r.OPEN):
                self.assertLess(abs((released ^ r.spin(self.door, a)).volume()), 1e-5)
            self.assertTrue(107 < check.contact(released, self.door) < 109)
            self.assertLess(check.contact(released, self.door, closing=True), 0.01)
            for angle in (110, -2):
                self.assertGreater((released ^ r.spin(self.door, angle)).volume(), 0.01)
            for pin in r.pin().decompose():
                direction = 1 if pin.bounding_box()[1] < 0 else -1
                for d in (0, 0.5, 4, 8, 11):
                    moved = pin.translate((0, d * direction, 0))
                    self.assertLess(abs((moved ^ (foot + self.door)).volume()), 1e-5)
                self.assertGreater((pin.translate((0, -2 * direction, 0)) ^ foot).volume(), 0.1)

    def test_closed_probe_and_damage(self):
        hole = g.box(20, 23, -2, 2, -1, 5)
        foot = self.kit["turn_left_foot"]
        self.assertLess(check.probe(foot, self.door, 0.15), 1e-6)
        self.assertGreater(check.probe(foot, self.door - hole), 1.0)
        parts = (r.guide(), r.lock())
        self.assertFalse(check.oblique(foot, self.door, parts))
        self.assertTrue(check.oblique(foot, self.door - hole, parts))
        jam = (r.guide(), r.lock(r.KEY))
        self.assertTrue(check.oblique(foot, r.spin(self.door, 5), jam))

    def test_twisted_corner_and_probes(self):
        data = json.loads((ROOT / "loads.json").read_text())["rods"]
        self.assertIn("0.5", data["control"]["cell"]["witnesses"])
        for load in ("centre", "pull0", "pull1", "pull2", "pull3", "jam"):
            for result in data[load].values():
                self.assertGreater(result["rays"], 900)
                self.assertFalse(result["witnesses"])

    def test_missing_return_allows_oblique_rod(self):
        from omnis_a import rocker_plate, rocker_rods

        samples = {}
        rocker_plate.analyse(0.50, fields=samples)
        door = rocker_plate.deformed(self.door, samples["pull0"])
        probe = rocker_rods.rod((-2.0, -23.26, 1.0), (25.0, -25.26, 3.5), 0.50)
        self.assertGreater((probe ^ r.cell()).volume(), 1.0e-5)
        self.assertGreater((probe ^ door).volume(), 1.0e-5)
        key = check.wear(r.lock(), 0.5).translate((0.30, 0, -0.2))
        damaged = door - g.box(12.0, 15.0, -28.0, -21.1, -5.0, 6.0)
        for part in (damaged, r.guide(), self.kit["turn_left_foot"], key):
            self.assertLess(abs((probe ^ part).volume()), 1.0e-6)

    def test_release_and_wear(self):
        trials = check.latch_cases(self.door, r.lock())
        self.assertEqual(len(trials), 12)
        for trial in trials:
            self.assertGreater(trial["overlap"], 0.34)
            self.assertLess(trial["collision_mm3"], 1e-5)
            self.assertLess(trial["angle_deg"], 2.2)
            self.assertGreater(trial["clearance"], 0.08)
        self.assertGreater((r.spin(self.door, 4) ^ r.lock()).volume(), 1)
        self.assertLess(abs((r.spin(self.door, 4) ^ check.wear(r.lock(), 1.45)).volume()), 1e-5)
        curve = check.press_curve(self.door, r.lock())
        self.assertEqual(len(curve), 49)
        self.assertTrue(1 < max(h for _, h in curve) < r.KEY - 0.6)
        self.assertEqual(curve[0][1], 0)
        self.assertEqual(curve[-1][1], 0)

    def test_spring_and_finger(self):
        forces = audit.forces()
        self.assertGreater(forces["min_N"], 5)
        self.assertTrue(6 < forces["press_N"] < 9)
        self.assertTrue(9 < forces["max_N"] < 10.7)
        self.assertLess(forces["misaligned_5deg_N"], forces["min_N"])
        self.assertTrue(all(q["to_solid_mm"] > 1 for q in audit.spring()["loads"]))
        self.assertLess(check.finger(6)["compression"], 1.01)
        self.assertLess(check.finger(10)["compression"], 1.42)

    def test_plate_loads(self):
        from omnis_a import rocker_plate

        data = json.loads((ROOT / "loads.json").read_text())
        recomputed = rocker_plate.analyse(0.75, 1200)
        for name, result in recomputed["cases"].items():
            self.assertAlmostEqual(
                result["margin_mm"], data["plate"][1]["cases"][name]["margin_mm"], places=5
            )
            self.assertLess(result["balance_N"], 1e-5)
        limits = {v["lift_mm"]: v["margin_mm"] for v in audit.stack(data["plate"])}
        self.assertLess(limits[4.8], 0)
        self.assertGreater(limits[r.D], 0.12)
        self.assertLess(data["without_ribs"]["cases"]["centre"]["margin_mm"], 0)
        self.assertGreater(data["unbonded_pin"]["cases"]["centre"]["margin_mm"], 0.0)
        self.assertLess(data["plate"][-1]["cases"]["pull0"]["min_mm"], -3)

    def test_printed_walls(self):
        loads = json.loads((ROOT / "loads.json").read_text())
        for prefix in ("turn_", "turn_right_"):
            lid = loads["roads"][prefix + "lid"]
            self.assertGreaterEqual(min(lid["entry_ramp"]), 2)
            self.assertGreaterEqual(min(lid["crown_coverage"]), 0.95)
            self.assertGreaterEqual(min(loads["roads"][prefix + "lock"]["cheek"]), 2)
            self.assertGreaterEqual(min(loads["roads"][prefix + "guide"]["wall"]), 2)

    def test_datum_contacts(self):
        fixtures = r.datum_x().decompose() + r.datum_yz().decompose()
        self.assertEqual(len(fixtures), 7)
        for part in fixtures:
            self.assertLess(part.min_gap(r.holder(), 1), 1e-4)
            self.assertLess(abs((part ^ r.holder()).volume()), 1e-5)
        self.assertEqual(len(r.bedding().decompose()), 4)
        for pad in r.bedding().decompose():
            for target in (r.holder(), self.kit["turn_left_foot"]):
                self.assertLess(pad.min_gap(target, 1), 1e-4)

    def test_end_registration_and_PP_grips(self):
        supplier = json.loads((ROOT / "holder.json").read_text())
        registered = [v for v in supplier["mounts"] if v["negative_datum"]]
        self.assertEqual({q["size"][0] for q in registered}, {56, 58})
        for q in registered:
            self.assertLess(max(q["gaps"]), 1.0e-4)
            self.assertLess(q["seat_mm3"], 1.0e-5)
        self.assertGreater(max(q["seat_mm3"] for q in supplier["mounts"] if not q["negative_datum"]), 1)
        self.assertGreater(supplier["spread_mm3"]["1.0"], 0)
        for side in assembly.SIDES:
            self.assertLess(min(q["U5_mm"] for q in supplier[side]), 6.524)
            for top in (r.TOP - 0.5, r.TOP + 0.5):
                self.assertLess(abs((r.cords(top) ^ r.foot(p, side)).volume()), 1.0e-5)

    def test_short_box_and_journal_eccentricity(self):
        supplier = json.loads((ROOT / "holder.json").read_text())
        row = next(
            q for q in supplier["cells"] if q["length"] == 56 and q["wall"] == 2.2 and q["negative_datum"]
        )
        self.assertLess(row["free_without_B"], 0)
        self.assertGreater(row["spring"][0], 1.0)
        self.assertGreater(row["B"][0], 0.01)
        shifted = next(q for q in supplier["eccentric"] if q["offset"] == -0.30)
        self.assertLess(shifted["old_peak_mm3"], 1.0e-5)
        self.assertGreater(shifted["peak_mm3"], 0.01)

    def test_adverse_cases(self):
        report = json.loads((ROOT / "check.json").read_text())
        self.assertEqual(
            report["failed"],
            [
                side + "_" + test
                for side in assembly.SIDES
                for test in ("free_mount_hit", "print_fixed_hit", "backlash")
            ],
        )
        for side in assembly.SIDES:
            row = report[side]
            self.assertGreater(row["forced_05_mm3"], 40)
            self.assertGreater(row["too_early"], 30)
            self.assertFalse(any(row["probe_path"]))
            self.assertEqual(row["gap_probe"], [False, True, True])
            self.assertGreaterEqual(row["worst_antenna"], 6.524)
            self.assertGreaterEqual(row["desk"], 1.6)
            self.assertGreater(min(row["tip"].values()), 4)
            for name in (
                "combined_sweep_hit",
                "spring_hit",
                "socket_hit",
                "located_box_hit",
                "pin_entry_hit",
                "short_travel_hit",
            ):
                value = row[name]
                self.assertLess(value[0] if isinstance(value, list) else value, 1e-5)

    def test_lighter_fill(self):
        data = json.loads((ROOT / "slice.json").read_text())
        grams = {k: row["grams"] for k, row in data["parts"].items()}
        grams["turn_right_foot"] = 77.07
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
            tab = check.envelope()["minus"].minkowski_sum(g.box(-0.52, 0.52, -0.52, 0.52, -0.50, 0.50))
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
            self.assertEqual(tuple(poses[50]), (0.9, 2.5, 0))
            dressed = r.cell() + r.ribbon()
            for pose in poses[::5]:
                cell = r.draw_cell(dressed, pose)
                self.assertLess(abs((cell ^ (fixed + r.holder())).volume()), 1e-5)
            pushed = r.draw_cell(dressed, (2.5, 0, 0))
            self.assertGreater((pushed ^ r.holder()).volume(), 1.0)
