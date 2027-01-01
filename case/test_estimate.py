"""Regression checks for the standard STL table, without running the slicer."""

import json
import tempfile
import unittest
from pathlib import Path
from contextlib import redirect_stdout
from io import StringIO

import estimate


class ReadmeEstimates(unittest.TestCase):
    def verify(self, duration, grams="13.62", setting="壁ループ24 ＋ Arachne（支え込み）"):
        file = "keycap_1u.stl"
        report = {"enable_support": 0, "model": estimate.MODEL, "fingerprint": "test",
                  "parts": {file: {"seconds": 3600, "grams": 13.62}}}
        row = f"| [`{file}`](stl/{file}) | 1 | {setting} | {duration} | {grams} |"
        with redirect_stdout(StringIO()):
            estimate.verify_readme(report, row, {"keycap_1u": file}, "test")

    def test_jitter_across_hour_boundary(self):
        for duration in ("00:59:55", "00:59:56", "01:00:00", "01:00:05"):
            with self.subTest(duration=duration):
                self.verify(duration)

    def test_larger_drift(self):
        for duration in ("00:59:50", "00:59:54", "01:00:06", "01:00:10"):
            with self.subTest(duration=duration), self.assertRaisesRegex(ValueError, "5秒"):
                self.verify(duration)

    def test_invalid_duration(self):
        for duration in ("00:59:60", "00:60:00", "1:00:00", "01:00", "01:00:00s"):
            with self.subTest(duration=duration), self.assertRaisesRegex(ValueError, "時:分:秒"):
                self.verify(duration)

    def test_settings_and_weight_remain_exact(self):
        with self.assertRaises(ValueError):
            self.verify("01:00:00", grams="13.63")
        with self.assertRaises(ValueError):
            self.verify("01:00:00", setting="Arachne")


class PublishedGuides(unittest.TestCase):
    def setUp(self):
        self.case = (estimate.HERE / "README.md").read_text()
        self.root = (estimate.HERE.parent / "README.md").read_text()
        _, _, files = estimate.manifest.load_intact_set(estimate.HERE / "stl", None, None)
        self.mark = estimate.manifest.fingerprint(estimate.HERE / "stl", files)

    def test_drift(self):
        estimate.verify_guides(self.case, self.root, self.mark)
        for old, new in (("（上下各7層）", ""), ("06_keycaps", "stale"), ("一式の指紋は", "stale"),
                         ("left_encoder_retainer.stl`]", "wrong.stl`]")):
            with self.subTest(old=old), self.assertRaises(ValueError):
                estimate.verify_guides(self.case, self.root.replace(old, new), self.mark)

    def test_case_fingerprint(self):
        with self.assertRaisesRegex(ValueError, "指紋"):
            estimate.verify_guides(self.case.replace(self.mark, "stale"), self.root, self.mark)

    def plate(self, name="05_right_trackball", **changes):
        baseline = json.loads(estimate.PLATE_TIMINGS.read_text())
        ref = baseline["plates"][name]
        timing = dict(ref, project=estimate.manifest.digest(estimate.HERE / "3mf" / f"{name}.3mf"),
                      slicer=baseline["slicer"])
        timing.update(changes)
        return dict(seconds=int(timing["total"]), grams=timing["grams"], timing=timing)

    def test_all_plates(self):
        names = {p.stem for p in (estimate.HERE / "3mf").glob("*.3mf")}
        self.assertEqual(names, json.loads(estimate.PLATE_TIMINGS.read_text())["plates"].keys())
        report = {name: self.plate(name) for name in names}
        estimate.verify_plate_table(report, self.case)
        for name, summary in report.items():
            for jitter in (-15, 6, 15):
                with self.subTest(name=name, jitter=jitter):
                    t = summary["timing"]
                    changed = self.plate(name, total=t["total"] + jitter, travel=t["travel"] + jitter)
                    estimate.verify_plate_estimate(name, changed, self.case)

    def test_non_travel_boundary_and_cancellation(self):
        for name in ("05_right_trackball", "06_keycaps", "01a_left_case"):
            t = self.plate(name)["timing"]
            for delta in (-5, 5):
                estimate.verify_plate_estimate(name, self.plate(name, total=t["total"] + delta), self.case)
            for total_delta, travel_delta in ((6, 0), (-6, 0), (0, -6), (0, -20), (1, 7), (5.01, 0)):
                changed = self.plate(name, total=t["total"] + total_delta, travel=t["travel"] + travel_delta)
                with self.subTest(name=name, delta=(total_delta, travel_delta)), self.assertRaisesRegex(ValueError, "5秒"):
                    estimate.verify_plate_estimate(name, changed, self.case)

    def test_plate_weight_limit(self):
        name = "05_right_trackball"
        for grams in (19.44, 19.46):
            estimate.verify_plate_estimate(name, self.plate(grams=grams), self.case)
        for grams in (19.439999, 19.460001, 19.47, float("nan")):
            with self.subTest(grams=grams), self.assertRaisesRegex(ValueError, "0.01 g"):
                estimate.verify_plate_estimate(name, self.plate(grams=grams), self.case)

    def test_measured_reslices(self):
        for name, length, volume in (("01b_right_case", 20024.14, 48163.70),
                                     ("03b_right_bottom", 22823.84, 54897.77),
                                     ("03b_right_bottom", 22823.88, 54897.87)):
            with self.subTest(name=name, volume=volume):
                summary = self.plate(name, length_mm=length, volume_raw=volume)
                estimate.verify_plate_estimate(name, summary, self.case)

    def test_filament_limits(self):
        name = "05_right_trackball"
        for field, limits, outside in (("length_mm", (6417.82, 6418.82), (6417.81, 6418.83)),
                                       ("volume_raw", (15436.63, 15439.13), (15436.62, 15439.14))):
            for value in limits:
                with self.subTest(field=field, value=value):
                    estimate.verify_plate_estimate(name, self.plate(**{field: value}), self.case)
            for value in (*outside, None, float("nan"), float("inf")):
                with self.subTest(field=field, value=value), self.assertRaisesRegex(ValueError, "フィラメント"):
                    estimate.verify_plate_estimate(name, self.plate(**{field: value}), self.case)

    def test_match_even_when_totals_agree(self):
        name = "05_right_trackball"
        summary = self.plate()
        for field, value in (("project", "changed"), ("slicer", "other"),
                             ("layers", 241), ("grams", 19.46), ("total", 4483.99),
                             ("travel", -1), ("travel", float("nan")), ("travel", None)):
            changed = dict(summary, timing={**summary["timing"], field: value})
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                estimate.verify_plate_estimate(name, changed, self.case)
        for old, new in (("01:14:44", "01:14:45"), ("19.45", "19.46")):
            with self.subTest(old=old), self.assertRaises(ValueError):
                estimate.verify_plate_estimate(name, summary, self.case.replace(old, new))
        del summary["timing"]
        with self.assertRaises(ValueError):
            estimate.verify_plate_estimate(name, summary, self.case)

    def test_travel_breakdown(self):
        name = "05_right_trackball"
        summary = dict(seconds=4490, grams=19.45)
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            plate = dict(total_predication=4490.16, feature_type_times={"Travel": 1344.43})
            (work / "result.json").write_text(json.dumps({"sliced_plates": [plate]}))
            (work / "plate_1.gcode").write_text(
                "; HEADER_BLOCK_START\n; BambuStudio 02.09.02.65\n; total layer number: 242\n"
                "; total filament length [mm] : 6418.32\n; total filament volume [cm^3] : 15437.88\n"
                "; total filament weight [g] : 19.45\n")
            estimate.verify_plate_estimate(name, summary, self.case, work=work)
            timing = estimate.plate_timing(estimate.HERE / "3mf" / f"{name}.3mf", work)
        estimate.verify_plate_estimate(name, dict(summary, timing=timing), self.case)

    def test_keycap_travel_residual(self):
        name = "06_keycaps"
        ref = self.plate(name)["timing"]
        summary = self.plate(name, total=ref["total"] - 125, travel=ref["travel"] - 124.6)
        del summary["timing"]["volume_raw"]  # Portable report from an earlier release.
        estimate.verify_plate_estimate(name, summary, self.case)
        t = self.plate(name)["timing"]
        limit = t["travel"] * 0.05
        for delta in (-129.93, -limit, limit):
            with self.subTest(delta=delta):
                changed = self.plate(name, total=t["total"] + delta, travel=t["travel"] + delta)
                estimate.verify_plate_estimate(name, changed, self.case)
        for delta in (-limit - .01, limit + .01):
            with self.subTest(delta=delta), self.assertRaisesRegex(ValueError, "移動時間の変動"):
                changed = self.plate(name, total=t["total"] + delta, travel=t["travel"] + delta)
                estimate.verify_plate_estimate(name, changed, self.case)

    def test_module_insert_pockets(self):
        import build_3mf

        items = build_3mf.PLATES["04a_left_corner_module"]
        for d in estimate.INSERT_DIAMETERS:
            profile = build_3mf.walls(items, d)
            for name, _, _ in items:
                self.assertEqual(profile, estimate.reinforcement(name, d))
            self.assertEqual(profile.get("minimum_sparse_infill_area"), "1800")
            self.assertEqual((profile["top_shell_layers"], profile["bottom_shell_layers"]), ("7", "7"))

    def test_mixed_plate_keeps_retainer_shells_and_wheel_fit(self):
        import build_3mf as bs

        items = bs.PLATES["04c_small_parts"]
        values = bs.walls(items)
        wheel = bs.object_settings("left_wheel", values)
        retainer = bs.object_settings("left_encoder_retainer", values)
        self.assertTrue({"left_wheel", "left_encoder_retainer"} <= {part for part, _, _ in items})
        self.assertEqual((wheel["wall_generator"], wheel["wall_loops"], wheel["xy_hole_compensation"]),
                         ("arachne", "4", "0.006"))
        self.assertEqual((retainer["wall_loops"], retainer["top_shell_layers"], retainer["bottom_shell_layers"]),
                         ("5", "7", "7"))
        self.assertEqual(retainer["minimum_sparse_infill_area"], "1000")
        self.assertEqual(wheel["bottom_shell_layers"], "16")

    def test_facet_boss_pocket(self):
        import build_3mf

        items = build_3mf.PLATES["01a_left_case"]
        for d in estimate.INSERT_DIAMETERS:
            self.assertEqual(estimate.reinforcement("left_base", d).get("minimum_sparse_infill_area"),
                             None)
            self.assertEqual(build_3mf.walls(items, d)["minimum_sparse_infill_area"], "5000")
