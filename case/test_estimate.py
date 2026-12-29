"""Regression checks for the standard STL table, without running the slicer."""

import unittest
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

    def test_plate_times(self):
        row = "| [04a_left_corner_module.3mf](3mf/04a_left_corner_module.3mf) | 1 | 5 | 01:00:00 | 22.17 |"
        for sec, grams in ((3606, 22.17), (3600, 22.19)):
            with self.subTest(seconds=sec, grams=grams), self.assertRaises(ValueError):
                estimate.verify_plate_estimate("04a_left_corner_module", dict(seconds=sec, grams=grams), row)

    def test_keycap_reslice_range(self):
        for seconds in (55777, 55827):
            row = "| [06_keycaps.3mf](3mf/06_keycaps.3mf) | 39 | 24 | 15:30:02 | 61.98 |"
            estimate.verify_plate_estimate("06_keycaps", dict(seconds=seconds, grams=61.98), row)

        for seconds, grams in ((55776, 61.98), (55828, 61.98), (55802, 62.00)):
            with self.subTest(seconds=seconds, grams=grams), self.assertRaises(ValueError):
                estimate.verify_plate_estimate("06_keycaps", dict(seconds=seconds, grams=grams), row)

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
