"""Regression checks for the standard STL table, without running the slicer."""

import unittest
from contextlib import redirect_stdout
from io import StringIO

import estimate


class ReadmeEstimates(unittest.TestCase):
    def verify(self, duration, grams="13.62", setting="壁ループ24 ＋ Arachne（支え込み）"):
        file = "cap_fit_test.stl"
        report = {"enable_support": 0, "model": estimate.MODEL, "fingerprint": "test",
                  "parts": {file: {"seconds": 3600, "grams": 13.62}}}
        row = f"| [`{file}`](stl/{file}) | 1 | {setting} | {duration} | {grams} |"
        with redirect_stdout(StringIO()):
            estimate.verify_readme(report, row, {"cap_fit_test": file}, "test")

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
        self.root = (estimate.HERE.parents[1] / "README.md").read_text()
        _, _, files = estimate.manifest.load_intact_set(estimate.HERE / "stl", None, None)
        self.mark = estimate.manifest.fingerprint(estimate.HERE / "stl", files)

    def test_drift(self):
        estimate.verify_guides(self.case, self.root, self.mark)
        for old, new in (("（上下各7層）", ""), ("2列10穴", "5穴"), (self.mark, "stale"),
                         ("left_encoder_retainer.stl`]", "wrong.stl`]")):
            with self.subTest(old=old), self.assertRaises(ValueError):
                estimate.verify_guides(self.case, self.root.replace(old, new), self.mark)

    def test_plate_times(self):
        row = "| [03_black_corner.3mf](3mf/03_black_corner.3mf) | 1 | 5 | 01:00:00 | 22.17 |"
        for sec, grams in ((3606, 22.17), (3600, 22.19)):
            with self.subTest(seconds=sec, grams=grams), self.assertRaises(ValueError):
                estimate.verify_plate_estimate("03_black_corner", dict(seconds=sec, grams=grams), row)

    def test_small_infill_pockets_at_29(self):
        import build_3mf

        items = build_3mf.PLATES["03_black_corner"]
        for d in (2.8, 2.9, 3.0, 3.1, 3.2):
            profile = build_3mf.walls(items, d)
            for name, _, _ in items:
                self.assertEqual(profile, estimate.reinforcement(name, d))
            self.assertEqual(profile.get("minimum_sparse_infill_area"), "50" if d == 2.9 else None)
            self.assertEqual((profile["top_shell_layers"], profile["bottom_shell_layers"]), ("7", "7"))

    def test_facet_boss_pocket_at_28(self):
        import build_3mf

        items = build_3mf.PLATES["01a_silver_left_base"]
        for d in (2.8, 2.9, 3.0, 3.1, 3.2):
            self.assertEqual(estimate.reinforcement("left_base", d).get("minimum_sparse_infill_area"),
                             "50" if d == 2.8 else None)
            self.assertEqual(build_3mf.walls(items, d)["minimum_sparse_infill_area"], "5000")
