"""Regression checks for the standard STL table, without running the slicer."""

import unittest
from contextlib import redirect_stdout
from io import StringIO

import estimate


class ReadmeEstimates(unittest.TestCase):
    def verify(self, duration, grams="13.62", setting="標準（既定）"):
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
