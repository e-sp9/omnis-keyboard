"""Small counterexamples for the local-support audit, independent of the slicer."""

import unittest

import numpy as np

from build_3mf import support_audit
from omnis_a.params import DEFAULT


class LocalSupport(unittest.TestCase):
    def setUp(self):
        origin = np.array(DEFAULT.rear_origin[:2])

        def line(x, y, span, kind="Support interface"):
            centre = origin + [x, y]
            delta = np.array([span / 2, 0])
            return centre - delta, centre + delta, 0.42, kind

        self.bridges = {9.2: [line(0, 0.725, 9.7, "Outer wall")],
                        10.4: [line(13, y, 9.66, "Outer wall") for y in (1.319, 1.692)]}
        self.support = {8.8: [line(0, 0.725, 9.7)], 10.: [line(13, 1.5, 9.66)]}

    def audit(self):
        return support_audit(self.support, self.bridges, "left_base", DEFAULT)

    def test_valid(self):
        result = self.audit()
        self.assertEqual(result["high_segments"], 0)
        self.assertEqual(result["divider_ring_layers"], 0)
        self.assertGreater(result["separation_mm"], 0.42)

    def test_ring_around_divider(self):
        origin = np.array(DEFAULT.rear_origin[:2])
        points = origin + np.array([(5, -1), (9, -1), (9, 1.6), (5, 1.6), (5, -1)])
        self.support[1.631] = [(a, b, 0.42, "Support") for a, b in zip(points, points[1:])]
        with self.assertRaisesRegex(ValueError, "encloses divider on 1 layers"):
            self.audit()
        # Opening the loop still leaves a joint along one side.
        self.support[1.631].pop()
        with self.assertRaisesRegex(ValueError, "Joined supports"):
            self.audit()

    def test_first_layer_connection(self):
        a, b, w, _ = self.support[8.8][0]
        self.support[0.2] = [(a - [0, 2], b + [6, -2], w, "Support")]
        with self.assertRaisesRegex(ValueError, "Joined supports"):
            self.audit()

    def test_interface_rounding(self):
        self.support[8.799] = self.support.pop(8.8)
        self.support[9.999] = self.support.pop(10.)
        self.assertEqual(self.audit()["max_support_z"], 9.999)

    def test_missing_interface_layer(self):
        self.support[8.525] = self.support.pop(8.8)
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_interface_gap(self):
        a, b, w, kind = self.support[8.8][0]
        self.support[8.8] = [(a, b - [2, 0], w, kind)]
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_interface_coverage(self):
        # Evenly spaced, so only total coverage is limiting.
        origin = np.array(DEFAULT.rear_origin[:2])
        for width in (0.40, 0.35):
            self.support[8.8] = [(origin + [x, 0], origin + [x, 1.5], width, "Support interface")
                                 for x in np.linspace(-4.5, 4.5, 10)]
            if width == 0.40:
                self.assertAlmostEqual(self.audit()["coverage_mm"][0], 4.0)
            else:
                with self.assertRaisesRegex(ValueError, "Missing local support"):
                    self.audit()

    def test_stray_above_ceiling(self):
        self.support[10.201] = self.support[8.8]
        with self.assertRaisesRegex(ValueError, "High support"):
            self.audit()

    def test_missing_usb_only(self):
        del self.support[8.8]
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_wrong_interface(self):
        self.support[10.] = self.support[8.8]
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_missing_power_road(self):
        self.bridges[10.4].pop()
        with self.assertRaisesRegex(ValueError, "Missing bridge"):
            self.audit()

    def test_outside_rear(self):
        a, b, w, kind = self.support[8.8][0]
        self.support[1.] = [(a + 30, b + 30, w, kind)]
        with self.assertRaisesRegex(ValueError, "outside rear"):
            self.audit()

    def test_non_silver(self):
        with self.assertRaisesRegex(ValueError, "Unexpected support"):
            support_audit(self.support, {}, "left_foot", DEFAULT)
