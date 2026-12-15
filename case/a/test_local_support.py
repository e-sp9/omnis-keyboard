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
        self.assertEqual(self.audit()["high_segments"], 0)

    def test_stray_above_ceiling(self):
        self.support[73.4] = self.support[8.8]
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
