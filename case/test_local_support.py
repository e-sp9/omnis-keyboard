"""Geometric counterexamples for the single supported bezel opening."""
import unittest
import numpy as np
from build_3mf import support_audit
from omnis_case.params import DEFAULT
from omnis_case import roof_audit


class BezelTest(unittest.TestCase):
    def setUp(self):
        self.offset = np.array(DEFAULT.rear_origin[:2])

        def line(x, y, span, kind="Support interface", width=.6):
            return (self.offset + [x - span / 2, y], self.offset + [x + span / 2, y], width, kind)

        self.line = line
        self.support = {.2: [line(6, 1.5, 24, "Support")], 10.: [line(6.05, 1.5, 26)]}
        self.body = {10.2: [line(-10, 1.5, 1, "Outer wall")], .2: [line(-10, 1.5, 1, "Outer wall")], 10.4: [line(6.05, 1.5, 30, "Outer wall")]}

    def audit(self):
        return support_audit(self.support, self.body, "left_base", DEFAULT)

    def test_valid(self):
        self.assertEqual(self.audit()["max_support_z"], 10.)

    def test_missing(self):
        self.support.clear()
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_missing_bottom(self):
        del self.support[.2]
        with self.assertRaisesRegex(ValueError, "Missing bezel"):
            self.audit()

    def test_lost_end(self):
        self.support[10.] = [self.line(6, 1.5, 20)]
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_center_gap(self):
        self.support[10.] = [self.line(x, 1.5, 11) for x in (-1.5, 13.5)]
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_missing_wall(self):
        self.body[10.4] = [self.line(6, 1.5, 24, "Outer wall")]
        with self.assertRaisesRegex(ValueError, "Missing bridge"):
            self.audit()

    def test_unexpected(self):
        with self.assertRaisesRegex(ValueError, "Unexpected support"):
            support_audit(self.support, {}, "left_foot", DEFAULT)

    def test_above_roof(self):
        self.support[10.3] = self.support[10.]
        with self.assertRaisesRegex(ValueError, "High support"):
            self.audit()

    def test_displaced(self):
        self.support[.2] = [self.line(23, 1, 2)]
        with self.assertRaisesRegex(ValueError, "outside"):
            self.audit()

    def test_collision(self):
        self.body[.2].append(self.line(2, 1.5, 2, "Outer wall"))
        with self.assertRaisesRegex(ValueError, "touches"):
            self.audit()

    def test_wrong_kind(self):
        self.support[10.] = [self.line(6, 1.5, 26, "Support")]
        with self.assertRaisesRegex(ValueError, "Missing local support"):
            self.audit()

    def test_wing_bounds(self):
        wing = (np.array([61, -18]), np.array([70, -13]), .42, "Support")
        local, other = roof_audit.partition_wing({72.88: [wing], **self.support})
        self.assertEqual(set(other), {.2, 10.})
        self.assertEqual(set(local), {72.88})
        with self.assertRaisesRegex(ValueError, "Missing or high wing"):
            roof_audit.wing_clearance({}, {**local, .2: [wing], 73.6: [wing]})

    def test_split_pad(self):
        self.support[.2] = [self.line(x, 1.5, 10, "Support") for x in (-1, 13)]
        with self.assertRaisesRegex(ValueError, "Split bezel pad"):
            self.audit()

    def test_extra_window_material(self):
        from omnis_case import rear_roads

        for h in (.2, .4, 7.8):
            layers = {round(i * .2, 3): [] for i in range(1, 52)}
            layers[h].append(self.line(6, 1, .43, "Outer wall"))
            with self.assertRaisesRegex(ValueError, "一体窓に余分"):
                rear_roads.single_window(layers, "left_base", DEFAULT)

    def test_wing_missing_or_misplaced(self):
        road = (np.array([61., -18]), np.array([70., -13]), .42, "Support")
        for wing in ({}, {.2: [road], 72.88: [road], 73.72: [road]}):
            with self.assertRaisesRegex(ValueError, "Missing or high wing"):
                roof_audit.wing_clearance({}, wing)
        with self.assertRaisesRegex(ValueError, "Unexpected wing footprint"):
            roof_audit.wing_clearance({}, {.2: [road], 72.88: [road]})
