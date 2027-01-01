"""Defects in the actual coupon, assembly coordinates and deposited roads."""

import unittest

import numpy as np
import shapely as sh
from shapely import affinity

from check import load_rear_coupon
from omnis_case import geom, power_checks as checks, rear, seam_checks
from omnis_case.params import DEFAULT as P


class PowerMarks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.part = "rear_fit_test"
        cls.mesh, cls.body = load_rear_coupon(P)
        cls.shapes = [q.buffer(-.06) for q in rear.legend()]

    def test_coupon(self):
        self.assertTrue(self.mesh.is_volume)
        self.assertEqual(len(self.body.decompose()), 1)
        checks.geometry(self.body, self.part, P)
        checks.shoulder(rear.slider().slice(3.8))

    def test_shallow_exterior_fold_is_still_counted(self):
        # Two 45° tapers of identical depth, one inside the footprint and one at its edge.
        slab = geom.box(-5, 5, -5, 5, 0, 3)
        tool = rear.along_y(geom.section([(-1, -.1), (1, -.1), (.7, .2), (-.7, .2)]), -6, 6)
        inside = slab - (tool ^ geom.box(-2, 2, -1, 1, -1, 1))
        self.assertEqual(seam_checks.folds(seam_checks.Mesh(inside), P), [])
        cut = inside - tool.translate((5, 0, 0))
        self.assertEqual(len(seam_checks.folds(seam_checks.Mesh(cut), P)), 1)

    def test_lost_rear_counter(self):
        hole = geom.box(9.99, 11.21, 1.98, 3, 5.18, 6.22)
        with self.assertRaisesRegex(ValueError, "rear profile"):
            checks.geometry(self.body - hole, self.part, P)

    def test_rear_overcut(self):
        with self.assertRaisesRegex(ValueError, "rear depth"):
            checks.geometry(self.body - geom.box(14.8, 15.2, 1.5, 2.2, 5, 6), self.part, P)

    def test_hidden_thin_floor(self):
        x, y = rear.legend_center(P, self.part)
        with self.assertRaisesRegex(ValueError, "bed depth"):
            checks.geometry(self.body - geom.box(x, x+1, y, y+1, .40, 2), self.part, P)

    def test_missing_bed_counter(self):
        o, n, arrow = self.shapes
        with self.assertRaisesRegex(ValueError, "counter"):
            checks.contours(sh.Polygon(o.exterior) | n | arrow, P, bed=True, sliced=True)

    def test_reversed_arrow(self):
        o, n, arrow = self.shapes
        with self.assertRaisesRegex(ValueError, "arrow"):
            checks.contours(o | n | affinity.scale(arrow, -1, 1), P, bed=True, sliced=True)

    def test_swapped_io(self):
        marks = checks.polygon(rear.signs(P))
        with self.assertRaisesRegex(ValueError, "counter"):
            checks.contours(affinity.scale(marks, -1, 1, origin=(P.switch_x, 0)), P, bed=False, sliced=True)

    def test_broken_n(self):
        o, n, arrow = self.shapes
        with self.assertRaisesRegex(ValueError, "gap"):
            checks.contours(o | (n - sh.box(.6, -1, .8, 1)) | arrow, P, bed=True, sliced=True)

    def test_missing_arrow_tip(self):
        o, n, arrow = self.shapes
        with self.assertRaisesRegex(ValueError, "overlap|arrow"):
            checks.contours(o | n | (arrow - sh.box(4, -2, 6, 2)), P, bed=True, sliced=True)

    def test_reversed_step(self):
        with self.assertRaisesRegex(ValueError, "shoulders"):
            checks.shoulder(rear.slider().slice(3.8).mirror((1, 0)))

    def test_flat_slider(self):
        with self.assertRaisesRegex(ValueError, "shoulders"):
            checks.shoulder(geom.rect(0, 1.25, 2, 2))

    def test_lost_first_layer_paths(self):
        with self.assertRaisesRegex(ValueError, "first layer"):
            checks.roads({.2: []}, self.part, P)

    def test_seam_in_legend(self):
        a = np.array(rear.legend_center(P, self.part))
        with self.assertRaisesRegex(ValueError, "seam"):
            checks.roads({.2: [(a, a + (1, 0), .5, "Outer wall")]}, self.part, P)

    def test_seam_on_shoulder(self):
        a = np.array([.48, -2.04])
        with self.assertRaisesRegex(ValueError, "seam"):
            checks.roads({2.8: [(a, a + (.2, 0), .42, "Outer wall")]}, "rear_switch_slider", P)


if __name__ == "__main__":
    unittest.main()
