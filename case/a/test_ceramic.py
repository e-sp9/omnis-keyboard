"""Negative controls cut or add material to printable cup and bezel meshes."""

import unittest
from dataclasses import replace

import numpy as np
import shapely as sh

from omnis_a import bezel as cad, ceramic, ceramic_checks as check, ceramic_roads as roads


class CeramicTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        parts = cad.printable()
        cls.cup = parts["right_ball_cup"].mirror((1, 0, 0))
        cls.face = parts["right_ball_bezel"].mirror((1, 0, 0)).translate((0, 0, -cad.HEIGHT))

    def at_center(self, feature):
        return cad.g.move(feature, *ceramic.frame(cad.C, cad.SEATS[0]))

    def test_intact(self):
        centers, rows = check.inspect(self.cup, self.face, cad.p)
        np.testing.assert_allclose(centers, cad.C + 29 * cad.SEATS, atol=1e-5)
        self.assertEqual([round(v[1], 3) for v in rows], [2.4] * 3)
        self.assertEqual([round(v[2], 3) for v in rows], [7.4] * 3)

    def test_proud_floor(self):
        bump = self.at_center(cad.box(-.5, .5, -.3, .4, -1.7, -1.3))
        with self.assertRaisesRegex(ValueError, "seat height"):
            check.inspect(self.cup + bump, self.face, cad.p)

    def test_contacting_rim(self):
        ridge = self.at_center(cad.box(2, 2.5, -1.8, -.4, -.5, 0))
        with self.assertRaisesRegex(ValueError, "rim clearance"):
            check.inspect(self.cup + ridge, self.face, cad.p)

    def test_missing_capture(self):
        cut = self.at_center(cad.box(1, 3.2, -1, .6, .3, 1.5))
        with self.assertRaisesRegex(ValueError, "clip"):
            check.inspect(self.cup - cut, self.face, cad.p)

    def test_welded_spring(self):
        tie = self.at_center(cad.box(2.5, 4.2, -.25, .5, -2, -1))
        with self.assertRaisesRegex(ValueError, "clip"):
            check.inspect(self.cup + tie, self.face, cad.p)

    def test_back_edge_pinches_only_with_lift(self):
        # A narrow ledge is clear at normal seating. Only the positive
        # tolerance stack should reveal the collision at maximum diameter.
        face = self.face + cad.arc(24.80, 26, 87, 93, -.2, .2)
        r = max(check.RADII)
        center = cad.C + roads.sphere(r)[1]
        self.assertGreater(check.clearance(face, center, r), 0)
        self.assertLess(check.clearance(face, center - [0, 0, .2], r), 0)
        with self.assertRaisesRegex(ValueError, "locked clearance"):
            check.inspect(self.cup, face, cad.p)

    def test_wrong_sensor_stack(self):
        with self.assertRaisesRegex(ValueError, "focus"):
            check.inspect(self.cup, self.face, replace(cad.p, lens_height=cad.p.lens_height + .1))

    def test_width_and_layer_top_matter(self):
        a, b = np.array([-4., 25.1]), np.array([4., 25.1])

        def gap(width):
            return roads.gaps({1.6: [(a, b, width, "Outer wall")]}, True)["raised_mm"][-1]

        self.assertGreater(gap(.42), 0)
        self.assertLess(gap(.70), 0)

    def test_sliced_floor_and_v(self):
        base = sh.linestrings([[[-.5, 0], [.5, 0]]])
        normals = np.array([[-.5, np.sqrt(.75)], [.5, np.sqrt(.75)]])
        tangent = normals[:, ::-1] * [-1, 1]
        walls = sh.linestrings(np.stack([1.7 * normals + delta * tangent
                                         for delta in (-.65, .65)], axis=1))

        def center(floor, width):
            stock = [(-1.7, floor, base, np.array([.2])),
                     (-.1, .1, walls, np.full(2, width / 2))]
            return roads.bearing_center(np.eye(3), np.zeros(3), stock)

        np.testing.assert_allclose(center(-1.5, .4), 0, atol=1e-7)
        with self.assertRaisesRegex(ValueError, "printed seat height"):
            center(-1.3, .4)
        with self.assertRaisesRegex(ValueError, "printed V"):
            center(-1.5, .5)

    def test_leaf_section_and_inadequate_capture(self):
        # I = b h^3 / 12 for a 2 x 1 mm rectangle loaded across its width.
        inverse_i, strain = roads.section_properties(sh.box(4, -2, 6, -1), np.array([1., 0.]))
        self.assertAlmostEqual(inverse_i, 1.5)
        self.assertAlmostEqual(strain, 1.5)
        profile = [(-7.7, 0, 1.55, inverse_i, strain), (0, .3, 1.5, inverse_i, strain),
                   (.3, .5, 1.42, inverse_i, strain)]
        self.assertGreater(roads.clip_response(profile)["pull_N"], .025)
        with self.assertRaisesRegex(ValueError, "capture"):
            roads.clip_response(profile, -.055)

    def test_split_gauge_backbone(self):
        leaves = [p.buffer(.68) for p in roads.leaf_points(20)]
        body = sh.box(-30, 4, 30, 8)
        self.assertEqual(roads.gauge_backbone(sh.union_all([body, *leaves]), 20), 1)
        with self.assertRaisesRegex(ValueError, "separate gauge"):
            roads.gauge_backbone(sh.union_all([body - sh.box(-1, 3, 1, 9), *leaves]), 20)
        with self.assertRaisesRegex(ValueError, "leaf"):
            roads.gauge_backbone(sh.union_all([body, *leaves[1:]]), 20)


if __name__ == "__main__":
    unittest.main()
