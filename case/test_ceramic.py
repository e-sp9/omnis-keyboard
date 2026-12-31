"""Negative controls cut or add material to printable cup and bezel meshes."""

import unittest
from dataclasses import replace

import numpy as np
import shapely as sh

from omnis_case import bezel as cad, ceramic, ceramic_checks as check, ceramic_roads as roads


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
        cut = self.at_center(cad.box(1, 3.2, -1, .1, .3, 1.5))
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

    def test_printed_lands(self):
        base = sh.linestrings([[[-.5, 0], [.5, 0]]])
        normals = np.array([[-ceramic.COSINE, ceramic.SINE], [ceramic.COSINE, ceramic.SINE]])
        tangent = normals[:, ::-1] * [-1, 1]
        walls = sh.linestrings(np.stack([(ceramic.STOP_R + .2) * normals + delta * tangent
                                         for delta in (-.3, .3)], axis=1))

        def center(floor, width):
            stock = [(-1.7, floor, base, np.array([.2])),
                     (ceramic.STOP_Z, ceramic.STOP_Z + .2, walls, np.full(2, width / 2))]
            return roads.bearing_center(stock)[0]

        np.testing.assert_allclose(center(-1.5, .4), 0, atol=1e-7)
        with self.assertRaisesRegex(ValueError, "printed seat height"):
            center(-1.3, .4)
        with self.assertRaisesRegex(ValueError, "printed stop"):
            center(-1.5, .5)

    def test_old_open_top_loses_all_seats_under_self_weight(self):
        old = [[0, 0, -1], [-.5, np.sqrt(.75), 0], [.5, np.sqrt(.75), 0]]
        for u in cad.SEATS:
            with self.assertRaisesRegex(ValueError, "stop unloads.*mu=0.0"):
                check.check_load(u, old)

    def test_low_stops_allow_rolling_off_floor_despite_static_balance(self):
        height, sine = .70, .475
        y = sine * np.sqrt(1.5**2 - height**2)
        x = np.sqrt(1.5**2 - height**2 - y**2)
        stops = np.array([[0, 0, -1.5], [-x, y, height], [x, y, height]]) / 1.5
        # All three prototype seats used the horizontal insertion frame.
        centers = np.array([[0, -28.7756668, 16.1], [17.6803076, -21.317627, 21.1],
                            [-17.6803076, -21.317627, 21.1]])
        for u in (centers - cad.C) / 29:
            normal = ceramic.frame(cad.C, u)[0].T @ u
            self.assertTrue(np.all(np.linalg.solve(stops.T, normal) > 0))
            with self.subTest(seat=u), self.assertRaisesRegex(ValueError, "stop pivot at mu=0.35"):
                check.equilibrium(stops, normal, 1.)

    def test_central_seat_rolls_out_only_under_tangential_force(self):
        # A V and an upper stop hold static weight. Friction toward -Z can
        # unload the upper stop. Isolate translation from the torque limit.
        stops = [[0, 0, 1], [-.5, np.sqrt(.75), 0], [.5, np.sqrt(.75), 0]]
        u = cad.SEATS[0]
        normal = ceramic.frame(cad.C, u)[0].T @ u
        self.assertTrue(np.all(np.linalg.solve(np.array(stops).T, normal) > 0))
        with self.assertRaisesRegex(ValueError, "stop unloads.*mu=0.35"):
            check.equilibrium(stops, normal, .47, socket_mu=1.)

    def test_torque_cannot_be_balanced_by_radial_reactions(self):
        stops = [[0, 0, -1], [-.8, .36, .48], [.8, .36, .48]]
        with self.assertRaisesRegex(ValueError, "stop torque"):
            check.equilibrium(stops, np.array([0., 1., 0.]), .47, socket_mu=0.)

    def test_clogged_release_slot(self):
        tie = self.at_center(cad.box(-.9, .9, 1.4, 2, 2, 3))
        with self.assertRaisesRegex(ValueError, "removal pin"):
            check.inspect(self.cup + tie, self.face, cad.p)

    def test_slot_fits_thin_pin_only(self):
        lip = self.at_center(cad.box(.24, .7, 1.25, 1.75, 1.2, 2))
        with self.assertRaisesRegex(ValueError, "removal pin"):
            check.inspect(self.cup + lip, self.face, cad.p)

    def test_unsupported_short_inner_road(self):
        road = [(np.array([0., 0.]), np.array([.13, 0.]), .35, "Inner wall")]
        below = [(np.array([0., .25]), np.array([.13, .25]), .35, "Inner wall")]
        self.assertAlmostEqual(roads.support(road, road), 1)
        with self.assertRaisesRegex(ValueError, "road support"):
            roads.support(road, below)

    def test_section_moments(self):
        inverse, fibers = roads.section_properties(sh.box(4, -2, 6, -1))
        self.assertAlmostEqual(inverse[0, 0], 1.5)
        self.assertAlmostEqual(abs(fibers[:, 0]).max(), 1.5)

    def test_tolerance_limits(self):
        def spring(x, width):
            return roads.clip_response([(-ceramic.LENGTH, .9, sh.box(x, -.90, x + width, -.33))])

        with self.assertRaisesRegex(ValueError, "play"):
            spring(1.42, 1.6)
        with self.assertRaisesRegex(ValueError, "weak capture"):
            spring(1.39, 1.6)
        with self.assertRaisesRegex(ValueError, "clip strain"):
            spring(1.28, 2.)
        limits = roads.solid_clips(self.cup)
        self.assertGreaterEqual(limits["seated_N"][0], .10)
        self.assertGreater(limits["preload_mm"][0], 0)
        self.assertLessEqual(limits["strain_pct"][1], .70)

    def test_split_gauge_backbone(self):
        for z, count in [(12, 2), (30, 4)]:
            with self.subTest(z=z):
                self.split_at(z, count)

    def split_at(self, z, count):
        leaves = [p.buffer(.68) for p in roads.leaf_points(z)]
        self.assertEqual(len(leaves), count)
        body = sh.box(-30, 4, 30, 8)
        self.assertEqual(roads.gauge_backbone(sh.union_all([body, *leaves]), z), 1)
        with self.assertRaisesRegex(ValueError, "separate gauge"):
            roads.gauge_backbone(sh.union_all([body - sh.box(-1, 3, 1, 9), *leaves]), z)
        with self.assertRaisesRegex(ValueError, "leaf"):
            roads.gauge_backbone(sh.union_all([body, *leaves[1:]]), z)


if __name__ == "__main__":
    unittest.main()
