"""Regressions that cannot be detected by unloaded three-point contact alone."""

import unittest

import numpy as np
import shapely as sh

import build
import build_3mf as bs
from omnis_case import ball_load, bezel as cad, ceramic_checks as cc, rear_seat_checks as rear
from omnis_case import bezel_checks, bezel_roads, ceramic_roads


class BallLoadTests(unittest.TestCase):
    def test_old_triangle_loses_center(self):
        old = np.array(
            [[0, -28.7756668, 16.1], [17.6803076, -21.317627, 21.1], [-17.6803076, -21.317627, 21.1]]
        )
        axes = (old - cad.C) / 29
        self.assertGreater(cc.reactions(axes, 0).min(), 0)
        with self.assertRaisesRegex(ValueError, "seat unloads"):
            cc.reactions(axes, 0.2)

    def test_combined_load(self):
        self.assertGreater(cc.reactions(cad.SEATS, 5, 0.5).min(), 0)

    def test_replacement_is_single_and_separate(self):
        self.assertEqual([part for part, *_ in bs.CUP_ITEMS], ["right_ball_cup"])
        self.assertNotIn(bs.CUP_ITEMS, (bs.PLATES | bs.ACCESSORIES).values())
        with self.assertRaisesRegex(ValueError, "outside"):
            bs.replacement(bs.PROJECTS / "cup.3mf", bs.STL, cad.p, True, name=bs.CUP_45C, items=bs.CUP_ITEMS)
        with self.assertRaises(ValueError):
            bs.check_project(bs.PROJECTS / "05_right_trackball.3mf", bs.CUP_ITEMS)

    def test_clogged_rear_release_groove(self):
        u = cad.SEATS[1]
        plug = cad.box(1.3, 1.6, -0.1, 0.1, 1.2, 1.6).translate(cad.C + 29 * u)
        with self.assertRaisesRegex(ValueError, "blocked rear removal pin"):
            rear.hard_stops(cad.bayonet() + plug, u)

    def test_weak_rear_clip(self):
        leaf = rear.profiles(cad.bayonet(), cad.SEATS[1])[0]
        with self.assertRaisesRegex(ValueError, "weak rear capture"):
            rear.capture(leaf, np.zeros(3), 0.1)

    def test_bezel_intrusion(self):
        state = [(cad.C, 27.5)]
        face = cad.bezel()
        self.assertGreater(ball_load.gap(face, state), 0.25)
        with self.assertRaisesRegex(ValueError, "loaded clearance"):
            ball_load.gap(face.translate((0, 0, 2.0)), state)

    def test_missing_rear_land(self):
        upper = cad.local(cad.assembly.base_world(cad.p, "right"))
        foot = cad.local(cad.assembly.foot_world(cad.p, "right"))
        cup = cad.bayonet()
        self.assertLess(ball_load.mount(cup, upper, foot)["post_error_mm"], 0.0001)
        with self.assertRaisesRegex(ValueError, "rear post gap"):
            ball_load.mount(cup, upper, foot.translate((0, 0, 0.14)))

    def test_shallow_rear_stops(self):
        # Prototype A, resolved in the previous horizontal insertion frame.
        n = cad.g.unit([-0.05617918, 0.65708045, 0.75172414])
        stops = np.array(
            [[0, 0, -1], [-0.57241855, 0.36682315, 0.73333333], [0.57241855, 0.36682315, 0.73333333]]
        )
        self.assertTrue(np.all(np.linalg.solve(stops.T, n) > 0))
        with self.assertRaisesRegex(ValueError, "stop pivot at mu=0.35"):
            cc.check_pivot(stops, n, 1.0)


class RearSeatTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.u = cad.SEATS[1]
        cls.origin = cad.C + 29 * cls.u
        cls.cup = cad.bayonet(stop=cad.PRINT_STOP)
        cls.upper = cad.local(cad.assembly.base_world(cad.p, "right"))
        cls.foot = cad.local(cad.assembly.foot_world(cad.p, "right"))

    def test_cut_stop(self):
        for cut in (cad.box(1, 3, -.6, .6, -6, 0), cad.box(-3, 2, .6, 3, .2, 2)):
            with self.subTest(cut=cut.bounding_box()), self.assertRaisesRegex(ValueError, "rear stop position"):
                rear.hard_stops(self.cup - cut.translate(self.origin), self.u)

    def test_one_end_of_post_missing(self):
        # Keep the opposite side and the centre of the pad at nominal height.
        for side in (-1, 1):
            cut = cad.box(26.8, 27.2, 5.5, 5.9, 26.3, 27).scale((side, 1, 1))
            with self.subTest(side=side), self.assertRaisesRegex(ValueError, "rear post gap"):
                ball_load.mount(self.cup - cut, self.upper, self.foot, cad.FLANGE_COMP)

    def test_ring_post_point_contact(self):
        for side in (-1, 1):
            cut = cad.arc(28.3, 29, 245, 250, 26.3, 27).scale((side, 1, 1))
            x, y, _ = cad.xyz(247, 28.6)
            tip = cad.M.sphere(.2, 32).translate((side * x, y, cad.BACK + cad.p.cheek_gap - .2))
            with self.subTest(side=side), self.assertRaisesRegex(ValueError, "rear post gap"):
                ball_load.mount((self.cup - cut) + tip, self.upper, self.foot, cad.FLANGE_COMP)

    def test_window_offset(self):
        result = ball_load.mount(self.cup, self.upper, self.foot, cad.FLANGE_COMP)
        np.testing.assert_allclose(result["window_mm"], [.147, .213], atol=.0001)
        self.assertLess(result["window_error_mm"], .0001)
        self.assertLess(result["post_play_mm"], .0001)
        with self.assertRaisesRegex(ValueError, "front flange gap"):
            ball_load.mount(self.cup, self.upper.translate((0, 0, -.05)), self.foot, cad.FLANGE_COMP)

    def test_leaf_too_tight(self):
        profile = rear.profiles(self.cup, self.u)[0]
        with self.assertRaisesRegex(ValueError, "rear principal strain"):
            rear.response(profile, np.array([0, .04, 0]))

    def test_cut_leaf(self):
        cut = cad.box(-1.5, 1.6, 1.2, 3.3, -3, -.2).translate(self.origin)
        with self.assertRaisesRegex(ValueError, "missing or fused rear leaf"):
            rear.profiles(self.cup - cut, self.u)

    def test_thin_arm(self):
        notch = cad.box(0, 35, -34, 34, 27, 27.5) - cad.box(23.6, 24.6, -1, 0, 26, 28)
        with self.assertRaisesRegex(ValueError, "rear arm strain"):
            ball_load.inspect(self.cup - notch, cad.bezel(), self.foot, cad.C + 29 * cad.SEATS)

    def test_overhanging_rear_shelf(self):
        shelf = cad.box(22, 27, 0, 1, 32, 33)
        with self.assertRaises(AssertionError):
            bezel_checks.rear_slope(build.to_trimesh(self.cup + shelf))


class CupRoadTests(unittest.TestCase):
    u = cad.SEATS[1]

    def bearing_roads(self):
        # One round-ended 0.4 mm bead tangent to each of the three contacts.
        def bead(lo, hi, x, y):
            p = np.array([x, y])
            axis = p / np.linalg.norm(p)
            return lo, hi, sh.linestrings([[p + .2 * axis, p + .6 * axis]]), np.array([.2])

        y = np.sqrt(1.5**2 - rear.LAND_X**2 - rear.LAND_Z**2)
        return [bead(-1, -.9, 1.2, 0),
                *(bead(rear.LAND_Z, rear.LAND_Z + .1, rear.LAND_X, s * y) for s in (-1, 1))]

    def test_missing_floor_or_upper_bead(self):
        stock = self.bearing_roads()
        np.testing.assert_allclose(rear.bearing(stock, self.u), 0, atol=1e-7)
        for i in range(3):
            with self.subTest(missing=i), self.assertRaisesRegex(ValueError, "missing rear stop"):
                rear.bearing(stock[:i] + stock[i + 1:], self.u)

    def test_shifted_seat(self):
        stock = [(lo + .03, hi + .03, lines, r) for lo, hi, lines, r in self.bearing_roads()]
        with self.assertRaisesRegex(ValueError, "printed rear position"):
            rear.bearing(stock, self.u)

    def test_obstructed_insertion(self):
        # Clear of the seated ball, directly on the approach path.
        obstruction = (-2.1, -2., sh.linestrings([[[-2.3, -.2], [-2.3, .2]]]), np.array([.2]))
        with self.assertRaisesRegex(ValueError, "blocked inclined insertion"):
            rear.bearing(self.bearing_roads() + [obstruction], self.u)

    def test_missing_or_fused_printed_leaf(self):
        origin = (cad.C + 29 * self.u)[:2]

        def bead(y0, y1):
            a, b = (origin + [[4.9, y0], [4.9, y1]]) * [-1, 1]
            return a, b, .9, "Outer wall"

        lower = [bead(-3, 3)]
        for layer in ([bead(-2.7, -1.6)], [bead(-2.7, -1.6), bead(0, 2.7)]):
            with self.subTest(count=len(layer)), self.assertRaisesRegex(ValueError, "missing or fused rear leaf"):
                rear.printed([(28.1, 28.2, lower), (28.2, 28.3, layer)], self.u, extrusion=True)

    def test_low_support(self):
        def line(y):
            return np.array([0., y]), np.array([5., y]), .5, "Outer wall"

        self.assertEqual(bezel_roads.layer_contact({.2: [line(0)], .4: [line(0)]}), 1)
        with self.assertRaisesRegex(ValueError, "Low support"):
            bezel_roads.layer_contact({.2: [line(0)], .4: [line(.3)]})

    def test_high_travel(self):
        gcode = "; Z_HEIGHT: 9\nG1 Z9\nG1 X2 Y0 F18000"
        with self.assertRaisesRegex(ValueError, "High flat travel"):
            bezel_roads.audit({}, {}, [], gcode)

    def test_thin_column(self):
        # A floor that separates from the shell and widens above a thin root.
        def layers(width):
            result = {}
            for i in range(51):
                h = i / 10
                half = 4 if i in (0, 50) else .16 + .46 * h
                column = (np.array([0., -half]), np.array([0., half]), width + .12 * h, "Outer wall")
                shell = (np.array([-5., 4.]), np.array([5., 4.]), .8, "Outer wall")
                result[round(h + .1, 1)] = [column, shell]
            return result

        good = ceramic_roads.column_stress(layers(1.3))
        self.assertAlmostEqual(good["root_z_mm"], .1)
        self.assertAlmostEqual(good["height_mm"], 4.9)
        self.assertGreater(good["area_mm2"], 1.7)
        self.assertGreater(good["MPa_per_N"], 0)
        self.assertLess(good["MPa_per_N"], 25)
        with self.assertRaisesRegex(ValueError, "isolated cup column"):
            ceramic_roads.column_stress(layers(.78))
