"""Regressions that cannot be detected by unloaded three-point contact alone."""

import unittest

import numpy as np

import build_3mf as bs
from omnis_case import ball_load, bezel as cad, ceramic_checks as cc, rear_seat_checks as rear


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
        self.assertLess(max(ball_load.mount(cup, upper, foot)), 0.0001)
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
