"""Defects in the actual printed lid, independent of the generator's glyph list."""

import unittest
from pathlib import Path

import numpy as np

from check import load_manifold
from omnis_case import battery, battery_logo_checks as checks, geom


class BatteryLogo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = Path(__file__).parent / "stl"
        cls.mesh, cls.cap = load_manifold(folder / "left_battery_cap.stl")
        cls.blank = battery.printpart("cap", battery.blank_lid(), False)

    def test_printed_lid(self):
        self.assertTrue(self.mesh.is_volume)
        self.assertEqual(len(self.cap.decompose()), 1)
        depth, backing, outside = checks.geometry(self.cap)
        self.assertAlmostEqual(depth, .20)
        self.assertAlmostEqual(backing, 1.40)
        self.assertAlmostEqual(outside, 0)

    def test_missing_n(self):
        fill = self.blank ^ geom.box(16, 22, 0, 4.5, 0, 1)
        with self.assertRaisesRegex(ValueError, "found 4"):
            checks.geometry(self.cap + fill)

    def test_lost_o_island(self):
        # Mill away the entire counter, leaving the outer O contour intact.
        center = geom.box(17.65, 20.35, -9.95, -7.30, -.1, .20)
        with self.assertRaisesRegex(ValueError, "counter"):
            checks.geometry(self.cap - center)

    def test_too_deep(self):
        notch = geom.box(18, 20, 5.6, 6, -.1, .6)
        with self.assertRaisesRegex(ValueError, "depth"):
            checks.geometry(self.cap - notch)

    def test_shallow_damage_below_inspection_plane(self):
        # Still 0.20 mm deep with the correct section at z=0.10.
        nick = geom.box(18, 20, 4.8, 5, -.1, .05)
        with self.assertRaisesRegex(ValueError, "taper"):
            checks.geometry(self.cap - nick)

    def test_lost_hook(self):
        with self.assertRaisesRegex(ValueError, "outside logo"):
            checks.geometry(self.cap - geom.box(13, 17, 17, 23, 4, 6))

    def test_wall_start_in_modifier(self):
        with self.assertRaisesRegex(ValueError, "Outer wall starts"):
            checks.first_layer([(np.array([19., 0]), np.array([19., 1]), .5, "Outer wall")])
