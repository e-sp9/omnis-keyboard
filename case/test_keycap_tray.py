"""Positive and negative controls on the actual storage plate, caps and extrusion sections."""

from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np
import shapely as sh

import build_3mf
import keycap_tray as tray
import tray_checks as checks
import tray_roads as roads
from omnis_case import geom

HERE = Path(__file__).parent


class Storage(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = checks.load(HERE / "stl")
        cls.caps = checks.caps(HERE / "stl")
        cls.pin = tray.post(tray.WIDTH, -tray.RISE)
        cls.foot = checks.socket("c1", cls.caps["c1"])[0]

    def test_release(self):
        checks.inspect(HERE / "stl")
        project = HERE / "3mf" / f"{tray.PROJECT}.3mf"
        build_3mf.check_project(project, build_3mf.ACCESSORIES[tray.PROJECT])
        roads.mesh_check(project, HERE / "stl" / f"{tray.PART}.stl")

    def test_zones_and_marks(self):
        places = list(tray.seats())
        self.assertEqual([s.label for s in places[:30] if s.label], ["F", "J"])
        self.assertEqual([s.below for s in places if s.label == "CLICK"], ["1", "2"])
        self.assertEqual([s.kind for s in places if s.turn == 180], ["macro"])
        self.assertEqual(len([s for s in places if not s.label and s.kind == "c1"]), 28)
        for seat in places:
            tile = geom.planar_slice(tray.segment(seat.cell, seat.wide), tray.DECK - .001)
            for mark in tray.marks(seat):
                with self.subTest(label=seat.label, x=seat.x, y=seat.y):
                    self.assertTrue(tile.buffer(-.40).covers(mark))
                    self.assertGreater(mark.distance(sh.Point(seat.x, seat.y)), tray.ROOT + .30)

    def test_missing_short_and_chipped_posts(self):
        checks.inspect_post(self.pin, self.foot, tray.WIDTH)
        for defect in (self.pin.trim_by_plane((0, 0, -1), 0),
                       self.pin.trim_by_plane((0, 0, -1), -2.4),
                       self.pin - geom.box(1.65, 2, -1, 1, .1, 1.2),
                       self.pin - geom.box(-.1, .1, -.1, .1, .1, 1.2),
                       self.pin - geom.box(2.3, 3.4, -.5, .5, -.1, .1)):
            with self.subTest(), self.assertRaises(ValueError):
                checks.inspect_post(defect, self.foot, tray.WIDTH)

    def test_barrel_bottoms_out_or_skirt_hits(self):
        seat = next(tray.seats())
        cap = seat.cap(self.caps[seat.kind])
        checks.clear(self.board, cap)
        with self.assertRaisesRegex(ValueError, "Interference"):
            checks.clear(self.board, cap.translate((0, 0, -.1)))
        rim = seat.place(geom.box(7, 8.4, -1, 1, 2, 8))
        with self.assertRaisesRegex(ValueError, "Interference"):
            checks.clear(self.board + rim, cap)

    def test_rotation_only_collision(self):
        first, second = list(tray.seats())[:2]
        bounds = {"c1": checks.envelopes(self.caps["c1"])}
        checks.gaps([first, second], bounds)
        close = replace(second, x=first.x + 16.7)
        checks.gaps([first, close], {"c1": bounds["c1"][:1]})
        with self.assertRaisesRegex(ValueError, "Neighbour collision"):
            checks.gaps([first, close], {"c1": bounds["c1"][:2]})

    def test_coupon_underlines_only_the_selected_width(self):
        self.assertEqual(tray.WIDTH, 1.26)
        for selected in tray.STEPS:
            with self.subTest(width=selected), patch.object(tray, "WIDTH", selected):
                deck = geom.planar_slice(tray.make(True), tray.FIT_DECK - tray.ENGRAVE / 2)
                for x, _, width in tray.positions(True):
                    line = sh.box(x - 5, -7.4, x + 5, -6.9)
                    if width == selected:
                        self.assertTrue(deck.disjoint(line))
                    else:
                        self.assertTrue(deck.covers(line))

    def test_coupon_clears_wide_skirts(self):
        sample = tray.make(True)
        checks.coupon(sample, self.caps)
        # A neighbouring post through the Macro skirt prevents vertical insertion.
        x, y, w = tray.positions(True)[0]
        obstacle = tray.post(w, tray.FIT_DECK).translate((x+16, y, 0))
        with self.assertRaises(ValueError):
            checks.coupon(sample + obstacle, self.caps)


class Extrusions(unittest.TestCase):
    def test_open_and_crossing_perimeter(self):
        corners = [np.array(xy) for xy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]]

        def ring(points):
            return [(a, b, .56, "Outer wall") for a, b in zip(points, points[1:] + points[:1])]

        roads.perimeter(ring(corners))
        with self.assertRaisesRegex(ValueError, "Broken"):
            roads.perimeter(ring(corners)[1:])
        with self.assertRaisesRegex(ValueError, "Invalid"):
            roads.perimeter(ring([corners[i] for i in (0, 2, 1, 3)]))

    def test_centre_end_island_and_point_contact(self):
        cross = geom.planar_slice(tray.post(tray.WIDTH, -tray.RISE), .5)
        roads.solid_cross(cross, tray.WIDTH, 0)
        for ink in (cross - sh.Point(0, 0).buffer(.1),
                    cross - sh.box(1.6, -1, 2, 1),
                    cross | sh.box(2.1, -.1, 2.3, .1),
                    sh.box(-2, -2, 0, 0) | sh.box(0, 0, 2, 2)):
            with self.subTest(), self.assertRaises(ValueError):
                roads.solid_cross(ink, tray.WIDTH, 0)

    def test_small_unsupported_patch_cannot_hide_in_average(self):
        def line(x, y, length):
            return np.array([x, y]), np.array([x + length, y]), .5, "Outer wall"

        long = line(10, 10, 35)
        for offset in (.34, 3):
            layers = {.16: [long, line(60, 10, 1)], .32: [long, line(60, 10 + offset, 1)]}
            with self.subTest(offset=offset), self.assertRaisesRegex(ValueError, "Low local support"):
                roads.support(layers)


if __name__ == "__main__":
    unittest.main()
