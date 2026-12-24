"""Rotary retainer, counterexamples and sliced-road measurements."""

import unittest
from unittest.mock import patch

import numpy as np
import shapely as sh

from omnis_case import bezel as cad, bezel_checks as verify, bezel_support, roof_audit
from omnis_case.bezel_roads import profile_paths, runs, air_check, ceiling


class BezelTest(unittest.TestCase):
    def test_exposed_entry_rejected(self):
        items = {"bezel": cad.bezel()}
        angle = cad.START[0] + np.mean(cad.ENTRY)
        items["bezel"] -= cad.arc(28, 28.7, angle - 1, angle + 1, -3, 0.1)
        with self.assertRaises(AssertionError):
            verify.cover_checks(items, {"upper": cad.local(cad.assembly.base_world(cad.p, "right"))})

    def test_only_keyed_entry(self):
        # Register any one lug in either wrong slot or reverse the bezel.
        entering = verify.pose(0).translate((0, 0, -1.0))
        self.assertLess(verify.contact(entering, cad.housing()), verify.EPS)
        offsets = {a - b for a in cad.START for b in cad.START if a != b}
        for angle in offsets | {180}:
            with self.subTest(rotation=angle):
                wrong = entering.rotate((0, 0, angle))
                self.assertGreater(verify.contact(wrong, cad.housing()), 1.0)

    def test_axial_extraction_only_after_turn(self):
        for u in (0.2, 0.5, 1.0):
            for angle, jammed in ((0, False), (cad.TURN, True)):
                lifted = verify.pose(angle).translate((0, 0, -u))
                self.assertEqual(
                    verify.contact(lifted, cad.trial()) > verify.EPS, jammed
                )

    def test_cam_requires_leaf_deflection(self):
        angle = np.mean(cad.FOLLOWER) - cad.CAM[1][0]
        face = verify.pose(angle)
        self.assertGreater(verify.contact(face, cad.springs(cad.PRELOAD)), 0.01)
        self.assertLess(
            verify.contact(face, cad.springs(cad.PRELOAD, verify.radial_at(angle))),
            verify.EPS,
        )
        self.assertGreater(verify.radial_at(cad.TURN), 0)
        self.assertEqual(verify.radial_at(0), 0)

    def test_shoe_holds_each_toe_at_constant_depth_from_insertion_to_lock(self):
        for angle in np.linspace(0, cad.TURN, 181):
            with self.subTest(phi=cad.TURN - angle):
                face = verify.pose(angle)
                radial = cad.radial_at(angle)
                # At 0.20 mm the shoe clears all three toes. Relaxing
                # each by just 0.01 mm must restore axial interference.
                seated = cad.springs(0.20, radial)
                self.assertLess(verify.contact(face, seated), verify.EPS)
                for leaf in cad.springs(0.19, radial).decompose():
                    self.assertGreater(verify.contact(face, leaf), verify.EPS)

    def test_no_dead_band_at_stop(self):
        widths = np.full((5, 3), cad.BEAM_W)
        d = np.tile(
            np.interp(np.arange(181), [0, 10, 40, 180], [0.03, 0.20, 0, 0]), (3, 1)
        )
        report = verify.preload(widths, cad.PRELOAD, d)
        self.assertGreater(report["lock_bias_Nmm"], 0)
        self.assertEqual(report["free_rotation_deg"], 0)
        for invalid in (0.0, d[0, 1]):
            d[0, 0] = invalid
            with self.assertRaises(AssertionError):
                verify.preload(widths, cad.PRELOAD, d)

    def test_push_clearance(self):
        ball = verify.sphere(verify.MAX)[0]
        face = cad.bezel()
        self.assertGreater(face.translate((0, 0, 0.25)).min_gap(ball, 1), 0.30)
        self.assertLess(verify.contact(face.translate((0, 0, 0.4)), ball), verify.EPS)

    def test_recess_clears_octagon_through_turn(self):
        # Cut a full circular relief in a copy of the shell. It clears
        # all rotating corners. Check the deeper lip relief over the same arc.
        upper = cad.local(cad.assembly.base_world(cad.p, "right"))
        ball = verify.sphere(verify.MAX)[0]
        for travel in (0.25, 0.30, 0.40):
            recessed = upper - cad.cyl(37, -1, travel)
            for t in np.linspace(0, cad.TURN, 19):
                sample = verify.pose(t).translate((0, 0, travel))
                self.assertLess(verify.contact(sample, recessed), verify.EPS)
                self.assertGreater(sample.min_gap(ball, 1), 0.25)

    def test_moving_flange_bound(self):
        bound = verify.motion_envelope(False)
        for t in (0, 4.7, 9, 14.3, cad.TURN):
            self.assertLess((verify.pose(t) - bound).volume(), verify.EPS)
        self.assertLess(verify.contact(bound, cad.local(cad.assembly.base_world(cad.p, "right"))), verify.EPS)
        self.assertLess(verify.contact(bound, verify.sphere(verify.MAX)[0]), verify.EPS)

    def test_lost_preload_rejected(self):
        self.assertGreater(verify.mechanical()["twist_sf_at_assumed_8MPa"], 2.5)
        with patch.object(verify, "PRELOAD", 0), self.assertRaises(AssertionError):
            verify.mechanical()

    def test_stop_profile_rejects_missing_tooth(self):
        face = {"bearing": np.zeros((11, 3, 120)), "stop": np.ones((11, 3, 501))}
        cup = {"bearing": np.ones((11, 3, 480)), "stop": np.ones((11, 3, 501))}
        with self.assertRaises(AssertionError):
            verify.sliced_mechanics(cup, face)


class TreeExtractionTests(unittest.TestCase):
    def test_grazing_contact_from_slicer_jitter(self):
        body = [(np.array([0., 0.]), np.array([2., 0.]), .42, "Outer wall")]
        branch = [(np.array([2.40, 0.]), np.array([3., 0.]), .42, "Support")]
        result = bezel_support.tree_extraction({70.8: body}, {70.92: branch})
        overlap = result["tree_blocked_mm2"][70.92]
        self.assertGreater(overlap, 0.)
        self.assertLessEqual(overlap, .005)

    def test_branch_overlapping_wall_by_point_two_mm_is_rejected(self):
        body = [(np.array([0., 0.]), np.array([2., 0.]), .42, "Outer wall")]
        branch = [(np.array([2.22, 0.]), np.array([3., 0.]), .42, "Support")]
        with self.assertRaisesRegex(ValueError, "Blocked tree extraction"):
            bezel_support.tree_extraction({70.8: body}, {70.92: branch})


class CeilingTests(unittest.TestCase):
    def test_mating_arc_chords(self):
        gcode = """; Z_HEIGHT: 0.2
; OBJECT_ID: 1
; FEATURE: Outer wall
; LINE_WIDTH: 0.5
G1 X28 Y0
G3 X0 Y28 I-28 J0 E1
G2 X28 Y0 I0 J-28 E1
"""
        paths = profile_paths(gcode, {1: ("trial", np.zeros(2))})
        self.assertEqual(len(paths["trial"][0.2]), 2)
        for line, r in paths["trial"][0.2]:
            self.assertEqual(r, 0.25)
            self.assertAlmostEqual(line.length, np.pi * 14, places=4)
            self.assertLessEqual(
                np.linalg.norm(np.diff(line.coords, axis=0), axis=1).max(), 0.05
            )

    def test_width_at_caps_corners_and_disjoint_roads(self):
        # Compare the fast interval union against independent polygon sections.
        rng = np.random.default_rng(55)
        points = rng.uniform(-2, 2, (350, 2))
        theta = rng.uniform(0, 2 * np.pi, len(points))
        normal = np.column_stack((np.cos(theta), np.sin(theta)))
        width = rng.uniform(0.35, 0.62, len(points))
        below = [
            (np.array(a), np.array(b), w, "Outer wall")
            for a, b, w in [
                ((-2, 0), (0, 0), 0.42),
                ((0, 0), (0, 2), 0.42),
                ((-2, 0), (0, 0), 0.42),
                ((-1, 0.6), (2, -1.8), 0.5),
            ]
        ]
        lines, rad = roof_audit.geometry(below)
        ink = sh.union_all(sh.buffer(lines, rad, quad_segs=256))
        h = normal * width[:, None] / 2
        cuts = sh.linestrings(np.stack((points - h, points + h), axis=1))
        expected = sh.length(sh.intersection(cuts, ink))
        np.testing.assert_allclose(
            ceiling.contact_width(points, normal, width, below), expected, atol=0.0001
        )

    def test_continuous_curve(self):
        def arc(radius):
            theta = np.linspace(0, 0.6, 51)
            points = radius * np.column_stack((np.cos(theta), np.sin(theta)))
            return [(a, b, 0.42, "Outer wall") for a, b in zip(points, points[1:])]

        below = arc(25)
        length, fraction = ceiling.layer(arc(24.72), below, 0.50, runs)
        self.assertGreater(length, 14)
        self.assertAlmostEqual(fraction, 1 / 3, places=3)
        self.assertEqual(ceiling.layer(arc(24.85), below, 0.60, runs)[0], 0)

    def test_travel_excludes_lift_and_wipe(self):
        gcode = """; Z_HEIGHT: 46.4
G1 Z46.4
G1 X1 Y2 E.4
G1 X4 Y6
G1 Z47
G1 X0 Y0
G1 Z46.4
; WIPE_START
G1 X3
; WIPE_END
G2 X5 I1 J0
"""
        np.testing.assert_allclose(
            list(ceiling.flat_travel(gcode)), [(46.4, 5), (46.4, np.pi)]
        )

    def test_travel_through_wall(self):
        wall = [(np.array([1, -2]), np.array([1, 2]), .42, "Outer wall")]
        gcode = "; Z_HEIGHT: 0.2\nG1 Z0.2\n; FEATURE: Support\nG1 X2\n"
        with self.assertRaisesRegex(ValueError, "wall crossings 1"):
            roof_audit.tree_travel(gcode, np.zeros(2), {.2: wall})
        with self.assertRaisesRegex(ValueError, "elevated or model 1"):
            roof_audit.tree_travel(gcode.replace("0.2", "1.2"), np.array([4, 0]), {.2: wall, 1.2: wall})

    def test_missing_floor(self):
        def road(y):
            return [(np.array([0., y]), np.array([4., y]), .45, "Outer wall")]
        self.assertFalse(air_check({.2: road(1), .4: road(0)}, {})["passed"])
        self.assertTrue(air_check({.2: road(0), .4: road(0)}, {})["passed"])
