"""Encoder fit calibration and printer-independent regression tests."""

import unittest

import numpy as np

from check import Report
from omnis_case import assembly, control_frame, dial_fit, encoder_tilt, geom, left_checks, left_corner
from omnis_case.params import DEFAULT


class EncoderCalibration(unittest.TestCase):
    def test_reference_is_independent_of_user_fit(self):
        p = DEFAULT.with_(dial_radial_gap=.015, dial_flat_gap=.040, dial_key_gap=.075,
                          dial_inner_flat_gap=.022, dial_rib_tip_d=5.95, dial_measured_d=6.05)
        reference = encoder_tilt.old_parts(p)
        self.assertEqual({name: encoder_tilt.stl_sha(part) for name, part in reference.items()},
                         encoder_tilt.REFERENCE_SHA256)

    def test_measured_shaft_and_full_tolerance_have_different_lower_limits(self):
        for tip in (5.90, 5.95):
            p = DEFAULT.with_(dial_rib_tip_d=tip)
            self.assertLessEqual(min(dial_fit.shaft_sizes(p)), tip)
            measured = p.with_(dial_measured_d=6.05)
            self.assertGreater(min(dial_fit.shaft_sizes(measured)), tip)
            with self.assertRaises(ValueError):
                dial_fit.shaft_sizes(p.with_(dial_measured_d=6.00))

    def test_singular_vector_can_exceed_every_axis(self):
        v = np.array([1., 1., 1.]) / np.sqrt(3.)
        C = np.zeros((6, 6))
        C[:3, :3] = .020 * np.outer(v, v)
        travel, _, _, axis, _ = encoder_tilt.worst_load(DEFAULT, C, np.zeros(3))
        self.assertGreater(travel, .10)
        self.assertAlmostEqual(abs(axis @ v), 1.)
        for u in np.eye(3):
            self.assertLess(encoder_tilt.rim_response(C, np.zeros(3), np.zeros(3), u*5)[0], .095)

    def test_lands_disappear_when_toolpath_is_rounded_to_a_circle(self):
        p = DEFAULT
        for pads in (False, True):
            dial = left_corner.dial(p, ribs=pads)
            layer = dial.slice(-1.)
            self.assertEqual(dial_fit.rib_profile(layer, p, 5.85, .004), pads)

class DialAccess(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = left_corner.module(DEFAULT, assembly.layout(DEFAULT, "left"))
        cls.frame = control_frame.control_frame(DEFAULT).translate((0, 0, -control_frame.HEIGHT))
        cls.wheel = geom.move(left_corner.dial(DEFAULT), *left_corner.dial_frame(DEFAULT))

    def inspect(self, wheel, frame):
        rep = Report()
        left_checks.dial_access(rep, DEFAULT, wheel, frame, self.module)
        return " ".join(rep.failures)

    def test_production_window(self):
        self.assertEqual(self.inspect(self.wheel, self.frame), "")

    def test_small_wheel_recessed(self):
        small = encoder_tilt.reference_params(DEFAULT)
        wheel = left_corner.dial_core(small, True, 192)
        self.assertIn("出代不足", self.inspect(geom.move(wheel, *left_corner.dial_frame(small)), self.frame))

    def test_wider_throat_exposes_shelf(self):
        widened = self.frame - geom.box(-8.5, 13.5, 19., 21., -1.2, .1)
        self.assertIn("露出", self.inspect(self.wheel, widened))

    def test_load_uses_remaining_clearance(self):
        rep = Report()
        left_checks.running_clearance(rep, DEFAULT, .75)
        self.assertIn("回転すき間不足", " ".join(rep.failures))

    def test_ear_driver_needs_wheel_removed(self):
        from omnis_case import fasteners, joint_checks, shell

        lay = assembly.layout(DEFAULT, "left")
        frame = shell.ball_cup_frame(DEFAULT, lay)
        h = {name: geom.move(solid, *frame) for name, solid in (
            ("encoder", geom.move(left_corner.encoder(DEFAULT), *left_corner.encoder_transform(DEFAULT))),
            ("saddle", left_corner.encoder_saddle(DEFAULT)),
            ("wheel", self.wheel),
        )}
        ears = [j for j in fasteners.joints(DEFAULT, lay) if j.group == "エンコーダー基板"]
        self.assertEqual(len(ears), 2)
        for j in ears:
            self.assertEqual(set(joint_checks.installed(j, h)), {"saddle", "encoder"})
            self.assertEqual(joint_checks.measure(DEFAULT, j, h)[0], [])
            self.assertGreater((j.driver() ^ h["wheel"]).volume(), joint_checks.EPS)

    def test_largest_pilot_preserves_left_post_wall(self):
        from omnis_case import fasteners, joint_checks, shell

        p = DEFAULT.with_(insert_hole_d=3.25)
        lay = assembly.layout(p, "left")
        j = next(j for j in fasteners.joints(p, lay) if j.group == "押さえ")
        host = j.local(geom.move(left_corner.module(p, lay), *shell.ball_cup_frame(p, lay)))
        self.assertGreaterEqual(joint_checks.wall_thickness(host, p, j), 1.25)
        # Expanding the guide beyond Ø3.76 breaks through the margin.
        host -= fasteners.pilot(p.with_(insert_mouth_d=3.90), j.depth)
        self.assertLess(joint_checks.wall_thickness(host, p, j), 1.25)
