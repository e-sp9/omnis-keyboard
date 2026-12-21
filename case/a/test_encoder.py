"""D-056 fit calibration and printer-independent regression tests."""

import unittest

import numpy as np

from omnis_a import dial_fit, encoder_tilt, left_corner
from omnis_a.params import DEFAULT


class EncoderCalibration(unittest.TestCase):
    def test_reference_is_independent_of_user_fit(self):
        p = DEFAULT.with_(dial_radial_gap=.015, dial_flat_gap=.040, dial_key_gap=.075,
                          dial_inner_flat_gap=.022, dial_rib_tip_d=5.95, dial_measured_d=6.05)
        reference = encoder_tilt.old_parts(p)
        for k, part in [("wheel", "left_wheel"), ("retainer", "left_encoder_retainer"),
                        ("gauge", "left_encoder_mock")]:
            with self.subTest(k=k):
                self.assertEqual(encoder_tilt.stl_sha(reference[k]), encoder_tilt.REFERENCE_SHA256[part+".stl"])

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
