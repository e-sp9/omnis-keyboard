"""Independent pitch, section and deposited-layer faults."""

from dataclasses import replace
import unittest

import numpy as np

import build_3mf as bs
from check import Report, load_manifold
import pin_fit as fit
from omnis_case import fasteners
from omnis_case.params import DEFAULT as P


class PairFit(unittest.TestCase):
    def test_release(self):
        def solid(name):
            return load_manifold(bs.STL / f"{name}.stl")[1]

        report = Report()
        fit.inspect(report, P, solid)
        self.assertEqual(len(report.lines), 4)

    def pair(self, width=1.28, height=1.32, gauge=fit.CORNER, extra=0., bead=.42):
        sites = np.array([[0., 0.], [46.857, 0.]])
        pin = fasteners.shaft(height, 0., 1.).scale((width / height, 1, 1))
        pins = [pin, pin.translate((46.857 + extra, 0, 0))]
        section = np.array([[.42, 0.], [0., .44], [-.42, 0.], [0., -.44]])
        roads = [(a, b, bead, "Outer wall") for a, b in zip(section, np.roll(section, 1, axis=0))]
        return fit.simultaneous("test", sites, pins, [[roads], [roads]], gauge)

    def test_round_pins_fail_together(self):
        for diameter in (1.50, 1.60):
            self.assertLess(diameter, fit.CORNER.diameter - fit.CORNER.tolerance)
            with self.subTest(diameter=diameter), self.assertRaisesRegex(ValueError, "同時挿入"):
                self.pair(diameter, diameter)
            # Even with Ø1.68 holes and no closure, isolate pitch error.
            wide = replace(fit.CORNER, shrink=0., receiver_pitch=0., print_pitch=0.)
            self.pair(diameter, diameter, wide)
            with self.assertRaisesRegex(ValueError, "同時挿入"):
                self.pair(diameter, diameter, replace(wide, receiver_pitch=.18))

    def test_bad_pitch(self):
        self.pair()
        for extra in (.04, -.04):
            with self.assertRaisesRegex(ValueError, "同時挿入"):
                self.pair(extra=extra)
        with self.assertRaisesRegex(ValueError, "同時挿入"):
            self.pair(gauge=replace(fit.CORNER, print_pitch=.05))

    def test_swapped_axes(self):
        self.pair()
        with self.assertRaisesRegex(ValueError, "同時挿入"):
            self.pair(1.32, 1.28)

    def test_excess_play(self):
        with self.assertRaisesRegex(ValueError, "遊び"):
            self.pair(1.1, 1.1)

    def test_overextrusion(self):
        with self.assertRaisesRegex(ValueError, "同時挿入"):
            self.pair(bead=.50)

    def test_missing_or_hollow_shank(self):
        with self.assertRaisesRegex(ValueError, "層欠落"):
            fit.key_profile({}, P)
        layers = {}
        for i, diameter in enumerate([2.327] + [2.471]*5 + [1.59]*6 + [1.411, 1.210], 1):
            width = .42 if i == 9 else diameter * .55
            theta = np.linspace(0, 2 * np.pi, 33)
            ring = np.column_stack((np.cos(theta), np.sin(theta))) * (diameter - width) / 2
            layers[i / 5] = [(a, b, width, "Outer wall") for a, b in zip(ring, ring[1:])]
        with self.assertRaisesRegex(ValueError, "1.8 中空"):
            fit.key_profile(layers, P)
        layers[1.8] = layers[1.6]
        fit.key_profile(layers, P)
        # A recessed lead under a sealed tip is an internal void.
        ring = np.column_stack((np.cos(theta), np.sin(theta))) * (.5 * (1.411 - .42))
        layers[2.6] = [(a, b, .42, "Outer wall") for a, b in zip(ring, ring[1:])]
        with self.assertRaisesRegex(ValueError, "閉じた空洞"):
            fit.key_profile(layers, P)
