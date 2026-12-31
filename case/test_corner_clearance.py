"""Real meshes and local faults at three differently oriented window edges."""

import unittest
from pathlib import Path

import corner_fit as fit
from omnis_case import geom, keycaps, left_corner as corner
from omnis_case.params import DEFAULT, HEIGHT


def part(name):
    return keycaps.load_stl(Path(__file__).parent / "stl" / f"{name}.stl")[1]


class WindowClearance(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.frame = part("left_control_frame").translate((0, 0, -HEIGHT))
        cls.module = part("left_corner_module")
        cls.well = fit.corner_stroke(DEFAULT, cls.module)
        cls.keys = {k.name: k for k in corner.keys(DEFAULT)}

    def check(self, name, frame, well=None):
        k = self.keys[name]
        cap = part(keycaps.FILES[keycaps.kind(k)]).rotate((0, 180, k.rot))
        cap = cap.translate((k.u, k.v, DEFAULT.corner_sink))
        return fit.edge_clearance(DEFAULT, k, cap, frame, self.well if well is None else well)

    def test_four_installed_caps(self):
        frame = fit.corner_stroke(DEFAULT, self.frame)
        for name in self.keys:
            with self.subTest(name=name):
                self.assertGreater(min(self.check(name, frame)), 0)

    def test_keyboard_sweep(self):
        from check import Report, HERE
        from omnis_case import manifest
        files = {name: name + ".stl" for name in manifest.PARTS}
        report = Report()
        fit.keyboard_stroke(report, DEFAULT, HERE / "stl", files)
        fit.corner_clearances(report, DEFAULT, part, self.module, self.frame)
        self.assertEqual(len(report.lines), 6)

    def test_intermediate_only_and_full_stroke(self):
        key = self.keys["click1"]
        cap = part("keycap_1u").rotate((0, 180, 0)).translate((key.u, key.v, DEFAULT.corner_sink))
        lip = geom.box(24.10, 25, 3, 5, -1.05, -.95)
        shoulder = geom.box(23.9, 25, 3, 5, .7, .9)
        for fault, depth in ((lip, 1.8), (shoulder, 3.6)):
            self.assertGreater(cap.min_gap(fault, 1), 0)
            self.assertGreater((cap.translate((0, 0, depth)) ^ fault).volume(), .001)
        self.assertGreater(cap.translate((0, 0, 3.6)).min_gap(lip, 1), 0)
        self.reject("click1", lip)
        with self.assertRaisesRegex(ValueError, "click1 04a"):
            self.check("click1", fit.corner_stroke(DEFAULT, self.frame),
                       fit.corner_stroke(DEFAULT, self.module + shoulder))

    def test_divider_only_with_rock_and_registration(self):
        key = self.keys["click1"]
        fault = geom.box(14, 18, -5.1, -4.36, -1.6, 0)
        raw = part("keycap_1u")
        cap = raw.rotate((0, 180, 0)).translate((key.u, key.v, DEFAULT.corner_sink))
        tilted = cap.translate((-key.u, -key.v, -.6)).rotate((-5, 0, 0)).translate((key.u, key.v, .6))
        swept = fit.corner_stroke(DEFAULT, fault)
        self.assertGreater(cap.min_gap(swept, 1), .09)
        self.assertGreater(tilted.min_gap(swept, 1), 0)
        self.assertGreater((tilted.translate((0, -.09, 1.)) ^ fault).volume(), .001)
        with self.assertRaisesRegex(ValueError, "click1 04b 積層"):
            fit.layer_clearance(DEFAULT, key, raw, fit.corner_stroke(DEFAULT, self.frame + fault), self.well)

    def test_one_corner_lip(self):
        self.reject("click1", geom.box(23.55, 25, 10, 11, -1.05, -.95))

    def reject(self, name, fault):
        self.assertGreater((fault ^ self.frame).volume(), 0)
        with self.assertRaisesRegex(ValueError, name + " 04b"):
            self.check(name, fit.corner_stroke(DEFAULT, self.frame + fault))

    def test_top(self):
        self.reject("voice", geom.box(-6, 6, 30.32, 31, -1.4, -.2))

    def test_far_side(self):
        self.reject("macro", geom.box(-25.2, -24.46, -7, 5, -1.2, -.1))

    def test_diagonal(self):
        edge = geom.rect(10.9, 26.9, 7, .90, -45)
        self.reject("voice", geom.prism(edge, -1.1, -.3))

    def test_raised_shoulder_inside_well(self):
        shoulder = geom.box(-11.4, -8., 18., 24., 0., 4.1)
        self.assertGreater((shoulder ^ self.module).volume(), 0)
        with self.assertRaisesRegex(ValueError, "voice 04a"):
            self.check("voice", fit.corner_stroke(DEFAULT, self.frame),
                       fit.corner_stroke(DEFAULT, self.module + shoulder))


if __name__ == "__main__":
    unittest.main()
