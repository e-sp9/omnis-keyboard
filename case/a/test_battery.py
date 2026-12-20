"""Negative controls for hatch geometry and sliced paths."""

import unittest
from contextlib import redirect_stdout
from io import StringIO
from unittest.mock import patch

import numpy as np

import build_3mf
from omnis_a import battery as hatch
from omnis_a import battery_checks as checks
from omnis_a import layer_audit


def line(start, stop, kind="Outer wall"):
    return np.array(start), np.array(stop), 0.42, kind


class Slices(unittest.TestCase):
    def test_one_road_across_consecutive_layers(self):
        for step in (0.12, 0.20):
            with self.subTest(step=step):
                walls = {round(i * step, 3): [line([0, 0], [30, 0])] for i in range(3)}
                self.assertGreater(
                    layer_audit.roads(walls)["single_3layers_samples"], 0
                )
                walls[step].append(line([0, 0.42], [30, 0.42]))
                self.assertEqual(layer_audit.roads(walls)["single_3layers_samples"], 0)

    def test_no_single_wall_allowance_for_new_geometry(self):
        result = {"single_3layers_samples": 1, "single_examples": []}
        with redirect_stdout(StringIO()):
            for name in ("left_battery_cap", "left_foot", "left_battery_roof"):
                with (
                    self.subTest(name=name),
                    self.assertRaisesRegex(ValueError, "Single extrusion"),
                ):
                    build_3mf.check_walls([(name, result)], build_3mf.STL, strict=False)
            old = [("left_base", result)]
            with self.assertRaisesRegex(ValueError, "Single extrusion"):
                build_3mf.check_walls(old, build_3mf.STL, strict=True)
            with patch.object(build_3mf.manifest, "digest", return_value="different"):
                with self.assertRaisesRegex(ValueError, "Single extrusion"):
                    build_3mf.check_walls(old, build_3mf.STL, strict=False)

    def test_bridge_cannot_support_itself(self):
        paths = {0.2: [line([0, -1], [0, 1])], 0.4: [line([0, 0], [10, 0], "Bridge")]}
        self.assertEqual(layer_audit.roads(paths)["unanchored_ends"], 1)
        paths[0.4].append(line([10, -1], [10, 1]))
        self.assertEqual(layer_audit.roads(paths)["tied_later"], 1)
        paths[0.2].append(paths[0.4].pop())
        self.assertEqual(layer_audit.roads(paths)["unanchored_ends"], 0)


class Hatch(unittest.TestCase):
    def test_cap_screw_envelope_and_pilot(self):
        self.assertEqual(len(hatch.BOLTS), 4)
        self.assertEqual(hatch.AA_PILOT, 1.71)
        screws = hatch.screws()
        for x, y, z in hatch.BOLTS:
            with self.subTest(seat=(x, y, z)):
                local = screws ^ hatch.B(x - 2, x + 2, y - 2, y + 2, 0, 20)
                np.testing.assert_allclose(
                    local.bounding_box(),
                    [x - 1.9, y - 1.9, z - 5, x + 1.9, y + 1.9, z + 2],
                    atol=1e-5,
                )
                np.testing.assert_allclose(
                    local.slice(z - 0.01).bounds(),
                    [x - 1, y - 1, x + 1, y + 1],
                    atol=1e-5,
                )
                np.testing.assert_allclose(
                    local.slice(z + 0.01).bounds(),
                    [x - 1.9, y - 1.9, x + 1.9, y + 1.9],
                    atol=1e-5,
                )
                self.assertGreaterEqual(z - 5, 1.20)

    def test_board_wall(self):
        self.assertTrue(checks.board_fit(hatch.coupon()))
        self.assertFalse(checks.board_fit(hatch.coupon() - hatch.guides()))

    def test_exposed_wire(self):
        exposed = hatch.B(18, 20, 0, 2, 1, 3)
        self.assertEqual(checks.probe(hatch.coupon(), exposed)[0], "hit")

    def test_removed_signs(self):
        roof = hatch.roof()
        marks = hatch.marks()
        self.assertLess((marks - roof).volume(), checks.EPS)
        self.assertGreater((marks - (roof - marks)).volume(), 1.0)

    def test_no_external_mark(self):
        self.assertGreater(hatch.marks().min_gap(hatch.lid(), 5), 0.5)


if __name__ == "__main__":
    unittest.main()
