"""Negative controls for hatch geometry and sliced paths."""

import unittest
from contextlib import redirect_stdout
from io import StringIO
from unittest.mock import patch

import numpy as np

import build_3mf
import estimate
from omnis_case import assembly, battery_wires
from omnis_case.params import DEFAULT
from omnis_case import battery as hatch
from omnis_case import battery_checks as checks
from omnis_case import layer_audit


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

    def test_no_free_wall_on_either_guard(self):
        for hand in ("left", "right"):
            for height in (1.4, 55.4):
                roads = dict(
                    unsupported_wall_z=height,
                    unsupported_wall_feature="Overhang wall",
                    unbraced_wall_mm=0.01,
                )
                self.assertTrue(estimate.failed_roads(roads, hand + "_battery_roof"))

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
        self.assertEqual(hatch.AA_PILOT, 1.78)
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
        for side in ("left", "right"):
            self.assertTrue(checks.board_fit(hatch.coupon(), side))
            self.assertFalse(checks.board_fit(hatch.coupon() - hatch.guides(), side))

    def test_face_up_board_and_leads(self):
        # Viewed from the component side, with the rear edge at the top.
        for side, turn in (("left", 1), ("right", -1)):
            lay = assembly.layout(DEFAULT, side)
            with patch.object(
                battery_wires, "curve", wraps=battery_wires.curve
            ) as routes:
                leads = list(battery_wires.leads(DEFAULT, lay))
            j1 = routes.call_args_list[0].args[0][-1][:2]
            j2 = routes.call_args_list[1].args[0][0][:2]
            fuse = hatch.lug(side).slice(8).bounds()
            centre = np.array([19.55, 35.675])
            pads = np.array([j1, j2, np.mean(np.reshape(fuse, (2, 2)), axis=0)])
            physical = (pads - centre) * [turn, 1]
            np.testing.assert_allclose(
                physical, turn * np.array([[-2, -1.175], [2.41, 1.985], [1.295, -0.77]])
            )
            for _, _, (_, radius) in leads:
                self.assertGreaterEqual(radius, 2.5)

    def test_no_spur_between_spine_and_contact(self):
        gap = hatch.B(16.2, 16.56, 29.97, 30.21, 4.55, 5.85)
        self.assertLess(checks.hit(gap, hatch.coupon()), checks.EPS)

    def test_leads_clear_both_populated_boards_across_thickness_tolerance(self):
        from omnis_case import fixtures, harness, pcb, shell

        for side in assembly.SIDES:
            for thickness in (1.44, 1.60, 1.76):
                p = DEFAULT.with_(pcb_t=thickness)
                lay = assembly.layout(p, side)
                face = fixtures.main_datum(p) - thickness
                parts = {"sockets": fixtures.socket_envelopes(p, lay),
                         "packages": pcb.components(p, lay), "roof": hatch.roof()}
                for i, port in enumerate(fixtures.main_ports(p, side == "left")):
                    plug = fixtures.top_plug(p, port, face, tolerance=0)
                    parts[f"plug{i}"] = shell.to_world(p, lay, plug)
                    parts[f"harness{i}"] = harness.tube(p, lay, i)
                for name, wire, (_, radius) in battery_wires.leads(p, lay):
                    with self.subTest(side=side, thickness=thickness, lead=name):
                        self.assertGreaterEqual(radius, 2.50)
                        for part, body in parts.items():
                            self.assertLess(checks.hit(wire, body), checks.EPS, part)
                            self.assertGreaterEqual(wire.min_gap(body, 1), .30 if part == "sockets" else .20, part)
                    parts[name] = wire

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
        self.assertGreaterEqual(
            hatch.marks().min_gap(hatch.flip(hatch.lid(), 15.4), 5), 0.30
        )


if __name__ == "__main__":
    unittest.main()
