"""Small, location-independent counterexamples for the production support audit."""

from io import BytesIO
import unittest
import zipfile

import numpy as np
import shapely as sh

import estimate
from omnis_a import support_stability as audit


def road(x1, x2, y=0, kind="Support"):
    return (x1, y), (x2, y), .4, kind


class Stability(unittest.TestCase):
    def test_disabled_support_cannot_excuse_a_missing_silver_case_pad(self):
        gcode = """; enable_support = 0
M83
M73 P1 R31
; Z_HEIGHT: 0.2
G1 Z.2
; FEATURE: Outer wall
G1 X4 E1
"""
        with zipfile.ZipFile(BytesIO(), "w") as archive:
            archive.writestr("3D/3dmodel.model",
                             '<model><build><item transform="1 0 0 0 1 0 0 0 1 0 0 0"/></build></model>')
            archive.writestr("Metadata/project_settings.config", '{"enable_support":"0"}')
            archive.writestr("Metadata/plate_1.gcode", gcode)
            with self.assertRaisesRegex(ValueError, "Missing support pad"):
                estimate.verify_support(archive)
            self.assertEqual(estimate.verify_support(archive, allow_no_support=True)["support_segments"], 0)

    def test_tall_island_needs_a_real_joint(self):
        # 2 mm wide, 9 mm high. A corner touching the brim cannot brace it.
        base = sh.box(0, 0, 3, 2)
        for neighbor in (sh.box(4, 0, 7, 3), sh.box(3, 2, 6, 5), sh.box(2.99, 0, 4, 2)):
            with self.subTest(neighbor=neighbor), self.assertRaisesRegex(ValueError, "Unbraced"):
                audit.pad_metrics(base, 9, (base & neighbor).area, .4)
        self.assertEqual(audit.pad_metrics(base, 9, .5, .4)["slenderness"], 4.5)
        with self.assertRaisesRegex(ValueError, "Unbraced"):
            audit.pad_metrics(sh.box(0, 0, 1, 1), 9, .5, .4)

    def test_small_contact_area_despite_large_caliper(self):
        frame = sh.box(0, 0, 12, 12) - sh.box(.4, .4, 11.6, 11.6)
        with self.assertRaisesRegex(ValueError, "Unbraced"):
            audit.pad_metrics(frame, 50, 0, .4)

    def test_missing_section_or_tangent_only(self):
        for middle in ([], [road(0, 10, .4)], [road(0, 10, .3)]):
            layers = {.2: [road(0, 10)], .4: middle, .6: [road(0, 10, kind="Support interface")]}
            with self.subTest(middle=middle), self.assertRaisesRegex(ValueError, "Missing|Detached|overlap"):
                audit.stack(layers, layers, sh.Polygon())

    def test_interface_needs_support_in_the_middle_and_at_both_ends(self):
        for base in ([road(0, 4), road(6, 10)], [road(0, 8)], [road(2, 10)]):
            # The whole-layer fraction stays above 60% in each broken sample.
            layers = {.2: base, .4: [road(0, 5, kind="Support interface"),
                                     road(5, 10, kind="Support interface")]}
            with self.subTest(base=base), self.assertRaisesRegex(ValueError, "Floating interface"):
                audit.stack(layers, layers, sh.Polygon())

    def test_missing_branch_is_not_hidden_by_a_neighboring_trunk(self):
        trunk = road(0, 50)
        tip = road(60, 61, kind="Support interface")
        layers = {.2: [trunk, road(60, 61)], .4: [trunk], .6: [trunk, tip]}
        with self.assertRaisesRegex(ValueError, "Detached support"):
            audit.stack(layers, layers, sh.Polygon())

    def test_overhang_needs_an_interface_across_the_breakaway_gap(self):
        body = [road(0, 1, kind="Outer wall"), road(5, 6, kind="Outer wall")]
        bridge = [road(i, i + 1, kind="Overhang wall") for i in range(6)]
        layers = {.2: body, .4: body, .6: body, .8: bridge}
        for supports in ({}, {.2: [road(1, 5)]}):
            with self.assertRaisesRegex(ValueError, "Floating overhang"):
                audit.overhang_gap(layers, supports)
        interface = {.2: [road(1, 5, kind="Support interface")]}
        self.assertEqual(set(audit.overhang_gap(layers, interface).values()), {0})

    def walls(self, *points, kind="Outer wall", below=(), coupon=False):
        """Print one continuous wall over the given lower walls.

        Beads are .4 mm wide, so a wall still touches .4 mm past the end of a lower centreline.
        """
        wall = [(a, b, .4, kind) for a, b in zip(points, points[1:])]
        return audit.overhang_gap({.2: list(below), .4: wall}, {}, coupon=coupon)

    def test_cantilevered_outer_wall(self):
        body = [road(0, 5, kind="Outer wall")]
        for kind in ("Outer wall", "Inner wall"):
            with self.subTest(kind=kind), self.assertRaisesRegex(ValueError, "Cantilevered wall"):
                self.walls((0, 0), (5, 0), (7, 0), kind=kind, below=body)
        result = self.walls((0, 0), (5, 0), (5.8, 0), below=body)
        self.assertAlmostEqual(result["max_cantilever_mm"], .4, delta=.06)
        self.assertEqual(result["max_bridge_mm"], 0)

    def test_bridge_span(self):
        for span, coupon, ok in ((7.5, False, True), (9.4, False, False), (9.4, True, True), (11, True, False)):
            body = [road(0, 2, kind="Outer wall"), road(2 + span, 4 + span, kind="Outer wall")]
            with self.subTest(span=span, coupon=coupon):
                if ok:
                    result = self.walls((0, 0), (4 + span, 0), below=body, coupon=coupon)
                    self.assertAlmostEqual(result["max_bridge_mm"], span - .8, delta=.06)
                    self.assertEqual(result["max_cantilever_mm"], 0)
                else:
                    with self.assertRaisesRegex(ValueError, "Long wall bridge"):
                        self.walls((0, 0), (4 + span, 0), below=body, coupon=coupon)

    def test_bridge_needs_two_real_abutments(self):
        near = road(0, 2, kind="Outer wall")
        for name, end, below in (("stops short", 6, [near, road(7, 9, kind="Outer wall")]),
                                 ("touches with its tip", 6.85, [near, road(7.2, 9, kind="Outer wall")]),
                                 ("crosses to nothing", 6, [near]),
                                 ("rests on nothing", 6, [road(20, 30, kind="Outer wall")])):
            with self.subTest(name), self.assertRaisesRegex(ValueError, "Cantilevered wall"):
                self.walls((0, 0), (end, 0), below=below)
        self.assertGreater(self.walls((0, 0), (8, 0), below=[near, road(7, 9, kind="Outer wall")])["max_bridge_mm"], 4)

    def test_loop_around_a_floating_tongue_is_no_bridge(self):
        # Both ends rest on the body, but the wall runs out 3 mm and back.
        body = [road(0, 10, kind="Outer wall")]
        with self.assertRaisesRegex(ValueError, "Cantilevered wall"):
            self.walls((0, 0), (4, 0), (4, 3), (5, 3), (5, 0), (10, 0), below=body)

    def test_seam_does_not_split_a_bridge(self):
        # The loop starts in mid-span. Its two halves form one bridge, not two cantilevers.
        body = [road(0, 2, y, "Outer wall") for y in (0, 3)] + [road(7, 9, y, "Outer wall") for y in (0, 3)]
        loop = (4.5, 0), (9, 0), (9, 3), (0, 3), (0, 0), (4.45, 0)
        result = self.walls(*loop, below=body + [((0, 0), (0, 3), .4, "Outer wall"), ((9, 0), (9, 3), .4, "Outer wall")])
        self.assertAlmostEqual(result["max_bridge_mm"], 4.2, delta=.06)
        self.assertEqual(result["max_cantilever_mm"], 0)

    def test_dab_at_the_start_of_a_loop_does_not_split_a_bridge(self):
        body = [road(0, 2, kind="Outer wall"), road(11, 13, kind="Outer wall"), road(0, 13, 3, "Outer wall")]
        body += [((x, 0), (x, 3), .4, "Outer wall") for x in (0, 13)]
        # The tip of a lower wall grazes the span over less than .1 mm.
        body += [((6.525, -2), (6.525, -.3985), .4, "Outer wall")]
        with self.assertRaisesRegex(ValueError, "Long wall bridge at Z=0.4: 8.1"):
            self.walls((4, 0), (13, 0), (13, 3), (0, 3), (0, 0), (3.95, 0), below=body)

    def test_feature_change_does_not_reset_the_span(self):
        body = [road(0, 2, kind="Outer wall"), road(12, 14, kind="Outer wall")]
        wall = [road(x, x + 2, kind=("Outer wall", "Inner wall")[x // 2 % 2]) for x in range(0, 14, 2)]
        with self.assertRaisesRegex(ValueError, "Long wall bridge"):
            audit.overhang_gap({.2: body, .4: wall}, {})

    @staticmethod
    def block(x1, x2, depth=8, kind="Support"):
        """A solid support section centred on Y=0."""
        rows = np.linspace(.2 - depth / 2, depth / 2 - .2, int(np.ceil((depth - .4) / .3)) + 1)
        return [road(x1 + .2, x2 - .2, y, kind) for y in rows]

    def column(self, section, *, height=20):
        """Stack section(z) at 1 mm steps under a small interface."""
        layers = {float(z): section(z) for z in range(1, height)}
        layers[float(height)] = [(a, b, w, "Support interface") for a, b, w, _ in section(height - 1)]
        return audit.stack(layers, layers, sh.Polygon())

    def hourglass(self, z, waist):
        """Narrow gradually to a waist at Z=10. Each section still rests on 64% of the last."""
        width = min(8, waist * 1.25**abs(z - 10))
        return self.block(4 - width / 2, 4 + width / 2, width)

    def test_waist_in_the_middle_of_a_wide_trunk(self):
        self.assertAlmostEqual(self.column(lambda z: self.hourglass(z, 2.4))["branches"]["slenderness"], 10 / 2.4, 2)
        with self.assertRaisesRegex(ValueError, r"Slender support branch at Z=10.0: 10.00 mm above .* 1.600 mm"):
            self.column(lambda z: self.hourglass(z, 1.6))

    def test_waist_is_not_hidden_by_a_neighboring_trunk(self):
        with self.assertRaisesRegex(ValueError, "Slender support branch at Z=10.0"):
            self.column(lambda z: self.block(20, 28) + self.hourglass(z, 1.6))

    def test_trunk_that_thins_to_an_open_shell(self):
        # An L-shaped shell keeps 6.1 mm of caliper but only 6.5 mm² of plastic.
        shell = [((0, -4), (8, -4), .4, "Support"), ((8, -4), (8, 4), .4, "Support")]
        with self.assertRaisesRegex(ValueError, r"Slender support branch at Z=4\d.0: 2\d.00 mm above 6.\d+ mm² × 6"):
            self.column(lambda z: self.block(-5, 13, 18) if z < 30 else shell, height=70)

    def test_narrow_neck_cannot_carry_a_wide_arm(self):
        # Each step rests on at least 60% of the last, but the arm ends 8.4 mm from a 2 mm neck.
        def section(z):
            return self.block(0, 8) if z < 14 else self.block(0, 2 + 1.2 * (z - 14), 2)
        with self.assertRaisesRegex(ValueError, "Cantilevered support branch at Z=1[4-6].0"):
            self.column(section, height=22)

    def test_cantilevered_transition(self):
        trunk = self.block(0, 8)
        def transition(x):
            layers = {.2: trunk, .4: trunk + self.block(6, x, 2, "Support transition"),
                      .6: self.block(0, 8, kind="Support interface")}
            return audit.stack(layers, layers, sh.Polygon())
        self.assertAlmostEqual(transition(9)["max_transition_reach_mm"], 1.2, delta=.25)
        with self.assertRaisesRegex(ValueError, "Cantilevered support transition at Z=0.4"):
            transition(12)

    def test_plate_options(self):
        self.assertEqual(estimate.support_options(["left_base"]), {})
        self.assertEqual(estimate.support_options(["renamed"]), {})
        self.assertEqual(estimate.support_options([]), {})
        self.assertEqual(estimate.support_options(["roof_fit_test"]), dict(allow_no_support=True, coupon=True))
        self.assertTrue(estimate.support_options(["keycap_1u"])["walls"])
        self.assertFalse(estimate.support_options(["left_foot"])["walls"])

    def test_lift_and_print_order(self):
        def inspect(move):
            gcode = f"""M83
M73 P1 R31
; Z_HEIGHT: 0.2
G1 Z.2
; FEATURE: Brim
G1 X4 E1
; FEATURE: Support
G1 X0 E1
; Z_HEIGHT: 0.4
G1 Z.4
; FEATURE: Outer wall
G1 X-.5 E1
G1 X0
; FEATURE: Support interface
G1 X4 E1
G1 Y-1
{move}
"""
            with zipfile.ZipFile(BytesIO(), "w") as archive:
                archive.writestr("3D/3dmodel.model",
                                 '<model><build><item transform="1 0 0 0 1 0 0 0 1 0 0 0"/></build></model>')
                archive.writestr("Metadata/plate_1.gcode", gcode)
                return estimate.verify_support(archive)

        with self.assertRaisesRegex(ValueError, "Unlifted support crossings: 1"):
            inspect("G1 X0 Y1")
        self.assertEqual(inspect("G1 Z1\nG1 X0 Y1\nG1 Z.4")["support_crossings"], 0)
        self.assertEqual(inspect("G1 X4 Y0")["support_crossings"], 0)
