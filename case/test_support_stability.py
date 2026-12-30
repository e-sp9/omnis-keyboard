"""Small, location-independent counterexamples for the production support audit."""

from io import BytesIO
import unittest
import zipfile

import numpy as np
import shapely as sh

import estimate
from omnis_case import support_stability as audit


def road(x1, x2, y=0, kind="Support"):
    return (x1, y), (x2, y), .4, kind


class Stability(unittest.TestCase):
    def test_disabled_support_cannot_excuse_a_missing_upper_case_pad(self):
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
        with self.assertRaisesRegex(ValueError, "Long wall bridge at Z=0.4: 8.2"):
            self.walls((4, 0), (13, 0), (13, 3), (0, 3), (0, 0), (3.95, 0), below=body)

    def test_seam_gap_counts_toward_the_span(self):
        def loop(span, seam, gap):
            """Print a closed wall around a body that leaves the span open between X=2.4 and 2.4 + span."""
            far = 4.8 + span
            body = [road(0, 2, kind="Outer wall"), road(far - 2, far, kind="Outer wall"), road(0, far, 3, "Outer wall")]
            body += [((x, 0), (x, 3), .4, "Outer wall") for x in (0, far)]
            return self.walls((seam, 0), (far, 0), (far, 3), (0, 3), (0, 0), (seam - gap, 0), below=body)

        # In the middle, off center, and with either lip of the gap on a rest.
        for seam in (6.4, 4, 2.45, 2.58, 10.4, 10.55):
            for gap in (0, .06, .18):
                with self.subTest(seam=seam, gap=gap):
                    result = loop(7.9, seam, gap)
                    self.assertAlmostEqual(result["max_bridge_mm"], 7.9, delta=.06)
                    self.assertEqual(result["max_cantilever_mm"], 0)
                    with self.assertRaisesRegex(ValueError, r"Long wall bridge at Z=0.4: 8\.(0[5-9]|1)"):
                        loop(8.1, seam, gap)

    def test_seam_gap_is_no_abutment(self):
        # A closed wall spans X=2.4 to 11.6. A lower wall ends at X=7, below its seam gap.
        body = [road(0, 2, kind="Outer wall"), road(12, 14, kind="Outer wall"), road(0, 14, 3, "Outer wall")]
        body += [((x, 0), (x, 3), .4, "Outer wall") for x in (0, 14)]

        def loop(tip, gap=.18):
            points = (7 + gap / 2, 0), (14, 0), (14, 3), (0, 3), (0, 0), (7 - gap / 2, 0)
            return self.walls(*points, below=body + [((7, -2), (7, tip), .4, "Outer wall")])

        # The tip misses both lips of the gap at first, then touches less than .1 mm of wall.
        for tip in (-.395, -.394, -.393, -.39):
            with self.subTest(tip=tip), self.assertRaisesRegex(ValueError, r"Long wall bridge at Z=0.4: 9\.2"):
                loop(tip)
        # A tip under enough extruded wall still holds the span, whether or not the seam is there.
        for gap in (0, .18):
            with self.subTest(gap=gap):
                self.assertLess(loop(-.3, gap)["max_bridge_mm"], 4.6)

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

    def test_transition_over_a_hollow(self):
        def cover(size, dx=0, dy=0):
            """Lay a solid transition over a square frame one bead wide."""
            a, b = .2 - size / 2, size / 2 - .2
            corners = [(a + dx, a + dy), (b + dx, a + dy), (b + dx, b + dy), (a + dx, b + dy)]
            frame = [(p, q, .4, "Support") for p, q in zip(corners, corners[1:] + corners[:1])]
            def solid(kind):
                return [((x1 + dx, y1 + dy), (x2 + dx, y2 + dy), w, k)
                        for (x1, y1), (x2, y2), w, k in self.block(-size / 2, size / 2, size, kind)]
            layers = {.2: frame, .4: solid("Support transition"), .6: solid("Support interface")}
            return audit.stack(layers, layers, sh.Polygon())["max_transition_reach_mm"]

        for shift in ((0, 0), (90.1, 139.7)):
            with self.subTest(shift=shift):
                # The middle of the hollow is size / 2 - .4 mm from the frame.
                self.assertAlmostEqual(cover(3.6, *shift), 1.4, delta=.005)
                for size, reach in ((4, r"1\.(599|600)"), (8, r"3\.(599|600)")):
                    with self.assertRaisesRegex(ValueError, f"Cantilevered support transition at Z=0.4: {reach} mm"):
                        cover(size, *shift)

    def test_position_and_neighbors_do_not_change_a_branch(self):
        def column(y=0, other=None):
            """Stand one line, exactly one bead wide, next to an optional branch with its own bead."""
            layers = {.2: [((x1, y1 + y), (x2, y2 + y), w, k) for (x1, y1), (x2, y2), w, k in self.block(0, 8)],
                      .4: [road(1, 7, y)], .6: [road(1, 7, y, "Support interface")]}
            if other:
                layers[.2] += self.block(12, 20)
                layers[.4].append(((13, 0), (19, 0), other, "Support"))
                layers[.6].append(((13, 0), (19, 0), other, "Support interface"))
            return audit.stack(layers, layers, sh.Polygon())["branches"]

        alone = column()
        self.assertEqual(alone["min_width_mm"], .4)
        for y in (-7.3, 10, 139.7):
            with self.subTest(y=y):
                self.assertEqual(column(y), alone)
        for other in (.4, .45, .6):
            with self.subTest(other=other):
                self.assertEqual(column(other=other), alone)

    def test_rounding_does_not_excuse_a_thin_branch(self):
        def line(width):
            # 2 mm of height needs .4 mm of width.
            return audit.branch_metrics([(0., sh.box(0, 0, 8, 8), (), .4), (1., sh.box(0, 10, 8, 10 + width), [0], .4),
                                         (3., sh.box(0, 10, 8, 10 + width), [1], .4)])
        self.assertEqual(line(.4 - 1e-9)["min_width_mm"], .4)
        with self.assertRaisesRegex(ValueError, "Slender support branch at Z=1.0"):
            line(.4 - 1e-4)

    def test_pad_width_is_its_own(self):
        # 1.9 mm wide and 8.6 mm high, so the pad must join the brim over .4² mm².
        pad, high = self.block(0, 8, 1.9), [road(1, 7, kind="Support interface")]
        layers = {.2: pad, 8.6: high}
        brim = sh.box(0, .95 - .025, 8, 3)
        alone = audit.stack(layers, layers, brim)["pads"][0]
        self.assertGreater(alone["slenderness"], 4)
        wide = [(a, b, .6, k) for a, b, _, k in self.block(12, 20)]
        layers = {.2: pad + wide, 8.6: high + [road(13, 19, kind="Support interface")]}
        self.assertEqual(audit.stack(layers, layers, brim)["pads"][0], alone)

    def test_rounding_does_not_decide_a_pad_joint(self):
        def pad(x, width=.4):
            """Cross a 1.8 mm high branch with a wall on the first layer, .4 mm by the given width."""
            layers = {i / 5: [road(x, x + 5)] for i in range(1, 9)}
            layers[1.8] = [road(x + 1, x + 3, kind="Support interface")]
            wall = audit.roof.ink([((x + 1, -1), (x + 1, 1), width, "Outer wall")])
            return audit.stack(layers, layers, wall)["pads"][0]

        # The joint is .16 mm² give or take the last digit, depending on the position.
        for x in (0, 1, 2, 10, 50, 100, 150):
            with self.subTest(x=x):
                self.assertEqual(pad(x), pad(1))
                self.assertEqual(pad(x)["joint_mm2"], .16)
                with self.assertRaisesRegex(ValueError, "Unbraced support: 1.8 mm"):
                    pad(x, .399)

    def test_plate_options(self):
        self.assertEqual(estimate.support_options(["left_base"]), {})
        self.assertEqual(estimate.support_options(["renamed"]), {})
        self.assertEqual(estimate.support_options([]), {})
        self.assertEqual(estimate.support_options(["left_plate", "unknown"]), {})
        self.assertTrue(estimate.support_options(["keycap_1u"])["walls"])
        self.assertTrue(estimate.support_options(["keycap_1u", "keycap_voice"])["per_object"])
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
