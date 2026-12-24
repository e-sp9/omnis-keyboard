"""Small, location-independent counterexamples for the production support audit."""

from io import BytesIO
import unittest
import zipfile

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
        self.assertEqual(audit.overhang_gap(layers, interface), 0)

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
G1 X-2 E1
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
