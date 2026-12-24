"""Synthetic counterexamples to the corner window G-code checks."""

import json
from pathlib import Path
import tempfile
import unittest
import zipfile

import numpy as np

import build_3mf as projects
from omnis_case import bambu_preview, bezel, bezel_support, roof_audit as roof, workdir


def line(a, b, kind="Outer wall"):
    return np.array(a, float), np.array(b, float), .4, kind


class RoofAudit(unittest.TestCase):
    def test_frame_counts_distinct_wall_crossings_at_both_corners(self):
        def stroke(x, depth):
            top = bezel.parts.ball_window_top(bezel.p)
            return (bezel.O + bezel.R @ [x, top, depth])[:2] * [-1, 1]

        walls = [line(stroke(-8, d), stroke(8, d)) for d in (.2, .62, 1.04)]
        self.assertEqual(bezel_support.frame_roads({73.92: walls})["frame_roads"], [3, 3, 3])
        walls[-1] = line(stroke(-7, 1.04), stroke(8, 1.04))
        with self.assertRaisesRegex(ValueError, "Thin window"):
            bezel_support.frame_roads({73.92: walls + walls[:1]})

    def test_tree_web_includes_bead_radius_and_limits_the_fork(self):
        tip = line((-68, 5), (-68, 18.28), "Support interface")
        self.assertEqual(bezel_support.tree_web({59.4: [tip]})["web_rear_mm"], 18.48)
        for z, end in [(59.52, (-68, 6)), (59.4, (-68, 19)), (57, (-63, 9)), (55, (-69, .9))]:
            with self.subTest(z=z, end=end), self.assertRaises(ValueError):
                bezel_support.tree_web({59.4: [tip], z: [line((-68, 5), end, "Support")]})

    def test_tree_rejects_roof_tip_overlap_like_any_other_layer(self):
        def measure(x, z, offset):
            body = line((x, -24), (x+1, -24))
            branch = line((x, -24+offset), (x+1, -24+offset), "Support")
            return bezel_support.tree_extraction({30: [body]}, {z: [branch]})["tree_blocked_mm2"]

        self.assertEqual(measure(-80, 29, 0), {})
        self.assertEqual(measure(-80, 72.6, .41), {})
        for args in [(-80, 72.6, .39), (-80, 72.6, .3), (-80, 70, .39), (-70, 72.6, .39)]:
            with self.subTest(args=args), self.assertRaisesRegex(ValueError, "Blocked tree"):
                measure(*args)

    def test_tree_rejects_free_loop_even_if_it_touches_a_sibling(self):
        base = [line((0, 0), (0, 2), "Support")]
        sibling = [line((0, 0), (2, 0), "Support")]
        loop = [line(a, b, "Support") for a, b in [
            ((2, 1), (2, 0)), ((2, 0), (3, 0)), ((3, 0), (2, 1))]]
        free = bezel_support.free_paths(sibling + loop, base)
        np.testing.assert_allclose(free, [2 + np.sqrt(2)])
        layers = {.2: [line((5, 0), (6, 0))], .4: [line((5, 0), (6, 0))]}
        with self.assertRaisesRegex(ValueError, "Free support"):
            bezel_support.tree_air(layers, {.2: base, .4: sibling + loop})
        anchored = bezel_support.tree_air(layers, {.2: base + loop[:1], .4: sibling + loop})
        self.assertEqual(anchored["free_support_paths"], 0)

    def test_tree_model_air_budget(self):
        layers = {.2: [line((0, 0), (30, 0))], .4: [line((0, 1), (30, 1))]}
        with self.assertRaisesRegex(ValueError, "Unsupported model"):
            bezel_support.tree_air(layers, {})

    def test_wall_label_uses_each_object_or_the_project_default(self):
        from io import BytesIO

        with zipfile.ZipFile(BytesIO(), "w") as archive:
            archive.writestr("Metadata/model_settings.config", """<config>
                <object><metadata key="wall_loops" value="12"/></object>
                <object/><object><metadata key="wall_loops" value="12"/></object>
                </config>""")
            for count, expected in [(4, "4 + 12"), (12, "12")]:
                label = bambu_preview.wall_label(archive, dict(wall_loops=count, wall_generator="arachne"))
                self.assertEqual(label, expected + " walls    /    Arachne")

    def test_turn_requires_contact_on_both_segments(self):
        corner = [line((0, 0), (1, 0)), line((1, 0), (1, 1))]
        self.assertEqual(roof.bends(corner, [line((0, 0), (0, 1))]), 1)
        self.assertEqual(roof.bends(corner, [line((0, .39), (2, .39))]), 0)

    def test_crossing_not_shared_end(self):
        sparse = [line((0, 0), (1, 1), "Sparse infill")]
        self.assertEqual(roof.crossings(sparse + [line((1, 1), (2, 0), "Sparse infill")]), 0)
        self.assertEqual(roof.crossings(sparse + [line((1, 0), (0, 1), "Sparse infill")]), 1)

    def test_wedge_requires_interface_under_air(self):
        wedge = line((68, 5), (68, 7))
        layers = {58.44: [line((70, 5), (70, 7))], 58.56: [wedge]}
        interface = [line(*wedge[:2], "Support interface")]
        for z in (58.24, 58.12):
            self.assertEqual(roof.walls(layers, {z: interface})["wedge_mm"], 2)
        for support in ({}, {58.: interface}, {58.24: [line(*wedge[:2], "Support")]}):
            with self.assertRaisesRegex(ValueError, "Missing wedge"):
                roof.walls(layers, support)
        layers[60.] = [line((68, 5), (68, 9))]
        with self.assertRaisesRegex(ValueError, "Unsupported wall"):
            roof.walls(layers, {58.24: interface})

    def test_lost_brim_and_profile(self):
        name = "01a_left_case"
        with zipfile.ZipFile(projects.PROJECTS / f"{name}.3mf") as archive:
            entries = {key: archive.read(key) for key in archive.namelist()}
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=workdir.scratch()) as folder:
            path = Path(folder) / f"{name}.3mf"
            settings = json.loads(entries[projects.SETTINGS])
            for key, value in (("minimum_sparse_infill_area", "15"), ("z_hop_types", ["Auto Lift"]), ("retraction_minimum_travel", ["1"]),
                               ("z_hop", ["0.4"]), ("reduce_infill_retraction_mode", "Auto"),
                               ("reduce_crossing_wall", "1")):
                changed = json.dumps(settings | {key: value}).encode()
                projects.write_project(path, entries | {projects.SETTINGS: changed})
                with self.assertRaisesRegex(ValueError, key):
                    projects.check_project(path, projects.PLATES[name])
            settings["brim_type"] = "no_brim"
            projects.write_project(path, entries | {projects.SETTINGS: json.dumps(settings).encode()})
            with self.assertRaisesRegex(ValueError, "brim_type"):
                projects.check_project(path, projects.PLATES[name])
            del entries[projects.PROFILE]
            projects.write_project(path, entries)
            with self.assertRaisesRegex(ValueError, "Layer profile"):
                projects.check_project(path, projects.PLATES[name])

    def test_trial_cannot_move_or_change_speed(self):
        wall = (*line((0, 0), (1, 0)), 20)
        body = {70.08: [wall]}
        for speed, dx in ((22, 0), (20, .1)):
            other = (*line((dx, 0), (1 + dx, 0)), speed)
            with self.assertRaisesRegex(ValueError, "Coupon wall match"):
                roof.coupon_match(body, {.92: [other]}, 69.16, (70, 73.6), (-1, -1, 2, 1))

    def test_roof_booleans_leave_lower_cavity_intact(self):
        from omnis_case import assembly, shell
        from omnis_case.params import DEFAULT

        for side in ("left", "right"):
            layout = assembly.layout(DEFAULT, side)
            original = shell.cavity(DEFAULT, layout, roof=False)
            updated = shell.cavity(DEFAULT, layout)
            # Compare before the single-precision weld and STL triangulation.
            for change in (original - updated, updated - original):
                self.assertGreater(change.volume(), 1)
                lower = change.trim_by_plane((0, 0, -1), -(DEFAULT.foot_h + 54))
                self.assertLess(abs(lower.volume()), 1e-8)

    def test_brim_contacts_only_the_single_rear_pad(self):
        brim = [line((-10, 46), (22, 46), "Brim")]
        body = [line((-6, 43), (18, 43))]
        pad = [line((1, 45.62), (3, 45.62), "Support")]
        result = projects.check_brim(brim, {.2: body}, {.2: pad})
        self.assertAlmostEqual(result["body_gap_mm"], 2.6)
        self.assertGreater(result["pad_overlap_mm2"], 0)
        for y in (45.572, 45.8):
            with self.assertRaisesRegex(ValueError, "Brim too close"):
                projects.check_brim(brim, {.2: body + [line((6, y), (7, y))]}, {.2: pad})
        for y in (45., 46.):
            with self.assertRaisesRegex(ValueError, "Unexpected brim-to-support joint"):
                projects.check_brim(brim, {.2: body}, {.2: [line((10, y), (16, y))]})

    def test_downward_removal_blocked_only_by_lower_roads(self):
        low, high = line((61, -10), (65, -10)), line((61, -12), (65, -12))
        wing = {.2: [low], .6: [high]}
        with self.assertRaisesRegex(ValueError, "Blocked wing extraction"):
            roof.extraction_gap({.2: [high], .6: [low]}, wing)
        lower = line((61, -11), (65, -11))
        self.assertAlmostEqual(roof.extraction_gap({.2: [lower], .6: [low]}, wing), .6)

    def test_flat_travel_bounds(self):
        roof.check_travel(roof.travel_counts([(2, .99), (10, .4)]))
        for move in ((3, .2), (9, .2), (2, 1.0)):
            with self.assertRaisesRegex(ValueError, "Unsafe roof travel"):
                roof.check_travel(roof.travel_counts([move]))

    def test_travel_uses_actual_z_and_remaining_minutes(self):
        from io import BytesIO
        from omnis_case import toolpaths

        moves = []
        with zipfile.ZipFile(BytesIO(), "w") as archive:
            archive.writestr("3D/3dmodel.model",
                             '<model><build><item transform="1 0 0 0 1 0 0 0 1 0 0 0"/></build></model>')
            archive.writestr("Metadata/plate_1.gcode", """; Z_HEIGHT: 72
M73 P95 R6
G1 Z72
G1 X1 E1
G1 X2
G1 Z72.6
G1 X3
G1 Z72
; WIPE_START
G1 X4
; WIPE_END
M73 P99 R2
G1 X5
""")
            toolpaths._segments(archive, (), travel=lambda h, m, xy: moves.append((m, xy[-1][0])))
        self.assertEqual(moves, [(6, 2), (2, 5)])

    def test_insert_totals_and_voids(self):
        good = {"inserts": 32, "sparse_mm2": 0, "missing_road_mm2": 0}
        projects.check_inserts([("part", good)])
        for change in ({"inserts": 31}, {"inserts": 33}, {"missing_road_mm2": .001}, {"sparse_mm2": .001}):
            with self.assertRaisesRegex(ValueError, "Insert"):
                projects.check_inserts([("part", good | change)])

    def test_free_tip_needs_a_connected_path_around_the_end(self):
        for sign in (1, -1):
            rib = [line((68 * sign, 5), (68 * sign, 12))]
            sides = [line((x * sign, 4), (x * sign, 9), "Support") for x in (67, 69)]
            joined = sides + [line((67 * sign, 4), (69 * sign, 4), "Support")]
            self.assertFalse(roof.wraps_tip(rib, sides))
            self.assertFalse(roof.wraps_tip(rib, joined[2:]))
            result = roof.clearance({.2: rib, .4: rib}, {.2: sides, .4: joined})
            self.assertEqual(result["tip_wrap_z"], [.4])
            self.assertEqual(result["rear_wrap_layers"], 0)

    def test_staggered_z_and_rib_wrap(self):
        body = {.2: [line((68, 5), (68, 6))], .4: [line((69, 5), (69, 6))]}
        web = {.28: [line((69, 5), (69, 6), "Support")]}
        with self.assertRaisesRegex(ValueError, "overlaps model"):
            roof.clearance(body, web)
        with self.assertRaisesRegex(ValueError, "wraps rib"):
            roof.clearance(body, {.2: [line((71, 17), (71, 20), "Support")]})
        with self.assertRaisesRegex(ValueError, "High support"):
            roof.split({60.01: web[.28]})


if __name__ == "__main__":
    unittest.main()
