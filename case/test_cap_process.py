"""Counterexamples for the V1 dish, cold bed commands and variable layer schedule."""

import json
import unittest
from io import BytesIO
from zipfile import ZipFile

import numpy as np
from manifold3d import Manifold

import build_3mf as bs
from omnis_case import cap_fit, cap_plates as plates, cap_roads as audit, cap_stand as st, keycaps as k


class Glacier(unittest.TestCase):
    raw = """; machine_start_gcode = G29.1 Z{-0.02}
M140 S45
M190 S45; wait
M109 S220
;curr_bed_type=High Temp Plate
; CHANGE_LAYER
M106 S0
; OBJECT_ID: 3
; CHANGE_LAYER
M106 S158.1
; OBJECT_ID: 3
; object ids of this layer2 end: 3
M106 S0
; MACHINE_END_GCODE_START
M140 S0
"""

    def test_persisted_project_overrides(self):
        settings = {
            "curr_bed_type": "High Temp Plate",
            "filament_settings_id": [plates.MATERIAL],
            "different_settings_to_system": ["", "hot_plate_temp;hot_plate_temp_initial_layer", ""],
            **{key: ["45"] for key in plates.BED_KEYS},
        }

        def check(cfg, extra=""):
            buf = BytesIO()
            with ZipFile(buf, "w") as z:
                z.writestr(bs.SETTINGS, json.dumps(cfg))
                z.writestr(bs.CONFIG, f"<config><plate>{extra}</plate></config>")
            audit.check_project_bed(buf)

        check(settings)
        for change in (
            {"hot_plate_temp": ["60"]},
            {"hot_plate_temp_initial_layer": ["55"]},
            {"curr_bed_type": "Textured PEI Plate"},
            {"different_settings_to_system": ["", "hot_plate_temp", ""]},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                check(settings | change)
        with self.assertRaises(ValueError):
            check(settings, '<metadata key="bed_type" value="Textured PEI Plate"/>')

    def test_glacier(self):
        evidence = audit.check_bed_cycle(self.raw)
        self.assertEqual(evidence["bed_commands"], ["M140 S45", "M190 S45", "M140 S0"])
        self.assertEqual(evidence["second_fan"], "M106 S158.1")

    def test_reject_offset_commands_not_comments(self):
        for command in ("G29.1 Z-0.02", " G29.1 Z{-0.04}", "N93 g29.1Z-.04", "M851 Z-0.04", "G92 Z-0.1"):
            with self.subTest(command=command), self.assertRaisesRegex(ValueError, "Z offset"):
                audit.check_bed_cycle(self.raw + command + "\n")

    def test_reject_wrong_plate_cycle_or_stopped_fan(self):
        for original, bad in (
            ("High Temp Plate", "Textured PEI Plate"),
            ("M140 S45", "M140 S65"),
            ("M190 S45", "M190 S65"),
            ("M190 S45", ""),
            ("M106 S158.1", "M140 S35\nM106 S158.1"),
            ("M106 S158.1", "M106 S0"),
            ("M106 S158.1", "M106 S158.1\nM106 S0"),
            ("M140 S0", "M140 S45"),
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                audit.check_bed_cycle(self.raw.replace(original, bad))


class Cradle(unittest.TestCase):
    def test_profile(self):
        for name in k.LETTERS:
            self.assertEqual(k.height(name, 0, 0), 8.52)
            for x, y in ((7.06, 0), (-7.06, 0), (0, 7.06), (0, -7.06)):
                self.assertAlmostEqual(k.height(name, x, y), 9.70)
            step = 0.01
            radius = step**2 / (2 * (k.height(name, step, 0) - 8.52))
            self.assertAlmostEqual(radius, 15.30, places=2)
        y = k.HOME_BAR["y"]
        self.assertAlmostEqual(k.height("home", 0, y) - k.height("c1", 0, y), 0.34)

    def test_old_markers_are_rejected(self):
        for name in k.WIDTH:
            cap = st.shape(name)
            cap_fit.unmarked(name, cap)
            for x, y in ((0., 4.9), (0., -4.6), (-1.35, -4.6), (1.35, -4.6)):
                dimple = Manifold.sphere(1.04, 64).translate((x, y, k.roof(name) - .76))
                with self.subTest(name=name, x=x, y=y), self.assertRaisesRegex(ValueError, "roof dimple"):
                    cap_fit.unmarked(name, cap - dimple)

    def test_rocking_detects_contact_with_the_guide(self):
        # Straight post clears the guide at rest but strikes its edge when rocked.
        post = Manifold.cylinder(4.5, 2.60, 2.60, 96).translate((0, 0, k.POST))
        with self.assertRaisesRegex(ValueError, "edge press"):
            cap_fit.edge_switch("thumb_main", post)

    def test_empty_layer(self):
        raw = "; total layer number: 3\n" + "".join(
            f"; CHANGE_LAYER\n; Z_HEIGHT: {z}\n" for z in (.12, .20, .28)
        )
        with self.assertRaisesRegex(ValueError, "empty layer"):
            audit.check_layers(raw, [({.12: [], .28: []}, ("c1", 0, 0))], True)

    def test_neighbour_does_not_hide_a_missing_layer(self):
        heights = (.12, .20, .28)
        raw = "; total layer number: 3\n" + "".join(
            f"; CHANGE_LAYER\n; Z_HEIGHT: {z}\n" for z in heights
        )
        missing = ({.12: [], .28: []}, ("voice", 0, 0))
        with self.assertRaisesRegex(ValueError, "empty layer or wrong layer height"):
            audit.check_layers(raw, [missing], True, [dict.fromkeys(heights)])

    def test_fine_layers_cover_socket_and_ties(self):
        # The socket gauge and tie area integrator in cap_roads assume 0.08 mm here.
        for n in k.WIDTH:
            z = st.offset(n)[2]
            heights = [
                z + (st.pose(n) @ [0, y, height])[2]
                for y in (-k.ARM / 2, k.ARM / 2)
                for height in (k.POST - 1, k.TIP)
            ]
            zones = [(min(heights), max(heights))]
            for _, _, start in st.ties(n):
                zones.append((start - st.LAYER, start + st.size(n, start)[1] + st.LAYER))
            for low, high in zones:
                self.assertTrue(
                    all(upper <= low or lower >= high for lower, upper in plates.coarse_bands(n)), (n, low, high)
                )
