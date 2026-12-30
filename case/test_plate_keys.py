"""Gauges for the two kinds of locating pins, including every manufactured copy."""

import json
import subprocess
import tempfile
import unittest
import zipfile
from io import BytesIO
from pathlib import Path

import numpy as np

import build_3mf as bs
import check_release
import corner_fit
from check import load_manifold
from omnis_case import fasteners, geom, plate_audit, satellite_roads, workdir
from omnis_case.params import DEFAULT as P


class LocatorGauges(unittest.TestCase):
    def test_socket_shrink_and_shoulder(self):
        # Radii in layer order. The last bore section is the positive stop.
        bore = [1.326] * 7 + [.73]
        key = [1.163] + [1.235] * 5 + [.795]
        clear, recess = plate_audit.fit(bore, key, .2)
        self.assertAlmostEqual(min(clear), .016)
        self.assertAlmostEqual(recess, .20)
        plate_audit.fit(bore, key, .2, shrink=.10)
        with self.assertRaisesRegex(ValueError, "すき間"):
            plate_audit.fit(bore, key, .2, shrink=.20)
        with self.assertRaisesRegex(ValueError, "引っ込み"):
            plate_audit.fit(bore[1:], key, .2)
        for index, radius, error in ((1, 1.30, "すき間"), (1, 1.18, "遊び"),
                                     (-1, .85, "遊び"), (-1, .74, "遊び")):
            with self.subTest(index=index, radius=radius), self.assertRaisesRegex(ValueError, error):
                bad = key.copy()
                bad[index] = radius
                plate_audit.fit(bore, bad, .2)

    def test_each_layer_is_constrained(self):
        diameters = [2.327] + [2.471] * 5 + [1.590] * 6 + [1.411, 1.210]
        plate_audit.check_key(diameters)
        for i in range(len(diameters)):
            for error in (-.03, .03):
                with self.subTest(i=i, error=error), self.assertRaises(ValueError):
                    damaged = diameters.copy()
                    damaged[i] += error
                    plate_audit.check_key(damaged)
        with self.assertRaises(ValueError):
            plate_audit.check_key(diameters[:-1])

    def test_stl_lands_and_leads(self):
        key = load_manifold(bs.STL / "plate_key.stl")[1]
        for z, diameter in ((.001, 2.221), (.24, 2.47), (1.19, 2.47),
                            (1.21, 1.59), (2.32, 1.59), (2.56, 1.35), (2.799, 1.111)):
            x, y, u, v = key.slice(z).bounds()
            np.testing.assert_allclose([u-x, v-y], diameter, atol=.002)
        module = load_manifold(bs.STL / "left_corner_module.stl")[1]
        z = P.corner_datum
        for q in P.corner_locators:
            corner_fit.locating_pin(module, q, z)
            base = module - fasteners.shaft(1.9, z, z + 2, q)
            for diameter in (1.30, 1.60):
                wrong = P.with_(corner_pin_d=diameter, corner_locators=(q,))
                with self.subTest(q=q, diameter=diameter), self.assertRaisesRegex(ValueError, "位置決めピン"):
                    corner_fit.locating_pin(base + fasteners.corner_pins(wrong).translate((0, 0, z)), q, z)
            for damaged in (base, base + fasteners.shaft(1.5, z, z + 1.4, q),
                            base + fasteners.shaft(1.6, z, z + 1.4, q),
                            module - fasteners.shaft(1.9, z + .5, z + .6, q)):
                with self.subTest(q=q), self.assertRaisesRegex(ValueError, "位置決めピン"):
                    corner_fit.locating_pin(damaged, q, z)

    def test_only_corner_pins_changed(self):
        name = "left_corner_module.stl"
        source = f"{check_release.BEFORE_CORNER_PINS}:case/stl/{name}"
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=workdir.scratch()) as tmp:
            old = Path(tmp) / name
            old.write_bytes(subprocess.check_output(["git", "show", source], cwd=bs.HERE))
            before = load_manifold(old)[1]
            # Retain the pin-only regression for the earlier, round-pin release.
            old.write_bytes(subprocess.check_output(["git", "show", f"{check_release.BEFORE_LOCK}:case/stl/{name}"],
                                                    cwd=bs.HERE))
            after = load_manifold(old)[1]
        z = float(np.float32(P.corner_datum))
        pins = fasteners.repeated(fasteners.shaft(1.61, z, z + 1.41), P.corner_locators)
        self.assertLess(abs((after - before).volume()), 1e-6)
        self.assertLess(abs(((before - after) - pins).volume()), 1e-6)
        self.assertAlmostEqual((before - after).volume(), .64927, places=5)
        with zipfile.ZipFile(bs.PROJECTS / "04a_left_corner_module.3mf") as current:
            base = f"{check_release.BEFORE_CORNER_PINS}:case/3mf/04a_left_corner_module.3mf"
            with zipfile.ZipFile(BytesIO(subprocess.check_output(["git", "show", base], cwd=bs.HERE))) as prior:
                self.assertEqual(current.read(bs.SETTINGS), prior.read(bs.SETTINGS))

    def test_corner_play(self):
        for small, large, gap, angle in ((1.68, 6.80, .18, .440201), (1.76, 6.80, .20, .538024),
                                         (1.84, 7., .26, .635847)):
            shift, yaw = corner_fit.board_play(P, small, large)
            self.assertAlmostEqual(shift, gap)
            self.assertAlmostEqual(np.degrees(yaw), angle, places=5)
        with self.assertRaisesRegex(ValueError, "ボス"):
            corner_fit.board_play(P, 1.84, 6.65)

    def test_seated_play_detects_a_shift_or_a_rotated_corner(self):
        cap = geom.box(-14, 14, -5, 5, 0, 1)
        for x, y in ((0., 5.02), (13.9, 5.04)):
            wall = geom.box(x, x + .1, y, y + 1, 0, 1)
            self.assertGreater(cap.min_gap(wall, 1), 0)
            with self.subTest(x=x), self.assertRaisesRegex(ValueError, "すき間"):
                corner_fit.seated_clearance(cap, wall, np.zeros(3), 14., 13.95, np.radians(.42))

    def test_corner_bead_gauge(self):
        layers = {}
        for i, diameter in enumerate([1.3085] * 4 + [1.242, 1.106, .972], 1):
            z = round(P.corner_datum + i * P.layer, 3)
            roads = layers[z] = []
            for q in P.corner_locators:
                a = np.linspace(0, 2 * np.pi, 17)
                width = diameter * .52
                path = q + np.column_stack([np.cos(a), np.sin(a)]) * (diameter - width) / 2
                roads.extend((u, v, width, "Outer wall") for u, v in zip(path, path[1:]))
        self.assertEqual(len(satellite_roads.corner_pins(layers, P)), 2)
        # A closed loop can have the correct outer envelope but no central bead.
        z = min(layers)
        hollow = []
        for q in P.corner_locators:
            points = q + np.column_stack([np.cos(a), np.sin(a)]) * (1.3085 - .42) / 2
            hollow.extend((u, v, .42, "Outer wall") for u, v in zip(points, points[1:]))
        with self.assertRaisesRegex(ValueError, "中空"):
            satellite_roads.corner_pins(layers | {z: hollow}, P)
        for z, roads in layers.items():
            for bad in (roads[2:], roads[:16], [],
                        [(a, b, w + .03, t) for a, b, w, t in roads]):
                with self.subTest(z=z), self.assertRaisesRegex(ValueError, "位置決めピン"):
                    satellite_roads.corner_pins(layers | {z: bad}, P)

    def test_replacements_are_separate(self):
        self.assertEqual([p for p, _, _ in bs.KEY_ITEMS], ["plate_key"] * 6)
        self.assertNotIn(bs.KEY_ITEMS, (bs.PLATES | bs.ACCESSORIES).values())
        with self.assertRaisesRegex(ValueError, "outside"):
            bs.left_corner_45c(bs.PROJECTS / "corner.3mf", bs.STL, P, True)
        with self.assertRaisesRegex(ValueError, "outside"):
            bs.plate_keys(bs.PROJECTS / "keys.3mf", bs.STL, P, True)

    @unittest.skipUnless(bs.estimate.APP.is_file(), "Requires BambuStudio for the A1 mini")
    def test_all_six_slices_match_the_mixed_plate(self):
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=workdir.scratch()) as tmp:
            work = Path(tmp).resolve()
            name = "04c_small_parts"
            path = bs.PROJECTS / f"{name}.3mf"
            items = bs.PLATES[name]
            offsets = bs.check_project(path, items)
            with zipfile.ZipFile(bs.slice_project(path, work / name)) as archive:
                results, _ = bs.inspect_plate(archive, items, offsets, P, bs.STL)
            mixed = [r["key_diameters_mm"] for n, r in results if n == "plate_key"]
            self.assertEqual(len(mixed), 6)
            project = work / "keys.3mf"
            report = bs.plate_keys(project, bs.STL, P, False)
            with zipfile.ZipFile(project) as archive:
                settings = json.loads(archive.read(bs.SETTINGS))
            self.assertEqual(settings["brim_type"], "no_brim")
            self.assertEqual(settings["prime_tower_brim_width"], "0")
            self.assertEqual(report["brim_segments"], 0)
            self.assertEqual(report["support_segments"], 0)
            np.testing.assert_allclose(report["diameters_mm"], mixed, atol=.002, rtol=0)
            for profile in mixed:
                np.testing.assert_allclose(profile[1:6], 2.471, atol=.005)
                np.testing.assert_allclose(profile[6:12], 1.590, atol=.005)

    @unittest.skipUnless(bs.estimate.APP.is_file(), "Requires BambuStudio for the A1 mini")
    def test_corner_reprint(self):
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=workdir.scratch()) as tmp:
            path = Path(tmp) / "corner.3mf"
            result = bs.left_corner_45c(path, bs.STL, P, False)
            with zipfile.ZipFile(path) as z:
                settings = json.loads(z.read(bs.SETTINGS))
                self.assertNotIn("Metadata/plate_1.gcode", z.namelist())
            self.assertEqual(settings["curr_bed_type"], "High Temp Plate")
            for key in ("hot_plate_temp", "hot_plate_temp_initial_layer"):
                self.assertEqual(settings[key], ["45"])
            self.assertEqual(result["inserts"], 4)
            self.assertEqual(result["adhesion_layers"], 132)
            self.assertGreaterEqual(result["minimum_contact"], .60)
            for field in ("floating_islands", "support_segments", "sparse_mm2", "missing_road_mm2"):
                self.assertEqual(result[field], 0)
            expected = [1.3085] * 4 + [1.242, 1.106, .972]
            np.testing.assert_allclose(result["corner_pin_diameters_mm"], [expected] * 2, atol=.002)
            with self.assertRaises(ValueError):
                bs.check_project(path, bs.CORNER_ITEMS)
            production = bs.PROJECTS / "04a_left_corner_module.3mf"
            with self.assertRaises(ValueError):
                bs.check_project(production, bs.CORNER_ITEMS, corner_45c=True)
