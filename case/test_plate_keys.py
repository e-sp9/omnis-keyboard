"""Gauges for the two kinds of locating pins, including every manufactured copy."""

import json
import tempfile
import unittest
import zipfile
from pathlib import Path

import numpy as np

import build_3mf as bs
import corner_fit
from check import load_manifold
from omnis_case import fasteners, plate_audit, workdir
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
            for damaged in (base, base + fasteners.shaft(1.4, z, z + 1.4, q),
                            base + fasteners.shaft(1.6, z, z + 1.4, q),
                            module - fasteners.shaft(1.9, z + .5, z + .6, q)):
                with self.subTest(q=q), self.assertRaisesRegex(ValueError, "位置決めピン"):
                    corner_fit.locating_pin(damaged, q, z)

    def test_replacements_are_separate(self):
        self.assertEqual([p for p, _, _ in bs.KEY_ITEMS], ["plate_key"] * 6)
        self.assertNotIn(bs.KEY_ITEMS, (bs.PLATES | bs.ACCESSORIES).values())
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
