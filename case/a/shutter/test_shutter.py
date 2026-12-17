"""Regression contracts. Raw failed manufacturing gates are listed independently."""

import csv
import json
import unittest
import zipfile
from hashlib import sha256
from pathlib import Path

import numpy as np
from manifold3d import CrossSection as C
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P

import foundation as b
from iris import pose, vol
from make import OUT, stamp
from mount import fixed
from projects import register
from shape_base import W, a, turn


class Shutter(unittest.TestCase):
    def test_archives(self):
        here = Path(__file__).resolve().parent
        for root in (here, OUT):
            for row in csv.DictReader((root / "measurements.csv").read_text().splitlines()):
                name = row["part"]
                for folder, ext, col in [
                    ("stl", ".stl", "stl_sha256"),
                    ("projects", ".3mf", "project_sha256"),
                ]:
                    path = root / folder / (name + ext)
                    self.assertEqual(sha256(path.read_bytes()).hexdigest(), row[col])
                with zipfile.ZipFile(path) as project:
                    self.assertFalse(any(k.endswith(".gcode") for k in project.namelist()))
                    register(project, name)
        self.assertEqual(
            stamp(),
            sha256(
                "".join(
                    json.loads((here / "build.json").read_text())[k]["sha256"]
                    for k in sorted(json.loads((here / "build.json").read_text()))
                ).encode()
            ).hexdigest()[:12],
        )

    def test_assembly(self):
        from motion import shp

        for side in ["left", "right"]:
            st, fr, tr, c, p = fixed(side)
            self.assertLess(abs(c.bounding_box()[2] - fr.bounding_box()[2]), 1.0e-5)
            # STL stores both faces as binary32 in different print frames. Retain the
            # raw test outcome, and distinguish a plane from real volume by one ULP.
            step = float(np.spacing(np.float32(2.4)))
            raw = st ^ fr
            print(side, "Z2.4 interface raw", raw.volume(), (fr ^ st).volume(), raw.bounding_box())
            if not raw.is_empty():
                for z in raw.bounding_box()[2::3]:
                    self.assertLessEqual(abs(z - 2.4), step)
            self.assertEqual(vol(st.translate((0, 0, step)), fr), 0)
            self.assertGreater(vol(st.translate((0, 0, -.0001)), fr), .3)
            for h in [0, a]:
                self.assertLess(vol(fr, pose(c, h)), 0.00005)
                self.assertLess(vol(st, pose(c, h)), 0.00005)
            for h in [2, 35, a - 2]:
                self.assertGreater(vol(fr, pose(c, h, dz=0.4)), 0.2)
            for pt in b.shell.pad_centres(P, b.assembly.layout(P, side)):
                crown = C.circle(4.30, 96).translate(pt)
                self.assertLess((g.prism(crown, 0.4, 2.9) - (fr + st)).volume(), 0.00001)
            self.assertLess((W - shp(c.slice(1.35))).area, 1e-5)
            self.assertGreater(W.distance(turn(shp(c.slice(1.35)), a)), 0.8)

    def test_landing(self):
        for side in ["left", "right"]:
            for grow, wear in [(0, 0), (-0.15, 0.05), (0.15, 0)]:
                for end in (0, a):
                    rows = np.loadtxt(OUT / f"{side}-xy-{grow}-{wear}-{end}.csv", delimiter=",")
                    ids, first = np.unique(rows[:, 0], return_index=True)
                    self.assertEqual(len(ids), 73)
                    self.assertTrue(np.all(rows[first, 5]))
                    self.assertLess(np.max(rows[:, 6]), 1.0e-5)

    def test_new_parts(self):
        for row in csv.DictReader((OUT / "measurements.csv").read_text().splitlines()):
            name = row["part"]
            raw = json.loads((OUT / (name + "-print.json")).read_text())
            self.assertEqual(raw["raw"]["floating_islands"], 0)
            self.assertEqual((row["supports"], row["dry"], row["first_patches"]), ("0", "0", "1"))
            self.assertFalse(raw["empty"])
            if name.endswith("door"):
                for k in ("arm", "tooth", "rim"):
                    self.assertGreaterEqual(min(raw[k]), 2)
            if name.endswith(("frame", "door")) or name in (
                "test_outer",
                "test_inner",
                "post",
                "retainer",
                "handle",
            ):
                self.assertFalse(raw["failed"])
                self.assertEqual((row["direct_end_loss"], row["loose_start"]), ("0", "0"))

    def test_strict_paths(self):
        for row in csv.DictReader((OUT / "measurements.csv").read_text().splitlines()):
            with self.subTest(part=row["part"]):
                self.assertEqual(
                    (row["failed"], row["direct_end_loss"], row["loose_start"]), ("False", "0", "0")
                )


if __name__ == "__main__":
    unittest.main(verbosity=2)
