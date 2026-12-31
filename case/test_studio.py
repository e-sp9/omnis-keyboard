"""外観図の撮影セット（studio.py）と、公開文書が参照する画像の検査。"""

import re
import unittest
from pathlib import Path

import numpy as np

import render
import studio

ROOT = Path(__file__).resolve().parent.parent


def fold(degrees):
    """1本の稜線で折れた2枚の三角形。"""
    a = np.radians(degrees)
    points = np.array([[0, 0, 0], [0, 1, 0], [1, 0, 0], [-np.cos(a), 0, -np.sin(a)]], float)
    return points, np.array([[0, 2, 1], [0, 1, 3]])


class StudioTest(unittest.TestCase):
    def test_facets_stay_sharp_and_dishes_are_smooth(self):
        body, cap = studio.crease("left_base"), studio.crease("left_caps")
        for degrees, angle, sharp in ((10, body, True), (6, body, False), (20, cap, False), (30, cap, True)):
            _, normals = studio.corner_normals(*fold(degrees), angle)
            with self.subTest(degrees=degrees, angle=angle):
                self.assertEqual(np.allclose(normals[0, 0], normals[1, 0]), not sharp)
        self.assertEqual(studio.crease("left_battery_cap"), body)

    def test_degenerate_triangle_is_dropped(self):
        points, faces = fold(10)
        tri, normals = studio.corner_normals(points, np.vstack([faces, [0, 0, 1]]), 8.5)
        self.assertEqual(len(tri), 2)
        self.assertTrue(np.isfinite(normals).all())

    def test_development_keeps_order_and_neutral_grey(self):
        grey = studio.develop(np.linspace(0, 20, 4001)[:, None].repeat(3, 1)).astype(int)
        self.assertTrue((np.diff(grey[:, 0]) >= 0).all())
        self.assertTrue((grey.min(1) == grey.max(1)).all())
        self.assertEqual((grey[0, 0], grey[-1, 0]), (0, 255))

    def test_every_finish_has_a_set_and_covers_the_same_materials(self):
        self.assertEqual(studio.FINISHES.keys(), studio.SETS.keys())
        self.assertEqual(len({frozenset(v) for v in studio.FINISHES.values()}), 1)
        self.assertLess(studio.FINISHES["black"].keys(), render.MATERIALS.keys())


class PreviewTest(unittest.TestCase):
    def test_documents_and_previews_match(self):
        """文書が指す画像はすべてあり、どの文書からも参照しない外観図は残さない。"""
        linked = set()
        for path in (ROOT / "README.md", ROOT / "case/README.md", ROOT / "docs/concept.md"):
            linked |= set(re.findall(r"preview/([\w.]+\.(?:jpg|png))", path.read_text()))
        present = {p.name for p in render.PREVIEW.iterdir() if p.suffix in (".jpg", ".png")}
        self.assertEqual(linked, present)


if __name__ == "__main__":
    unittest.main()
