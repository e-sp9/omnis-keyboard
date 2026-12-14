"""底面のくぼみの境界テスト。配布STLはメモリ上でだけ変更する。"""

import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from manifold3d import CrossSection

import build
import check
from omnis_a import assembly, fasteners, geom, pad_checks, shell
from omnis_a.params import DEFAULT as P


class Pads(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lay = assembly.layout(P, "left")
        cls.foot = check.load_manifold(Path(__file__).parent / "stl/left_foot.stl")[1]
        cls.centres = shell.pad_centres(P, cls.lay)

    def inspect(self, foot, p=P):
        rep = check.Report()
        pad_checks.inspect(rep, p, self.lay, foot)
        return "\n".join(rep.failures)

    def test_reference(self):
        for side in ("left", "right"):
            shape = check.load_manifold(Path(__file__).parent / f"stl/{side}_foot.stl")[1]
            if side == "right":
                shape = shape.mirror((1, 0, 0))
            rep = check.Report()
            pad_checks.inspect(rep, P, assembly.layout(P, side), shape)
            self.assertEqual(rep.failures, [])
            self.assertEqual(sum("8.600 | 0.600" in row for row in rep.lines), 6)

    def test_profile(self):
        c = self.centres[0]
        disk = CrossSection.circle(4.3, 96).translate(c)
        self.assertIn("くぼみが5か所", self.inspect(self.foot + geom.prism(disk, 0, .65)))
        self.assertIn("径または円形", self.inspect(self.foot - fasteners.shaft(8.61, -1, .6, c)))
        self.assertIn("橋が10 mm", self.inspect(self.foot - fasteners.shaft(10.1, -1, .6, c)))
        self.assertIn("ざぐりとの壁厚", self.inspect(self.foot - fasteners.shaft(4.7, -1, 2.6, P.base_screws[2])))
        self.assertIn("深さ", self.inspect(self.foot - geom.prism(disk, .5, .61)))
        self.assertIn("深さ", self.inspect(self.foot + geom.prism(disk, .59, .65)))

    def test_position(self):
        for index, delta, expected in (
            (0, (-.01, 0), "外周余白"),
            (3, (-.1, 0), "ざぐりとの壁厚"),
            (5, P.base_screws[1] - self.centres[5], "ドライバーの干渉"),
            (5, (-.02, 0), "背面下穴の平面投影"),
        ):
            with self.subTest(expected):
                centres = np.array(self.centres)
                centres[index] += delta
                disk = CrossSection.circle(4.3, 96).translate(self.centres[index])
                filled = self.foot + geom.prism(disk, 0, .65)
                with patch.object(shell, "pad_centres", return_value=centres):
                    moved = filled - shell.pad_pockets(P, self.lay)
                    self.assertIn(expected, self.inspect(moved))
                    if expected == "背面下穴の平面投影":
                        for diameter in (3.1, 3.2):
                            self.assertIn(expected, self.inspect(moved, P.with_(insert_hole_d=diameter)))

    def test_floor(self):
        for c, label in ((P.aa_xy, "電池室"), ((41, 10), "ウエイト室")):
            self.assertIn(label + "の重なり", self.inspect(self.foot - fasteners.shaft(2, -1, .6, c)))
        for h in (1.20, 1.19):
            errors = self.inspect(self.foot - fasteners.shaft(1, h, 10, P.aa_xy))
            self.assertEqual("床厚" in errors, h < 1.20)
        deeper = P.with_(insert_depth=7.5, insert_hole_d=3.2)
        self.assertIn("背面下穴の干渉", self.inspect(self.foot, deeper))

    def test_bridge_length(self):
        with patch.object(check, "PRINTED", ("left_foot",)):
            for width in (10, 10.01):
                sample = geom.box(-10, 10, -10, 10, 0, 4) - geom.box(-width/2, width/2, -8, 8, -1, .6)
                rep = check.Report()
                check.printing(rep, {"left_foot": build.to_trimesh(sample)}, {"left_foot": "sample"})
                self.assertEqual(any("の橋がある" in s for s in rep.failures), width > 10)

    def test_bridge_ends(self):
        layers = {.6: [], .8: []}
        for c in self.centres:
            for x in (-5, 5):
                layers[.6].append((c + [x, -5], c + [x, 5], .5, "Outer wall"))
            for y in np.arange(-4.4, 4.5, .4):
                layers[.8].append((c + [-5, y], c + [5, y], .5, "Bridge"))
        self.assertEqual(len(pad_checks.bridge_ends(layers, "left_foot", P)), 6)
        broken = dict(layers)
        broken[.8] = layers[.8][:10] + layers[.8][12:]
        with self.assertRaisesRegex(ValueError, "天井に欠損"):
            pad_checks.bridge_ends(broken, "left_foot", P)
        layers[.6].pop()
        with self.assertRaisesRegex(ValueError, "橋の端"):
            pad_checks.bridge_ends(layers, "left_foot", P)

    def test_support_interface(self):
        a = self.centres[0]

        def inspect(z=.2, end=4, kind="Support interface"):
            return pad_checks.support_interfaces({z: [(a, a + [end, 0], .5, kind)]}, "left_foot", P)

        self.assertEqual(inspect(), [.2])
        for kwargs in (dict(z=.6), dict(end=4.1), dict(kind="Support")):
            with self.subTest(kwargs), self.assertRaisesRegex(ValueError, "サポート"):
                inspect(**kwargs)

    def test_tipping(self):
        # 支点を中央に寄せると、外周キーで転倒力の下限を割り込む。
        centres = np.array(self.centres) * .3 + [35, 0]
        with patch.object(shell, "pad_centres", return_value=centres):
            rep = check.Report()
            check.tipping(rep, P)
            self.assertTrue(any("キー外接矩形の転倒力" in s for s in rep.failures))


if __name__ == "__main__":
    unittest.main()
