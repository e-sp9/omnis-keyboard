"""底面のくぼみの境界テスト。配布STLはメモリ上でだけ変更する。"""

import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import numpy as np
from manifold3d import CrossSection

import build
import check
from omnis_a import analysis, assembly, fasteners, geom, pad_checks, shell
from omnis_a.params import DEFAULT as P


class Pads(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lay = assembly.layout(P, "left")
        cls.foot = check.load_manifold(Path(__file__).parent / "stl/left_foot.stl")[1]
        cls.centres = shell.pad_centres(P, cls.lay)

    def inspect(self, foot, p=P):
        rep = check.Report()
        pad_checks.inspect(rep, p, self.lay, shell.foot_from_print(p, foot, "left"))
        return "\n".join(rep.failures)

    def test_reference(self):
        for side in ("left", "right"):
            shape = check.load_manifold(Path(__file__).parent / f"stl/{side}_foot.stl")[1]
            shape = shell.foot_from_print(P, shape, side)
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
                    moved = filled - shell.pad_pockets(P, self.lay).translate((0, 0, P.foot_extra))
                    self.assertIn(expected, self.inspect(moved))
                    if expected == "背面下穴の平面投影":
                        for diameter in (3.1, 3.2):
                            self.assertIn(expected, self.inspect(moved, P.with_(insert_hole_d=diameter)))

    def test_rear_pilot_position(self):
        # 下穴を左右から中央に寄せる。許容範囲は背面基板の配置に追従する。
        screws = tuple((.995 * x, y) for x, y in P.rear_screws)
        for diameter in (3.0, 3.1, 3.2):
            p = P.with_(rear_screws=screws, insert_hole_d=diameter)
            errors = self.inspect(self.foot, p)
            self.assertEqual("背面下穴の平面投影" in errors, diameter == 3.0)

    def test_floor(self):
        lug = (P.aa_xy[0], P.aa_xy[1] + 31.5)
        for c, label in ((lug, "電池室"), ((41, 10), "ウエイト室")):
            self.assertIn(label + "の重なり", self.inspect(self.foot - fasteners.shaft(2, -1, .6, c)))
        # 両極の逃げの下に残した床を0.01 mm削る。
        for c in (lug, (P.aa_xy[0], P.aa_xy[1]-29.5)):
            floor = P.aa_floor + P.foot_extra - P.aa_terminal_well
            for h in (floor, floor-.01):
                errors = self.inspect(self.foot - fasteners.shaft(1, h, 10, c))
                self.assertEqual("端子の下の床" in errors, h < floor)
        self.assertIn("端子の下の床",self.inspect(self.foot,P.with_(aa_terminal_well=0.)))
        deeper = P.with_(insert_depth=7.5 + P.foot_extra, insert_hole_d=3.2)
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
        with self.assertRaisesRegex(pad_checks.PadGCodeError, "天井に欠損"):
            pad_checks.bridge_ends(broken, "left_foot", P)
        layers[.6].pop()
        with self.assertRaisesRegex(pad_checks.PadGCodeError, "橋の端"):
            pad_checks.bridge_ends(layers, "left_foot", P)

    def test_support_interface(self):
        a = self.centres[0]

        def inspect(z=.2, end=4, kind="Support interface"):
            return pad_checks.support_interfaces({z: [(a, a + [end, 0], .5, kind)]}, "left_foot", P)

        self.assertEqual(inspect(), [.2])
        for kwargs in (dict(z=.6), dict(end=4.1), dict(kind="Support")):
            with self.subTest(kwargs), self.assertRaisesRegex(pad_checks.PadGCodeError, "サポート"):
                inspect(**kwargs)

    def test_point_contact_limit(self):
        # 頂点接触の外接矩形だけを下限以下にし、全面接触の合格に隠れないか調べる。
        original = analysis.stability

        def boundary(p, side, support="pads", spot="centre"):
            st = original(p, side, support, spot)
            if support == "centres" and spot == "box":
                key = min(st.tip_force, key=st.tip_force.get)
                limit = 4.0 if side == "right" else 3.9999
                return replace(st, tip_force={**st.tip_force, key: limit})
            return st

        with patch.object(analysis, "stability", side_effect=boundary):
            rep = check.Report()
            check.tipping(rep, P)
        self.assertEqual(len(rep.failures), 2, rep.failures)
        for side in ("left", "right"):
            self.assertTrue(any(f"{side} 頂点接触（下限） キー外接矩形" in s for s in rep.failures))

    def test_tipping(self):
        # 支点を中央に寄せると、外周キーで転倒力の下限を割り込む。
        centres = np.array(self.centres) * .3 + [35, 0]
        with patch.object(shell, "pad_centres", return_value=centres):
            rep = check.Report()
            check.tipping(rep, P)
            for contact in ("頂点接触", "全面接触"):
                self.assertTrue(any(contact in s and "キー外接矩形の転倒力" in s for s in rep.failures))


if __name__ == "__main__":
    unittest.main()
