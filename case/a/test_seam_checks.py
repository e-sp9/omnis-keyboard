"""合わせ目の検査が、棚・傾きのずれ・控えの不足を見つけるか。配布STLはメモリ上でだけ変更する。"""

import math
import unittest
from pathlib import Path

import numpy as np

import check
from omnis_a import assembly, geom, seam_checks, shell
from omnis_a.geom import Plane
from omnis_a.params import DEFAULT as P

HERE = Path(__file__).parent


class Seam(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lay = assembly.layout(P, "left")
        cls.base = check.load_manifold(HERE / "stl/left_base.stl")[1].translate((0, 0, P.foot_h))
        cls.foot = check.load_manifold(HERE / "stl/left_foot.stl")[1]

    def inspect(self, foot, base=None):
        rep = check.Report()
        seam_checks.inspect(rep, P, "left", self.base if base is None else base, foot)
        return "\n".join(rep.failures)

    def test_reference(self):
        for side in ("left", "right"):
            base, foot = (check.load_manifold(HERE / f"stl/{side}_{part}.stl")[1] for part in ("base", "foot"))
            if side == "right":
                base, foot = base.mirror((1, 0, 0)), foot.mirror((1, 0, 0))
            rep = check.Report()
            seam_checks.inspect(rep, P, side, base.translate((0, 0, P.foot_h)), foot)
            self.assertEqual(rep.failures, [])
            self.assertEqual(sum("° | " in row for row in rep.lines), 11)

    def test_shelf(self):
        # 嵌合のがたの範囲で黒ベースが動いても棚は出ない。0.30 mmのはみ出しは見つける。
        for index, plane in enumerate(shell.foot_planes(P, self.lay)):
            flat = geom.unit(plane.n[:2])
            step = np.array([*flat, 0.0])
            with self.subTest(index):
                self.assertNotIn("棚", self.inspect(self.foot.translate(tuple(P.foot_lip_gap * step))))
                self.assertIn("棚", self.inspect(self.foot.translate(tuple(0.30 * step))))

    def test_old_plate(self):
        # 垂直な板を敷いた形（A-5.10.0 までの作り）は、棚、傾き、引っ込みのどれにも掛かる。
        plate = geom.prism(shell.corner_hull(P, self.lay).project(), 0, P.foot_h)
        errors = self.inspect(plate)
        for word in ("棚", "黒ベースの傾き", "控え", "机ぎわの引っ込み"):
            self.assertIn(word, errors)

    def test_angle(self):
        # 八角枠の下の1面だけを0.3°起こす。
        ahead = geom.unit(shell.facet_normal(P, self.lay)[:2])
        faces = list(shell.foot_planes(P, self.lay))
        i = max(range(len(faces)), key=lambda k: float(geom.unit(faces[k].n[:2]) @ ahead))
        steep = math.radians(math.degrees(math.asin(-float(faces[i].n[2]))) - 0.3)
        reach = (faces[i].d - faces[i].n[2] * P.foot_h) / float(np.hypot(*faces[i].n[:2]))
        faces[i] = Plane.through((*(math.cos(steep) * ahead), -math.sin(steep)), (*(reach * ahead), P.foot_h))
        slab = geom.convex((*faces, Plane((0, 0, 1), P.foot_h), Plane((0, 0, -1), 0)))
        errors = self.inspect(slab)
        self.assertIn("-35.0° の辺：黒ベースの傾き", errors)
        self.assertEqual(errors.count("黒ベースの傾き"), 1)


class Pavilion(unittest.TestCase):
    def test_faces_follow_the_pads(self):
        # 支点を内へ寄せると、その分だけ面が寝る。八角枠の辺は動かない。
        lay = assembly.layout(P, "left")
        before = shell.pavilion(P, lay)
        sites = np.array(P.pad_sites)
        ahead = geom.unit(shell.facet_normal(P, lay)[:2])
        sites[1:3] -= ahead
        after = shell.pavilion(P.with_(pad_sites=tuple(map(tuple, sites))), lay)
        lean = [math.degrees(math.asin(-float(faces[0].n[2]))) for faces in (before, after)]
        self.assertGreater(lean[1], lean[0] + 3)
        low = shell.facet_frame(P, lay)[:, 2].min()
        reach = [shell._reach(faces[0], float(low))[1] for faces in (before, after)]
        self.assertAlmostEqual(*reach, places=6)

    def test_rejects_a_pad_outside(self):
        lay = assembly.layout(P, "left")
        sites = list(P.pad_sites)
        sites[2] = (110.0, -8.95)
        with self.assertRaisesRegex(ValueError, "ゴム足の縁"):
            shell.pavilion(P.with_(pad_sites=tuple(sites)), lay)


if __name__ == "__main__":
    unittest.main()
