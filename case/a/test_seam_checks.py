"""合わせ目の検査が、棚・傾きのずれ・足もとの折り返し・控えの不足を見つけるか。配布STLはメモリ上でだけ変更する。"""

import math
import unittest
from pathlib import Path

import numpy as np

import check
from omnis_a import assembly, geom, seam_checks, seam_fit, shell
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

    @staticmethod
    def tilt(plane, z, deg):
        """高さ z の稜を動かさずに、面を鉛直から deg へ傾け直す。"""
        flat, reach = shell._reach(plane, z)
        return shell._tucked(flat[:2], reach, z, deg)

    @staticmethod
    def under(plane):
        return math.degrees(math.asin(-float(plane.n[2])))

    def slab(self, faces):
        return geom.convex((*faces, Plane((0, 0, 1), P.foot_h), Plane((0, 0, -1), 0)))

    def test_reference(self):
        for side in ("left", "right"):
            base, foot = (check.load_manifold(HERE / f"stl/{side}_{part}.stl")[1] for part in ("base", "foot"))
            if side == "right":
                base, foot = base.mirror((1, 0, 0)), foot.mirror((1, 0, 0))
            rep = check.Report()
            seam_checks.inspect(rep, P, side, base.translate((0, 0, P.foot_h)), foot)
            self.assertEqual(rep.failures, [])
            rows = [row for row in rep.lines if "° | " in row]
            self.assertEqual(len(rows), 12)
            self.assertEqual(sum("机まで1枚" in row for row in rows), 5)       # 手前と、八角枠の下の3面

    def test_fold_stays_low_and_printable(self):
        self.assertTrue(1.6 <= P.keel_z <= 2.4)
        self.assertTrue(30 <= P.keel_deg <= 38)

    def test_shelf(self):
        # 嵌合のがたの範囲で黒ベースが動いても棚は出ない。0.30 mmのはみ出しは見つける。
        walls = {tuple(np.round(geom.unit(plane.n[:2]), 6)) for plane in shell.foot_planes(P, self.lay)}
        self.assertEqual(len(walls), 12)
        for flat in sorted(walls):
            step = np.array([*flat, 0.0])
            with self.subTest(flat):
                self.assertNotIn("棚", self.inspect(self.foot.translate(tuple(P.foot_lip_gap * step))))
                self.assertIn("棚", self.inspect(self.foot.translate(tuple(0.30 * step))))

    def test_old_plate(self):
        # 垂直な板を敷いた形（A-5.10.0 までの作り）は、どの項目にも掛かる。
        plate = geom.prism(shell.corner_hull(P, self.lay).project(), 0, P.foot_h)
        errors = self.inspect(plate)
        for word in ("棚", "合わせ目の上の傾き", "足もとの折り返し", "控えが", "面の延長", "机ぎわの引っ込み"):
            self.assertIn(word, errors)

    def test_fold_at_the_seam(self):
        # 奥と外側を合わせ目から16°絞る形（この版の初めの試作）は、合わせ目で面が折れるので不合格にする。
        faces = []
        for plane in shell.foot_planes(P, self.lay):
            if self.under(plane) < P.keel_deg - 1:
                faces.append(plane if self.under(plane) > 1 else self.tilt(plane, P.foot_h, 16.0))
        errors = self.inspect(self.slab(faces))
        self.assertEqual(errors.count("合わせ目の上の傾き"), 7)
        self.assertNotIn("棚", errors)

    def test_fold_missing_or_flat(self):
        planes = shell.foot_planes(P, self.lay)
        straight = self.inspect(self.slab([f for f in planes if self.under(f) < P.keel_deg - 1]))
        self.assertEqual(straight.count("足もとの折り返し"), 7)
        self.assertIn("机ぎわの引っ込み", straight)
        # 50°まで寝かせると支えなしで印刷できない。
        faces = [self.tilt(f, P.keel_z, 50.0) if self.under(f) > P.keel_deg - 1 else f for f in planes]
        self.assertIn("足もとの折り返しが 50.0", self.inspect(self.slab(faces)))

    def test_bump_between_the_measured_heights(self):
        # 上下の傾きと合わせ目の控えが合っていても、途中のふくらみは面の延長との差で見つける。
        x = self.foot.slice(3.4).bounds()[0]
        errors = self.inspect(self.foot + geom.box(x - 0.1, x + 1, -2, 2, 3.4, 4.2))
        self.assertIn("面の延長", errors)
        self.assertNotIn("控えが", errors)

    def test_angle(self):
        # 八角枠の下の1面だけを0.3°起こす。
        ahead = geom.unit(shell.facet_normal(P, self.lay)[:2])
        faces = list(shell.foot_planes(P, self.lay))
        i = max(range(len(faces)), key=lambda k: float(geom.unit(faces[k].n[:2]) @ ahead))
        faces[i] = self.tilt(faces[i], P.foot_h, self.under(faces[i]) - 0.3)
        errors = self.inspect(self.slab(faces))
        self.assertIn("-35.0° の辺：合わせ目の上の傾き", errors)
        self.assertEqual(errors.count("合わせ目の上の傾き"), 1)

    def test_coupon_matches_the_body(self):
        # 単精度の丸めは通し、一辺0.5 mmの欠けは試験片の側でも本体の側でも見つける。
        base = check.load_manifold(HERE / "stl/left_base.stl")[1]
        parts = [check.load_manifold(HERE / f"stl/{name}.stl")[1] for name in seam_fit.NAMES]
        chip = geom.box(104.5, 105.0, 0, 0.5, 3.0, 3.5)
        for body, top, message in ((base, parts[0], ""), (base, parts[0] - chip, "不足"), (base - chip, parts[0], "余分")):
            rep = check.Report()
            seam_fit.inspect(rep, P, body, self.foot, [top, parts[1]])
            self.assertEqual(bool(rep.failures), bool(message), rep.failures)
            self.assertIn(message, "".join(rep.failures))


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
