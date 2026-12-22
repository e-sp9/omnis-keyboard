"""合わせ目の検査が、棚・傾きのずれ・足もとの折り返し・控えの不足を見つけるか。配布STLはメモリ上でだけ変更する。"""

import math
import unittest
from pathlib import Path
from unittest import mock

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
            self.assertEqual(sum("机まで1枚" in row for row in rows), 5)       # 手前の2面と、八角枠の下の3面
            self.assertEqual(sum("稜線に収束" in row for row in rows), 1)
            self.assertEqual(sum("37.0°（" in row for row in rows), 6)

    def test_hem_by_triangle_normals(self):
        # 検査のたどり方に頼らず、底から2.0 mmまでの三角形の法線だけで面を数える。
        for side in ("left", "right"):
            solid = check.load_manifold(HERE / f"stl/{side}_foot.stl")[1]
            mesh = (solid.mirror((1, 0, 0)) if side == "right" else solid).to_mesh()
            tri = np.asarray(mesh.vert_properties, dtype=float)[np.asarray(mesh.tri_verts)]
            cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            size = np.linalg.norm(cross, axis=1)
            lean = np.degrees(np.arcsin(-cross[:, 2] / np.maximum(size, 1e-12)))
            yaw = np.degrees(np.arctan2(cross[:, 1], cross[:, 0])) % 360
            low = (tri[:, :, 2].max(axis=1) < P.keel_z + 1e-3) & (size > 1e-4)
            area = {}
            for i in np.flatnonzero(low & (abs(lean - P.keel_deg) < 0.05)):
                area[round(yaw[i], 1)] = area.get(round(yaw[i], 1), 0) + size[i] / 2
            self.assertEqual(sorted(area), [16.1, 42.0, 90.0, 118.6, 149.2, 180.0], side)
            self.assertGreater(min(area.values()), 5.0)
            # 小指側の手前の角（−134.8°）は、折り目のすぐ上の1点で終わる。
            corner = tri[(size > 1e-4) & (abs(yaw - 225.158) < 0.05) & (tri[:, :, 2].max(axis=1) < P.foot_h + 1e-3)]
            points = np.unique(corner.reshape(-1, 3), axis=0)
            self.assertAlmostEqual(points[:, 2].min(), 2.0283, places=3)
            self.assertEqual(np.count_nonzero(points[:, 2] < points[:, 2].min() + 1e-3), 1)

    def test_seam_is_measured_at_the_parting_height(self):
        rows, whole = seam_checks.measure(self.base, self.foot, P)
        self.assertEqual(f"{whole['slope']:.1f}", "29.6")
        self.assertLess(whole["step"], seam_checks.SHELF)
        for row in rows:
            self.assertAlmostEqual(row["reveal"], P.seam_reveal, places=3)

    def test_ridge_is_not_a_fold(self):
        # 小指側の手前の角は、異なる高さの最外点を結ぶと37°に見えるが、面はない。
        rows, whole = seam_checks.measure(self.base, self.foot, P)
        corner, = (row for row in rows if abs(row["yaw"] + 134.842) < 0.01)
        flat = np.array([math.cos(math.radians(corner["yaw"])), math.sin(math.radians(corner["yaw"]))])
        reach = [max((loop @ flat).max() for loop in geom.polygons(self.foot.slice(z))) for z in (0.01, P.keel_z - 0.1)]
        self.assertAlmostEqual(math.degrees(math.atan2(reach[1] - reach[0], P.keel_z - 0.11)), P.keel_deg, delta=0.1)
        self.assertEqual((corner["kind"], corner["fold"]), ("ridge", None))
        self.assertAlmostEqual(corner["ridge"], P.keel_z, places=3)
        self.assertEqual(len(whole["folds"]), 6)
        self.assertEqual(len(shell.foot_planes(P, self.lay)), 18)

    def test_seventh_fold_is_reported(self):
        # 角に折り返しの面ができるほど隣の面を外へ出すと、稜線に収束する今の形と違うことを知らせる。
        faces = list(shell.foot_planes(P, self.lay))
        yaw = [math.degrees(math.atan2(f.n[1], f.n[0])) for f in faces]
        i = next(k for k, y in enumerate(yaw) if abs(y + 134.842) < 0.01)
        faces[i] = faces[i].shifted(-0.5)
        reach = shell._reach(faces[i], P.keel_z)
        faces.append(shell._tucked(reach[0][:2], reach[1], P.keel_z, P.keel_deg))
        errors = self.inspect(self.slab(faces))
        self.assertIn("折り返し 7、稜線に収束 0", errors)

    def test_lost_fold(self):
        # 折り返しを1面だけ外す。広い面は机まで下りたまま、狭い面は折り目より下で1点に狭まる。
        for yaw, message in ((180.0, "180.0° の辺：足もとの折り返しが 0.00°"), (149.191, "149.2° の辺：高さ 1.151 mm で1点に狭まり")):
            flat = np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw))])
            faces = [f for f in shell.foot_planes(P, self.lay)
                     if self.under(f) < P.keel_deg - 1 or float(geom.unit(f.n[:2]) @ flat) < 0.999]
            errors = self.inspect(self.slab(faces))
            with self.subTest(yaw):
                self.assertIn("折り返し 5", errors)
                self.assertIn(message, errors)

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
        # 小指側の手前の角は、折り返しがなくても机より上で1点に狭まる。残る6面を不合格にする。
        self.assertEqual(straight.count("足もとの折り返しが 0.00°"), 6)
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

    def coupon(self, base=None, top=None, low=None):
        if not hasattr(Seam, "parts"):
            Seam.parts = [check.load_manifold(HERE / f"stl/{name}.stl")[1] for name in seam_fit.NAMES]
            Seam.body = check.load_manifold(HERE / "stl/left_base.stl")[1]
        rep = check.Report()
        seam_fit.inspect(rep, P, base or self.body, self.foot, [top or self.parts[0], low or self.parts[1]])
        return "\n".join(rep.failures)

    def test_coupon_matches_the_body(self):
        # 単精度の丸めは通し、一辺0.5 mmの欠けは試験片の側でも本体の側でも見つける。
        self.assertEqual(self.coupon(), "")
        chip = geom.box(104.5, 105.0, 0, 0.5, 3.0, 3.5)
        self.assertIn("seam_base_fit_test が期待形状と違う", self.coupon(top=self.parts[0] - chip))
        self.assertIn("seam_base_fit_test が期待形状と違う", self.coupon(base=self.body - chip))
        self.assertIn("seam_foot_fit_test が期待形状と違う", self.coupon(low=self.parts[1] - geom.box(90, 90.5, 0, 0.5, 3, 3.5)))

    def test_coupon_beam_is_complete(self):
        # 梁がつながったまま欠けても、余分な肉が付いても不合格にする。
        self.coupon()
        x = seam_fit.CUT
        for name, cut, volume in (("切り口側の0.5 mm角", geom.box(x - 1, x + 0.5, 0, 0.5, 3.0, 3.5), 0.125),
                                  ("中央40 mmの上3 mm", geom.box(x - 1, x + 3, -20, 20, 1.0, 5.0), 240.0)):
            with self.subTest(name):
                worn = self.parts[0] - cut
                self.assertAlmostEqual(self.parts[0].volume() - worn.volume(), volume, delta=0.01)
                self.assertEqual(len(worn.decompose()), 1)
                errors = self.coupon(top=worn)
                self.assertIn(f"不足 {volume:.4f}"[:-2], errors)
                self.assertNotIn("ひとつながりでない", errors)
        self.assertIn("余分 0.125", self.coupon(top=self.parts[0] + geom.box(x - 0.5, x + 0.1, 0, 0.5, 3.0, 3.5)))

    def test_coupon_prop(self):
        # 本番の3個だけでは重心が支持辺の外へ出る。4個目のくぼみで、重心も底ネジも切り口側の辺から離れる。
        self.coupon()
        placed = [self.parts[0].translate((0, 0, P.foot_h)), self.parts[1]]
        centres = seam_fit.pads(P)
        self.assertEqual(len(centres), 4)
        self.assertLess(seam_fit.balance(centres[:3], placed)[1], -0.7)
        self.assertGreater(seam_fit.balance(centres, placed)[1], 7.0)
        self.assertEqual(self.parts[1].bounding_box()[2], 0.0)                     # 底は平らなまま
        filled = self.parts[1] + seam_fit.pocket(P).trim_by_plane((0, 0, 1), 0)
        self.assertIn("余分", self.coupon(low=filled))
        for prop, message in (((92.0, 14.0), "重心が支持辺から"), ((88.5, 14.0), "底ネジが切り口側の支持辺から"),
                              ((82.1, 20.0), "壁厚が"), ((81.0, 14.0), "切り口まで")):
            with self.subTest(prop), mock.patch.object(seam_fit, "PROP", prop):
                self.assertIn(message, self.coupon())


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
