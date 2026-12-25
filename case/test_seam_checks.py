"""合わせ目の検査が、棚・傾きのずれ・足もとの折り返し・控えの不足を見つけるか。配布STLは書き換えず、変更した形はメモリ上か使い捨ての置き場に作る。"""

import math
import re
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

import check
from build import write_stl
from omnis_case import assembly, geom, seam_checks, seam_fit, shell, workdir
from omnis_case.geom import Plane
from omnis_case.params import DEFAULT as P

HERE = Path(__file__).parent


class Seam(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.lay = assembly.layout(P, "left")
        cls.base = check.load_manifold(HERE / "stl/left_base.stl")[1].translate((0, 0, P.foot_h))
        cls.foot = check.load_manifold(HERE / "stl/left_foot.stl")[1]

    def inspect(self, foot, base=None, side="left"):
        rep = check.Report()
        seam_checks.inspect(rep, P, side, self.base if base is None else base, foot)
        return "\n".join(rep.failures)

    @staticmethod
    def desk(side):
        """配布STLのアッパーケースとボトムベースを、鏡映を戻した机座標で返す。"""
        base, foot = (check.load_manifold(HERE / f"stl/{side}_{part}.stl")[1] for part in ("base", "foot"))
        if side == "right":
            base, foot = base.mirror((1, 0, 0)), foot.mirror((1, 0, 0))
        return base.translate((0, 0, P.foot_h)), foot

    @staticmethod
    def lengths(runs):
        return sorted(b - a for a, b in runs)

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
            base, foot = self.desk(side)
            rep = check.Report()
            seam_checks.inspect(rep, P, side, base, foot)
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
            self.assertEqual(sorted(area), [16.1, 42.0, 90.0, 115.6, 147.7, 180.0], side)
            self.assertGreater(min(area.values()), 5.0)
            # 小指側の手前の角（−134.8°）は、折り目のすぐ上の1点で終わる。
            corner = tri[(size > 1e-4) & (abs(yaw - 225.158) < 0.05) & (tri[:, :, 2].max(axis=1) < P.foot_h + 1e-3)]
            points = np.unique(corner.reshape(-1, 3), axis=0)
            self.assertAlmostEqual(points[:, 2].min(), 2.0283, places=3)
            self.assertEqual(np.count_nonzero(points[:, 2] < points[:, 2].min() + 1e-3), 1)

    def test_seam_is_measured_at_the_parting_height(self):
        rows, whole = seam_checks.measure(self.base, self.foot, P)
        self.assertEqual(f"{whole['slope']:.1f}", "29.9")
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
        np.testing.assert_allclose(corner["lines"]["ridge"].runs, [(0.0, 2.0283)], atol=0.001)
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
        for yaw, message in ((180.0, "180.0° の辺：足もとの折り返しが 0.00°"), (147.714, "147.7° の辺：高さ 1.130 mm で1点に狭まる")):
            flat = np.array([math.cos(math.radians(yaw)), math.sin(math.radians(yaw))])
            faces = [f for f in shell.foot_planes(P, self.lay)
                     if self.under(f) < P.keel_deg - 1 or float(geom.unit(f.n[:2]) @ flat) < 0.999]
            errors = self.inspect(self.slab(faces))
            with self.subTest(yaw):
                self.assertIn("折り返し 5", errors)
                self.assertIn(message, errors)

    def reload(self, solid):
        """STLに書いて読み直した、閉じた一体の立体。"""
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=workdir.scratch()) as folder:
            path = Path(folder) / "foot.stl"
            write_stl(solid, path)
            raw, back = check.load_manifold(path)
        self.assertTrue(raw.is_volume)
        self.assertEqual(len(back.decompose()), 1)
        return raw, back

    def hem_row(self, foot, yaw):
        rows, whole = seam_checks.measure(self.base, foot, P)
        self.assertEqual(len(whole["folds"]), 6)                 # 折り返しの面は、どの試料にも6面とも残る
        return next(r for r in rows if seam_checks.turn(r["yaw"], yaw) < 0.1)

    @staticmethod
    def adjacent(raw):
        """小指側の−6°の面と37°の面が共有する辺の長さ。検査を使わず、trimeshの隣接関係から求める。"""
        lean = np.degrees(np.arcsin(-raw.face_normals[:, 2]))
        west = (raw.face_normals[:, 0] < 0) & (abs(raw.face_normals[:, 1]) < 1e-4)
        upper, lower = (west & (abs(lean - deg) < 0.01) for deg in (-6.0, P.keel_deg))
        pairs = raw.face_adjacency
        ends = raw.vertices[raw.face_adjacency_edges[upper[pairs].any(axis=1) & lower[pairs].any(axis=1)]]
        return sorted(np.linalg.norm(ends[:, 0] - ends[:, 1], axis=1))

    def test_fold_edge_is_shared(self):
        # 配布STLの折り目は、両端の頂点の間を1本の辺で結ぶ。
        for side in ("left", "right"):
            rows, _ = seam_checks.measure(*self.desk(side), P, side)
            found = {round(r["yaw"] % 360, 1): r for r in rows if r["kind"] == "fold"}
            for yaw, length in {16.1: 4.032, 42.0: 11.656, 90.0: 75.790, 115.6: 21.098, 147.7: 2.633, 180.0: 72.026}.items():
                row = found.pop(yaw)
                for key in ("fold", "upper", "lower"):
                    line = row["lines"][key]
                    for runs in (line.runs, [line.ends], line.ideal):
                        np.testing.assert_allclose(self.lengths(runs), [length], atol=0.001, err_msg=f"{side} {yaw} {key}")
            self.assertEqual(found, {})

    def test_fold_touching_only_at_its_ends(self):
        # 小指側の折り目を約0.10 mm内側まで削る。面も両端の頂点も残るが、上下の面が共有する辺はほとんど残らない。
        ends = (-38.67665100097656, 33.34957504272461)
        taper = [(-1.5, ends[0]), (-1.111250638961792, ends[0]), (-1.01, -38.5),
                 (-1.01, 33.23), (-1.111249327659607, ends[1]), (-1.5, ends[1])]
        for name, cut, left in (
                ("両端の短い辺だけ", geom.box(-1.5, -1.01, -38.5, 33.23, -1, 2.2), (0.120, 0.177)),
                ("両端の頂点だけ", geom.prism(geom.section(taper), -1, 2.2), ()),
                ("中央の0.5 mmだけ欠けた辺", geom.box(-1.5, -1.01, -0.25, 0.25, -1, 2.2), (33.100, 38.427))):
            with self.subTest(name):
                raw, foot = self.reload(self.foot - cut)
                shared = self.adjacent(raw)
                self.assertEqual(len(shared), len(left))
                np.testing.assert_allclose(shared, left, atol=0.001)
                line = self.hem_row(foot, 180.0)["lines"]["fold"]
                np.testing.assert_allclose(self.lengths([line.ends]), [72.026], atol=0.001)
                np.testing.assert_allclose(self.lengths(line.runs), left, atol=0.001)
                self.assertIn("180.0° の辺：折り目で上下の面が続けて共有する辺が、隣の面から求めた区間と合わない", self.inspect(foot))

    def test_fold_cut_from_one_end(self):
        # 奥の折り目を片端から削る。残った頂点の両端も同じだけ縮むので、隣の面から求めた区間と比べる。
        whole, left = 75.790, 1.608
        for name, z, upper, lower, span in (("上の面だけ", (2.0, 2.5), left, whole, whole),
                                            ("下の面だけ", (1.5, 2.0), whole, left, whole),
                                            ("両方の面", (1.5, 2.5), left, left, left)):
            with self.subTest(name):
                foot = self.reload(self.foot - geom.box(18.0, 93.5, 43.75, 45, *z))[1]
                lines = self.hem_row(foot, 90.0)["lines"]
                for runs, value in ((lines["upper"].runs, upper), (lines["lower"].runs, lower), (lines["fold"].runs, left),
                                    ([lines["fold"].ends], span), (lines["fold"].ideal, whole)):
                    np.testing.assert_allclose(self.lengths(runs), [value], atol=0.001)
                self.assertIn("90.0° の辺：折り目で上下の面が続けて共有する辺が、隣の面から", self.inspect(foot))

    @staticmethod
    def chip(face, z, end, low, high):
        """面の高さ z の片端を、面に沿って0.5 mm、面から0.3 mm内側まで、高さ low から high の範囲で削る直方体。"""
        levels = face.points[:, 2].min(), face.points[:, 2].max()
        at = np.interp(z, levels, [end * (end * (face.corners(level)[1] @ face.along)).max() for level in levels])
        a, b = sorted((at - 0.5 * end, at + 0.3 * end))
        out = np.array([*geom.unit(face.n[:2]), 0.0])
        frame = np.column_stack([face.along, out, [0, 0, 1], out * face.reach(z, out[:2])])
        return geom.box(a, b, -0.3, 0.6, low, high).transform(frame)

    def test_edges_cut_from_one_end(self):
        # 折り目以外の辺も、どちらの端から欠けても見つける。端の頂点ごと削るので、残った頂点の両端の距離も一緒に縮む。
        rows, _ = seam_checks.measure(self.base, self.foot, P)
        for row in rows:
            cases = [("base", row["face"], P.foot_h, (5.5, 6.1), "合わせ目の高さでアッパーケースの辺が"),
                     ("foot", row["under"], P.foot_h, (5.1, 5.7), "合わせ目の高さでボトムベースの辺が")]
            if row["kind"] != "ridge":
                cases.append(("foot", row["fold"] or row["under"], 0.0, (-1.0, 0.3), "机ぎわで続く辺が"))
            for part, face, z, heights, message in cases:
                for end in (-1, 1):
                    with self.subTest(yaw=round(row["yaw"], 1), message=message, end=end):
                        worn = self.reload(getattr(self, part) - self.chip(face, z, end, *heights))[1]
                        errors = self.inspect(self.foot, worn) if part == "base" else self.inspect(worn)
                        self.assertRegex(errors, rf" {row['yaw']:.1f}° の辺：[^\n]*{message}")

    def test_window_edge_in_the_upper_case(self):
        # 奥のアッパーケースの下端は背面の窓で2本に分かれる。窓の外を欠いても、窓をふさいでも見つける。
        back = self.base.bounding_box()[4]
        for name, base in (("窓の外を0.5 mm欠く", self.base - geom.box(30, 30.5, 44, 46, 5.5, 6.1)),
                           ("窓を半分ふさぐ", self.base + geom.box(41, 60, 44, back, P.foot_h, 6.1))):      # 窓は x = 41.22〜70.88
            with self.subTest(name):
                self.assertIn("90.0° の辺：合わせ目の高さでアッパーケースの辺が", self.inspect(self.foot, self.reload(base)[1]))

    def test_window_offsets_do_not_cancel(self):
        # 窓の外を欠いた分だけ窓を狭めた形と、窓の幅を保って横へずらした形は、辺の長さの合計が設計値と同じになる。
        def cut(solid, x):
            return solid - geom.box(x - 0.15, x + 0.15, 44, 46, 5.5, 6.1)

        def fill(solid, x):
            return solid + geom.box(x - 0.15, x + 0.15, 44.7, solid.bounding_box()[4], P.foot_h, 6.1)

        for side, low, high in (("left", 41.22, 70.88), ("right", 29.12, 58.78)):      # 窓の両端のX座標
            base, foot = self.desk(side)
            for name, steps, count in (("窓の外を欠いて窓を狭める", ((cut, 25.0), (fill, low), (fill, high)), 3),
                                       ("窓を +X へずらす", ((cut, high), (fill, low)), 2),
                                       ("窓を −X へずらす", ((cut, low), (fill, high)), 2)):
                with self.subTest(name, side=side):
                    worn = base
                    for change, x in steps:       # 1か所ずつ読み直す。まとめて変えると、STLの丸めで右手の形が閉じない。
                        worn = self.reload(change(worn, x))[1]
                    rows, _ = seam_checks.measure(worn, foot, P, side)
                    line = next(r for r in rows if seam_checks.turn(r["yaw"], 90.0) < 0.1)["lines"]["case"]
                    self.assertEqual(len(line.runs), count)
                    self.assertAlmostEqual(sum(self.lengths(line.runs)), sum(self.lengths(line.ideal)), delta=0.001)
                    np.testing.assert_allclose(line.ends, (line.ideal[0][0], line.ideal[-1][1]), atol=0.001)
                    self.assertIn(" 90.0° の辺：合わせ目の高さでアッパーケースの辺が", self.inspect(foot, worn, side))

    def test_window_side(self):
        # 窓の設計位置は左右で違う。取り違えると、配布STLでも合わない。
        for side, other in (("left", "right"), ("right", "left")):
            base, foot = self.desk(side)
            self.assertEqual(self.inspect(foot, base, side), "")
            self.assertIn(" 90.0° の辺：合わせ目の高さでアッパーケースの辺が", self.inspect(foot, base, other))

    def test_line_matches_each_end(self):
        # 区間の本数、始点、終点のどれか1つでも違えば、長さの合計が同じでも不合格にする。
        one, two = [(0.0, 10.0)], [(0.0, 4.0), (6.0, 10.0)]
        ends = (0.0, 10.0)
        for runs, at, ideal, fits in ((one, ends, one, True), (two, ends, two, True),
                                      ([(0.0009, 10.0009)], (0.0009, 10.0009), one, True),
                                      ([(0.0011, 10.0011)], (0.0011, 10.0011), one, False),       # 横へずれる
                                      ([(0.0, 5.0), (5.1, 10.0)], ends, one, False),               # 途中で切れる
                                      ([(0.0, 4.1), (6.1, 10.0)], ends, two, False),               # 切れ目がずれる
                                      ([(0.0, 1.5), (1.6, 4.05), (5.95, 10.0)], ends, two, False),  # 切れ目が増える
                                      (one, (0.0, 10.1), one, False),                              # 外に頂点が残る
                                      ([], (math.nan, math.nan), one, False), ([], (math.nan, math.nan), [], False)):
            with self.subTest(runs=runs, ends=at):
                self.assertIs(seam_checks.Line(runs, at, ideal).fits, fits)

    def test_ridges_between_the_faces(self):
        # 上下の辺に触れない高さで面どうしの稜線を欠いても、面の面積で見つける。
        rows, _ = seam_checks.measure(self.base, self.foot, P)
        for row in rows:
            cases = [("合わせ目から下の面", row["under"], 3.5, (3.35, 3.65))]
            if row["kind"] == "fold":
                cases.append(("折り返しの面", row["fold"], 1.0, (0.85, 1.15)))
            for name, face, z, heights in cases:
                for end in (-1, 1):
                    with self.subTest(yaw=round(row["yaw"], 1), name=name, end=end):
                        errors = self.inspect(self.reload(self.foot - self.chip(face, z, end, *heights))[1])
                        self.assertIn(f" {row['yaw']:.1f}° の辺：{name}の面積が", errors)

    def test_broken_edge_at_the_desk(self):
        # 机ぎわの辺を0.5 mmだけ欠く。折り返しの下端でも、机まで1枚で続く面の下端でも見つける。
        for yaw in (180.0, 0.1):
            row = self.hem_row(self.foot, yaw)
            low = (row["fold"] or row["under"]).corners(0.0)[1]
            x, y = low[:, 0].mean(), low[:, 1].mean()
            foot = self.reload(self.foot - geom.box(x - 0.1, x + 0.1, y - 0.25, y + 0.25, -1, 0.1))[1]
            with self.subTest(yaw):
                self.assertRegex(self.inspect(foot), rf"{yaw}° の辺：.*机ぎわで続く辺が")

    def test_fold_stays_low_and_printable(self):
        self.assertTrue(1.6 <= P.keel_z <= 2.4)
        self.assertTrue(30 <= P.keel_deg <= 38)

    def test_shelf(self):
        # 嵌合のがたの範囲でボトムベースが動いても棚は出ない。0.30 mmのはみ出しは見つける。
        walls = {tuple(np.round(geom.unit(plane.n[:2]), 6)) for plane in shell.foot_planes(P, self.lay)}
        self.assertEqual(len(walls), 12)
        for flat in sorted(walls):
            step = np.array([*flat, 0.0])
            with self.subTest(flat):
                self.assertNotIn("棚", self.inspect(self.foot.translate(tuple(P.foot_lip_gap * step))))
                self.assertIn("棚", self.inspect(self.foot.translate(tuple(0.30 * step))))

    def test_old_plate(self):
        # 垂直な板を敷いた形は、どの項目にも掛かる。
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
            Seam.parts = seam_fit.samples(P)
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
                # Compare the reported volume numerically across rounding boundaries.
                missing = re.search(r"不足 ([0-9.]+) mm³", errors)
                self.assertIsNotNone(missing, errors)
                self.assertAlmostEqual(float(missing[1]), self.parts[0].volume() - worn.volume(), delta=.001)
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
