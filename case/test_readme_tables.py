"""READMEの手動設定表とサポートの枚数が、3MFを作るコードと配布ファイルに一致するか。"""

import json
import re
import subprocess
import unittest
import zipfile
from collections import Counter
from decimal import Decimal
from io import BytesIO
from pathlib import Path

import trimesh

import build_3mf
import check
import check_release
import keycap_tray as tray
import tray_checks
from omnis_case import analysis, assembly, cap_checks, cap_plates, keycaps, left_corner, manifest
from omnis_case.params import DEFAULT

HERE = Path(__file__).parent
README = (HERE / "README.md").read_text()
OVERVIEW = (HERE.parent / "README.md").read_text()
ROWS = {"背面": "Bezel", "縦リブ横": "Web", "小さい屋根": "Wing"}


def numbers(text):
    return tuple(float(v) for v in re.findall(r"-?\d+(?:\.\d+)?", text.replace("−", "-")))


def manual_table(text):
    """「場所」の表から、部品ごとの {名前: (中心, 寸法)} を読む。寸法が左右で違う行は「左…、右…」と書く。"""
    out = {"left_base": {}, "right_base": {}}
    lines = text.split("| 場所 | 左の中心 | 右の中心 | 寸法 X × Y × Z |\n", 1)[1].splitlines()[1:]
    for line in lines:
        if not line.startswith("|"):
            break
        place, left, right, size = (cell.strip() for cell in line.strip("|").split("|"))
        sizes = re.fullmatch(r"左(.+)、右(.+)", size)
        for part, centre, extent in zip(out, (left, right), sizes.groups() if sizes else (size, size)):
            out[part][ROWS[place]] = (numbers(centre), numbers(extent))
    return out


def code_table():
    return {part: {name: (centre, size) for _, name, centre, size in build_3mf.enforcers(part)}
            for part in ("left_base", "right_base")}


class ManualSupports(unittest.TestCase):
    def differences(self, text):
        written, coded = manual_table(text), code_table()
        self.assertEqual({part: set(rows) for part, rows in written.items()},
                         {part: set(rows) for part, rows in coded.items()})
        return [(part, name) for part, rows in coded.items() for name, boxes in rows.items()
                if any(abs(a - b) > 1e-6 or len(x) != 3
                       for x, y in zip(written[part][name], boxes) for a, b in zip(x, y, strict=True))]

    def test_table_matches_the_code(self):
        self.assertEqual(self.differences(README), [])

    def test_stale_values_are_found(self):
        for old, new, where in (("(−72.1, −13.5, 69)", "(−72, −13.5, 69)", ("right_base", "Wing")),
                                ("右23 × 23 × 10", "右23 × 22 × 10", ("right_base", "Wing")),
                                ("(69, −15.6, 68.9)", "(65, −17, 68)", ("left_base", "Wing"))):
            with self.subTest(new):
                self.assertEqual(README.count(old), 1)
                self.assertEqual(self.differences(README.replace(old, new)), [where])


class ReleaseGuide(unittest.TestCase):
    def check_baseline(self, text):
        stls = {f"{name}.stl" for name in manifest.PARTS}
        projects = {f"{name}.3mf" for name in build_3mf.PLATES}
        self.assertEqual(set(check_release.PILOTS), {f"{name}.stl" for name in keycaps.FILES.values()})
        meshes, plates = check_release.LOCATOR_MESHES.keys(), check_release.LOCATOR_PROJECTS.keys()
        stls -= check_release.KEEPER_MESH.keys() | check_release.CUP_MESH.keys()
        projects -= check_release.CUP_PROJECT.keys()
        self.assertIn(f"支持球カバーの追加前と同じSTL {len(stls)+1}点・3MF {len(projects)+1}枚", text)
        self.assertIn(check_release.BEFORE_KEEPER, text)
        stls -= check_release.POWER_MESH.keys()
        projects -= check_release.POWER_PROJECT.keys()
        power = re.findall(r"電源表示の追加前と同じSTL (\d+)点・3MF (\d+)枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(power, [(str(len(stls)+1), str(len(projects)+1), check_release.BEFORE_POWER)])
        changed = check_release.BARS | {"left_corner_module.stl"}
        revised = {"04a_left_corner_module.3mf", "06_keycaps.3mf"}
        skirts = re.findall(r"裾の変更前と同じSTL (\d+)点・3MF (\d+)枚・フォーム型紙4枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(skirts, [(str(len(stls - changed) + 1), str(len(projects - revised) + 1),
                                    check_release.BEFORE_SKIRTS)])
        logo = re.findall(r"刻印の追加前と同じSTL (\d+)点・3MF (\d+)枚・フォーム型紙4枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(logo, [(str(len(stls - changed)), str(len(projects - revised)), check_release.BEFORE_LOGO)])
        stls -= check_release.LOGO_MESH.keys()
        projects -= check_release.LOGO_PROJECT.keys()
        cup = re.findall(r"カップの変更前と同じSTL (\d+)点・3MF (\d+)枚・フォーム型紙4枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(cup, [(str(len(stls - changed)+1), str(len(projects - revised)+1), check_release.BEFORE_CUP)])
        counts = (str(len(stls - check_release.PILOTS.keys() - meshes)),
                  str(len(projects - check_release.PROJECTS_CHANGED.keys() - plates)))
        bars = re.findall(r"大型キーの変更前と同じSTL (\d+)点・3MF (\d+)枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(bars, [(str(len(stls - check_release.BARS)), str(len(projects) - 1), check_release.BEFORE_BARS)])
        pins = re.findall(r"04aのピンを細くする前と同じSTL (\d+)点・3MF (\d+)枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(pins, [(str(len(stls - check_release.BARS) - 3), str(len(projects - plates)), check_release.BEFORE_CORNER_PINS)])
        lock = re.findall(r"上部固定の変更前と同じSTL (\d+)点・3MF (\d+)枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(lock, [(str(len(stls - check_release.BARS) - 3), str(len(projects - plates)), check_release.BEFORE_LOCK)])
        latest = re.findall(r"位置決め部品の変更前と同じSTL (\d+)点・3MF (\d+)枚[^\n]*?`([0-9a-f]{40})`", text)
        self.assertEqual(latest, [(str(len(stls - meshes - check_release.BARS) + 1), str(len(projects - plates)),
                                   check_release.BEFORE_LOCATORS)])
        rows = re.findall(r"変更のないSTL\s*(\d+)点・3MF\s*(\d+)枚[^\n]*?`([0-9a-f]{8,40})`", text)
        self.assertEqual(len(rows), 1)
        stl, project, sha = rows[0]
        self.assertEqual((stl, project), counts)
        self.assertEqual(sha, check_release.BASE[:len(sha)])
        self.assertEqual(re.findall(r"キーキャップ(\d+)種類のSTLと `([^`]+)` はファイルごと", text),
                         [(str(len(check_release.PILOTS)), name) for name in check_release.PROJECTS_CHANGED])

    def test_baseline(self):
        self.check_baseline(README)

    def test_previous_commit(self):
        with self.assertRaises(AssertionError):
            self.check_baseline(README.replace(check_release.BASE[:8], "05f35748"))

    def test_previous_counts(self):
        for before, after in (("STL 13点", "STL 14点"), ("3MF 4枚", "3MF 5枚"),
                              ("STL 20点", "STL 21点"), ("3MF 5枚", "3MF 6枚"),
                              ("STL 18点", "STL 19点"), ("STL 23点", "STL 24点"),
                              ("STL 30点", "STL 29点"), (check_release.BEFORE_LOGO, check_release.BEFORE_CUP),
                              ("STL 24点", "STL 25点"), ("STL 27点", "STL 28点"),
                              (check_release.BEFORE_SKIRTS, check_release.BEFORE_POWER),
                              (check_release.BEFORE_LOCK, check_release.BASE)):
            with self.subTest(before=before), self.assertRaises(AssertionError):
                self.check_baseline(README.replace(before, after))

    def test_wrong_individual_checks(self):
        for before, after in (("6種類のSTL", "5種類のSTL"), ("06_keycaps.3mf", "05_other.3mf")):
            with self.subTest(before=before), self.assertRaises(AssertionError):
                self.check_baseline(README.replace(before, after))


class VerticalLoad(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Use the same installed STL corners and three-decimal result as check.py.
        stl = HERE / "stl"
        _, p, files = manifest.load_intact_set(stl, None, None)
        caps = {name: check.load_manifold(stl / files[name])[1] for name in keycaps.FILES.values()}
        report = check.Report()
        cap_checks.all_edges(report, p, stl, files, check.load_manifold, caps)
        if report.failures:
            raise AssertionError(report.failures)
        cls.loads, = re.findall(r"転倒開始は左(\d+)キーで最小 ([\d.]+) N、マクロで ([\d.]+) N", "\n".join(report.lines))

    def check_loads(self, text):
        self.assertEqual(re.findall(r"転倒開始力の計算値は左(\d+)キーで最小([\d.]+) N、マクロキーで([\d.]+) N", text),
                         [self.loads])

    def test_vertical_loads(self):
        self.check_loads(README)

    def test_previous_loads(self):
        for actual, old in zip(self.loads[1:], ("7.88", "11.55"), strict=True):
            with self.subTest(old=old), self.assertRaises(AssertionError):
                self.check_loads(README.replace(actual + " N", old + " N"))


class EstimatedMass(unittest.TestCase):
    def check_specs(self, text):
        depth = keycaps.BOWL["c1"]
        radius = keycaps.span("c1")[0] ** 2 / (2 * depth * keycaps.EXPONENT)
        self.assertEqual(re.findall(r"皿の深さは([\d.]+) mm、中央の曲率半径は([\d.]+) mm", text),
                         [(f"{depth:.2f}", f"{radius:.2f}")])
        self.assertNotRegex(text, r"(?<![\d.])0\.76\s*mm(?![A-Za-z])", msg="旧型の皿の深さ")
        keys = sum(len(assembly.layout(DEFAULT, side).keys) for side in assembly.SIDES) + len(left_corner.keys(DEFAULT))
        self.assertEqual(re.findall(r"マクロキーを含む(\d+)キー", text), [str(keys)])
        self.assertEqual(set(re.findall(r"(?:合計|全|## )(\d+)キー", text)), {str(keys)})
        self.assertEqual(re.findall(r"全(\d+)種類の必要数", text), [str(len(manifest.PARTS))])
        rows = [line.split("|") for line in text.splitlines() if ".3mf](" in line and line.startswith("| [")]
        storage = [row for row in rows if row[1].strip().startswith(f"[{tray.PROJECT}.3mf]")]
        self.assertEqual(len(storage), 1)
        rows.remove(storage[0])
        self.assertEqual([row[1].split("]")[0].strip("[ ") for row in rows],
                         [f"{name}.3mf" for name in build_3mf.PLATES])
        seconds = sum(sum(int(t) * scale for t, scale in zip(row[-3].split(":"), (3600, 60, 1), strict=True))
                      for row in rows)
        weight = sum(Decimal(row[-2].strip()) for row in rows)
        hours, rest = divmod(seconds, 3600)
        duration = f"{hours:02}:{rest // 60:02}:{rest % 60:02}"
        self.assertEqual([line for line in text.splitlines() if line.startswith("| **合計**")],
                         [f"| **合計** | **{len(rows)}枚** | | **{duration}** | **{weight:.2f}** |"])
        return seconds, weight

    def test_both_guides(self):
        self.assertEqual(self.check_specs(README), self.check_specs(OVERVIEW))
        for text in (README, OVERVIEW):
            self.assertIn(f"キーキャップ{len(keycaps.FILES)}種類{len(list(cap_plates.seats('06_keycaps')))}個", text)

    def test_old_dish(self):
        for text in (README, OVERVIEW):
            with self.assertRaises(AssertionError):
                self.check_specs(text.replace("1.18 mm", "0.76 mm"))

    def test_stale_specs(self):
        for old, new in (("15.30 mm", "16.30 mm"), ("40キー", "39キー"), ("全31種類", "全28種類"),
                         ("26:35:49", "25:33:02"), ("455.26", "449.58")):
            for text in (README, OVERVIEW):
                with self.subTest(old=old), self.assertRaises(AssertionError):
                    self.check_specs(text.replace(old, new))

    def test_keeper_quantities(self):
        for text in (README, OVERVIEW):
            self.assertIn("公開STLは32点", text)
            self.assertRegex(text, r"(?m)^\| \[.right_ball_keeper\.stl.\]\((?:case/)?stl/right_ball_keeper\.stl\) \| 3 \|")
            self.assertIn("53°", text)
        self.assertNotIn("#セラミック球を圧入する", README)
        self.assertIn("カップ1個と支持球カバー3個", README)

    def test_keycap_plate_and_set_totals(self):
        seconds, weight = self.check_specs(README)
        hours, rest = divmod(seconds, 3600)
        self.assertIn(f"約{hours}時間{round(rest / 60)}分、材料は約{round(weight)} g", README)
        counts = Counter(keycaps.FILES[k] for k, _, _ in cap_plates.seats("06_keycaps"))
        self.assertEqual(counts.total(), 40)
        for name, quantity in counts.items():
            self.assertIn(f"| [`{name}.stl`](stl/{name}.stl) | {quantity} |", README)
        self.assertIn(f"初層も2層目以降も{cap_plates.BED_TEMP} °C", README)

    def test_both_guides_use_the_tipping_masses(self):
        # The assembly instructions and overview describe the previous cap set.
        # Derive their masses from the released STLs, keeping the same case and hardware.
        volumes = {}
        for name, stem in keycaps.FILES.items():
            data = subprocess.check_output(
                ["git", "show", f"{check_release.BASE}:case/stl/{stem}.stl"], cwd=HERE)
            volumes[name] = trimesh.load(BytesIO(data), file_type="stl").volume
        with zipfile.ZipFile(HERE / "3mf/06_keycaps.3mf") as archive:
            settings = json.loads(archive.read(build_3mf.SETTINGS))
        self.assertAlmostEqual(analysis.CAP_PLA, float(settings["filament_density"][0]) / 1000)
        caps = README.split("## キーキャップの印刷と支えの外し方", 1)[1].split("\n## ", 1)[0]
        instructions = README.split("## 組み立てる", 1)[1].split("\n## ", 1)[0]
        for side, label in (("left", "左"), ("right", "右")):
            mass, _ = analysis.mass_and_cg(DEFAULT, side)
            half = assembly.half(DEFAULT, side, knurl=False)
            keys = list(assembly.layout(DEFAULT, side).keys)
            if side == "left":
                keys.extend(left_corner.keys(DEFAULT))
            current = sum(analysis.centroid(half[group])[1] for group in ("caps", "voice_cap", "click_caps")
                          if group in half)
            previous = sum(volumes[keycaps.kind(key)] for key in keys)
            old = mass - current * analysis.CAP_PLA + previous * analysis.PLA
            self.assertIn(f"{label}{mass:.2f} g", caps)
            # Compare the two displayed weights at the precision used in the guide.
            self.assertIn(f"{label}は{round(mass, 2) - round(old, 2):.2f} g", caps)
            for text in (instructions, OVERVIEW):
                self.assertIn(f"{label}{old:.2f} g", text, msg=f"{label} 旧型の質量")


class StorageGuide(unittest.TestCase):
    def test_accessory_is_separate(self):
        for text, prefix in ((README, ""), (OVERVIEW, "case/")):
            name = f"{tray.PROJECT}.3mf"
            self.assertEqual(text.count(f"[{name}]({prefix}3mf/{name})"), 1)
            self.assertIn(f"]({prefix}preview/{tray.PART}.jpg)", text)
            self.assertIn("111.0 × 129.2 mm", text)
            self.assertIn("python build_3mf.py --keycap-tray-fit", text)
            self.assertIn("CLICK 1", text)
            self.assertIn("CLICK 2", text)
            self.assertIn("真上へ", text)
            self.assertIn("**26:35:49** | **455.26**", text)
            self.assertIn(f"下線付きの{tray.WIDTH:.2f} mm", text)
        self.assertIn("、".join(f"{w:.2f}" for w in tray.STEPS), README)
        stress, base = tray_checks.bending()
        self.assertIn(f"十字の根元は{stress:.2f} MPa、台座の根元は{base:.2f} MPa", README)


class SupportCount(unittest.TestCase):
    def test_count_matches_the_projects(self):
        enabled = set()
        projects = sorted((HERE / "3mf").glob("*.3mf"))
        for path in projects:
            with zipfile.ZipFile(path) as archive:
                settings = json.loads(archive.read("Metadata/project_settings.config"))
            if settings["enable_support"] == "1":
                enabled.add(path.name.split("_")[0])
        self.assertEqual({p.stem for p in projects}, (build_3mf.PLATES | build_3mf.ACCESSORIES).keys())
        self.assertEqual(len(build_3mf.PLATES), 12)
        self.assertEqual(enabled, {"01a", "01b"})
        self.assertEqual(re.findall(r"残り(\d+)件はサポートを無効", README), [str(len(build_3mf.PLATES) - len(enabled))])


if __name__ == "__main__":
    unittest.main()
