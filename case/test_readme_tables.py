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
import check_release
from omnis_case import analysis, assembly, cap_plates, keycaps, left_corner
from omnis_case.params import DEFAULT

HERE = Path(__file__).parent
README = (HERE / "README.md").read_text()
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


class EstimatedMass(unittest.TestCase):
    def test_keycap_plate_and_set_totals(self):
        rows = [line.split("|") for line in README.splitlines() if ".3mf](" in line and line.startswith("| [")]
        self.assertEqual(len(rows), 12)
        seconds = sum(sum(int(t) * scale for t, scale in zip(row[-3].split(":"), (3600, 60, 1), strict=True))
                      for row in rows)
        weight = sum(Decimal(row[-2].strip()) for row in rows)
        hours, rest = divmod(seconds, 3600)
        self.assertIn(f"**{hours:02}:{rest // 60:02}:{rest % 60:02}** | **{weight:.2f}**", README)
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
        overview = (HERE.parent / "README.md").read_text()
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
            for text in (instructions, overview):
                self.assertIn(f"{label}{old:.2f} g", text, msg=f"{label} 旧型の質量")


class SupportCount(unittest.TestCase):
    def test_count_matches_the_projects(self):
        enabled = set()
        projects = sorted((HERE / "3mf").glob("*.3mf"))
        for path in projects:
            with zipfile.ZipFile(path) as archive:
                settings = json.loads(archive.read("Metadata/project_settings.config"))
            if settings["enable_support"] == "1":
                enabled.add(path.name.split("_")[0])
        self.assertEqual(len(projects), 12)
        self.assertEqual(enabled, {"01a", "01b"})
        self.assertEqual(re.findall(r"残り(\d+)件はサポートを無効", README), [str(len(projects) - len(enabled))])


if __name__ == "__main__":
    unittest.main()
