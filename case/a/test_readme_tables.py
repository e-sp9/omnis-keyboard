"""READMEの手動設定表とサポートの枚数が、3MFを作るコードと配布ファイルに一致するか。"""

import json
import re
import unittest
import zipfile
from pathlib import Path

import build_3mf
from omnis_a import analysis
from omnis_a.params import DEFAULT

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
    def test_both_guides_use_the_tipping_masses(self):
        for side, label in (("left", "左"), ("right", "右")):
            mass, _ = analysis.mass_and_cg(DEFAULT, side)
            for text in (README, (HERE.parents[1] / "README.md").read_text()):
                self.assertIn(f"{label}{mass:.2f} g", text)


class SupportCount(unittest.TestCase):
    def test_count_matches_the_projects(self):
        enabled = set()
        projects = sorted((HERE / "3mf").glob("*.3mf"))
        for path in projects:
            with zipfile.ZipFile(path) as archive:
                settings = json.loads(archive.read("Metadata/project_settings.config"))
            if settings["enable_support"] == "1":
                enabled.add(path.name.split("_")[0])
        self.assertEqual(len(projects), 27)
        self.assertEqual(enabled, {"01a", "01b", "07g"})
        self.assertEqual(re.findall(r"残り(\d+)件はサポートを無効", README), [str(len(projects) - len(enabled))])


if __name__ == "__main__":
    unittest.main()
