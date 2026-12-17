"""Regressions and negative controls for this comparison, including failed requirements."""

import json
import unittest
import zipfile
from hashlib import sha256
from pathlib import Path

import numpy as np

from build import write_stl

from .contact import profile, spring
from .model import STOP, assembly
from .produce import OUT, models

ROOT = Path(__file__).parent


def record(k):
    return json.loads((ROOT / "data" / f"{k}.json").read_text())


class RockingCover(unittest.TestCase):
    def test_geometry(self):
        data = record("build")
        stamp = sha256(
            "".join(data[n]["sha256"] for n in sorted(data)).encode()
        ).hexdigest()[:12]
        for n, body in models():
            path = OUT / "verify" / (n + ".stl")
            geo = write_stl(body, path)
            self.assertEqual(geo.body_count, {"coupon": 2, "roundtrip": 3}.get(n, 1))
            self.assertEqual(data[n]["sha256"], sha256(path.read_bytes()).hexdigest())
            self.assertEqual(path.read_bytes(), (ROOT / "stl" / path.name).read_bytes())
        for f in (ROOT / "data").glob("*.json"):
            if f.stem != "build":
                self.assertEqual(record(f.stem)["fingerprint"], stamp, f.stem)

    def test_turn_and_lift(self):
        for n in [*assembly.SIDES, "roundtrip"]:
            q = record("audit")[n]
            self.assertEqual(q["count"], [411, 410])
            self.assertLess(np.max(q["trip"]), 1e-5)
            if n == "roundtrip":
                continue
            for hits in q["controls"].values():
                self.assertGreater(max(hits), 0.01)
            pull = dict(q["flat_pull"])
            self.assertGreater(pull[11.43], 0.05)
            self.assertLess(pull[11.45], 1e-8)
            self.assertEqual(len(q["lands"][0][1]), 5)
            self.assertGreater(q["rock_early"][-2][-1], 1e-4)
            self.assertLess(np.max(np.array(q["bent"])[:, 2:]), 1e-5)

    def test_torque_and_wear(self):
        for sign in (-1, 1):
            for t in (0, STOP):
                p = profile(t, sign)
                self.assertGreater(p["clear"], 0.4)
                self.assertEqual(spring(p, 0.2, 1)[0], 0)
            self.assertAlmostEqual(profile(STOP / 2, sign)["d"], 1.15)
        q = record("contact")
        self.assertGreater(q["mu"]["0.2"]["open"], 5 * 18 * 0.45)
        self.assertLess(q["mu"]["0.2"]["open"], 5 * 24 * 0.45)
        self.assertFalse(q["mu"]["0.3"]["go"])
        self.assertLess(min(q["controls"]["shift"]["endgap"]), 0)
        self.assertLess(record("limits")["windows"][-2]["exit_window"], 0)

    def test_gravity_and_prying(self):
        for side in assembly.SIDES:
            q = record("loads")[side]
            self.assertGreater(q[2]["centre"][0]["desk_with_stack"], 1.60)
            self.assertLess(q[1]["by_case"]["out"]["desk"]["desk"], 1.60)
            self.assertLess(q[2]["by_case"]["out"]["desk"]["desk"], 0)
            self.assertLess(q[3]["by_case"]["out"]["desk"]["desk"], 0)
            self.assertGreater(record("roads")["tipping"][side]["0"][2], 4)

    def test_holder_and_hands(self):
        for side in assembly.SIDES:
            q = record("service")[side]
            self.assertEqual(len(q["variants"]), 9)
            for v in q["variants"]:
                self.assertLess(max(v["fit"], v["K2"], v["spread"]), 1e-6)
                self.assertGreater(min(v["corners"]), 1.9)
                self.assertGreater(v["K1"][0], 0)
            self.assertGreater(q["U5"][2][-1], 6.524)
            self.assertLess(q["U5"][4][-1], 6.524)
            self.assertGreater(q["spread"][0][-1], 30)
            self.assertLess(q["spread"][2][-1], 1e-6)
            hand = record("hands")[side]
            self.assertLess(max(hand["tab"][0][2:]), 1e-6)
            self.assertGreater(max(hand["tab"][1][2:]), 1)
            self.assertLess(max(max(v[3:]) for v in hand["press"] if v[2] == 24), 1e-7)
            for probe in record("limits")[side].values():
                for k, v in probe.items():
                    self.assertGreater(v["rays"], 0, k)
                    self.assertFalse(v["hits"], k)

    def test_screws_and_assembly(self):
        for side in assembly.SIDES:
            q = record("fit")[side]
            self.assertLess(np.max(np.array(q["route"])[:, 3:5]), 1e-5)
            self.assertGreater(np.max(np.array(q["route"])[:, 5]), 1)
            for screw in q["screw"]:
                self.assertLess(max(screw["shaft"]), 1e-6)
                self.assertGreater(screw["seat_area"], 0.8)
            frame = np.array(record("bores")[side + "_frame"])
            self.assertGreater(frame[:, 1:].min(), 1.1)
            self.assertGreater(frame[frame[:, 0] <= 8.8, 1:].min(), 2.2)
            self.assertGreaterEqual(
                min(record("roads")[side + "_frame"]["roads"]["web_walls"]), 2
            )

    def test_print(self):
        roads = record("roads")
        for name in record("build"):
            q = roads[name]
            self.assertFalse(q["dry_feet"] or q["empty"])
            self.assertEqual(sum(row[2] for row in q["chains"].values()), 0)
            self.assertEqual(q["floating_islands"], 0)
            self.assertEqual(q["support_lines"], 0)
        for n in ["left_frame", "left_carrier"]:
            self.assertIn("error", roads[n])
            self.assertGreater(roads[n]["bridges"]["unbraced_wall_mm"], 0)
        for n in ["roundtrip", "coupon"]:
            p = ROOT / (n + ".3mf")
            r = record("replay")[n]
            self.assertEqual(r["sha256"], sha256(p.read_bytes()).hexdigest())
            self.assertFalse(r["support"])
            with zipfile.ZipFile(p) as archive:
                self.assertIsNone(archive.testzip())
                self.assertIn("Metadata/plate_1.gcode", archive.namelist())
