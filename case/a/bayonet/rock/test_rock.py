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
            self.assertEqual(q["count"], [526, 525])
            self.assertLess(np.max(q["trip"]), 1e-5)
            if n == "roundtrip":
                continue
            for hits in q["controls"].values():
                self.assertGreater(max(hits), 0.01)
            pull = dict(q["flat_pull"])
            self.assertGreater(pull[11.43], 0.05)
            self.assertGreater(min(pull.values()), 1)
            self.assertEqual(len(q["lands"][0][1]), 6)
            self.assertGreater(q["rock_early"][-2][-1], 1e-4)
            self.assertLess(np.max(np.array(q["bent"])[:, 2:]), 1e-5)

    def test_hard_stops_and_gravity(self):
        for side in [*assembly.SIDES, "roundtrip"]:
            gates = record("gates")[side]
            self.assertLess(max(abs(row[1] - 28.12) for row in gates["second"]), 0.01)
            self.assertTrue(all(row[3] > 0.1 for row in gates["second"]))
            for row in gates["samples"]:
                if row["e"] <= 0.3:
                    self.assertLess(
                        max(row[k] for k in ("flat", "turn", "tilt", "lift", "out")),
                        1e-5,
                    )
                    self.assertGreater(min(row["areas"]), 3.5)
                    self.assertGreater(row["after"], 0.01)
                    self.assertGreater(row["pull"], 1)
            self.assertTrue(
                any(row["lift"] > 0.01 for row in gates["samples"] if row["e"] == 0.44)
            )
            free = record("release")[side]
            self.assertGreater(min(row[4] for row in free["balance"]), 0)
            self.assertLess(min(row[3] for row in free["balance"]), 0)
            self.assertLess(
                max(max(row[3:]) for row in free["free"] if row[1] <= 4.5), 1e-5
            )
            self.assertGreater(min(row[-1] for row in free["damage"][:-1]), 2)
            self.assertLess(free["damage"][-1][-1], 1e-5)

    def test_torque_and_wear(self):
        for sign in (-1, 1):
            for t in (0, STOP):
                p = profile(t, sign)
                self.assertGreater(p["clear"], 0.4)
                self.assertEqual(spring(p, 0.2, 1)[0], 0)
            self.assertAlmostEqual(profile(STOP / 2, sign)["d"], 0.71)
        q = record("contact")
        self.assertGreater(q["mu"]["0.35"]["open"], 5 * 24 * 0.30)
        self.assertLess(q["mu"]["0.2"]["open"], 5 * 24 * 0.45)
        self.assertFalse(q["mu"]["0.3"]["go"])
        self.assertGreater(min(q["controls"]["shift"]["endgap"]), 0)
        self.assertGreater(
            min(v["margin_to_flat_loss"] for v in record("limits")["windows"]), 2
        )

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
                self.assertLess(max(v["K1"]), 1e-6)
            self.assertGreater(q["U5"][2][-1], 6.524)
            self.assertLess(q["U5"][4][-1], 6.524)
            self.assertGreater(q["spread"][0][-1], 30)
            self.assertLess(q["spread"][2][-1], 1e-6)
            entry = np.asarray(record("grip")[side])
            self.assertLess(np.max(entry[:, 3:8]), 1e-6)
            self.assertGreater(np.min(entry[:, 9]), 0.8)
            hand = record("hands")[side]
            self.assertLess(max(max(row[3:8]) for row in hand["tab"]), 1e-6)
            self.assertGreater(
                min(row[-3] for row in hand["catch"] if row[1] == -8), 0.5
            )
            self.assertLess(min(row[-3] for row in hand["catch"] if row[1] == 0), 0)
            self.assertLess(max(max(row[2:]) for row in q["follow"]), 1e-6)
            self.assertGreater(q["insert"][-1][1], 5)
            self.assertLess(max(max(row[2:]) for row in q["service"]), 1e-6)
            self.assertLess(max(max(v[3:]) for v in hand["press"] if v[2] == 24), 1e-7)
            for probe in record("limits")[side].values():
                for k, v in probe.items():
                    self.assertGreater(v["rays"], 0, k)
                    self.assertFalse(v["hits"], k)

    def test_lead_motion(self):
        for side in assembly.SIDES:
            cable = record("leads")[side]
            self.assertEqual(len(cable["moving"]), 193)
            np.testing.assert_allclose(
                np.array(cable["moving"])[:, 1:3],
                np.tile([84, 86], (193, 1)),
                atol=1e-5,
            )
            self.assertGreater(np.min(np.array(cable["moving"])[:, 3:]), 2.79)
            self.assertLess(max(cable["terminals"].values()), 1e-5)
            for pair in cable["envelope"].values():
                for wire in pair:
                    self.assertGreater(wire["U5"][0], 10.4)
                    for key, (_, intersection) in wire.items():
                        if key != "terminals":
                            self.assertLess(intersection, 1e-5, key)

    def test_screws_and_assembly(self):
        for side in assembly.SIDES:
            q = record("fit")[side]
            self.assertLess(np.max(np.array(q["route"])[:, 3:5]), 1e-5)
            self.assertGreater(np.max(np.array(q["route"])[:, 5]), 1)
            for screw in q["screw"]:
                self.assertLess(max(screw["shaft"]), 1e-6)
                self.assertGreater(screw["seat38_mm2"], 2)
                self.assertGreater(screw["projected_mm2"], 3)
                self.assertGreater(screw["dw348"][0][1], 0.53)
                self.assertEqual(screw["dw348"][1][1], 0)
                self.assertAlmostEqual(screw["engagement"], 3)
            frame = np.array(record("bores")[side + "_frame"])
            self.assertGreater(frame[:, 1:].min(), 1.1)
            self.assertGreater(frame[frame[:, 0] <= 8.4, 1:].min(), 2.2)
            self.assertGreater(frame[frame[:, 0] <= 8.8, 1:].min(), 2.15)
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
            levels = record("layers")[name]["layers"]
            self.assertEqual(len(levels), q["layers"])
            self.assertEqual(
                max(row[6] for row in levels), q["bridges"]["unbraced_wall_mm"]
            )
        for side in assembly.SIDES:
            self.assertEqual(roads[side + "_frame"]["bridges"]["unbraced_wall_mm"], 0)
            base = record("layers")[side + "_carrier"]["main"]
            self.assertLess(max(base["stl_delta_mm3"]), 1.0e-4)
            for _, area, a, b in base["windows"]:
                self.assertLess(area, 1.0e-4)
                self.assertEqual(a[1], b[1])
        self.assertIn("error", roads["left_carrier"])
        self.assertEqual(roads["left_carrier"]["bridges"]["unbraced_wall_mm"], 6.298)
        for n in ["roundtrip", "coupon"]:
            p = ROOT / (n + ".3mf")
            r = record("replay")[n]
            self.assertEqual(r["sha256"], sha256(p.read_bytes()).hexdigest())
            self.assertFalse(r["support"])
            with zipfile.ZipFile(p) as archive:
                self.assertIsNone(archive.testzip())
                self.assertIn("Metadata/plate_1.gcode", archive.namelist())
