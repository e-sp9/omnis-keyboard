"""Run after the B9 comparison. Negative controls reproduce the reasons for rejection."""

import json
import unittest
import zipfile
from hashlib import sha256

from build import write_stl

from .model import STOP, assembly
from .produce import GCODE, OUT, models, stamp


class FlatBayonet(unittest.TestCase):
    def record(self, name):
        return json.loads((OUT / (name + ".json")).read_text())

    def test_stl_matches_design(self):
        manifest = self.record("build")
        for n, part in models():
            path = OUT / "verify" / (n + ".stl")
            mesh = write_stl(part, path)
            self.assertEqual(manifest[n]["sha256"], sha256(path.read_bytes()).hexdigest())
            self.assertEqual(mesh.body_count, 2 if n == "coupon" else 1)
        for n in ["roads", "audit", "bounds", "service", "contact", "storage", "sensitivity"]:
            self.assertEqual(self.record(n)["fingerprint"], stamp())

    def test_locked_and_pressed(self):
        for side in assembly.SIDES:
            r = self.record("audit")[side]
            self.assertEqual(len(r["lands"]), 4)
            self.assertGreater(min(sorted(r["lands"])[1:]), 17.8)
            self.assertGreater(min(r["stops"].values()), 1)
            self.assertEqual(r["poses"], 283)
            self.assertLess(r["maxima"][0][3], 1e-5)
            self.assertEqual([r["maxima"][i][3 + i] for i in (1, 2)], [0, 0])
            track = self.record("sensitivity")[side]["flat_turn"]
            self.assertEqual(track[-1][0], STOP)
            self.assertGreater(min(min(t[2:6]) for t in track), 15)
            self.assertEqual(max(t[-1] for t in track), 0)

    def test_release_precedes_stop(self):
        for side in assembly.SIDES:
            r = self.record("bounds")[side]["latch"]
            peaks = dict(r["exit_peak"])
            self.assertGreater(peaks[9.99], 0.13)
            self.assertEqual(peaks[10.01], 0)
            self.assertLess(10.01, STOP)
            self.assertLess(r["angular"][-1][-1], 0)
            self.assertGreater(dict(r["entry"])[131.2], 100)

    def test_gravity_and_relaxation(self):
        for side in assembly.SIDES:
            sag = self.record("loads")[side + "_inverted"]
            self.assertLess(max(sag[0]["at_shoulders"]), 0.001)
            self.assertGreater(min(sag[3]["at_shoulders"]), 0.6)
            self.assertGreater(max(self.record("sensitivity")[side]["no_short"]["at_shoulders"]), 0.8)
            q = self.record("storage")[side]["rise"]
            self.assertGreater(q[0][2], 3.9)
            self.assertLess(q[4][2], 0)
            self.assertFalse(q[5][-1])
            self.assertLess(self.record("contact")[side][0]["support"], 0)

    def test_friction_threshold(self):
        s = self.record("spring")
        self.assertLess(s["beam"][0]["elbow"], s["straight"][2]["root"])
        values = {(f, d, p): mu for f, d, p, seat, t, mu in s["torque"] if seat}
        self.assertLess(values[5, 48, 0.2], 0.45)
        self.assertGreater(values[5, 48, 0.35], 0.45)
        self.assertGreater(values[10, 48, 0.2], values[2, 48, 0.2])

    def test_envelope(self):
        for side in assembly.SIDES:
            q = self.record("bounds")[side]
            self.assertGreater(q["height"]["5.0"]["aa"], 100)
            self.assertGreater(max(q["height"]["6.0"]["floor_hits"]), 1.7)
            self.assertLess(q["height"]["6.4"]["gap"], 0.75)
            self.assertEqual(q["rods"]["minus"]["tested_frame_clear_lid_clear"], [902, 0, 0])
            r = self.record("service")[side]
            self.assertEqual(max(r["storage"]), 0)
            for head in r["heads"]:
                self.assertEqual(head[0][1], 0)
                self.assertGreater(head[3][1], 0.62)
            self.assertGreater(r["spread"][-2][1], 70)
            self.assertGreater(r["pinch"][0][1], 400)
            self.assertEqual(r["pinch"][3][1], 0)
            self.assertGreater(r["draw"]["peak"][-1][-1], 0.05)
            self.assertGreater(r["insert"][0][-1][-1], 20)
            self.assertLess(r["U5"][1][-1], 6.524)
            self.assertGreater(r["grip"][2][1], 0.92)

    def test_desk(self):
        for side in assembly.SIDES:
            _, nominal, thin = self.record("loads")[side]
            self.assertLess(nominal["max_residual"], 1e-5)
            self.assertGreater(nominal["centre"][0]["desk"], 1.6)
            self.assertEqual(nominal["centre"][1]["reactions"][:4], [0] * 4)
            self.assertLess(nominal["by_case"]["out"]["desk"]["desk"], 1.6)
            self.assertLess(thin["by_case"]["couple"]["desk"]["desk"], 0)

    def test_roads_and_trials(self):
        r = self.record("roads")
        for n in self.record("build"):
            self.assertEqual(r[n]["support_lines"], 0)
            self.assertEqual(r[n]["floating_islands"], 0)
            self.assertGreater(r[n]["contact_mm2"], 390)
        for side in assembly.SIDES:
            self.assertGreater(r["tipping"][side]["0"][2], 4.0)
            frame = r[side + "_frame"]["roads"]
            self.assertEqual(len(frame["pad_ends"]), 6)
            self.assertGreaterEqual(min(frame["web_pad6"]), 2)
            carrier = r[side + "_carrier"]
            self.assertEqual(min(map(min, carrier["roads"]["spring"])), 5)
            self.assertGreater(sum(v[2] for v in carrier["chains"].values()), 0)
        self.assertIn("error", r["left_carrier"])
        self.assertGreater(self.record("hold")["support"]["unbraced_wall_mm"], 12.0)
        for path in (GCODE / "coupon.3mf", OUT / "longterm" / "hold.3mf"):
            with zipfile.ZipFile(path) as z:
                self.assertIn("Metadata/plate_1.gcode", z.namelist())


if __name__ == "__main__":
    unittest.main()
