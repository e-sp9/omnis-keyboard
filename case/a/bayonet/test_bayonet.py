"""Regression controls for a rejected comparison. Run after producing B8."""

import json
import unittest
import zipfile

from .model import assembly
from .produce import GCODE, OUT, stamp


class Bayonet(unittest.TestCase):
    def record(self, name):
        return json.loads((OUT / (name + ".json")).read_text())

    def test_identity(self):
        for name in ("audit", "estimate", "roads"):
            self.assertEqual(stamp(), self.record(name)["fingerprint"])
        with zipfile.ZipFile(GCODE / "coupon.3mf") as z:
            self.assertIn("Metadata/plate_1.gcode", z.namelist())
        self.assertEqual(self.record("build")["coupon"]["components"], 2)

    def test_load_faces_and_controls(self):
        for side in assembly.SIDES:
            trial = self.record("audit")[side + "_motion"]
            self.assertEqual(len(trial["lands"]), 3)
            self.assertGreater(min(trial["lands"]), 17.8)
            for k in ["pull", "turn", "over"]:
                self.assertGreater(trial["negative_controls"][k], 0.1)
            worst = trial["peak_rigid_frame_pack_freeSpring"]
            self.assertLess(worst[0], 0.0001)
            self.assertEqual(worst[1:3], [0, 0])
            self.assertGreater(worst[3], 5)

    def test_negative_controls(self):
        for side in assembly.SIDES:
            trial = self.record("audit")[side + "_battery"]
            self.assertGreater(trial["k1"], 1)
            self.assertGreater(trial["grip_collision"], 50)
            self.assertEqual(trial["vertical_sweep"], 0)
            self.assertEqual(trial["insert_peak"], 0)
            self.assertTrue(all(v["matched"] == 0 and v["free_offsets"] > 0 for v in trial["variants"]))
            self.assertLess(trial["antenna"]["1"][0], 6.524)
            self.assertGreater(self.record("thin")[side]["5.0"]["cell_pressed"], 100)
            self.assertLess(self.record("limits")[side]["open_pull_15"], 0.001)

    def test_roads(self):
        result = self.record("roads")
        for side in assembly.SIDES:
            self.assertGreater(result["tipping"][side]["0"][2], 4.0)
            frame = result[side + "_frame"]
            self.assertEqual(len(frame["roads"]["pad_ends"]), 6)
            self.assertGreaterEqual(min(frame["roads"]["web_pad6"]), 2)
            self.assertTrue(all(min(a) >= 2 for a in result[side + "_carrier"]["roads"]["tongues"]))
        for n in self.record("build"):
            self.assertEqual(result[n]["support_lines"], 0)
            self.assertEqual(result[n]["floating_islands"], 0)

    def test_compression_only(self):
        for side in assembly.SIDES:
            model = self.record("loads")[side][1]
            self.assertLess(model["max_residual"], 1.0e-5)
            self.assertGreater(model["centre"][0]["desk"], 1.6)
            self.assertEqual(model["centre"][1]["reactions"][:3], [0, 0, 0])
            self.assertLess(model["by_case"]["couple"]["desk"]["desk"], 1.6)

    def test_inside_holder(self):
        r = self.record("inside")
        self.assertEqual(r["fingerprint"], stamp())
        self.assertEqual(r["band_on_cell"], 0)
        self.assertEqual(r["vertical"][1]["peak"][1], 0)
        self.assertGreater(r["vertical"][-1]["peak"][1], 0)
        self.assertGreater(r["tilt"]["final"]["overlap"], 20)
        self.assertEqual(r["shift_inside"], 0)
        for side in assembly.SIDES:
            self.assertGreater(r["stops"][side]["spread_contact"][4], 100)
            self.assertEqual(r["stops"][side]["shifted_insert_outside"], 0)
