"""Damage the published parts in memory and exercise the assembled gauges."""

import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np

import build_3mf as bs
import check
import check_release
import corner_fit
from omnis_case import fasteners as fs, geom, satellite_roads, upper_lock as lock, workdir
from omnis_case.params import DEFAULT as P, HEIGHT


class UpperLock(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        def part(name):
            return check.load_manifold(bs.STL / f"left_{name}.stl")[1]

        cls.module = part("corner_module")
        cls.frame = part("control_frame").translate((0, 0, -HEIGHT))
        cls.parts = lock.in_place(part("corner_bridge"), part("corner_latch"))

    def inspect(self, **changes):
        lock.inspect(check.Report(), P, **(dict(module=self.module, frame=self.frame, **self.parts) | changes))

    def test_exterior(self):
        workdir.scratch().mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=workdir.scratch()) as directory:
            path = Path(directory) / "left_control_frame.stl"
            path.write_bytes(subprocess.check_output(
                ["git", "show", f"{check_release.BEFORE_LOCK}:case/stl/{path.name}"], cwd=bs.HERE))
            old = check.load_manifold(path)[1].translate((0, 0, -HEIGHT))
        self.assertAlmostEqual(self.frame.bounding_box()[3] - self.frame.bounding_box()[0], 60.82, places=4)
        before, after = (part.trim_by_plane((0, 0, -1), lock.SEAT_RELIEF + 1e-5) for part in (old, self.frame))
        self.assertLess(abs((before - after).volume()) + abs((after - before).volume()), .0005)
        a, b = (part.trim_by_plane((0, 0, -1), .001).project() for part in (old, self.frame))
        self.assertLess((a - b).area() + (b - a).area(), .0005)

    def test_lock_and_damaged_parts(self):
        self.inspect()
        bridge = self.parts["corner_bridge"]
        key = self.parts["corner_latch"]
        top = lock.REAR
        for xy in P.corner_screws:
            blocked = bridge + fs.shaft(2.5, top - .3, top, xy)
            with self.subTest(xy=xy), self.assertRaisesRegex(ValueError, "背当て板"):
                self.inspect(corner_bridge=blocked)
        for damaged in (bridge + fs.shaft(3.3, top - 2, top - 1.8, lock.KEY_BOLT),
                        bridge + fs.shaft(3.8, top - .15, top, lock.KEY_BOLT),
                        bridge - fs.shaft(3.3, 8., top, lock.KEY_BOLT),
                        bridge - geom.box(-2, 2, 28, 30, 6, 8)):
            with self.assertRaisesRegex(ValueError, "背当て板"):
                self.inspect(corner_bridge=damaged)
        for damaged in (key + fs.shaft(2.6, top, top + .5, lock.KEY_BOLT),
                        key - geom.box(-4, 4, 31, 38, 12, 20),
                        key - geom.box(0, 3, 32, 34, 15, 20)):
            with self.assertRaisesRegex(ValueError, "かんぬき"):
                self.inspect(corner_latch=damaged)
        for damaged in (self.frame - lock.tongue(), self.frame + (lock.window() ^ lock.tongue_section().extrude(20)),
                        self.frame - geom.box(-1, 1, 31, 34, 17, 21)):
            with self.assertRaisesRegex(ValueError, "上部の舌"):
                self.inspect(frame=damaged)

    def test_clamping_shoulders(self):
        from omnis_case import interfaces
        for x, y in P.corner_screws:
            mate = self.parts["corner_bridge"].translate((-x, -y, -lock.BOSS_TOP))
            self.assertTrue(interfaces.boss_recess(mate, "コーナー基板"))
            for altered in (mate.translate((0, 0, -.18)), mate.translate((0, 0, .1)),
                            mate - geom.box(-2, -1.3, -.2, .2, 0, .8)):
                self.assertFalse(interfaces.boss_recess(altered, "コーナー基板"))

    def test_positioning_pins(self):
        d = P.corner_datum
        for q in P.corner_locators:
            core = fs.shaft(.40, d + .2, d + .5, q)
            straight = fs.shaft(1.32, d, d + .8, q)
            for damaged in (self.module - core, self.module + straight):
                with self.assertRaisesRegex(ValueError, "位置決めピン"):
                    corner_fit.locating_pin(damaged, q, d)

    def test_bolt_catches_in_one_layer(self):
        def wall(x, y):
            return np.array([x, y - 1]), np.array([x, y + 1]), .4, "Inner wall"

        seats = [(-x, y - 20) for x, y in P.corner_screws]
        for name, centres, level in (("left_corner_bridge", seats, .6), ("left_corner_latch", [(0, 1)], 8.)):
            layers = {i / 5: [wall(x + 1.36, y) for x, y in centres] for i in range(1, 60)}
            np.testing.assert_allclose(satellite_roads.lock_clearance(layers, P, name), 2.32)
            for x, y in centres:
                broken = layers | {level: layers[level] + [wall(x + 1.29, y)]}
                with self.assertRaisesRegex(ValueError, "M2の有効幅"):
                    satellite_roads.lock_clearance(broken, P, name)
