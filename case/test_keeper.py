"""Counterexamples for the three identical retainers and both cup projects."""
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import shapely as sh

import build_3mf as bs
import check
import test_cap_process
import print_fit
from omnis_case import (bezel, cap_roads, ceramic_roads, keeper, keeper_checks,
                        keeper_roads as roads, layer_audit, workdir)


class KeeperStock(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reference = keeper.local(bezel.bayonet(stop=bezel.PRINT_STOP), 0)
        cls.part = check.load_manifold(bs.STL / "right_ball_keeper.stl")[1].translate((0, 0, keeper.F))
        cls.cup = check.load_manifold(bs.STL / "right_ball_cup.stl")[1].mirror((1, 0, 0))

    def test_installed_and_reversed(self):
        poses = keeper_checks.inspect(self.cup, self.part)
        self.assertEqual(len(poses), 3)
        for clash, wrong in poses:
            self.assertLess(clash, .0005)
            self.assertGreater(wrong, 1.)

    def test_chiral(self):
        notch = keeper.box(-13, -11, .8, 1.6, -2, 1)
        with self.assertRaisesRegex(ValueError, "chiral keeper"):
            keeper_checks.symmetry(self.part - notch)

    def reject(self, cut, message):
        self.assertGreater((self.reference ^ cut).volume(), .0005)
        with self.assertRaisesRegex(ValueError, message):
            keeper_checks.bearing_stock(self.reference - cut, self.reference)

    def test_middle_of_hood(self):
        self.reject(keeper.sector(-57, -51, 2.54, 3.71, -2, .2), "missing ear hood")

    def test_end_of_hood(self):
        self.reject(keeper.sector(-69, -63, 2.54, 3.71, -2, .2), "missing ear hood")

    def test_one_rail(self):
        self.reject(keeper.box(-10, -8, -3.5, -2.5, -2.4, -.9), "missing rail hood")

    def test_detent(self):
        self.reject(keeper.box(-13.8, -13.01, 2.1, 2.46, -.22, .32), "missing detent wall")


class KeeperRoads(unittest.TestCase):
    @staticmethod
    def ring(r=1.30, broken=False):
        angles = np.linspace(.45 if broken else 0, 2*np.pi, 129)
        xy = (r+.32)*np.c_[np.cos(angles), np.sin(angles)]
        return {.2: [(a, b, .64, "Outer wall") for a, b in zip(xy, xy[1:])]}

    def test_open_window(self):
        self.assertLess(roads.aperture(self.ring())[0], 1.375)
        with self.assertRaisesRegex(ValueError, "open keeper window"):
            roads.aperture(self.ring(broken=True))

    def test_oversize_window(self):
        with self.assertRaisesRegex(ValueError, "oversized keeper window"):
            roads.aperture(self.ring(1.43))

    def test_escape_surface(self):
        # Leave a continuous window but remove the supporting socket behind the ball.
        origin = keeper.O[0] * [-1, 1, 1]
        line = (origin[:2]+[2.8, 0], origin[:2]+[3., 0], .4, "Inner wall")
        with self.assertRaisesRegex(ValueError, "escape margin"):
            roads.seal(0, {15.: [line], 15.2: [line]}, self.ring())

    def test_point_only(self):
        self.bad_contact(1.)

    def test_line_only(self):
        self.bad_contact(0.)

    def bad_contact(self, shift):
        self.assertGreater(roads.engagement(sh.box(0, 0, 1, 1), sh.box(.8, 0, 2, 1)), 0)
        # Translate touching rectangles to the -139 degree land.
        m = keeper.box(-.55, 0, -.24, .24, -.56, -.36).translate((-2.32, -2.01, 0))
        k = keeper.box(0, .55, -.24, .24, -.21, .12).translate((-2.32, -2.01+.48*shift, 0))
        with self.assertRaisesRegex(ValueError, "missing bearing area -139"):
            roads.lands([m], [k])

    def test_loaded_clearance(self):
        self.assertEqual(roads.clearance(.250), .250)
        with self.assertRaisesRegex(ValueError, "loaded road clearance"):
            roads.clearance(.2499)

    def test_unbraced_column(self):
        layers = {i/5: [(np.array([0., 0.]), np.array([0., 1.]), .45, "Outer wall")]
                  for i in range(1, 26)}
        with self.assertRaisesRegex(ValueError, "isolated cup column"):
            ceramic_roads.column_stress(layers)

    def test_unsupported_island(self):
        foot = sh.box(0, 0, 6, 4)
        stack = [print_fit.Slab(0, .2, foot), print_fit.Slab(.2, .3, foot | sh.box(6.1, 0, 6.6, 1))]
        with self.assertRaisesRegex(ValueError, "low bearing"):
            print_fit.layer_bearing(stack, .8, 10.)

    def test_overhanging_edge(self):
        stack = [print_fit.Slab(0, .2, sh.box(0, 0, 6, 4)), print_fit.Slab(.2, .3, sh.box(0, 0, 7, 4))]
        with self.assertRaisesRegex(ValueError, "overhanging edge"):
            print_fit.layer_bearing(stack, .8, 10.)

    def test_gap_cannot_brace_wall(self):
        wall = keeper.box(-.2, .2, -3, 3, 0, 5)
        root = keeper.box(-1, 1, -3, 3, 0, .4)
        self.assertTrue(layer_audit.braced(wall + root, [0, 0], [1, 0], .8))
        self.assertFalse(layer_audit.braced(wall.translate((0, 0, .5)) + root, [0, 0], [1, 0], .8))

    def barrier(self, height=.5, strain=.7, stiffness=3):
        return roads.barrier(np.array([0., .25]), np.array([0., height]),
                             dict(maximum_percent=strain, k_direct=stiffness), .3)

    def test_release_strain(self):
        with self.assertRaisesRegex(ValueError, "release tongue strain"):
            self.barrier(strain=.751)

    def test_lost_shoulder(self):
        with self.assertRaisesRegex(ValueError, "lost detent overlap"):
            self.barrier(height=.3, stiffness=12)

    def test_weak_barrier(self):
        with self.assertRaisesRegex(ValueError, "reverse rotation barrier"):
            self.barrier(stiffness=.1)


class KeeperProjects(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        temp = TemporaryDirectory(dir=workdir.scratch())
        cls.addClassCleanup(temp.cleanup)
        cls.root = Path(temp.name)
        bs.build(cls.root, bs.STL, bs.DEFAULT.insert_hole_d, {bs.CUP_45C: bs.CUP_ITEMS})
        cls.projects = {}
        for name, folder, items in (("05_right_trackball", bs.PROJECTS, bs.TRACKBALL),
                                    (bs.CUP_45C, cls.root, bs.CUP_ITEMS)):
            path = folder / (name+".3mf")
            bs.check_project(path, items)
            with ZipFile(path) as z:
                cls.projects[name] = items, {n: z.read(n) for n in z.namelist()}

    def mutate(self, name, count):
        items, entries = self.projects[name]
        model = ET.fromstring(entries[bs.MODEL])
        build = model.find("{*}build")
        if count == 2:
            build.remove(build[-1])
        elif count == 4:
            build.append(deepcopy(build[-1]))
        else:
            transform = build[-1].get("transform").split()
            transform[4] = transform[8] = "-1"
            build[-1].set("transform", " ".join(transform))
        dest = self.root / "mutant.3mf"
        bs.write_project(dest, entries | {bs.MODEL: bs.xml(model)})
        message = "Orientation: right_ball_keeper" if count == 3 else "Trackball keeper count"
        with self.assertRaisesRegex(ValueError, message):
            bs.check_project(dest, items)

    def test_05_two(self):
        self.mutate("05_right_trackball", 2)

    def test_05_four(self):
        self.mutate("05_right_trackball", 4)

    def test_05_upside_down(self):
        self.mutate("05_right_trackball", 3)

    def test_45c_two(self):
        self.mutate(bs.CUP_45C, 2)

    def test_45c_four(self):
        self.mutate(bs.CUP_45C, 4)

    def test_45c_upside_down(self):
        self.mutate(bs.CUP_45C, 3)

    def test_45c_65_degrees(self):
        with self.assertRaisesRegex(ValueError, "bed cycle"):
            cap_roads.check_bed_cycle(test_cap_process.Glacier.raw.replace("M190 S45", "M190 S65"))

    def test_45c_offset(self):
        with self.assertRaisesRegex(ValueError, "Z offset"):
            cap_roads.check_bed_cycle(test_cap_process.Glacier.raw + "G29.1 Z-0.02\n")
