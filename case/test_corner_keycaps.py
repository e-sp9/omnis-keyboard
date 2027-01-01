"""Counterexamples at the clipped Voice wall, SK4 well and actual plate boundaries."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import shapely as sh

import build_3mf as bs
import cap_seams
import check_release
import corner_fit as fit
from omnis_case import cap_fit, cap_roads, keycaps, left_corner as corner, roof_audit, workdir
from omnis_case.params import DEFAULT as P, HEIGHT


def solid(name):
    return keycaps.load_stl(bs.STL / (name + ".stl"))[1]


def previous(name):
    data = subprocess.check_output(["git", "show", f"{check_release.BEFORE_SKIRTS}:case/stl/{name}.stl"],
                                   cwd=bs.HERE)
    workdir.scratch().mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=workdir.scratch()) as temp:
        path = Path(temp) / (name + ".stl")
        path.write_bytes(data)
        return keycaps.load_stl(path)[1]


class InstalledBars(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.keys = {k.name: k for k in corner.keys(P)}
        cls.frame = solid("left_control_frame").translate((0, 0, -HEIGHT))
        cls.voice = solid("keycap_voice")
        cls.macro = solid("keycap_macro")

    def test_closed_mesh_with_diagonal_tunnels(self):
        old = previous("keycap_voice")
        self.assertEqual(old.genus(), 2)
        keycaps.shell_integrity("voice", self.voice)
        with self.assertRaisesRegex(ValueError, "through hole"):
            keycaps.shell_integrity("voice", old)

    def test_end_press_against_previous_well(self):
        key = self.keys["macro"]
        module = previous(bs.MODULE)
        pose = self.macro.rotate((0, 180, key.rot)).translate((key.u, key.v, P.corner_sink))
        for angle in ((0, -5, 0), (0, 5, 0)):
            rocked, = cap_fit.edge_poses(self.macro, [angle])
            down = rocked.rotate((0, 180, key.rot)).translate((key.u, key.v, P.corner_sink + 3.60))
            self.assertAlmostEqual((down ^ module).volume(), .336, places=3)
        frame = fit.corner_stroke(P, self.frame)
        fit.edge_clearance(P, key, pose, frame, fit.corner_stroke(P, solid(bs.MODULE)))
        with self.assertRaisesRegex(ValueError, "macro 04a"):
            fit.edge_clearance(P, key, pose, frame, fit.corner_stroke(P, module))

    def test_old_dish(self):
        old = previous("keycap_macro")
        self.assertAlmostEqual(old.ray_cast((0, 0, 14), (0, 0, 0))[0].position[2], 10.196, places=3)
        with self.assertRaisesRegex(ValueError, "high macro"):
            fit.bar_dimensions("macro", old)

    def test_old_skirt_on_lowered_dish(self):
        # Isolate the skirt limit from the independent height check.
        fit.bar_dimensions("macro", self.macro)
        trimmed = self.macro.trim_by_plane((0, 0, 1), 7.37)
        with self.assertRaisesRegex(ValueError, "short macro"):
            fit.bar_dimensions("macro", trimmed)

    def test_one_short_end(self):
        from omnis_case import geom
        for x in (-16, 16):
            cut = geom.box(x - 1.1, x + 1.1, -10, 10, 0, 7.37)
            with self.assertRaisesRegex(ValueError, "short macro"):
                fit.bar_dimensions("macro", self.macro - cut)

    def test_installed_top_view(self):
        key = self.keys["voice"]
        view = fit.sightlines(P)["top"]

        def visible(cap):
            placed = cap.rotate((0, 180, key.rot)).translate((key.u, key.v, P.corner_sink))
            return fit.exposure(P, key, "top", view, [self.frame, solid(bs.MODULE), placed])

        self.assertAlmostEqual(visible(self.voice), 9.874, places=2)
        with self.assertRaisesRegex(ValueError, "voice top switch exposure"):
            visible(previous("keycap_voice"))


class DepositedShell(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.item = ("voice", 0, 0)
        cls.cap = cap_roads.key_solid(cls.item)
        cls.slices = [(z, cap_roads.outline(cls.cap, z)) for z in
                      np.arange(.04, cls.cap.bounding_box()[5], .08)]

    def raster(self, damage=None):
        shell = cap_roads.ShellRaster(self.item, self.cap)
        for index, (mid, ink) in enumerate(self.slices):
            if damage and index in (50, 51, 52):
                ink = damage(ink)
            shell.layer(mid, ink)
        return shell.verify()

    def test_intact_layers(self):
        self.assertGreater(self.raster(), 0)

    def test_three_missing_layers(self):
        slot = sh.box(-16, -7.8, -6, -7.1)
        with self.assertRaisesRegex(ValueError, "open shell"):
            self.raster(lambda ink: ink - slot)

    def test_isolated_loop_cannot_seal_wall(self):
        slot = sh.box(-16, -8.0, -6, -6.9)
        points = list(sh.box(-11.2, -7.55, -11., -7.35).exterior.coords)
        loop = [(a, b, .32, "Outer wall", 30.) for a, b in zip(points, points[1:])]
        self.assertEqual(loop[0][0], loop[-1][1])
        with self.assertRaisesRegex(ValueError, "open shell"):
            self.raster(lambda ink: (ink - slot) | roof_audit.ink(loop))


class PlatePolicy(unittest.TestCase):
    def setUp(self):
        workdir.scratch().mkdir(parents=True, exist_ok=True)
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory(dir=workdir.scratch())))

    def test_retired_option(self):
        import sys
        dest = self.folder / "mixed.3mf"
        result = subprocess.run([sys.executable, bs.__file__, "--left-corner-keys-45c", dest],
                                capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("--left-corner-keycaps-45c", result.stderr)
        self.assertIn("--left-corner-45c", result.stderr)
        self.assertFalse(dest.exists())

    def test_mixed_plate_in_either_order(self):
        for items in (bs.corner_key_items() + bs.CORNER_ITEMS, bs.CORNER_ITEMS + bs.corner_key_items()):
            with self.assertRaisesRegex(ValueError, "Mixed cap"):
                bs.walls(items)

    def damaged(self, change):
        path = self.folder / "damaged.3mf"
        with ZipFile(bs.PROJECTS / "06_keycaps.3mf") as z:
            entries = {name: z.read(name) for name in z.namelist()}
        change(entries)
        bs.write_project(path, entries)
        bs.check_project(path, bs.PLATES["06_keycaps"])

    def test_coarse_plate(self):
        def coarse(entries):
            settings = json.loads(entries[bs.SETTINGS])
            settings["layer_height"] = "0.20"
            entries[bs.SETTINGS] = json.dumps(settings).encode()

        with self.assertRaisesRegex(ValueError, "layer_height"):
            self.damaged(coarse)

    def test_undeclared_structure(self):
        def mixed(entries):
            root = ET.fromstring(entries[bs.CONFIG])
            part = ET.SubElement(root, "object", id="5000")
            ET.SubElement(part, "metadata", key="name", value=bs.MODULE + ".stl")
            entries[bs.CONFIG] = bs.xml(root)

        with self.assertRaisesRegex(ValueError, "Mixed cap"):
            self.damaged(mixed)

    def test_outer_start_on_dish(self):
        item = ("voice", 0, 0)
        section = cap_roads.outline(cap_roads.key_solid(item), 8.).buffer(-.25)
        ring = max(sh.get_parts(section), key=lambda q: q.area)
        points = list(ring.exterior.coords)[:-1]
        i = min(range(len(points)), key=lambda i: points[i][1])
        points = points[i:] + points[:i+1]
        loop = [(a, b, .5, "Outer wall", 30.) for a, b in zip(points, points[1:])]
        with self.assertRaisesRegex(ValueError, "exterior seams"):
            cap_seams.check_seams({7.96: [], 8.04: loop}, item)

    def test_fast_burst(self):
        item = ("macro", 0, 0)
        roads = [((0, 0), (1, 1), .5, wall, 30.) for wall in ("Inner wall", "Outer wall")]
        cap_roads.wall_speeds({.12: roads}, item)
        for road in roads:
            burst = (*road[:4], 61.)
            with self.assertRaisesRegex(ValueError, "fast wall"):
                cap_roads.wall_speeds({.12: roads, .20: [burst], .28: roads}, item)
