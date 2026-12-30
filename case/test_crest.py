"""Crest interfaces, in each half's coordinates before mirroring."""
import unittest

import numpy as np

from omnis_case import assembly, battery_wires, fixtures, geom, shell
from omnis_case.params import DEFAULT as p
from omnis_case.parts import ball_cup_flange_top_z


class CrestTest(unittest.TestCase):
    def test_four_cuts_reach_the_finished_shell(self):
        for side in assembly.SIDES:
            lay = assembly.layout(p, side)
            base = assembly.base_world(p, side)
            xyz = np.asarray(base.to_mesh().vert_properties)[:, :3]
            for plane in shell.shoulders(p, lay):
                offsets = xyz @ plane.n - plane.d
                self.assertLessEqual(offsets.max(), 1e-4)
                face = xyz[abs(offsets) < 1e-4]
                self.assertGreaterEqual(len(face), 3)
                self.assertGreaterEqual(np.linalg.matrix_rank(face - face[0], tol=1e-3), 2)

    def test_plate_ends_on_the_same_two_crest_planes(self):
        for side in assembly.SIDES:
            lay = assembly.layout(p, side)
            plate = shell.to_world(p, lay, assembly.plate_deck(p, side))
            xyz = np.asarray(plate.to_mesh().vert_properties)[:, :3]
            for plane in shell.shoulders(p, lay)[:2]:
                offsets = xyz @ plane.n - plane.d
                self.assertLessEqual(offsets.max(), 1e-4)
                face = xyz[abs(offsets) < 1e-4]
                self.assertGreaterEqual(len(face), 3)
                self.assertGreaterEqual(np.linalg.matrix_rank(face - face[0], tol=1e-3), 2)

    def test_both_chamfers_reach_the_pcb_gauge(self):
        for side in assembly.SIDES:
            lay = assembly.layout(p, side)
            gauge = fixtures.main_board(p, lay)
            uv = np.asarray(gauge.to_mesh().vert_properties)[:, :2]
            self.assertAlmostEqual(max(uv @ [1, -1]), p.pcb_front_clip, places=4)
            self.assertAlmostEqual(max(uv @ [1, 1]), p.pcb_rear_clip, places=4)

    def test_light_shelf_is_open_at_the_lip_and_closed_underneath(self):
        for side in assembly.SIDES:
            key = assembly.layout(p, side).thumbs[0]
            plate = assembly.plate_deck(p, side).translate((-key.u, -key.v, 0)).rotate((0, 0, -key.rot))
            lip = -key.cap_d / 2 - p.wide_well_gap
            floor = geom.box(-7, 7, lip - 2.15, lip - .01, 0, 2.75)
            mouth = geom.box(-6.5, 6.5, lip - 1.8, lip, 4.3, 4.5)
            self.assertLess((floor - plate).volume(), 1e-5)
            self.assertLess((mouth ^ plate).volume(), 1e-5)

    def test_positive_lead_clears_the_fitted_top_entry_j3(self):
        # BM07B mating gauges from the two production B.Fab outlines.
        for side, u, v, angle in (("left", 7.2, 35.65, 180), ("right", 6.984, 35.294, 184)):
            lay = assembly.layout(p, side)
            plug = geom.prism(geom.rect(u, v, 10, 2.8, angle), -10.26, -4.94)
            leads = {name: tube for name, tube, _ in battery_wires.leads(p, lay)}
            self.assertGreater(leads["fuse_out"].min_gap(shell.to_world(p, lay, plug), 5), .4)


class ControlFrameTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from omnis_case import left_corner, control_frame, upper_lock
        from omnis_case.params import HEIGHT

        cls.lay = assembly.layout(p, "left")
        cls.panel = left_corner.module(p, cls.lay)
        cls.frame = control_frame.control_frame(p).translate((0, 0, -HEIGHT))
        cls.tongue = upper_lock.tongue()

    def test_voice_window_rejects_reversed_slope_shelf_and_thin_web(self):
        from check import Report
        from omnis_case import cap_stand, left_checks, left_corner

        cap = cap_stand.shape("voice")
        shelf = geom.box(-1, 1, 13.90, 14.15, 0, 1)
        key = left_corner.clicks(p)[0]
        wider = geom.prism(geom.grow(left_corner.cap_window(p, key), .25), -2, 0)
        for shape, frame, module, error in (
            (cap, self.frame, self.panel, None),
            (cap.rotate((0, 0, 180)), self.frame, self.panel, "傾斜"),
            (cap, self.frame, self.panel + shelf, "棚"),
            (cap, self.frame - wider, self.panel, "肉厚"),
        ):
            rep = Report()
            left_checks.voice_fit(rep, p, shape, frame, module)
            if error:
                self.assertIn(error, str(rep.failures))
            else:
                self.assertFalse(rep.failures)

    def test_voice_divider_needs_two_roads_on_each_side(self):
        from omnis_case.satellite_roads import voice_webs

        roads = [(np.array([x-1, y+d]), np.array([x+1, y+d]), .45, "Outer wall")
                 for x,y in ((16.06,-5.),(9,13.17)) for d in (-.3,.3)]
        for bezel, depth in ((True, 1.6), (False, 2.)):
            self.assertEqual(voice_webs({.2: roads, depth: roads}, p, bezel), 2)
            for damaged in (roads[1:], roads[:-1]):
                with self.assertRaisesRegex(ValueError, "仕切り"):
                    voice_webs({.2: damaged, depth: roads}, p, bezel)

    def test_four_separate_hooks_hold_the_frame(self):
        rear = self.frame.trim_by_plane((0, 0, 1), .001)
        self.assertEqual(len(rear.decompose()), 5)
        self.assertLess((self.tongue.trim_by_plane((0, 0, 1), .001) - rear).volume(), .0005)
        tongue, = [piece for piece in rear.decompose() if (piece ^ self.tongue).volume() > .001]
        self.assertLess(abs((tongue - self.tongue).volume()), .0005)
        arms = [piece for piece in rear.decompose() if (piece ^ self.tongue).volume() <= .001]
        self.assertEqual(len(arms), 4)
        self.assertLess(abs((self.frame ^ self.panel).volume()), .0005)
        for arm in arms:
            self.assertGreater((arm.translate((0, 0, -.4)) ^ self.panel).volume(), .1)
            # Removing the nose must eliminate all retention.
            stem = arm.trim_by_plane((0, 0, -1), -ball_cup_flange_top_z(p))
            self.assertLess(abs((stem.translate((0, 0, -.4)) ^ self.panel).volume()), .0005)

    def test_outer_root_tapers_without_moving_the_inner_face(self):
        inner = p.latch_land + p.latch_clearance
        for z, extra in ((.1, .4), (.3, .2), (.6, 0)):
            section = self.frame.slice(z)
            self.assertEqual(len(section.decompose()), 5)
            sections = (section - self.tongue.slice(z)).to_polygons()
            self.assertEqual(len(sections), 4)
            for section in sections:
                x = abs(section[:, 0])
                self.assertAlmostEqual(x.min(), inner, places=4)
                self.assertAlmostEqual(x.max(), inner + p.latch_t + extra, places=4)

    def test_seam_closed_even_at_former_detents(self):
        from omnis_case import parts

        edge = parts.ball_arch_section(p)
        joint = geom.grow(edge, .25) - geom.grow(edge, -.5)
        from omnis_case import upper_lock
        mask = self.frame.slice(-.05 - upper_lock.SEAT_RELIEF)
        self.assertLess((joint - mask).area(), .0005)
        for sign in (-1, 1):
            reopened = mask - geom.rect(sign * p.ball_win_hw, -7, 1, 8)
            self.assertGreater((joint - reopened).area(), 5)

    def test_pressed_caps_and_dial_clear_frame(self):
        from omnis_case import left_corner

        rot, org = shell.ball_cup_frame(p, self.lay)
        ring = geom.move(self.frame, rot, org)
        parts = left_corner.corner_items(p, self.lay, p.travel_max + p.sw_stem_tol)
        for name in ("voice_cap", "click_caps", "wheel"):
            with self.subTest(name=name):
                self.assertGreater(parts[name].min_gap(ring, 2), .10)

    def test_top_entry_headers_and_led_recess(self):
        from omnis_case import pcb

        for side in assembly.SIDES:
            lay = assembly.layout(p, side)
            board = fixtures.main_board(p, lay)
            for port in fixtures.main_ports(p, side == "left"):
                self.assertEqual(port[4], 4.25)
            u, v, w, d, _, angle = pcb.snapshot(side)["front"]["D23"]
            self.assertEqual(angle, 349)
            mark = geom.rect(u, v, w - .02, d - .02, angle)
            self.assertLess((board.slice(-p.seat_t - .05) ^ mark).area(), .0005)
            self.assertLess((mark - board.slice(-p.seat_t - p.layer - .05)).area(), .0005)
        board = fixtures.main_board(p, assembly.layout(p, "right"))
        x, y, _, _, h, _ = pcb.snapshot("right")["bodies"]["U6"]
        gauge = geom.rect(x, y, 4, 3)
        self.assertLess((gauge - board.slice(-p.seat_t - p.pcb_t - h + .05)).area(), .0005)


class LayerContactTest(unittest.TestCase):
    @staticmethod
    def line(x, end, feature="Outer wall"):
        return np.array([x, 1]), np.array([end, 1]), .42, feature

    def test_detect_detached_layer(self):
        from omnis_case.layer_support import contact

        with self.assertRaisesRegex(ValueError, "Missing layer contact"):
            contact({.2: [self.line(0, 1)], .4: [self.line(2, 3)]})

    def test_bridge_area_is_counted_separately(self):
        from omnis_case.layer_support import contact

        result = contact({
            .2: [self.line(0, 1), self.line(9, 10)],
            .4: [self.line(0, 10, "Bridge")],
            .6: [self.line(1, 9)],
        })
        self.assertLess(result["minimum"][0], .3)
        self.assertEqual(result["without_bridges"], (1., .6, False))
        self.assertEqual(result["below_60"], [result["minimum"]])
        self.assertEqual(result["wall_contact_on_low_layers"], [(.4, None)])

    def test_measures_walls_even_on_layers_with_bridges(self):
        from omnis_case.layer_support import contact

        result = contact({
            .2: [self.line(0, 1), self.line(9, 10)],
            .4: [self.line(0, 1), self.line(1, 9, "Bridge"), self.line(9, 10)],
        })
        self.assertLess(result["minimum"][0], .3)
        self.assertEqual(result["wall_contact_on_low_layers"], [(.4, 1.)])
