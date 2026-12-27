"""Encoder fit calibration and printer-independent regression tests."""

import unittest

import numpy as np

from check import Report
from omnis_case import assembly, control_frame, dial_fit, encoder_tilt, geom, left_checks, left_corner, satellite_checks
from omnis_case.params import DEFAULT


class EncoderCalibration(unittest.TestCase):
    def test_measured_shaft_and_full_tolerance_have_different_lower_limits(self):
        for tip in (5.90, 5.95):
            p = DEFAULT.with_(dial_rib_tip_d=tip)
            self.assertLessEqual(min(dial_fit.shaft_sizes(p)), tip)
            measured = p.with_(dial_measured_d=6.05)
            self.assertGreater(min(dial_fit.shaft_sizes(measured)), tip)
            with self.assertRaises(ValueError):
                dial_fit.shaft_sizes(p.with_(dial_measured_d=6.00))

    def test_drum_bends_with_the_retainer(self):
        """The limit applies to the sum. Either part alone may pass."""
        C = np.zeros((6, 6))
        C[:3, :3] = .012 * np.eye(3)
        D = .012 * np.eye(3)
        for _, rim, drum, _ in encoder_tilt.load_case(DEFAULT, C, np.zeros(3), D)[:4]:
            self.assertTrue(encoder_tilt.passes(0., rim, 0.) and encoder_tilt.passes(0., drum, 0.))
            self.assertFalse(encoder_tilt.passes(0., rim + drum, 0.))

    def test_side_load_with_both_ears(self):
        # As in check.py, take no credit for load sharing by the front pin.
        p = DEFAULT
        r, o = left_corner.encoder_transform(p)
        bar = geom.move(left_corner.encoder_saddle(p), r.T, -r.T @ o)
        C, x0, _ = encoder_tilt.elastic(p, bar)
        D, _ = encoder_tilt.drum_compliance(p)
        loads = encoder_tilt.load_case(p, C, x0, D, force_scale=15 / encoder_tilt.FORCE)
        self.assertLess(max(rim + drum for _, rim, drum, _ in loads), .30)

    def test_lands_disappear_when_toolpath_is_rounded_to_a_circle(self):
        p = DEFAULT
        for pads in (False, True):
            dial = left_corner.dial(p, ribs=pads)
            layer = dial.slice(-1.)
            self.assertEqual(dial_fit.rib_profile(layer, p, 5.85, .004), pads)


class EdgeClearance(unittest.TestCase):
    def failures(self, p):
        rep = Report()
        satellite_checks.check_edges(rep, p)
        return " ".join(rep.failures)

    def test_production_edges(self):
        self.assertEqual(self.failures(DEFAULT), "")
        gaps = satellite_checks.board_margins(DEFAULT)
        for name, value in (
            ("tab", 0.90),
            ("slot", 1.35),
            ("socket", 1.92686598),
            ("switch", 1.05),
            ("locator", 1.72),
        ):
            self.assertAlmostEqual(gaps[name], value)

    def test_card_front_clips_tab_margin(self):
        self.assertIn("小基板のランド", self.failures(DEFAULT.with_(encoder_front=2.5)))

    def test_socket_and_harness_land_edges(self):
        board = list(DEFAULT.corner_board)
        board = [(x, min(y, 25.0)) for x, y in board]
        self.assertIn("コーナー基板のランド", self.failures(DEFAULT.with_(corner_board=tuple(board))))
        # The 2 mm pad at Y=5.30 leaves exactly 0.85 mm to the wider tongue.
        self.assertEqual(self.failures(DEFAULT.with_(corner_lead_y=5.30)), "")
        self.assertIn("コーナー基板のランド", self.failures(DEFAULT.with_(corner_lead_y=5.31)))
        self.assertIn("小基板のランド", self.failures(DEFAULT.with_(encoder_lead_x=12.4)))

    def test_drill_edges(self):
        self.assertIn("小基板の穴", self.failures(DEFAULT.with_(encoder_ear_xy=(12., -13.4))))
        self.assertIn("コーナー基板の穴", self.failures(DEFAULT.with_(corner_locators=((-22.8, 2.35), (23.0, -5.01)))))

    def test_socket_margin_rejects_previous_outline(self):
        board = tuple((20.85 if x == 21.75 else x, y) for x, y in DEFAULT.corner_board)
        p = DEFAULT.with_(corner_board=board)
        rep = Report()
        left_checks.pcb(rep, p, left_corner.board_print(p), left_corner.sockets(p).project(),
                        left_corner.keys(p), -1, left_corner.switch_turn)
        self.assertEqual(rep.failures, ["左3キーの穴とソケットの余白"])


class DialAccess(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = left_corner.module(DEFAULT, assembly.layout(DEFAULT, "left"))
        cls.frame = control_frame.control_frame(DEFAULT).translate(
            (0, 0, -control_frame.HEIGHT - DEFAULT.control_rise)
        )
        cls.wheel = geom.move(left_corner.dial(DEFAULT), *left_corner.dial_frame(DEFAULT))
        cls.rotor = cls.wheel.translate((-DEFAULT.dial_x, 0, 0))

    def inspect(self, wheel, frame):
        rep = Report()
        left_checks.dial_access(rep, DEFAULT, wheel, frame, self.module)
        return " ".join(rep.failures)

    def test_voice_shoulder_defects(self):
        def failures(body):
            rep = Report()
            left_checks.voice_support(rep, DEFAULT, body)
            return " ".join(rep.failures)

        self.assertEqual(failures(self.module), "")
        for label, defect, expected in (
            ("central", geom.box(-1, 1, 30.9, 32.1, 8, 9), "中央"),
            ("one side", geom.box(4, 12, 29.9, 30.3, 5.4, 14), "連結断面積"),
            (
                "thin necks",
                geom.box(-12, 12, 29.9, 30.3, 0, 4.4) + geom.box(-12, 12, 29.9, 30.3, 5.4, 14),
                "連結断面積",
            ),
            ("between sections", geom.box(6, 7, 29.9, 30.2, 6, 7), "補強壁"),
            ("open mid-plane", geom.box(-1, 1, 28, 35, 3.85, 4.0), "連続した枠"),
        ):
            with self.subTest(label):
                self.assertIn(expected, failures(self.module - defect))

    def test_detached_material_stops_generation(self):
        chip = geom.box(40, 40.1, 0, .1, 0, .1)
        with self.assertRaises(ValueError):
            left_corner.connected(self.module + chip)

    def test_production_window(self):
        self.assertEqual(self.inspect(self.wheel, self.frame), "")

    def test_encoder_side_requires_bevel_for_standard_bolt_heads(self):
        self.assertTrue(satellite_checks.rim_contains(self.rotor))
        uncut = self.rotor + left_corner.axle(15.2, -4.2, -4.0)
        self.assertFalse(satellite_checks.rim_contains(uncut))

    def test_journal_requires_both_bore_and_pin(self):
        journal = left_corner.journal()
        plug = left_corner.axle(2.3, 3.75, 4.1)
        self.assertTrue(satellite_checks.journal_fit(self.rotor, journal))
        self.assertFalse(satellite_checks.journal_fit(self.rotor + plug, journal))
        self.assertFalse(satellite_checks.journal_fit(self.rotor, journal - plug))

    def test_journal_rejects_press_fit_axial_preload_and_oversize_pin(self):
        clean = left_corner.journal()

        def failures(part):
            rep = Report()
            satellite_checks.check_journal(
                rep, self.rotor, part, self.module.translate((-DEFAULT.dial_x, 0, 0)), 0.10
            )
            return " ".join(rep.failures)

        self.assertEqual(failures(clean), "")
        self.assertIn("軸受の溝", failures(clean + geom.box(5.4, 6.7, -16, -15, 2, 5)))
        self.assertIn("軸方向遊び", failures(clean + left_corner.axle(3.2, 4.25, 4.60)))
        self.assertIn("軸方向遊び", failures(clean + left_corner.axle(1.8, 3.43, 3.8)))
        self.assertIn("抜け止め", failures(clean - geom.box(5.7, 7, -14.5, -7.5, 4, 9)))
        self.assertFalse(satellite_checks.journal_fit(self.rotor, clean + left_corner.axle(2.17, 3.8, 4.4)))

    def test_tilted_rim_rejects_larger_heads_and_recessed_thrust_face(self):
        from unittest.mock import patch
        from omnis_case import fasteners, shell

        p = DEFAULT
        lay = assembly.layout(p, "left")
        frame = shell.ball_cup_frame(p, lay)
        h = left_corner.corner_items(p, lay)
        rep = Report()
        with patch.object(fasteners, "HEAD_D", 4.4):
            satellite_checks.corner(rep, p, lay, h)
        self.assertIn("標準頭M2と歯先", " ".join(rep.failures))

        rep = Report()
        shim = left_corner.axle(3.3, 4.55, 4.64) - left_corner.axle(2.3, 4.54, 4.65)
        h["journal"] -= geom.move(shim.translate((p.dial_x, 0, 0)), *frame)
        satellite_checks.corner(rep, p, lay, h)
        self.assertIn("軸方向遊び", " ".join(rep.failures))

    def test_obstruction_reached_only_when_rocked_at_full_stroke(self):
        key = left_corner.keys(DEFAULT)[-1]
        bar = geom.box(-14, 14, key.v - 2, key.v + 2, -1, 0)
        for side in (-1, 1):
            rep = Report()
            stop = geom.box(13, 14, key.v - 1, key.v + 1, 4.24, 4.4)
            if side < 0:
                stop = stop.mirror((1, 0, 0))
            self.assertAlmostEqual((bar.translate((0, 0, 3.6)) ^ stop).volume(), 0.)
            left_checks.edge_press(rep, bar, key, [stop])
            self.assertIn("音声キー端押し", " ".join(rep.failures))

    def test_router_stock_needs_relief_at_inside_corners(self):
        p = DEFAULT
        stock = satellite_checks.router_stock(p)
        self.assertAlmostEqual((stock ^ self.module).volume(), 0.)
        sharp = geom.grow(left_corner.board_outline(p), p.card_gap, True)
        self.assertGreater((stock - geom.prism(sharp, 0, 50)).volume(), .5)

    def test_wire_ends_cannot_lift_the_board(self):
        self.assertTrue(satellite_checks.solder_relief(DEFAULT, self.module))
        for x in (-9.0, -4.0, 1.0):
            bump = geom.box(x-.1, x+.1, 7., 8., 4.4, 5.0)
            self.assertFalse(satellite_checks.solder_relief(DEFAULT, self.module + bump))

    def test_solder_gauge_rejects_shallow_shelves_on_both_parts(self):
        from omnis_case.interfaces import encoder_relief, local

        frame = left_corner.encoder_transform(DEFAULT)
        module = local(self.module, frame)
        saddle = local(left_corner.encoder_saddle(DEFAULT), frame)
        rep = Report()
        encoder_relief(rep, module, saddle)
        self.assertEqual(rep.failures, [])
        for x in (5.77, -5.77):
            for y in (0., -2.35, 2.35):
                shelf = geom.box(x - .2, x + .2, y - .1, y + .1, -2.4, -.95)
                rep = Report()
                encoder_relief(rep, module + shelf, saddle + shelf)
                self.assertEqual(rep.failures, ["モジュールのはんだ逃げ", "押さえのはんだ逃げ"])
        # A ridge between terminals passes three circular gauges.
        ridge = geom.box(1.15, 1.35, -7.6, -7.4, -2., -1.)
        rep = Report()
        encoder_relief(rep, module, saddle + ridge)
        self.assertEqual(rep.failures, ["押さえのはんだ逃げ"])

    def test_both_encoder_fillets_clear_switches(self):
        from omnis_case import fixtures, shell
        from omnis_case.interfaces import local

        p = DEFAULT
        lay = assembly.layout(p, "left")
        switch = left_corner.corner_items(p, lay)["corner_switch"]
        body = local(local(switch, shell.ball_cup_frame(p, lay)), left_corner.encoder_transform(p))
        for x in (-5.77, 5.77):
            fillet = fixtures.patch(x, 0, 2.6, 4.4, -2.2, 0.)
            self.assertGreater(fillet.min_gap(body, 1), .20)

    def test_module_seats_before_retainer_even_with_print_allowance(self):
        from omnis_case import shell
        from omnis_case.interfaces import local

        frame = shell.ball_cup_frame(DEFAULT, assembly.layout(DEFAULT, "left"))
        foot = local(assembly.foot_world(DEFAULT, "left"), frame)
        for back, passes in ((26., True), (26.2, False), (26.4, False)):
            rep = Report()
            saddle = left_corner.encoder_saddle(DEFAULT.with_(retainer_z=(16.6, back)))
            play = left_checks.seating_order(rep, self.module, saddle, foot)
            self.assertAlmostEqual(play, .14, places=3)
            self.assertEqual(not rep.failures, passes)

    def test_retainer_pressure_rejects_a_damaged_head_seat(self):
        from omnis_case import parts

        p = DEFAULT
        saddle = left_corner.encoder_saddle(p)
        z = parts.ball_cup_flange_top_z(p) + p.retainer_grip
        for x, y in p.retainer_screws:
            for width, passes in ((0., True), (2., False), (4., False)):
                body = saddle
                if width:
                    body -= geom.box(x - 2, x - 2 + width, y - 2, y + 2, z - 1, z + 1)
                rep = Report()
                left_checks.bearing_pressure(rep, "押さえ", body, z, p.retainer_screws, 35., 50 / 3)
                self.assertEqual(not rep.failures, passes)

    def test_small_wheel_recessed(self):
        small = DEFAULT.with_(dial_d=28.)
        wheel = geom.move(left_corner.dial(small), *left_corner.dial_frame(small))
        self.assertIn("出代不足", self.inspect(wheel, self.frame))

    def test_wide_slot_exposes_shelf(self):
        widened = self.frame - geom.box(-7.5, 7.5, -26., 4., -2., .1)
        self.assertIn("露出", self.inspect(self.wheel, widened))

    def test_low_drum_is_level_with_the_clicks(self):
        self.assertIn("段差", self.inspect(self.wheel.translate((0, 0, 1.)), self.frame))

    def test_square_clamp_fails_running_and_tilted_gauges(self):
        from omnis_case import fasteners, shell

        p = DEFAULT
        lay = assembly.layout(p, "left")
        h = left_corner.corner_items(p, lay)
        frame = shell.ball_cup_frame(p, lay)
        drum = left_checks.swept_cylinder(p.dial_d, p.dial_t - p.dial_w, p.dial_t)
        swept = geom.move(geom.move(drum, *left_corner.dial_frame(p)), *frame)
        old = geom.box(-3, 3, -2.9, 9.85, 0, 3) - fasteners.shaft(p.m2_clear_d, -.1, 4)
        for strap in (fasteners.clamp(p), old):
            pair = fasteners.corner_keepers(p, fasteners.washer(p), strap)["clamps"]
            h["clamps"] = geom.move(pair, *frame)
            rep = Report()
            left_checks.drum_clearance(rep, p, swept, h["clamps"], h["corner_module"])
            satellite_checks.corner(rep, p, lay, h)
            if strap is old:
                self.assertIn("回転すき間不足 0.249 mm", " ".join(rep.failures))
                self.assertIn("窓枠押さえのすき間 0.338 mm", " ".join(rep.failures))
            else:
                self.assertEqual(rep.failures, [])

    def test_load_uses_remaining_clearance(self):
        rep = Report()
        left_checks.running_clearance(rep, DEFAULT, .78)
        self.assertIn("回転すき間不足", " ".join(rep.failures))

    def test_card_screws_can_be_driven_with_the_wheel_on(self):
        from omnis_case import fasteners, joint_checks, shell

        lay = assembly.layout(DEFAULT, "left")
        frame = shell.ball_cup_frame(DEFAULT, lay)
        h = {name: geom.move(solid, *frame) for name, solid in (
            ("encoder", geom.move(left_corner.encoder(DEFAULT), *left_corner.encoder_transform(DEFAULT))),
            ("saddle", left_corner.encoder_saddle(DEFAULT)),
            ("wheel", self.wheel),
        )}
        ears = [j for j in fasteners.joints(DEFAULT, lay) if j.group == "エンコーダー基板"]
        self.assertEqual(len(ears), 2)
        for j in ears:
            self.assertEqual(set(joint_checks.installed(j, h)), {"saddle", "encoder", "wheel"})
            self.assertEqual(joint_checks.measure(DEFAULT, j, h)[0], [])
            self.assertLess((j.driver() ^ h["wheel"]).volume(), joint_checks.EPS)

    def test_both_retainer_screws_accessible(self):
        from omnis_case import fasteners, shell

        lay = assembly.layout(DEFAULT, "left")
        wheel = geom.move(self.wheel, *shell.ball_cup_frame(DEFAULT, lay))
        bars = [j for j in fasteners.joints(DEFAULT, lay) if j.group == "押さえ"]
        self.assertEqual([j.length for j in bars], [6, 6])
        for j in bars:
            self.assertGreater(j.driver().min_gap(wheel, 3), .5)

    def test_backup_catches_one_missing_foot_and_partial_contact(self):
        from omnis_case.interfaces import local

        wall = local(self.module, left_corner.encoder_transform(DEFAULT)).translate((0, 0, -1.6))
        self.assertTrue(satellite_checks.backup(wall))
        for x in (-5., 5.):
            for left, right in ((-.8, .8), (-.1, .1), (.40, .60)):
                gap = geom.box(x + left, x + right, 5., 6.5, -1., 0.)
                self.assertFalse(satellite_checks.backup(wall - gap))

    def test_loose_screws_allow_rim_play(self):
        from omnis_case import fasteners

        p = DEFAULT
        lay = assembly.layout(p, "left")
        card = encoder_tilt.card_frame(p, lay)
        h = left_corner.corner_items(p, lay)
        stack = card(h["encoder"] + h["wheel"])
        carrier = card(h["saddle"])
        stops = carrier + card(h["corner_module"] + h["corner_pcb"] + h["corner_sockets"])
        heads = geom.union_all(card(j.screw()) for j in fasteners.joints(p, lay) if j.group == "エンコーダー基板")
        for lift in (0., .05):
            screws = heads.translate((0., 0., lift))
            contacts = encoder_tilt.bearing_vertices(stack, carrier, screws, p.pcb_t)
            play = sum(encoder_tilt.rigid_play(stack, stops + screws, pt, d, contacts, p.pcb_t)[1]
                       for _, pt, d, _ in encoder_tilt.pushes(p)[4:])
            self.assertEqual(encoder_tilt.passes(play, 0., 0.), lift == 0.)

    def test_largest_pilot_preserves_left_post_wall(self):
        from omnis_case import fasteners, joint_checks, shell

        p = DEFAULT.with_(insert_hole_d=3.25)
        lay = assembly.layout(p, "left")
        j = next(j for j in fasteners.joints(p, lay) if j.group == "押さえ")
        host = j.local(geom.move(left_corner.module(p, lay), *shell.ball_cup_frame(p, lay)))
        self.assertGreaterEqual(joint_checks.wall_thickness(host, p, j), 1.25)
        # Expanding the guide to Ø4.30 breaks through the margin.
        host -= fasteners.pilot(p.with_(insert_mouth_d=4.30), j.depth)
        self.assertLess(joint_checks.wall_thickness(host, p, j), 1.25)
