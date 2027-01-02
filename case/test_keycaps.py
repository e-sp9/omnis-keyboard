"""Geometry and sliced counterexamples for the production caps."""

import itertools
import unittest
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import cache
from unittest import mock

import numpy as np
import shapely as sh
import trimesh
from manifold3d import Manifold
from omnis_case import assembly, cap_checks, keycaps, manifest, parts as case_parts

from omnis_case import cap_roads as audit, cap_fit as fit, cap_mechanics as mechanics
from omnis_case import cap_plates as plates, cap_stand as stand, workdir
from omnis_case.keycaps import BOWL, FLOOR, ROOF, ROOT, THUMB, WIDTH, P, g, height, nominal, span


def road(a, b, width=0.48, feature="Inner wall", speed=20.0):
    return (a, b, width, feature, speed)


@cache
def sliced():
    """Take the roads from a new slice, shared within this test process only."""
    import build_3mf as bs
    path = ROOT / "3mf" / "06_keycaps.3mf"
    archive = bs.slice_project(path, workdir.scratch("cap-controls").resolve())
    _, groups, _, _ = audit.read(archive)
    return next((layers, item) for layers, item in audit.match(groups, path.stem) if item[0] == "c1")


@cache
def owned():
    layers, item = sliced()
    parts = audit.owners(layers, item)
    return {"all": layers, "key": {z: k for z, (k, _) in parts.items() if k}, "stand": {z: r for z, (_, r) in parts.items()}}


def on_bed(item, x, y, z):
    """A point of the key on the bed, and the layer that holds it."""
    p = stand.pose(item[0]) @ [x, y, z] + audit.shift(item)
    level = stand.FIRST
    while level < p[2] - 1e-7:
        thick = any(a <= level < b for a, b in plates.coarse_bands(item[0]))
        level = round(level + (0.12 if thick else stand.LAYER), 2)
    return p, level


class Rests(unittest.TestCase):
    """What a tie may leave on the key."""

    def test_stubs_stay_in_their_pockets(self):
        for name in WIDTH:
            for found in (fit.scars(name), fit.scars(name, fit.cut_off(name))):
                self.assertEqual(set(found), {key for key, *_ in stand.ties(name)})

    def test_long_stub_is_rejected(self):
        with self.assertRaises(ValueError):
            fit.scars("c1", fit.stubs("c1", 0.40))

    def test_ties_are_the_only_contact(self):
        """The dish, the shoulder, the skirt and the post touch nothing."""
        for name in WIDTH:
            key, rest = stand.to_print(stand.shape(name), name), stand.stand(name)
            rooms = g.union_all([stand.pocket(name, x, z).translate((0, s, 0)) for _, x, z in stand.ties(name) for s in (0, -0.12)])
            # In the first layer the pad is a brim beside the foot; audit.apart measures it in the G-code.
            joint = (key ^ rest).trim_by_plane((0, 0, 1), stand.FIRST)
            self.assertLess((joint - rooms).volume(), 1e-6, name)
            parts = [p for p in joint.decompose() if p.volume() > 1e-6]  # the pad leaves films of no thickness
            self.assertEqual(len(parts), len(list(stand.ties(name))), name)
            for part in parts:
                self.assertLess(stand.to_cap(part, name).bounding_box()[5], keycaps.roof(name) + stand.POCKET + 0.11, name)

    def test_nothing_in_the_socket(self):
        for name in WIDTH:
            plug = g.prism(g.rect(0, 0, 4.15, 1.32) + g.rect(0, 0, 1.32, 4.15), 2.0, 6.4)
            self.assertEqual((stand.stand(name) ^ stand.to_print(plug, name)).volume(), 0, name)


class Support(unittest.TestCase):
    below = road((0.0, 0.0), (4.0, 0.0))

    def layers(self, *roads):
        return {0.12: [self.below], 0.20: list(roads)}

    def test_full(self):
        found = audit.support(self.layers(self.below))
        self.assertEqual((found["below_60"], found["islands"], found["corner_nicks"]), (0, 0, 0))

    def test_side_step(self):
        self.assertEqual(audit.support(self.layers(road((0.5, 0.18), (3.5, 0.18))))["below_60"], 0)
        self.assertGreater(audit.support(self.layers(road((0.5, 0.20), (3.5, 0.20))))["below_60"], 100)

    def test_free_end(self):
        found = audit.support(self.layers(road((1.0, 0.0), (4.8, 0.0))))
        self.assertGreater(found["below_60"], 0)
        self.assertGreater(found["in_air"], 0)

    def test_island(self):
        self.assertEqual(audit.support(self.layers(self.below, road((0.0, 2.0), (1.0, 2.0))))["islands"], 1)

    def test_bridge_needs_two_ends_and_a_short_span(self):
        for gap, fine in ((1.9, True), (2.6, False)):  # the round ends of the roads below shorten the free run
            two = [road((0.0, 0.0), (1.0, 0.0)), road((1.0 + gap, 0.0), (3.0 + gap, 0.0))]
            found = audit.support({0.12: two, 0.20: [road((0.2, 0.0), (2.5 + gap, 0.0))]})
            self.assertEqual(found["below_60"] == 0, fine, (gap, found))
            self.assertEqual(found["bridged_samples"] > 0, fine)

    def test_gap_over_the_prop(self):
        """A road two empty layers above the prop is fine, higher up or above plastic of the key it is not."""
        base, far = road((0.0, 0.0), (4.0, 0.0)), road((0.0, 5.0), (4.0, 5.0))
        for empty, ours, fine in ((2, True, True), (3, True, False), (2, False, False)):
            stack = {round(0.12 + 0.08 * i, 2): [far] for i in range(6)}
            stack[0.12] = [far, base]
            stack[round(0.12 + 0.08 * (empty + 1), 2)] = [far, base]
            found = audit.support(stack, lambda z, roads, ours=ours: [r for r in roads if ours and r is base])
            self.assertEqual(found["below_60"] == 0, fine, (empty, ours, found))


class Pieces(unittest.TestCase):
    """The faults of the print that ended as spaghetti."""

    def test_key_stays_in_one_piece(self):
        for name in WIDTH:
            mechanics.body(name)

    def test_post_that_grows_alone_is_rejected(self):
        """The dish looks up by 45 degrees: the post starts in the air, apart from the skirt."""
        tilted = np.array([[1, 0, 0], [0, 0.5**0.5, 0.5**0.5], [0, -(0.5**0.5), 0.5**0.5]])
        turned = g.move(nominal("c1"), tilted, np.zeros(3))
        lowest = turned.bounding_box()[2]
        with mock.patch.object(stand, "to_print", lambda solid, name: g.move(solid, tilted, np.array([0, 0, -lowest]))), self.assertRaisesRegex(ValueError, "separate piece"):
            mechanics.body("c1")

    def test_thin_ties_are_rejected(self):
        good = {k: 0.4 for k, *_ in stand.ties("c1")}
        self.assertGreater(mechanics.strength("c1", good)["printed_lowest_N"], mechanics.LEAST)
        thin = {k: 0.12 for k in good}
        self.assertLess(mechanics.strength("c1", thin)["printed_lowest_N"], mechanics.LEAST)

    def test_one_missing_layer_of_a_tie(self):
        parts, (layers, item) = owned(), sliced()
        audit.held(parts, item)
        _, x, z = next(iter(stand.ties("c1")))
        y = stand.at("c1", -stand.POCKET, z + 0.2)[0]
        self.assertGreater(audit.held(parts, item)["low left"]["layers"], round(stand.TIE["low"][1] / stand.LAYER))
        level = min(layers, key=lambda v: abs(v - 0.04 - z - 0.2))
        spot = sh.Point(item[1] + x, item[2] + y).buffer(0.6)
        rest = [r for r in layers[level] if not sh.LineString(r[:2]).intersects(spot)]
        with self.assertRaises(ValueError):
            audit.held({"all": layers | {level: rest}}, item)

    def test_prop_fused_with_the_post(self):
        parts, (layers, item) = owned(), sliced()
        audit.apart(parts, item)
        p, z = on_bed(item, 0.0, 2.45, 5.0)
        touching = road((p[0] - 0.5, p[1]), (p[0] + 0.5, p[1]))
        low = round(z - 0.08, 2)
        spoiled = parts | {"stand": parts["stand"] | {low: [*parts["stand"][low], touching]}}
        with self.assertRaises(ValueError):
            audit.apart(spoiled, item)

    def test_fast_overhang(self):
        below = road((0.0, 0.0), (4.0, 0.0))
        for speed, fine in ((20.0, True), (60.0, False)):
            layers = {0.12: [below], 0.20: [road((0.0, 0.4), (4.0, 0.4), speed=speed)]}
            found, _ = audit.slow(layers)
            self.assertEqual(found <= audit.SLOW, fine)
            if not fine:
                with self.assertRaisesRegex(ValueError, "overhang"):
                    audit.check_support(layers, "fast")

    def test_fast_overhang_in_short_commands(self):
        """The same weak stretch is found in one command and in many, none of them longer than 0.1 mm."""
        below = road((0.0, 0.0), (4.0, 0.0))
        for length, fine in ((0.45, True), (0.57, False)):
            for pieces in (1, 6, 12):
                x = [round(float(v), 4) for v in np.linspace(1.0, 1.0 + length, pieces + 1)]
                roads = [road((a, 0.4), (b, 0.4), speed=80.0) for a, b in itertools.pairwise(x)]
                top, longest = audit.slow({0.12: [below], 0.20: roads})
                self.assertAlmostEqual(longest, length, delta=0.01)
                self.assertEqual(top <= audit.SLOW, fine, (length, pieces, top))
            # Two separate paths of half the length are no long stretch.
            half = [road((1.0, 0.4), (1.3, 0.4), speed=80.0), road((2.0, 0.4), (2.3, 0.4), speed=80.0)]
            self.assertLessEqual(audit.slow({0.12: [below], 0.20: half})[0], audit.SLOW)

    def test_prop_one_layer_below_the_post(self):
        """A sliver far below the former limit of 0.05 mm2, with one empty layer instead of two."""
        parts, (layers, item) = owned(), sliced()
        p, z = on_bed(item, 0.0, 2.45, 5.0)
        low = round(z - 0.16, 2)
        sliver = road((p[0] - 0.02, p[1]), (p[0] + 0.02, p[1]), width=0.10)
        self.assertLess(audit.roof_audit.ink([sliver]).area, 0.02)
        with self.assertRaises(ValueError):
            audit.apart(parts | {"stand": parts["stand"] | {low: [*parts["stand"][low], sliver]}}, item)

    def test_way_between_roads(self):
        high = [road((0.0, 0.0), (1.0, 0.0), 0.5)]
        self.assertAlmostEqual(audit.reach(high, high, 3), 0.16)
        self.assertAlmostEqual(audit.reach(high, [road((0.0, 0.52), (1.0, 0.52), 0.5)], 1), np.hypot(0.10, 0.08) - 0.08)
        self.assertLess(audit.reach(high, [road((0.0, 0.5), (1.0, 0.5), 0.5)], 2), audit.WAY)

    def test_missing_tab(self):
        """Without the tabs the first layer of the key stands alone."""
        parts, (layers, item) = owned(), sliced()
        first = min(layers)
        joint = sh.union_all([sh.affinity.translate(t, *item[1:]) for t in stand.tabs(item[0])]).buffer(0.05)
        rest = [r for r in parts["stand"][first] if not sh.LineString(r[:2]).buffer(r[2] / 2).intersects(joint)]
        with self.assertRaises(ValueError):
            audit.apart(parts | {"stand": parts["stand"] | {first: rest}}, item)


class PostWalls(unittest.TestCase):
    def test_broken_thumb_post(self):
        # A slit across the annulus splits the printed post into separate beads.
        item = ("thumb_sub", 90, 90)
        centre, z = on_bed(item, 0., 0., 4.5)
        x, y = centre[:2]
        roads = [road((x + dx, y + dy), (x + dx, y + dy + .4))
                 for dx in (-2.35, 2.35) for dy in (-1., .6)]
        with self.assertRaisesRegex(ValueError, "fragmented post wall"):
            audit.shape({z - .08: roads, z: roads}, item)

    def test_post_walls_on_all_release_plates(self):
        import build_3mf as bs

        count = 0
        with ProcessPoolExecutor(max_workers=4) as pool:
            for name in plates.ROWS:
                path = ROOT / "3mf" / f"{name}.3mf"
                archive = bs.slice_project(path, workdir.scratch("post-walls", name).resolve())
                _, groups, _, _ = audit.read(archive)
                layers, items = zip(*audit.match(groups, name), strict=True)
                count += len(list(pool.map(audit.shape, layers, items)))
        self.assertEqual(count, 40)


class Paths(unittest.TestCase):
    def test_wall_crossed_without_lift(self):
        groups = {7: {3.4: [road((0.0, 0.0), (1.0, 0.0), 0.5, "Outer wall")]}}
        move = [(0.04, 3.4, (0.5, -0.02), (0.5, 0.02))]
        self.assertEqual(audit.crossings(move, groups), 1)
        self.assertEqual(audit.crossings([(0.04, 3.48, *move[0][2:])], groups), 0)

    def test_ray(self):
        wall = [road((2.0, -1.0), (2.0, 1.0))]
        self.assertAlmostEqual(audit.rays(wall, np.zeros(2), (1, 0)), 1.76)
        self.assertEqual(audit.rays(wall, np.array([2.1, 0]), (1, 0)), 0)
        self.assertEqual(audit.rays(wall, np.zeros(2), (-1, 0)), np.inf)

    def test_blocked_socket(self):
        """The whole check of the socket, on the roads of a real slice with one more road in it."""
        (layers, item), parts = sliced(), owned()
        audit.slot(parts, item)
        for a, b in (
            ((-1.9, 0.0, 6.0), (-1.0, 0.0, 6.0)),  # a string across the end of an arm
            ((0.0, -1.6, 4.5), (0.1, -1.6, 4.5)),  # a blob half way down
            ((0.0, 1.2, 2.9), (0.3, 1.2, 2.9)),  # a film in the mouth
        ):
            (p, z), (q, _) = on_bed(item, *a), on_bed(item, *b)
            with self.subTest(at=a), self.assertRaises(ValueError):
                audit.slot({"key": parts["key"] | {z: [*parts["key"][z], road(tuple(p[:2]), tuple(q[:2]))]}}, item)

    def test_contact_is_a_depth(self):
        """A road that reaches into the switch cross from the side is found with its depth."""
        _, item = sliced()
        p, z = on_bed(item, 0.0, 1.4, 4.5)
        for reach in (0.02, 0.06):
            x = p[0] + 0.65 + 0.24 - reach
            deep, _ = audit.intrusion({z: [road((x, p[1] - 0.5), (x, p[1] + 0.5))], round(z - 0.08, 2): []}, item)
            self.assertAlmostEqual(deep, reach, delta=0.006)

    def test_post_that_nearly_fills_the_ring(self):
        """A road that leaves 0.0997 mm on the 1u post: its round end, just above the edge of the bore."""
        item = ("c1", 0.0, 0.0)
        a, b, width = (-2.352, -6.793), (-2.370, -7.040), 0.599781
        layers = {7.80: [], 7.88: [road(a, b, width, "Outer wall", 30.0)]}
        least, where = audit.ring(layers, item)
        self.assertAlmostEqual(least, 0.099735, delta=2e-6)
        self.assertGreater(where[2], audit.RING_TOP)
        with self.assertRaisesRegex(ValueError, "switch"):
            audit.housing(layers, item)
        # The search finds the smallest value: no point of a fine grid on the outline is nearer.
        t = np.radians(np.arange(0, 360, 0.01))
        w = width / 2 - audit.HALF
        ends = [np.c_[p[0] + w * np.cos(t), p[1] + w * np.sin(t), np.full(len(t), 7.84)] for p in (a, b)]
        p = audit.to_key(item, np.vstack(ends))
        over = np.maximum(0, p[:, 2] - audit.RING_TOP)
        p, over = p[over < audit.HALF], over[over < audit.HALF]
        gap = audit.RING / 2 - np.hypot(p[:, 0], p[:, 1]) - np.sqrt(audit.HALF**2 - over**2)
        self.assertAlmostEqual(least, gap.min(), delta=1e-6)
        # A value that only looks like 0.100 after rounding is no pass either.
        for off, fine in ((0.0002, False), (0.0004, True)):
            moved = {7.80: [], 7.88: [road((a[0] + off, a[1]), (b[0] + off, b[1]), width, "Outer wall", 30.0)]}
            self.assertEqual(audit.ring(moved, item)[0] >= audit.RING_GAP, fine, off)

    def test_road_near_the_housing(self):
        """The distance is that of the round road, not of its middle line, at full travel."""
        up = audit.DOWN
        for point in ((7.4, 0, up + 2.4), (6.9, 6.9, up + 2.9), (0, -7.9, up + 1.4), (0, 0, up + 3.5), (7.2, -7.3, up + 1.7)):
            self.assertAlmostEqual(float(audit.to_housing(np.array([point], float))[0]), self.nearest(point), delta=0.01)  # its crown begins 0.01 lower
        parts, (_, item) = owned(), sliced()
        audit.housing(parts["key"], item)
        p, z = on_bed(item, 0.0, -7.2, 5.3)
        close = road((p[0] - 0.5, p[1]), (p[0] + 0.5, p[1]))
        with self.assertRaises(ValueError):
            audit.housing(parts["key"] | {z: [*parts["key"][z], close]}, item)

    @staticmethod
    def nearest(point):
        """The same distance from the solid of the switch."""
        housing = case_parts.switch(P, P.sw_height_tol)[0].translate((0, 0, audit.DOWN))
        return housing.min_gap(Manifold.sphere(1e-4, 8).translate(point), 5)

    def test_settings(self):
        path = ROOT / "3mf" / "06_keycaps.3mf"
        header = {k: v[0] if isinstance(v, list) else v for k, v in (plates.PROCESS | plates.FILAMENT | plates.MACHINE).items()}
        header |= {
            "nozzle_diameter": "0.4",
            "printer_model": "Bambu Lab A1 mini",
            "printable_area": "0x0,180x0,180x180,0x180",
            "filament_type": "PLA",
        }
        audit.settings(path, header)
        for change in ({"enable_support": "1"}, {"textured_plate_temp": "60"}, {"z_hop": "0"}, {"reduce_crossing_wall": "0"}, {"overhang_4_4_speed": "60"}):
            with self.assertRaises(ValueError):
                audit.settings(path, header | change)


class Fit(unittest.TestCase):
    def test_all_three_keepers_clear_every_right_key(self):
        stl = ROOT / "stl"
        _, p, files = manifest.load_set(stl)
        right = fit.verify(p, stl, files)["case"]["right"]
        self.assertIn("right_ball_keeper", right["files"])
        for seat in range(3):
            for prefix in ("", "edge_"):
                label = f"{prefix}ball_keeper_{seat}"
                self.assertEqual(right["comparisons"][label], len(right["keys"]))
                self.assertEqual(right["overlap_mm3"][label], 0)

    def test_unknown_stl_is_rejected_even_with_a_cap_or_fit_name(self):
        stl = ROOT / "stl"
        _, p, files = manifest.load_set(stl)
        for name in ("right_unknown", "keycap_unknown", "fit_unknown"):
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, name):
                fit.verify(p, stl, files | {name: f"{name}.stl"})

    def test_overlap(self):
        a = Manifold.cube((1, 1, 1))
        self.assertAlmostEqual(fit.spacing(a, a.translate((1.25, 0, 0)))[1], 0.25)
        volume, gap = fit.spacing(a, a.translate((0.9, 0, 0)))
        self.assertAlmostEqual(volume, 0.1)
        self.assertEqual(gap, 0)

    def test_self_intersection(self):
        box = trimesh.creation.box()
        self.assertEqual(fit.self_intersections(box), 0)
        self.assertGreater(fit.self_intersections(box + box.copy().apply_translation([0.3, 0.1, 0.2])), 0)

    def test_first_layer_includes_extrusion_width(self):
        a = [road((1, 1), (20, 1), width=.5)]
        b = [road((1, 2), (20, 2), width=.5)]
        self.assertAlmostEqual(audit.first_layer([a, b])[1], .5)
        with self.assertRaisesRegex(ValueError, "overlapping first layers"):
            audit.first_layer([a, [road((1, 1.4), (20, 1.4), width=.5)]])
        with self.assertRaisesRegex(ValueError, "bed"):
            audit.first_layer([[road((1, 1), (179.9, 1), width=.5)]])

    def test_all_keys(self):
        self.assertEqual(set(plates.ROWS), {"06_keycaps"})
        have = Counter(n for n, _, _ in plates.seats("06_keycaps"))
        self.assertEqual(have, Counter(c1=30, home=2, voice=1, macro=1, thumb_main=2, thumb_sub=4))
        solids = {n: Manifold.cube() for n in WIDTH}
        want = Counter(fit.kind(k) for side in assembly.SIDES for k, _ in fit.on_keys(side, solids))
        self.assertEqual(have, want)
        self.assertEqual(sum(have.values()), 40)

    def test_voice_slope_and_directional_socket(self):
        from omnis_case import left_corner, shell

        key, = (k for k in left_corner.keys(P) if k.name == "voice")
        self.assertEqual((key.u, key.v, key.rot, key.turn), (0., 22.26, 0, 90))
        self.assertEqual(fit.kind(key), "voice")
        cap = fit.exported("voice", ROOT / "stl")[1]
        solids = dict.fromkeys(WIDTH, cap)
        rot, org = shell.ball_cup_frame(P, assembly.layout(P, "left"))
        placed = g.move(dict(fit.on_keys("left", solids))[key], rot.T, -rot.T @ org)
        self.assertAlmostEqual(placed.bounding_box()[2], P.corner_sink - cap.bounding_box()[5], places=5)
        for point, axis, width in (((0, 1.9, 4.5), 0, 1.345), ((2.04, 0, 4.5), 1, 1.380)):
            hits = [cap.ray_cast(point, point + np.eye(3)[axis] * s)[0].position[axis] for s in (-2, 2)]
            self.assertAlmostEqual(hits[1] - hits[0], width, places=5)
        seat = cap.ray_cast((0, 0, 2), (0, 0, 10))[0].position[2]
        self.assertAlmostEqual(seat - keycaps.POST, 3.84, places=5)

    def test_well_sizes_reject_a_wide_click(self):
        stl = ROOT / "stl"
        _, p, files = manifest.load_set(stl, None, None)
        self.assertEqual(cap_checks.check_cap_sizes(p, stl, files, keycaps.load_stl), 40)
        original = keycaps.kind
        for position in ("click1", "click2"):
            with self.subTest(position), mock.patch.object(
                keycaps, "kind", side_effect=lambda k: "voice" if k.name == position else original(k)
            ), self.assertRaisesRegex(ValueError, rf"{position}: keycap_voice.*28\.25.*16\.34"):
                cap_checks.check_cap_sizes(p, stl, files, keycaps.load_stl)

    def test_well_sizes_check_the_short_axis_of_the_export(self):
        stl = ROOT / "stl"
        _, p, files = manifest.load_set(stl, None, None)

        def shortened(path):
            mesh, solid = keycaps.load_stl(path)
            if path.stem == "keycap_thumb_main":
                mesh.apply_scale([1, 0.9, 1])
            return mesh, solid

        with self.assertRaisesRegex(ValueError, r"space: keycap_thumb_main.*14\.79.*16\.43"):
            cap_checks.check_cap_sizes(p, stl, files, shortened)

    def test_plates_are_apart(self):
        for plate in plates.ROWS:
            pads = [sh.affinity.translate(plates.footprint(n), x, y) for n, x, y in plates.seats(plate)]
            self.assertTrue(all(a.distance(b) > 0.95 for i, a in enumerate(pads) for b in pads[:i]), plate)

    def test_dishes(self):
        a, b = span("c1")
        for name in ("c1", "home"):
            a, b = span(name)
            self.assertAlmostEqual(height(name, 0, 0), FLOOR)
            self.assertAlmostEqual(height(name, a, 0) - FLOOR, BOWL[name])
        y = np.linspace(-7, 7, 99)
        for name in THUMB:
            self.assertTrue(np.all(np.diff(height(name, 0, y)) > 0))

    def test_roof_must_outlast_the_ties(self):
        ties = {k: 0.26 for k, *_ in stand.ties("thumb_sub")}
        self.assertGreaterEqual(mechanics.roof("thumb_sub", ties)["margin"], 1.50)
        with self.assertRaisesRegex(ValueError, "roof"):
            mechanics.roof("thumb_sub", ties | {"high left": 0.30})

    def test_missing_middle_or_end_of_foundation(self):
        top = [road((0, 0), (6, 0))]
        for spans in [[(0, 1), (5, 6)], [(0, 5)], [(1, 6)]]:
            lower = [road((a, 0), (b, 0)) for a, b in spans]
            with self.subTest(spans=spans), self.assertRaisesRegex(ValueError, "foundation"):
                audit.check_support({0.12: lower, 0.20: top}, "missing support")

    def test_tangent_is_not_a_foundation(self):
        lower = [road((0, 0), (1, 0))]
        layers = {0.12: lower, 0.20: [road((0, .48), (1, .48))]}
        self.assertEqual(audit.support(layers)["islands"], 1)
        with self.assertRaisesRegex(ValueError, "foundation"):
            audit.check_support(layers, "tangent")
