"""Checks using the two exported black bases and the shared cover, including failures."""

from pathlib import Path
import unittest

import check
from omnis_a import door, door_checks as audit, door_fem, rocker_limits, rocker_roads, shell
from omnis_a.params import DEFAULT as P


class Rocker(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stl = Path(__file__).parent / "stl"
        cls.lid = door.from_print(P, check.load_manifold(stl / "battery_door.stl")[1])
        cls.feet = [shell.foot_from_print(P, check.load_manifold(stl / f"{side}_foot.stl")[1], side)
                    for side in ("left", "right")]

    def test_lock_release_and_stop(self):
        for foot in self.feet:
            # Register the two printed surfaces, which are stored as float32 at different heights.
            # Both contact pairs must agree to the existing 0.0000001 mm threshold.
            z=[]
            for x in (7.5,35.6):
                ray=((x,-18,-6),(x,-18,0))
                z.append(foot.ray_cast(*ray)[1].position[2]-self.lid.ray_cast(*ray)[0].position[2])
            self.assertLess(max(map(abs,z)),1.e-7)
            lid=self.lid.translate((0,0,max(z)))
            for angle, lift in audit.travel(P):
                m = door.moving(P, lid, angle, lift)
                self.assertLess(abs((m ^ foot).volume()), 1e-7)
            for angle, lift in ((0, 1.8), (6, 1)):
                self.assertGreater((door.tilt(P, self.lid, angle, lift) ^ foot).volume(), .01)

            self.assertGreater((door.moving(P, self.lid, 35) ^ foot).volume(), .001)

    def test_no_internal_voids(self):
        for part in (self.lid, *self.feet):
            self.assertEqual(len(part.decompose()), 1)

    def test_return_force(self):
        calc = door_fem.effort(P)
        self.assertGreater(calc["loose"]["lift_N"], 0)
        self.assertGreater(calc["loose"]["open_N"], 1.5)
        self.assertGreater(calc["tight"]["open_N"], calc["nominal"]["open_N"])
        for foot in self.feet:
            for a in (6,12,20,28,32):
                pose = door.moving(P,self.lid,a)
                self.assertLess(abs((pose^foot).volume()),audit.ZERO)
                self.assertGreater((pose.translate((0,0,.05))^foot).volume(),1.e-7)
            for a in (0,14):
                pose=door.moving(P,self.lid,a,2)
                self.assertGreater((pose^foot).volume(),.01)
        for angle, lift in audit.travel(P):
            m=door.moving(P,self.lid,angle,lift)
            self.assertLess(abs((m^door.buffer(P,angle,lift)).volume()),audit.ZERO)

    def test_self_weight_keeps_both_ends_seated(self):
        # A held tooth alone is insufficient. Its opposite edge must return
        # to the land, even in the absence of friction.
        previous = rocker_limits.OLD_PAD
        self.assertLess(previous["nominal_desk_mm"], 0.)
        res = door_fem.press(P, lid_grams=previous["lid_grams"])["gravity"]
        self.assertTrue(res["success"])
        self.assertLess(res["equilibrium"], 1.e-5)
        self.assertGreater(res["min_slack"], -.001)
        self.assertTrue({"outer0", "outer1", "inner0", "inner1"} <= set(res["active"]))
        self.assertLess(abs(res["roll_deg"]), .1)
        self.assertGreater(res["desk_mm"],1.6)
        bare=door_fem.press(P,no_pad=True,lid_grams=previous["lid_grams"])
        self.assertGreater(bare["gravity"]["desk_mm"],1.6)
        self.assertGreater(bare["twist"]["edge"],-1.)

    def test_deformed_envelope_includes_lateral_motion(self):
        from types import SimpleNamespace
        import numpy as np
        f = door.frame(P)
        body = np.array([(f.cx+x,f.cy+y,f.axis+z)
                         for x in (-10.5,-10.) for y in (-1.,1.) for z in (-.1,.1)])
        mesh = SimpleNamespace(xyz=body,elements=np.arange(8).reshape(1,8))
        d = np.zeros((8,3))
        self.assertGreater(door_fem.deformed_cell_gap(P,mesh,d),0)
        d[:,0] = 3.
        self.assertLess(door_fem.deformed_cell_gap(P,mesh,d),0)

    def test_holder_extremes_are_not_nominal(self):
        sizes=rocker_limits.internal(P)
        self.assertEqual(len(sizes),8)
        self.assertLess(min(row["spring_after_push"] for row in sizes),0)
        self.assertGreater(max(row["sweep"] for row in sizes),40)
        self.assertLess(min(row["sweep"] for row in sizes),audit.ZERO)

    def test_mechanical_seat(self):
        for foot in self.feet:
            result = audit.seat_tests(P, foot)
            self.assertLess(result["nominal"], 1e-7)
            self.assertGreater(min(result["at_limits"]), 0.)
            self.assertGreater(result["wrong_box"], 0.)

    def test_antenna_threshold(self):
        self.assertEqual(audit.ANTENNA_LIMIT, 6.524)
        for side in ("left", "right"):
            zone = audit.antenna_zone(P, side)
            self.assertGreater(zone.min_gap(door.holder(P), 20), 6.524)
            self.assertLess(zone.min_gap(door.holder(P, dl=1.).translate((0, -.5, 1.10)), 20), 6.524)

    def test_ribbon_and_probe(self):
        ribbon = door.ribbon(P)
        cell = door.cell(P, 14.5, 50.5, P.door_ribbon)
        self.assertLess((ribbon ^ cell).volume(), audit.ZERO)
        self.assertEqual(len(ribbon.decompose()),1)
        self.assertLess(abs((ribbon ^ door.strap_world(P,lift=P.door_ribbon)).volume()),audit.ZERO)
        self.assertGreater(ribbon.bounding_box()[2]-door.ribbon(P,True).bounding_box()[2],4.)
        for foot in self.feet:
            hits = audit.rod_examples(P, foot, self.lid)
            self.assertLess(hits["block"], audit.ZERO)
            self.assertGreater(hits["closed"], .5)
            self.assertGreater(hits["plus"], .5)
            path = audit.cell_path(P, foot, cell + door.sling(P))
            self.assertGreater(path["button_clear"], 2.)
            self.assertLess(max(path[k] for k in ("frame", "holder", "free_frame")), 1e-7)

    def test_pinched_root_and_sliding_direction(self):
        from omnis_a import rocker_motion, rocker_start
        detail = rocker_motion.ribbon(P,self.feet[0],self.lid)
        for row in detail["root_free_mm"]:
            self.assertLess(row["centred_hit"],audit.ZERO)
            self.assertLess(row["range"][0],0)
            self.assertGreater(row["range"][1],0)
        self.assertGreater(max(row["hit"] for row in detail["root_at_width_limits"]),2.)
        self.assertGreater(detail["blocked_return"],0.)
        self.assertTrue(all(r["fail_count"] for r in rocker_start.fixed(P,15.)))

    def test_negative_controls(self):
        old = rocker_limits.PREVIOUS
        self.assertLess(old["cone_roads_at_0_70_mm"], 2)
        self.assertLess(old["magnet_max_Nmm"], old["required_Nmm"])
        self.assertGreater(old["loose_cell_mm3"], 10)
        self.assertLess(old["right_tip_N"], 4)
        self.assertLess(old["loose_antenna_mm"], audit.ANTENNA_LIMIT)
        leaf = rocker_limits.SHORT_LEAF
        self.assertGreater(leaf["high_MPa"],35)
        self.assertEqual(leaf["loose_Nmm"],0)
        self.assertLess(leaf["tilt_mm"],audit.ANTENNA_LIMIT)

    def test_visor_covers_both_sides(self):
        for foot in self.feet:
            for x in (8.68, 8.90, 9.08):
                for y in (9.8, 10.5, 11., 11.5):
                    hits = foot.ray_cast((x,y,-6),(x,y,5.55))
                    self.assertTrue(hits,(x,y))

    def test_vertical_exchange_and_detail_b(self):
        item = rocker_limits.alternate(P,"left")
        self.assertLess(item["vertical"][.25]["loose"],audit.ZERO)
        self.assertLess(item["vertical"][.25]["B"],audit.ZERO)
        self.assertGreater(item["vertical"][.60]["loose"],audit.ZERO)
        self.assertLess(item["negative_first"]["frame"],audit.ZERO)
        self.assertGreater(item["B_at_rest"],0)
        self.assertGreater(item["both_B_at_rest"],item["B_at_rest"])

    def test_shoulder_and_bent_bridge(self):
        import numpy as np
        def line(a,b,kind):
            return (np.array(a,dtype=float),np.array(b,dtype=float),.42,kind)
        left = line((0,-1),(0,1),"Inner wall")
        right = line((3,-1),(3,1),"Inner wall")
        bead = [line((0,0),(.6,0),"Bridge"),line((.6,0),(3,0),"Bridge")]
        got = rocker_roads.bridges({.2:[left,right],.4:bead},P)
        self.assertEqual(got["unsupported_ends"],2)
        self.assertEqual(got["unbacked_run_ends"],0)
        got = rocker_roads.bridges({.2:[right],.4:bead},P)
        self.assertEqual(got["unbacked_run_ends"],1)

    def test_end_seam_with_wear(self):
        self.assertGreater(rocker_limits.OPEN_END["rod_minus"],0)
        self.assertGreater(P.door_gap-door.END_LIP-2*audit.FAT,0.)
        for side in ("left","right"):
            results = rocker_limits.end_probes(P,side)
            for x in results.values():
                self.assertGreater(x["tested"],0)
                self.assertEqual(x["open_paths"],0)

    def test_unanchored_wall(self):
        import numpy as np
        def wall(x0,x1):
            return (np.array((x0,0.)),np.array((x1,0.)),.42,"Outer wall")
        gap = {.2:[wall(0.,1.),wall(3.,4.)], .4:[wall(.5,3.5)]}
        ok = rocker_roads.wall_bridges(gap)
        self.assertEqual((ok["spans"],ok["unanchored"]),(1,0))
        gap[.2].pop()
        self.assertEqual(rocker_roads.wall_bridges(gap)["unanchored"],1)
