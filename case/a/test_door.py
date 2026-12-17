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
        from omnis_a.rocker_force import rigid
        body=rigid(P,self.lid)
        for foot in self.feet:
            for angle, lift in audit.travel(P):
                m=door.tilt(P,body,angle,lift)
                self.assertLess(abs((m^foot).volume()),1.e-7)
            for angle, lift in ((0,1.8),(6,2.4),(-1,0),(29.,0)):
                self.assertGreater((door.tilt(P,self.lid,angle,lift)^foot).volume(),.001)
            self.assertGreater((door.tilt(P,self.lid,7)^foot).volume(),.001)

    def test_flat_cover(self):
        from omnis_a import geom,assembly
        f=door.frame(P)
        for hand,foot in zip(("left","right"),self.feet):
            # The entire underside directly outside both diagonal seams must be solid.
            yz=geom.box(9,35,f.cy-29.2,f.cy+29.2,f.zb+.45,f.zb+1.)
            skin=yz-geom.prism(door.recess_plan(P),f.zb-1,f.zb+2.)
            for x,y in shell.pad_centres(P,assembly.layout(P,hand)):
                skin-=geom.prism(geom.rect(x,y,P.pad_pocket_d,P.pad_pocket_d),f.zb-1,f.zb+1.5)
            self.assertLess((skin-foot).volume(),audit.ZERO)

    def test_no_internal_voids(self):
        for part in (self.lid, *self.feet):
            self.assertEqual(len(part.decompose()), 1)

    def test_zero_preload_and_free_cam_control(self):
        from omnis_a.rocker_force import follower
        for foot in self.feet:
            follow=follower(P,foot,self.lid)
            self.assertEqual(follow(0.)[0],0.)
            self.assertEqual(follow(P.door_tilt)[0],0.)
            self.assertGreater(follow(7.)[0],.07)
            self.assertEqual(follow(7.,bias=-.35)[0],0.)
            self.assertGreater(follow(7.,bias=.30)[0],.37)

    def test_stray_centres(self):
        from omnis_a.rocker_motion import about
        for foot in self.feet:
            for x in (5.4,11.,18.):
                pose=about(P,self.lid,x,1.)
                self.assertGreater((pose^foot).volume(),audit.ZERO)

    def test_one_end_can_escape_with_receding_seat(self):
        from omnis_a.rocker_start import worn_guide
        from omnis_a.rocker_motion import about
        for foot in self.feet:
            # A positive result on the nominal stop must not hide the loose control.
            self.assertGreater((about(P,self.lid,20.,1.) ^ foot).volume(), audit.ZERO)
            small, _, adverse = worn_guide(P, self.lid, foot, axes=(20.,))
            self.assertIsNotNone(small["first_deg"])
            self.assertLess(small["desk_mm"], 1.60)
            self.assertIsNone(adverse["first_deg"])
            self.assertLess(adverse["peak_mm3"], audit.ZERO)
            self.assertLess(adverse["pull_mm3"], audit.ZERO)

    def test_reject_single_road_on_arc(self):
        example = dict(hood=[], joint_mm2=[], common={}, patches=1, support=0,
                       contact_mm2=20., floating_islands=0, wall_spans={"unanchored":0},
                       walls={"floating_vertical_void_mm":0}, bridge={"unbacked_run_ends":0},
                       sections={}, profiles=[["arc", -1, 3.6, .426, 1]])
        self.assertEqual(rocker_roads.problems(example), ["arc-single-road"])
        example["profiles"] = [["arc", -1, 3.6, 1.0, 2]]
        self.assertEqual(rocker_roads.problems(example), [])

    def test_common_lid_and_coupon(self):
        stl=Path(__file__).parent/"stl"
        coupon=check.load_manifold(stl/"door_fit_test.stl")[1]
        base=check.load_manifold(stl/"left_foot.stl")[1]
        self.assertLess(abs((door.coupon(P,base)-coupon).volume()),audit.ZERO)
        self.assertLess(abs((coupon-base).volume()),audit.ZERO)
        # Test the actual mirrored print, including noses and both short ends.
        axis=door.frame(P).cy
        flipped=self.lid.translate((0,-axis,0)).mirror((0,1,0)).translate((0,axis,0))
        self.assertLess(abs((flipped-self.lid).volume()),audit.ZERO)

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

    def test_terminal_floor_under_both_ends(self):
        from omnis_a import geom
        f=door.frame(P)
        floor=f.rim-P.aa_terminal_well
        # Include the inner edge of each insulation pocket, even where the
        # full-height pad mask excludes the door itself.
        for sign,half,start,end in (
            (-1,P.minus_tab[0]/2+1.42,f.length/2-1.43,f.length/2+P.minus_tab[1]+1.365),
            (1,P.aa_lug[0]/2+P.aa_play+P.lug_wrap+P.lug_tolerance+.65,
             f.length/2+P.lug_setback-1.46,f.length/2+P.lug_setback+P.aa_lug[1]+P.lug_end_relief),
        ):
            lo,hi=sorted((f.cy+sign*start,f.cy+sign*end))
            target=geom.box(f.cx-half,f.cx+half,lo,hi,floor-3.40,floor)
            for part in self.feet:
                self.assertLess(abs((target-part).volume()),audit.ZERO)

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
            self.assertLess(max(path[k] for k in ("frame", "holder")), 1e-7)
            for dx in (.10,.15,.20):
                adjusted=audit.cell_path(P,foot,cell+door.sling(P),recenter=dx)
                self.assertLess(max(adjusted[k] for k in ("frame","holder","free_frame")),1e-7)

    def test_ribbon_root_width(self):
        from omnis_a import rocker_motion
        detail = rocker_motion.ribbon(P,self.feet[0],self.lid)
        for row in detail["root_free_mm"]:
            self.assertLess(row["centred_hit"],audit.ZERO)
            self.assertLess(row["range"][0],0)
            self.assertGreater(row["range"][1],0)
        self.assertLess(max(row["hit"] for row in detail["root_at_width_limits"]),audit.ZERO)
        self.assertGreater(detail["blocked_return"],0.)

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
        for offset in (0.,.25,.60):
            self.assertLess(item["vertical"][offset]["frame"],audit.ZERO)
        # Preserve the counterexample: the maximum independent inward errors
        # clip the new diagonal. This is a service failure, not a new tolerance.
        self.assertGreater(item["vertical"][.25]["loose"],audit.ZERO)
        self.assertLess(item["vertical"][.25]["B"],audit.ZERO)
        self.assertGreater(item["vertical"][.60]["loose"],audit.ZERO)
        self.assertGreater(item["negative_first"]["frame"],audit.ZERO)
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
        self.assertGreater(P.door_gap-2*audit.FAT,0.)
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
