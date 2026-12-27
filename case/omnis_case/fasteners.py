"""M2 interfaces in millimetres. Joint +Z points out of the insert, towards the tool."""

from dataclasses import dataclass

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom as g, parts, shell


HEAD_D = 3.8
SHELF_OVERHANG = 0.85  # Distance from the high seat centre to the free edge.


def disc(xy, diameter):
    return CrossSection.circle(diameter / 2, 64).translate(xy)


def shaft(diameter, low, high, xy=(0, 0)):
    return g.prism(disc(xy, diameter), low, high)


def pilot(p, depth, diameter=None):
    """Flat guide at the seat, then a slope printable with the seat on the bed."""
    d = diameter or p.insert_hole_d
    r = p.insert_mouth_d / 2
    h = p.insert_relief - p.insert_land
    transition = Manifold.cylinder(h, d / 2, r, 64).translate((0, 0, -p.insert_relief))
    return (shaft(d, -depth, -p.insert_land) + transition
            + shaft(2 * r, -p.insert_land, 0.05))


@dataclass(frozen=True)
class Joint:
    group: str
    host: str
    mate: str
    origin: np.ndarray
    rotation: np.ndarray
    depth: float
    grip: float
    length: int

    def world(self, m):
        return g.move(m, self.rotation, self.origin)

    def local(self, m):
        return g.move(m, self.rotation.T, -self.rotation.T @ self.origin)

    def screw(self):
        return self.world(
            shaft(2, self.grip - self.length, self.grip + 0.1) + shaft(HEAD_D, self.grip, self.grip + 2)
        )

    def brass(self, p):
        # Show the insert in the pilot without modelling displaced plastic.
        return self.world(shaft(p.insert_od, -p.insert_length, 0) - shaft(2, -5, 0.1))

    def driver(self):
        z = self.grip + 2
        return self.world(shaft(3.5, z, z + 35) + shaft(6, z + 35, z + 115))


def saddle_sites(p):
    return list(p.retainer_screws)


def rear_frame(p, lay):
    # Use one physical PCB. Undo the final reflection of the right-hand STL.
    return np.diag([-1.0 if lay.side == "right" else 1.0, 1.0, 1.0]), np.array(p.rear_origin)


def optical_mount(p):
    from . import fixtures as f

    return g.rot_x(90), np.array([0.0, f.board_plane(p), p.ball_z])


def joints(p, lay):
    from . import fixtures as f

    groups = []

    def add(group, host, mate, sites, frame, z, grip, length, reverse=False, depth=None):
        r, o = frame
        for x, y in sites:
            groups.append(
                Joint(
                    group,
                    host,
                    mate,
                    o + r @ [x, y, z],
                    r @ g.rot_x(180) if reverse else r,
                    depth or p.insert_depth,
                    grip,
                    length,
                )
            )

    deck = shell.frame(p, lay)
    add(
        "底面",
        "base",
        "foot",
        p.base_screws,
        (np.eye(3), np.zeros(3)),
        p.foot_h,
        p.foot_h - p.m2_head_depth,
        6,
        True,
    )
    add(
        "メイン基板",
        "plate",
        "main_pcb",
        p.plate_screws,
        deck,
        -p.seat_t,
        p.pcb_t,
        5,
        True,
    )
    add("プレート", "plate", "base", p.deck_screws, deck, -p.seat_t, 2.6, 6, True)
    add("背面", "foot", "rear_pcb", p.rear_screws, rear_frame(p, lay), 0.0, p.pcb_t, 5)
    if lay.side == "right":
        r, o = f.optical_frame(p)
        a, b = optical_mount(p)
        add("光学", "foot", "ball_pcb", p.optical_screws, (r @ a, o + r @ b), 0.0, p.pcb_t, 5, True)
    else:
        face = shell.ball_cup_frame(p, lay)
        add("コーナー基板", "corner_module", "washer", p.corner_screws, face, p.corner_datum + 4.0, 2.2, 5)
        add(
            "押さえ",
            "corner_module",
            "saddle",
            saddle_sites(p),
            face,
            parts.ball_cup_flange_top_z(p),
            p.retainer_grip,
            6,
        )
        # M2 x 5 from the F side through the card into the bar of the retainer.
        from .left_corner import ear_sites, encoder_transform
        card, origin = encoder_transform(p)
        add("エンコーダー基板", "saddle", "encoder", ear_sites(p),
            (face[0] @ card, face[1] + face[0] @ origin), 0.0, p.pcb_t, 5, depth=p.encoder_depth)
        add(
            "ファセット",
            "base",
            "clamps",
            p.clamp_screws,
            face,
            parts.ball_cup_flange_top_z(p) - 0.3,
            3.3,
            6,
        )
    return groups


def repeated(body, sites, z=0):
    return g.union_all(body.translate((x, y, z)) for x, y in sites)


def mounting_holes(p, screws, locators, gap=None):
    gap = p.dowel_gap if gap is None else gap
    return g.union_all(
        [disc(q, p.m2_clear_d) for q in screws] + [disc(q, p.dowel_d + 2 * gap) for q in locators]
    )


def register(p, locators):
    return repeated(shaft(p.dowel_d, -0.05, p.pcb_t - 0.2), locators)


def crown(p, depth, diameter=None, slope=1.0):
    """45° roof in a vertical section through a side-facing insert."""
    r = (diameter or p.insert_hole_d) / 2
    t = r / np.hypot(1, slope)
    profile = g.section([(-t * slope, t), (t * slope, t), (0, r * np.hypot(1, slope) + 0.03)])
    body = pilot(p, depth, diameter) + g.prism(profile, -depth, 0.02)
    if slope > 1:
        # The top of the bevel follows the gable too.
        scale = p.insert_mouth_d / (2 * r)
        roof = g.prism(profile.scale((scale, scale)), -0.03, 0.02)
        body += Manifold.batch_hull([roof, g.prism(profile, -1.0, -0.95)])
    return body


def optical_pin(p, gap=0.0):
    r = p.dowel_d / 2
    shape = g.section([(-r, 0), (0, -1.7 * r), (r, 0), (0, 1.7 * r)])
    return g.grow(shape, gap, True) if gap else shape


def optical_keys(p):
    # The narrowing underside grows out from the cheek at 45 degrees.
    pin = g.prism(optical_pin(p), -1.4, 0.05)
    pin ^= g.convex([g.Plane.through((0, -0.90, -1), (0, -1.36, -0.07))])
    return repeated(pin, p.optical_locators)


def key_blank(p):
    # The flat end seats on an annular shoulder, independently of the radial fit.
    r, h = p.key_head_d / 2, p.key_head_h
    key = Manifold.cylinder(0.18, r - 0.18, r, 64) + shaft(2 * r, 0.18, h)
    key += shaft(p.dowel_d, h - 0.04, h + 1.3)
    return key + Manifold.cylinder(0.3, p.dowel_d / 2, p.dowel_d / 2 - 0.30, 64).translate((0, 0, h + 1.3))


def keys_in_place(p, key):
    return repeated(key.rotate((180, 0, 0)), p.plate_locators, p.key_depth - p.seat_t)


def key_socket(p):
    r = p.key_head_d / 2 + p.key_head_gap
    wall = shaft(2 * r, -0.01, p.key_depth)
    lead = Manifold.cylinder(0.20, r + 0.20, r, 64).translate((0, 0, -0.02))
    roof = Manifold.cylinder(0.85, 0.85, 0, 64).translate((0, 0, p.key_depth))
    return repeated(wall + lead + roof, p.plate_locators, -p.seat_t)


def edge_section(points, v, half):
    # Extrude a section in the plate's (u,w) plane over the full width of the lug.
    return g.move(g.prism(g.section(points), -half, half), g.rot_x(90), np.array([0, v, 0]))


def plate_back(p, m, inner_home):
    m -= g.box(-120, 120, -120, 120, -20, -p.seat_t)
    # The inner insert sits next to the sloping edge. Complete its mouth
    # before cutting the pilot so the chamfer keeps a full annular wall.
    m += shaft(p.insert_boss_d, -p.seat_t, -0.8, p.plate_screws[-1])
    holes = repeated(pilot(p, p.insert_depth).mirror((0, 0, 1)), p.plate_screws + p.deck_screws, -p.seat_t)
    holes += key_socket(p)
    # Keep both ribs on solid web outside the home latch (v=10.25..16.25).
    # The 9.60 mm span between them stays below the unsupported bridge limit.
    for centre in (9.20, 20.70):
        m += g.loft(g.rect(75.63, centre, 0.98, 1.9), -p.seat_t, g.rect(75.86, centre, 1.44, 1.9), -1.2)
    edge = inner_home.u + p.hole / 2
    half = p.clip_w / 2
    holes += g.box(edge, edge + p.clip_d, inner_home.v - half, inner_home.v + half,
                   -p.seat_t - .1, -p.clip_t)
    for v in p.tongues:
        m += g.box(edge + p.clip_d, 79.39, v - 3.50, v + 3.50, -p.seat_t, -0.40)
        holes += edge_section(
            [(77.78, -0.38), (81, -0.38), (81, 1.18), (78.37, 1.18), (77.78, 0.59)], v, 3.90
        )
    return g.weld(m - holes)


def pocket(p, v, *, mock_datum=False):
    # The ceiling and the tongue are normal to the pull, including the
    # centre of the pocket. Set the leading edge back 0.10 mm so the
    # first Arachne bead clears the tongue. Keep the outer seam intact.
    tip = 77.95 if mock_datum else 78.05
    return g.loft(g.rect(77.16, v, 4.72, 7.46), -2.55, g.rect(77.27, v, 4.94, 7.46), -0.20) + edge_section(
        [(75, -0.30), (tip, -0.30), (tip + 0.10, 0.55), (75, 0.55)], v, 3.73
    )


def web_transition(p, lay):
    """Height interval in which the web leans towards the high PCB seat."""
    r, o = shell.frame(p, lay)
    u, v = p.supports(lay.side)[2]
    toe = o + r @ [u - SHELF_OVERHANG, v, -p.seat_t - p.pcb_t]
    return p.foot_h + 59.8, toe[2]


def supports(p, lay, *, relief=0.0):
    """Three bearing pads under the socket side, rooted in the shell."""
    r, o = shell.frame(p, lay)
    z = -p.seat_t - p.pcb_t
    # Trim the bearing surfaces before adding the low-side foot. That foot
    # crosses the inclined bearing plane outside the PCB footprint.
    limit = g.convex([g.Plane.through(r[:, 2], o + r[:, 2] * (z - relief))])
    out = []
    for i, (u, v) in enumerate(p.supports(lay.side)):
        a = 0.72 if i == 2 else 1.05
        seat = g.move(g.box(u - a, u + a, v - a, v + a, z - 1.6, z), r, o)
        x, _, h = o + r @ [u, v, z]
        if i == 0:
            root = g.box(-1, x + 0.1, v - 1.05, v + 1.05, p.foot_h, p.foot_h + 0.2)
        elif i == 1:
            root = g.box(x, x + 2, 43.25, 44.0, h - 7.6, h - 3)
        else:
            # A short shelf with a triangular web under the pad.
            # Centre the left web between the two possible pin envelopes.
            half = 0.77 if lay.side == "left" else 0.92
            pad = g.move(g.box(u - SHELF_OVERHANG, 77, v - half, v + half, z - 1.2, z), r, o)
            toe = o + r @ [u - SHELF_OVERHANG, v, z]
            # Continue the lower face into the wall so even the first layer
            # of the shelf grows directly out of the shell.
            heel = g.box(105, 105.1, v - half, v + half, toe[2] - (105 - toe[0]) / 0.98, 71)
            shelf = Manifold.batch_hull([pad, heel])
            # Leave the web behind the cup and keep the rib under the roof.
            # Only the last few millimetres lean forward to the new seat.
            split, end = web_transition(p, lay)
            shift = p.web_v(lay.side) - v
            lower = (shelf ^ g.box(0, 110, -60, 60, 0, split)).translate((0, shift, 0))
            neck = shelf ^ g.box(0, 110, -60, 60, split, end)
            lean = shift / (end - split)
            neck = neck.transform([[1, 0, 0, 0], [0, 1, -lean, lean * end], [0, 0, 1, 0]])
            top = shelf ^ g.box(0, 110, -60, 60, end, 90)
            # Continue the rear edge into the roof to avoid an enclosed pocket.
            bridge = Manifold.batch_hull([neck, top, top.translate((0, shift, 0))])
            shelf = lower + neck + top + (bridge ^ g.box(70, 105, v, p.web_v(lay.side) + 0.1, split, 90))
            if relief:
                shelf ^= limit
            out.append(shelf ^ shell.monolith(p, lay))
            continue
        block = Manifold.batch_hull([seat, root])
        block ^= limit
        if i == 0:
            block += g.box(-0.1, 6.5, v - 1.05, v + 1.05, p.foot_h, p.foot_h + 1.05)
        out.append(block ^ shell.monolith(p, lay))
    return g.union_all(out)


def deck_lugs(p, lay):
    # Two low-side flanges under the counterbored plate.
    r, o = shell.frame(p, lay)
    z = -p.seat_t
    out = []
    for x, y in p.deck_screws:
        tab = g.prism(g.rect(x, y, 7.0, 6.4), z - 2.6, z)
        root = g.prism(g.rect(-13.0, y, 5.8, 6.4), z - 2.6, z)
        flange = Manifold.batch_hull([tab, root])
        flange -= shaft(p.m2_clear_d, z - 4, z + 0.1, (x, y))
        flange = g.move(flange, r, o)
        shoulder = g.move(root, r, o)
        foot = shoulder.translate((0, 0, -7))
        web = Manifold.batch_hull(
            [shoulder, foot, g.move(g.prism(g.rect(x - 2.8, y, 1.0, 6.4), z - 2.58, z), r, o)]
        )
        # The low wall lies beyond the projected edge of the plate insert.
        q = o + r @ [x - 1.0, y, z - 1.6]
        anchor = g.box(-2.0, q[0], y - 3.2, y + 3.2, p.foot_h, q[2])
        if y < 0:
            anchor += g.box(2.0, 6.8, -41.0, y + 0.2, p.foot_h, q[2])
        out.append(flange + web + anchor)
    clip = shell.monolith(p, lay) ^ g.box(-10, 120, -50, 50, p.foot_h, 110)
    above = g.move(g.box(-60, 100, -60, 60, z, 50), r, o)
    return (g.union_all(out) ^ clip) - above


def base_pillars(p, lay):
    z, d = p.foot_h, p.insert_boss_d
    # 内側奥の受けは、角を落とす42°の壁へ直角に突き当てる。離すと、壁との間に位置決めリブが薄く残る。
    shapes = []
    for q, end in zip(p.base_screws, [(24, -43), (28.5, 45), (97.4, 43.0)], strict=True):
        post = shaft(d, z, z + 8.0, q)
        web = shaft(d, z, z + 8.0, end)
        shapes.append(Manifold.batch_hull([post, web]))
    return g.union_all(shapes) ^ shell.monolith(p, lay)


def facet_boss(p):
    # Widen the internal gusset for five wall loops. The shallower gable leaves
    # a continuous wall at both shoulders across the full pilot sweep.
    return 3.48, 3.52, 1.04


def pillar_tip(p):
    r = p.insert_hole_d / 2
    return Manifold.cylinder(r + 0.05, r, 0, 64).translate((0, 0, p.insert_depth - 0.01))


def base(p, lay, m, *, mock_datum=False):
    bosses = base_pillars(p, lay)
    point = pillar_tip(p)
    holes = repeated(pilot(p, p.insert_depth).rotate((180, 0, 0)) + point, p.base_screws, p.foot_h)
    m += bosses + deck_lugs(p, lay)
    deck = shell.frame(p, lay)
    for x, y in p.deck_screws:
        for d, low, high in ((p.m2_clear_d, -2.8, 0.1), (p.m2_head_d, -15.0, -2.60)):
            t = d / (2 * np.sqrt(2))
            roof = g.section([(t, -t), (2 * t, 0), (t, t)])
            section = disc((0, 0), d) + roof
            cut = g.prism(section.translate((x, y)), low - p.seat_t, high - p.seat_t)
            m -= g.move(cut, *deck)
    if lay.side == "left":
        face = shell.ball_cup_frame(p, lay)
        for x, y in p.clamp_screws:
            width, offset, slope = facet_boss(p)
            pad = g.box(x - width, x + width, y - offset, y + 4.55, 0, 13.0)
            support = g.move(pad, *face)
            foot = g.prism(support.project(), p.foot_h, p.foot_h + 0.1)
            block = Manifold.batch_hull([support, foot]) ^ shell.monolith(p, lay)
            limit = g.move(g.box(-40, 40, -55, y + 4.55, -20, 13.0), *face)
            m += block ^ limit ^ g.box(-10, 150, -60, 60, p.foot_h, 50)
            holes += g.move(crown(p, p.insert_depth, slope=slope).translate((x, y, 13.0)), *face)
    for v in p.tongues:
        m += g.move(g.box(77.94, 79.26, v - 3.75, v + 3.75, -0.24, 0.49), *deck)
        holes += g.move(pocket(p, v, mock_datum=mock_datum), *deck)
    m += supports(p, lay, relief=p.pcb_relief)
    if lay.side == "left":
        # Relief for the outer land of c2r2.
        m -= g.box(24, 41, 42.84, 43.24, 35, 52)
    return m - holes


def bottom_holes(p):
    # Two one-layer, orthogonal slit bridges leave a flat bearing face.
    z = p.m2_head_depth
    r, a = p.m2_head_d / 2, p.m2_clear_d / 2
    relief = shaft(2 * r, -1, z)
    relief += shaft(2 * r, z - 0.1, z + p.layer) ^ g.box(-r, r, -a, a, 0, z + 1)
    relief += g.box(-a, a, -a, a, z - 0.1, z + 2 * p.layer)
    return repeated(relief + shaft(2 * a, 0, p.foot_h + 1), p.base_screws)


def rear_ports():
    # (x, y, width, extraction sense), side entry parallel to the PCB.
    return [(-1.32, -11.17, 10.0, -1), (8.03, -11.17, 7.0, -1)]


def rear_board(p):
    from . import rear
    return rear.board(p)


def rear_pins(p):
    return repeated(shaft(p.dowel_d, -.05, .20), p.rear_locators)


def rear_bosses(p, bottom):
    # Allow the variable-width roads to turn at the flared mouth of the bore.
    return (repeated(shaft(7.0, bottom, 0), p.rear_screws)
            + repeated(shaft(p.insert_boss_d, bottom, 0), p.rear_locators))


def rear_seat(p, lay):
    z = p.foot_h - p.rear_origin[2]
    bosses = rear_bosses(p, z - 0.2)
    seats = bosses + rear_pins(p)
    return g.move(seats, *rear_frame(p, lay))


def bezel_notch(p, lay):
    from . import rear
    return g.move(rear.notch(lay.side), *rear_frame(p, lay))


def foot(p, lay, m):
    m += rear_seat(p, lay)
    opening = g.grow(
        (
            base_pillars(p, lay) + deck_lugs(p, lay) + (supports(p, lay) ^ g.box(-2, 15, -25, 25, 5, 10))
        ).project(),
        0.20,
        True,
    )
    m -= g.prism(opening, p.foot_h, 65)
    # Break the locating rib only under the webs and the rear board seats.
    skirt = shell.monolith(p, lay) - shell.cavity(p, lay, roof=False)
    rim = skirt ^ g.box(-5, 120, -60, 60, p.foot_h, p.foot_h + 1.7)
    m -= g.prism(g.grow(rim.project(), 0.11, True), p.foot_h, p.foot_h + 1.7)
    if lay.side == "left":
        for x, y in p.clamp_screws:
            pad = g.move(g.box(x - 3.8, x + 3.8, y - 3.85, y + 4.82, 0, 13.25), *shell.ball_cup_frame(p, lay))
            m -= g.prism(pad.project(), p.foot_h, p.foot_h + 3.0)
        # Lower only the hidden part of the lip beneath the strap.
        seats = corner_keepers(p, washer(p), clamp_blank(p))["clamps"]
        recess = g.move(seats, *shell.ball_cup_frame(p, lay)).project()
        m -= g.prism(g.grow(recess, 0.5, True), p.foot_h - 0.52, p.foot_h + 3.0)
    m -= bottom_holes(p)
    return m - g.move(repeated(pilot(p, p.insert_depth), p.rear_screws), *rear_frame(p, lay))


def washer(p):
    # Print both clamps head down. The annular foot bears on the FR4.
    return shaft(9.6, 0, 4.6) - shaft(6.8, 1.92, 5) - shaft(p.m2_clear_d, -0.1, 5)


def clamp_blank(p):
    # Keep the original rectangular datum for the recess in the foot.
    return g.box(-3.0, 3.0, -2.9, 9.85, 0, 3.0) - shaft(p.m2_clear_d, -0.1, 4)


def clamp(p):
    # In print coordinates the top bears on the flange. Relieve 0.70 × 1.40
    # at the drum end. Both screws use this part, so widen the opposite
    # edge by 0.60 to preserve the contact area on the second land.
    # Taper the extra width back 0.30 at the harness side.
    toe = g.prism(g.section([(-3.60, 4.8), (-3, 4.8), (-3, 9.85), (-3.60, 9.55)]), 0, 3)
    tip = g.box(-.95, 4, 9, 11, 0, 4)
    bevel = tip.trim_by_plane((0, 2, 1), (2 * 9.15 + 3) / np.sqrt(5))
    return g.weld(clamp_blank(p) + toe - bevel)


def corner_keepers(p, cap, strap):
    h = parts.ball_cup_flange_top_z(p)
    return dict(
        washer=repeated(cap.mirror((0, 0, 1)), p.corner_screws, p.corner_datum + 6.2),
        clamps=repeated(strap.mirror((0, 0, 1)), p.clamp_screws, h + 3),
    )
