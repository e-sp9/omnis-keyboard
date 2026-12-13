"""M2 interfaces in millimetres. Joint +Z points out of the insert, towards the tool."""

from dataclasses import dataclass

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom as g, parts, shell


def disc(xy, diameter):
    return CrossSection.circle(diameter / 2, 64).translate(xy)


def shaft(diameter, low, high, xy=(0, 0)):
    return g.prism(disc(xy, diameter), low, high)


def pilot(p, depth, diameter=None):
    """Seat at zero. The conical lead-in is included in the blind depth."""
    d = diameter or p.insert_hole_d
    c = p.insert_chamfer
    bore = shaft(d, -depth, 0.05)
    lead = Manifold.cylinder(c + 0.02, d / 2, d / 2 + c + 0.02, 64)
    return bore + lead.translate((0, 0, -c))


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
            shaft(2, self.grip - self.length, self.grip + 0.1) + shaft(4, self.grip, self.grip + 2)
        )

    def brass(self, p):
        # Show the insert in the pilot without modelling displaced plastic.
        return self.world(shaft(p.insert_hole_d, -p.insert_length, 0) - shaft(2, -5, 0.1))

    def driver(self):
        z = self.grip + 2
        return self.world(shaft(3.5, z, z + 35) + shaft(6, z + 35, z + 115))


def saddle_sites(p):
    from .left_corner import mounts

    return [(x, y - 3.90) for _, x, y in mounts(p)]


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
        "主基板",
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
        add("コーナー基板", "corner_module", "washer", p.corner_screws, face, 6.2, 2.2, 5)
        add(
            "押さえ",
            "corner_module",
            "saddle",
            saddle_sites(p),
            face,
            10.5,
            p.encoder_head_z - p.encoder_seat_gap - 10.5,
            12,
            depth=p.encoder_depth,
        )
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
        roof = g.prism(profile.scale(((r + 0.38) / r, (r + 0.38) / r)), -0.03, 0.02)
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


def plate_back(p, m):
    m -= g.box(-120, 120, -120, 120, -20, -p.seat_t)
    holes = repeated(pilot(p, p.insert_depth).mirror((0, 0, 1)), p.plate_screws + p.deck_screws, -p.seat_t)
    holes += key_socket(p)
    for centre in (11.6, 21.35):
        m += g.loft(g.rect(75.63, centre, 0.98, 1.9), -p.seat_t, g.rect(75.86, centre, 1.44, 1.9), -1.2)
    for v in p.tongues:
        m += g.box(75.80, 79.39, v - 3.50, v + 3.50, -p.seat_t, -0.40)
        holes += edge_section(
            [(77.78, -0.38), (81, -0.38), (81, 1.18), (78.37, 1.18), (77.78, 0.59)], v, 3.90
        )
    return g.weld(m - holes)


def pocket(p, v):
    # The ceiling and the tongue are normal to the pull, including the
    # centre of the pocket. Keep the outer face and upper seam intact.
    return g.loft(g.rect(77.16, v, 4.72, 7.46), -2.55, g.rect(77.27, v, 4.94, 7.46), -0.20) + edge_section(
        [(75, -0.30), (77.95, -0.30), (78.05, 0.55), (75, 0.55)], v, 3.73
    )


def supports(p, lay):
    """Three bearing pads under the socket side, rooted in the shell."""
    r, o = shell.frame(p, lay)
    z = -p.seat_t - p.pcb_t
    out = []
    for i, (u, v) in enumerate(p.supports(lay.side)):
        a = 0.72 if i == 2 else 1.05
        seat = g.move(g.box(u - a, u + a, v - a, v + a, z - 1.6, z), r, o)
        x, _, h = o + r @ [u, v, z]
        if i == 0:
            root = g.box(-1, x + 0.1, v - 1.05, v + 1.05, p.foot_h, p.foot_h + 0.2)
        elif i == 1:
            root = g.box(x, x + 2, 43.25, 44.0, h - 7.4, h - 3)
        else:
            # A short shelf with a triangular web under the pad.
            # Centre the left web between the two possible pin envelopes.
            half = 0.77 if lay.side == "left" else 0.92
            pad = g.move(g.box(u - 1.1, 77, v - half, v + half, z - 1.2, z), r, o)
            toe = o + r @ [u - 1.1, v, z]
            # Continue the lower face into the wall so even the first layer
            # of the shelf grows directly out of the shell.
            heel = g.box(105, 105.1, v - half, v + half, toe[2] - (105 - toe[0]) / 0.98, 71)
            out.append(Manifold.batch_hull([pad, heel]) ^ shell.monolith(p, lay))
            continue
        block = Manifold.batch_hull([seat, root])
        block ^= g.convex([g.Plane.through(r[:, 2], o + r[:, 2] * z)])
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
    shapes = []
    for q, end in zip(p.base_screws, [(24, -43), (28.5, 45), (94, 35)], strict=True):
        post = shaft(d, z, z + 8.0, q)
        web = shaft(d, z, z + 8.0, end)
        shapes.append(Manifold.batch_hull([post, web]))
    return g.union_all(shapes) ^ shell.monolith(p, lay)


def facet_boss(p):
    # Widen the gusset and flatten the roof of larger horizontal holes together.
    step = max(0.0, (p.insert_hole_d - 3.1) / 0.1)
    return tuple(round(x, 3) for x in (3.23 + 0.25 * step, 3.40 + 0.12 * step, 1.15 - 0.10 * step))


def base(p, lay, m):
    bosses = base_pillars(p, lay)
    r = p.insert_hole_d / 2
    point = Manifold.cylinder(r + 0.05, r, 0, 64).translate((0, 0, p.insert_depth - 0.01))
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
        holes += g.move(pocket(p, v), *deck)
    m += supports(p, lay)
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
    return [(-6.2, -11.5, 10.0, -1), (5.3, -11.5, 7.0, -1)]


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


def battery(p):
    w, length = p.aa_size
    a, b, c = p.aa_lug
    # Represent the exposed root by a narrow web, keeping the gauge printable.
    root = length / 2 + p.lug_setback
    return (g.prism(g.rect(0, 0, w, length), 0, p.aa_height)
            + g.box(-1, 1, length / 2 - .1, root + .1, 0, c)
            + g.prism(g.rect(0, root + b / 2, a, b), 0, c)
            + negative_tab(p))


def negative_tab(p):
    """Gauge the entire space beneath the provisional tab for a flat print."""
    w, reach, height = p.minus_tab
    y = -p.aa_size[1]/2
    return g.box(-w/2, w/2, y-reach, y+.1, 0, height)


def cradle(p):
    w, length = p.aa_size
    x, y = p.aa_xy
    outline = g.rect(x, y, w + 3.2, length + 3.2)
    return g.prism(outline, p.foot_h - 0.1, p.foot_h + 1.6)


def battery_exit(p, lay, negative=False):
    x, y = p.aa_xy
    if negative:
        dx, dy = p.minus_channel
        return x + dx, y - p.aa_size[1]/2 - dy, 1
    # Same physical lug PCB, face up in both halves. Undo the final reflection.
    sign = 1 if lay.side == "left" else -1
    y += p.aa_size[1] / 2 + p.lug_setback + p.lug_wire_xy[1]
    return x + sign * p.battery_channel_offset, y - p.battery_channel_forward, sign


def strain_relief(p, lay, foot, negative=False):
    """Two independently rooted jaws. A lacing hole in each backs up the snap."""
    x, y, sign = battery_exit(p, lay, negative)
    bore = p.battery_wire_d/2 + p.battery_channel_gap
    edge = bore + p.battery_channel_wall
    low, high = p.battery_clips
    half = p.battery_throat/2
    # The feed turns up below the lower bond. Grow both ribs at 45 degrees
    # from the cradle, leaving the full swept lug width clear at the floor.
    base = .20 if negative else -.03
    lift = 8.0 if negative else 5.4
    width = 2.90
    tip = high[1]
    root = g.box(base, edge, -3.7, 3.7, 1.55, lift)
    cap = g.box(-width, edge, -3.7, 3.7, lift + width + base, tip)
    post = Manifold.batch_hull([root ^ g.box(-4, 4, -4, 4, lift-.2, lift), cap]) + root
    if negative:
        # The tab lead enters from +y. The opposite rib can be full width
        # from the bed, so the lower tie eye never starts in mid-air.
        post += g.box(-width, edge, -3.7, -half, 1.6, tip)
    # Each jaw has its own bonding area and through eye. Relieve the entry
    # between the two heights to avoid one long stiff snap.
    split = g.box(-4, 4, -half, half, 1., tip+.1)
    bore_cut = shaft(2*bore, 1, tip+.1)
    entry = g.box(-4, 4, -bore, bore, 1, low[0]-.25)
    if negative:
        entry += g.box(-4, .26, -1.18, 1.30, 1, 8.55)
    else:
        entry += g.box(-4, .50, -1.18, 1.30, 1, 5.9)
    for z0, z1 in ((low[1], high[0]), (tip, tip+.4)):
        entry += g.box(-4, 4, -bore, bore, z0, z1-.24)
    for sense, (z0, z1) in zip((-1, 1), p.battery_clips, strict=True):
        z = (z0+z1)/2
        # Self-supporting gable. Thread the two cords before routing the lead.
        wall = g.section([(-1.68,z-.48), (-.78,z-.48), (-.78,z+.12),
                          (-1.23,z+.57), (-1.68,z+.12)])
        hole = g.prism(wall, *sorted((0., -sense*4.))).rotate((90, 0, 0))
        post -= hole
    post -= split + bore_cut + entry
    # Two separate gussets rooted in the tray/foot, ending below the rear
    # seat. The front pair reaches the transverse wall beside the terminal.
    flare = 6.4 if negative else 4.65
    stop = 8.5 if negative else 7.45
    gusset = g.box(base, flare, -3.7, 3.7, 1.6, stop)
    if negative:
        gusset += Manifold.batch_hull([
            g.box(1., flare, -3.7, 3.7, stop-.1, stop),
            g.box(1., edge, -3.7, 3.7, 11.9, 12.),
        ])
    post += gusset - (entry + split + bore_cut)
    if sign < 0:
        post = post.mirror((1, 0, 0))
    # Face the free end of the wire toward the open notch at the bottom.
    if not negative:
        foot -= g.box(x-1.32, x+1.32, y-1.22, y+1.45, 2.9, 6.2)
    return foot + post.translate((x,y,0))


def foot(p, lay, m):
    x, y = p.aa_xy
    w, length = p.aa_size
    z = p.aa_floor
    m += cradle(p) + rear_seat(p, lay)
    m -= g.prism(g.rect(x, y, w + 2 * p.aa_play, length + 2 * p.aa_play), z - p.aa_tape, p.foot_h + 3)
    root = y + length / 2 + p.lug_setback
    end = root + p.aa_lug[1]
    half = p.aa_lug[0] / 2 + p.aa_play + p.lug_wrap + .25
    m -= g.box(x - half, x + half, root - .85, end + p.lug_end_relief,
               z - p.lug_floor_relief, p.foot_h + 3)
    # Keep two perimeters between the finger recess and the rear counterbore.
    m -= shaft(5, z, p.foot_h + 3, (x - 0.30, y + length / 2 + 5.70))
    m -= g.prism(g.rect(x + 3, y + length / 2 + 5, 7, 2.6), z + 1.6, p.foot_h + 3)
    opening = g.grow(
        (
            base_pillars(p, lay) + deck_lugs(p, lay) + (supports(p, lay) ^ g.box(-2, 15, -25, 25, 5, 10))
        ).project(),
        0.20,
        True,
    )
    m -= g.prism(opening, p.foot_h, 65)
    # Break the locating rib only under the webs and the rear board seats.
    skirt = shell.monolith(p, lay) - shell.cavity(p, lay)
    rim = skirt ^ g.box(-5, 120, -60, 60, p.foot_h, p.foot_h + 1.7)
    m -= g.prism(g.grow(rim.project(), 0.11, True), p.foot_h, p.foot_h + 1.7)
    if lay.side == "left":
        for x, y in p.clamp_screws:
            pad = g.move(g.box(x - 3.8, x + 3.8, y - 3.85, y + 4.82, 0, 13.25), *shell.ball_cup_frame(p, lay))
            m -= g.prism(pad.project(), p.foot_h, p.foot_h + 3.0)
        # Lower only the hidden part of the lip beneath the strap.
        seats = corner_keepers(p, washer(p), clamp(p))["clamps"]
        recess = g.move(seats, *shell.ball_cup_frame(p, lay)).project()
        m -= g.prism(g.grow(recess, 0.5, True), p.foot_h - 0.52, p.foot_h + 3.0)
    # Front terminal and the lead leaving it. Do not cut the three roads
    # behind the front M2 counterbore or the full-height box locating corners.
    x, y = p.aa_xy
    tab_w, reach, _ = p.minus_tab
    front = y - length/2
    m -= g.box(x-tab_w/2-.9, x+tab_w/2+.9, front-reach-.9, front+.95, z-.4, 10)
    m -= g.box(x+1, x+7.5, front-5.2, front+.1, z+3.6, 10)
    m = strain_relief(p, lay, m)
    m = strain_relief(p, lay, m, True)
    m -= bottom_holes(p)
    return m - g.move(repeated(pilot(p, p.insert_depth), p.rear_screws), *rear_frame(p, lay))


def washer(p):
    # Print both clamps head down. The annular foot bears on the FR4.
    return shaft(9.6, 0, 4.6) - shaft(6.8, 1.92, 5) - shaft(p.m2_clear_d, -0.1, 5)


def clamp(p):
    # The bolt pulls the toe against the module. The heel clears the boss.
    return g.box(-3.0, 3.0, -2.9, 9.85, 0, 3.0) - shaft(p.m2_clear_d, -0.1, 4)


def corner_keepers(p, cap, strap):
    h = parts.ball_cup_flange_top_z(p)
    return dict(
        washer=repeated(cap.mirror((0, 0, 1)), p.corner_screws, 8.4),
        clamps=repeated(strap.mirror((0, 0, 1)), p.clamp_screws, h + 3),
    )
