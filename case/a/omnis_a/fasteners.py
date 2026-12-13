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
        p.backing_t - p.seat_t,
        p.pcb_t + p.backing_t,
        5,
        True,
    )
    add(
        "プレート", "plate", "base", p.deck_screws, deck, p.backing_t - p.seat_t, 2.6 + p.backing_t, 6, True
    )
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


def mounting_holes(p, screws, locators):
    return g.union_all(
        [disc(q, p.m2_clear_d) for q in screws] + [disc(q, p.dowel_d + 2 * p.dowel_gap) for q in locators]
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


def hook(p, released=False):
    # Draw the section in u,w. A 0.75 mm return enters the wall pocket.
    points = [
        (75.33, p.backing_t - p.seat_t),
        (75.33, -15.2),
        (76.0, -15.2),
        (77.0, -13.8),
        (77.0, -13.44),
        (76.25, -12.54),
        (76.25, p.backing_t - p.seat_t),
    ]
    if released:
        points = [(x - max(0, -z - p.seat_t) * 0.103, z) for x, z in points]
    shape = g.prism(g.section(points), -2.7, 2.7).rotate((90, 0, 0))
    # The upper end of the root must leave the adjacent switch clip open.
    # Widen the return gradually from the three-layer backing.
    shape -= g.box(74, 78, 1.85, 3.0, -4, 0) ^ g.convex(
        [g.Plane.through((0, -1.0, -1.0), (75.0, 1.85, -2.4))]
    )
    return repeated(shape, [(0, y) for y in p.hook_centres])


def release(p, lay, body):
    # Use the actual printed tongues. Apply the small release displacement
    # below the root and leave the plate face and all keys stationary.
    r, o = shell.frame(p, lay)
    slot = repeated(g.box(74.95, 77.2, -2.8, 2.8, -15.4, -p.seat_t), [(0, y) for y in p.hook_centres])
    local = g.move(body, r.T, -r.T @ o)
    tabs = local ^ slot
    shear = np.array([[1.0, 0, 0.103], [0, 1, 0], [0, 0, 1]])
    return g.move((local - slot) + g.move(tabs, shear, np.array([p.seat_t * 0.103, 0, 0])), r, o)


def plate_back(p, m):
    # Two parts clamped through one continuous planar interface. Keep the clip
    # lands and wells on the face part and print the integral keys pointing up.
    join = -p.seat_t + p.backing_t
    m -= g.box(-120, 120, -120, 120, -20, -p.seat_t)
    sites = p.plate_screws + p.deck_screws
    holes = repeated(pilot(p, p.insert_depth).mirror((0, 0, 1)), sites, join)
    holes += repeated(shaft(p.m2_clear_d, -1, 0.01), sites, join)
    pin = shaft(p.dowel_d, -1.1, 0.05)
    pin += Manifold.cylinder(0.3, p.dowel_d / 2 - 0.3, p.dowel_d / 2, 64).translate((0, 0, -1.4))
    return g.weld((m - holes) + repeated(pin, p.plate_locators, -p.seat_t) + hook(p))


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
            top = h - (35.2 if lay.side == "left" else 36.0)
            root = g.box(x + 18.0, x + 20.0, 43.55, 44.0, top - 2.0, top)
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
            pad = g.box(x - 3.23, x + 3.23, y - 3.4, y + 4.55, 0, 13.0)
            support = g.move(pad, *face)
            foot = g.prism(support.project(), p.foot_h, p.foot_h + 0.1)
            block = Manifold.batch_hull([support, foot]) ^ shell.monolith(p, lay)
            limit = g.move(g.box(-40, 40, -55, y + 4.55, -20, 13.0), *face)
            m += block ^ limit ^ g.box(-10, 150, -60, 60, p.foot_h, 50)
            holes += g.move(crown(p, p.insert_depth, slope=1.15).translate((x, y, 13.0)), *face)
    for y in p.hook_centres:
        r, o = deck
        # Bridge between the two cheeks at constant print height. The
        # 45-degree inside face guides the spring into the undercut.
        x, _, z = o + r @ [76.4, y, -11.85]
        # A pair of 45° webs carries a pitched pocket, with no flat ceiling.
        reach = 6.9 if lay.side == "left" else 5.0
        root = g.box(x - 10, x + 12.0, y - reach, y + reach, z - 16.0, z + 7.45)
        rail = root ^ g.convex([g.Plane.through((-1, 0, -1), (x, y, z))])
        sides = []
        for sign in (-1, 1):
            surface = g.Plane.through((0, -sign, -1), (x, y, z + 2.64))
            ramp = g.Plane.through((-1, 0, -1), (x + 2.8, y, z))
            shoulder = g.Plane.through((0, -sign, 0), (x, y + sign * 3.3, z))
            sides += [rail ^ g.convex([surface]), rail ^ g.convex([ramp, shoulder])]
        m += g.union_all(sides) ^ shell.monolith(p, lay)
        holes += g.convex([g.Plane.through((1, 0, 1), (x + 0.02, y, z))]) ^ g.move(
            g.box(72, 78.5, y - 3.8, y + 3.8, -12.1, -1.5), *deck
        )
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


def rear_parts(p):
    t = p.pcb_t
    uw, ud, uh = p.usb_size
    x = p.switch_x
    parts = [
        g.prism(g.rect(0, -ud / 2, uw, ud), t, t + uh),
        g.prism(g.rect(x, -1.5, 6, 3), t, t + 2.5),
        g.box(x - 2, x + 2, -0.1, p.switch_reach, t + 0.45, t + 2.05),
    ]
    for cx, y, width, _ in rear_ports():
        parts.append(g.prism(g.rect(cx, y, width, 4.25), t, t + 2.95))
    # The knob narrows towards its bottom so its underside prints at 45°.
    toe = g.convex([g.Plane.through((0, 1, -1), (x, p.switch_reach, t + 1.9))])
    parts[2] ^= toe
    return g.union_all(parts)


def rear_board(p):
    outline = g.rect(0.0, -7.0, 35.0, 14.0)
    holes = mounting_holes(p, p.rear_screws, p.rear_locators)
    for side in (-1, 1):
        outline -= g.rect(17.5 * side, -13.6, 4.6, 3.8)
    return g.prism(outline - holes, 0, p.pcb_t) + rear_parts(p)


def rear_seat(p, lay):
    d = p.insert_boss_d
    z = p.foot_h - p.rear_origin[2]
    bosses = repeated(shaft(d, z - 0.2, 0), p.rear_screws + p.rear_locators)
    seats = bosses + register(p, p.rear_locators)
    return g.move(seats, *rear_frame(p, lay))


def switch_window(p, lay):
    # The middle channel is open to the bottom for vertical assembly.
    x = p.switch_x
    points = []
    for y, extra in ((-1, 0), (1.4, 0), (3.0, 1.6)):
        for sign in (-1, 1):
            points.extend(
                [
                    (x + sign * (5.0 + extra), y, 0.6 - extra),
                    (x + sign * (5.0 + extra), y, 5.4 + extra),
                    (x + sign * 1.5, y, 9.0 + 2 * extra),
                ]
            )
    mouth = Manifold.batch_hull([Manifold.hull_points(np.array(points[:12], float))])
    mouth += Manifold.hull_points(np.array(points[6:], float))
    return g.move(mouth + g.box(x - 3.8, x + 3.8, -1, 5, -4, 3), *rear_frame(p, lay))


def battery(p):
    w, length = p.aa_size
    a, b, c = p.aa_lug
    return g.prism(g.rect(0, 0, w, length), 0, p.aa_height) + g.prism(
        g.rect(0, length / 2 + b / 2, a, b), 0, c
    )


def cradle(p):
    w, length = p.aa_size
    x, y = p.aa_xy
    outline = g.rect(x, y, w + 3.2, length + 3.2)
    return g.prism(outline, p.foot_h - 0.1, p.foot_h + 1.6)


def foot(p, lay, m):
    x, y = p.aa_xy
    w, length = p.aa_size
    z = p.aa_floor
    m += cradle(p) + rear_seat(p, lay)
    m -= g.prism(g.rect(x, y, w + 2 * p.aa_play, length + 2 * p.aa_play), z - p.aa_tape, p.foot_h + 3)
    m -= g.prism(g.rect(x, y + length / 2 + 3, p.aa_lug[0] + 2 * p.aa_play, 7.0), z, p.foot_h + 3)
    m -= shaft(5, z, p.foot_h + 3, (x, y + length / 2 + 6))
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
            pad = g.move(
                g.box(x - 3.5, x + 3.5, y - 3.6, y + 4.75, 0, 13.25), *shell.ball_cup_frame(p, lay)
            )
            m -= g.prism(pad.project(), p.foot_h, p.foot_h + 3.0)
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
