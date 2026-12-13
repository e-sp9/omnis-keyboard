"""M2 interfaces in millimetres. Joint +Z points out of the insert, towards the tool."""

from dataclasses import dataclass
from functools import lru_cache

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
    bore = shaft(d, -depth, .05)
    lead = Manifold.cylinder(c + .02, d / 2, d / 2 + c + .02, 64)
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
        return self.world(shaft(2, self.grip - self.length, self.grip + .1)
                          + shaft(4, self.grip, self.grip + 2))

    def brass(self, p):
        # Show the insert in the pilot without modelling displaced plastic.
        return self.world(shaft(p.insert_hole_d, -int(self.depth), 0) - shaft(2, -5, .1))

    def driver(self):
        z = self.grip + 2
        return self.world(shaft(3.5, z, z + 35) + shaft(6, z + 35, z + 115))


def saddle_sites(p):
    from .left_corner import mounts
    return [(x, y - 3.90) for _, x, y in mounts(p)]


def rear_frame(p, lay):
    # Use one physical PCB. Undo the final reflection of the right-hand STL.
    return np.diag([-1. if lay.side == 'right' else 1., 1., 1.]), np.array(p.rear_origin)


def optical_mount(p):
    from . import fixtures as f
    return g.rot_x(90), np.array([0., f.board_plane(p), p.ball_z])


def joints(p, lay):
    from . import fixtures as f
    groups = []

    def add(group, host, mate, sites, frame, z, grip, length, reverse=False, short=False):
        r, o = frame
        for x, y in sites:
            groups.append(Joint(group, host, mate, o + r @ [x, y, z],
                                r @ g.rot_x(180) if reverse else r,
                                p.insert_short_depth if short else p.insert_depth, grip, length))

    deck = shell.frame(p, lay)
    add('底面', 'base', 'foot', p.base_screws, (np.eye(3), np.zeros(3)), p.foot_h,
        p.foot_h - p.m2_head_depth, 7, True)
    add('主基板', 'plate', 'main_pcb', p.plate_screws, deck, -p.seat_t, p.pcb_t, 5, True, True)
    add('プレート', 'plate', 'base', p.deck_screws, deck, -p.seat_t, 3., 6, True, True)
    add('背面', 'foot', 'rear_pcb', p.rear_screws, rear_frame(p, lay), 0., p.pcb_t, 6)
    if lay.side == 'right':
        r, o = f.optical_frame(p)
        a, b = optical_mount(p)
        add('光学', 'foot', 'ball_pcb', p.optical_screws, (r @ a, o + r @ b), 0., p.pcb_t, 5, True, True)
    else:
        face = shell.ball_cup_frame(p, lay)
        add('コーナー基板', 'corner_module', 'washer', p.corner_screws, face, 6.2, 2.2, 6)
        add('押さえ', 'corner_module', 'saddle', saddle_sites(p), face, 10.5,
            p.encoder_head_z - p.encoder_seat_gap - 10.5, 14)
        add('ファセット', 'corner_module', 'clamps', p.clamp_screws, face,
            parts.ball_cup_flange_top_z(p), 3., 7)
    return groups


def repeated(body, sites, z=0):
    return g.union_all(body.translate((x, y, z)) for x, y in sites)


def mounting_holes(p, screws, locators):
    return g.union_all([disc(q, p.m2_clear_d) for q in screws]
                       + [disc(q, p.dowel_d + 2 * p.dowel_gap) for q in locators])


def register(p, locators):
    return repeated(shaft(p.dowel_d, -.05, p.pcb_t - .2), locators)


def plate_back(p, m):
    # Machine a common flat back. Separate press-fit dowels allow this face to
    # stay on the print bed, preserving the tested direction of all clip ledges.
    m -= g.box(-120, 120, -120, 120, -10, -p.seat_t)
    holes = repeated(pilot(p, p.insert_short_depth).rotate((180, 0, 0)),
                     p.plate_screws + p.deck_screws, -p.seat_t)
    holes += repeated(shaft(p.dowel_d, -.05, 2.6), p.plate_locators, -p.seat_t)
    return g.weld(m - holes)


def deck_lugs(p, lay):
    # The original tapered high-side shoulder remains the register. Grow two
    # low-side flanges from the nearest outer wall on a triangular web.
    r, o = shell.frame(p, lay)
    z = -p.seat_t
    out = []
    for x, y in p.deck_screws:
        tab = g.prism(g.rect(x, y, 7., 6.4), z - 3, z)
        root = g.prism(g.rect(-13.0, y, 5.8, 6.4), z - 3, z)
        flange = Manifold.batch_hull([tab, root])
        flange -= shaft(p.m2_clear_d, z - 4, z + .1, (x, y))
        flange = g.move(flange, r, o)
        shoulder = g.move(root, r, o)
        foot = shoulder.translate((0, 0, -7))
        web = Manifold.batch_hull([shoulder, foot, g.move(
            g.prism(g.rect(x - 2.8, y, 1., 6.4), z - 3, z), r, o)])
        # The low wall lies beyond the projected edge of the plate insert.
        q = o + r @ [x - 1.0, y, z - 1.6]
        anchor = g.box(-2., q[0], y - 3.2, y + 3.2, p.foot_h, q[2])
        if y < 0:
            anchor += g.box(2.0, 6.8, -41., y + .2, p.foot_h, q[2])
        out.append(flange + web + anchor)
    clip = shell.monolith(p, lay) ^ g.box(-10, 120, -50, 50, p.foot_h, 110)
    above = g.move(g.box(-60, 100, -60, 60, z, 50), r, o)
    return (g.union_all(out) ^ clip) - above


def base_pillars(p, lay):
    z, d = p.foot_h, p.insert_boss_d
    shapes = []
    for q, end in zip(p.base_screws, [(24,-43), (28.5,45), (94,35)], strict=True):
        post = shaft(d, z, z + 7.8, q)
        web = shaft(d, z, z + 7.8, end)
        shapes.append(Manifold.batch_hull([post, web]))
    return g.union_all(shapes) ^ shell.monolith(p, lay)


def base(p, lay, m):
    bosses = base_pillars(p, lay)
    r = p.insert_hole_d / 2
    point = Manifold.cylinder(r + .05, r, 0, 64).translate((0, 0, p.insert_depth - .01))
    holes = repeated(pilot(p, p.insert_depth).rotate((180, 0, 0)) + point, p.base_screws, p.foot_h)
    m += bosses + deck_lugs(p, lay)
    deck = shell.frame(p, lay)
    for x, y in p.deck_screws:
        for d, low, high in ((p.m2_clear_d, -3.1, .1), (p.m2_head_d, -15., -3.)):
            t = d / (2 * np.sqrt(2))
            crown = g.section([(t,-t), (2*t,0), (t,t)])
            section = disc((0,0), d) + crown
            cut = g.prism(section.translate((x,y)), low-p.seat_t, high-p.seat_t)
            m -= g.move(cut, *deck)
    if lay.side == 'left':
        for x, y in p.clamp_screws:
            pad = g.box(x - 3.2, x + 3.2, y - 6.65, y - 3.50, 1.55, 4.8)
            support = g.move(pad, *shell.ball_cup_frame(p, lay))
            foot = g.prism(support.project(), p.foot_h, p.foot_h + .1)
            block = Manifold.batch_hull([support, foot]) ^ shell.monolith(p, lay)
            # Stop the gusset flush at the clamp bearing surface.
            limit = g.move(g.box(-40, 40, -50, 40, -20, 4.8), *shell.ball_cup_frame(p, lay))
            m += block ^ limit
    return m - holes


def bottom_holes(p):
    # Two one-layer, orthogonal slit bridges leave a flat bearing face.
    z = p.m2_head_depth
    r, a = p.m2_head_d / 2, p.m2_clear_d / 2
    relief = shaft(2 * r, -1, z)
    relief += shaft(2 * r, z - .1, z + p.layer) ^ g.box(-r, r, -a, a, 0, z + 1)
    relief += g.box(-a, a, -a, a, z - .1, z + 2 * p.layer)
    return repeated(relief + shaft(2 * a, 0, p.foot_h + 1), p.base_screws)


def rear_parts(p, clearance=False):
    t = p.pcb_t
    uw, ud, uh = p.usb_size
    # +Y is the rear. Board and connectors stop short of the inside wall.
    parts = [g.prism(g.rect(0, -ud / 2, uw, ud), t, t + uh),
             g.prism(g.rect(11, -1.5, 6, 3), t, t + 2.5),
             g.prism(g.rect(11, .1, 4, 1.0), t + .45, t + 2.05)]
    for x, width in [(-6.2, 10), (5., 7)]:
        parts.append(g.prism(g.rect(x, -10.35, width, 2.8), t, t + (7 if clearance else 2.6)))
    return g.union_all(parts)


def rear_board(p):
    outline = g.rect(0., -6.3, 35.0, 12.6)
    holes = mounting_holes(p, p.rear_screws, p.rear_locators)
    return g.prism(outline - holes, 0, p.pcb_t) + rear_parts(p)


def rear_seat(p, lay):
    d = p.insert_boss_d
    z = p.foot_h - p.rear_origin[2]
    bosses = repeated(shaft(d, z - .2, 0), p.rear_screws + p.rear_locators)
    seats = bosses + register(p, p.rear_locators)
    return g.move(seats, *rear_frame(p, lay))


def switch_window(p, lay):
    profile = g.section([(6.9,1.3),(15.1,1.3),(15.1,4.1),(11.,8.4),(6.9,4.1)])
    slot = g.prism(profile, -5, 1).rotate((90,0,0))
    return g.move(slot, *rear_frame(p, lay))


def battery(p):
    w, length = p.aa_size
    a, b, c = p.aa_lug
    return (g.prism(g.rect(0, 0, w, length), 0, p.aa_height)
            + g.prism(g.rect(0, length / 2 + b / 2, a, b), 0, c))


def cradle(p):
    w, length = p.aa_size
    x, y = p.aa_xy
    outline = g.rect(x, y, w + 3.2, length + 3.2)
    return g.prism(outline, p.foot_h - .1, p.foot_h + 1.6)


def foot(p, lay, m):
    x, y = p.aa_xy
    w, length = p.aa_size
    z = p.aa_floor
    m += cradle(p) + rear_seat(p, lay)
    m -= g.prism(g.rect(x, y, w + .4, length + .4), z, p.foot_h + 3)
    m -= g.prism(g.rect(x, y + length / 2 + 3, p.aa_lug[0] + .6, 6.5), z, p.foot_h + 3)
    m -= shaft(5, z, p.foot_h + 3, (x, y + length / 2 + 6))
    m -= g.prism(g.rect(x + 3, y + length / 2 + 5, 7, 2.6), z + 1.6, p.foot_h + 3)
    opening = g.grow((base_pillars(p, lay) + deck_lugs(p, lay)).project(), .20, True)
    m -= g.prism(opening, p.foot_h, 65)
    # Break the locating rib only under the webs and the rear board seats.
    skirt = shell.monolith(p, lay) - shell.cavity(p, lay)
    rim = skirt ^ g.box(-5, 120, -60, 60, p.foot_h, p.foot_h + 1.7)
    m -= g.prism(g.grow(rim.project(), .11, True), p.foot_h, p.foot_h + 1.7)
    m -= bottom_holes(p)
    return m - g.move(repeated(pilot(p, p.insert_depth), p.rear_screws), *rear_frame(p, lay))


def washer(p):
    # Print both clamps head down. The annular foot bears on the FR4.
    return (shaft(9.6, 0, 4.6) - shaft(6.8, 2.2, 5)
            - shaft(p.m2_clear_d, -.1, 5))


def clamp(p):
    # Heel over the bezel. The long toe bears on the back of the window.
    bridge = g.box(-2.9, 2.9, -6.6, 2.7, 0, 3)
    toe = g.box(-2.9, 2.9, -6.6, -3.55, 2.9, parts.ball_cup_flange_top_z(p) + 3 - 4.8)
    return (bridge + toe) - shaft(p.m2_clear_d, -.1, 4)


def corner_keepers(p, cap, strap):
    h = parts.ball_cup_flange_top_z(p)
    return dict(washer=repeated(cap.mirror((0, 0, 1)), p.corner_screws, 8.4),
                clamps=repeated(strap.mirror((0, 0, 1)), p.clamp_screws, h + 3))
