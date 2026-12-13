"""Left controls. The printable bezel lies face down, with +z pointing into the case."""

from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, Manifold

from . import fasteners, fixtures as f, geom, parts, shell
from .layout import Key


def click_key(p, name="click", u=0.0, v=0.0, rot=180.0, turn=-90.0):
    """1.75u click. The same cap as keycap_space.stl (tall profile, symmetric cross)."""
    w = p.click_w * p.pitch - (p.pitch - p.cap)
    return Key(name, "thumb", u, v, rot=rot, cap_w=w, cap_d=p.cap, turn=turn)


def voice_key(p, name="voice", u=0.0, v=0.0, rot=0.0, turn=0.0):
    """14 mm voice key. The same low cap as keycap_voice.stl; on the corner the switch is not sunk."""
    return Key(name, "voice", u, v, rot=rot, cap_w=p.voice_cap, cap_d=p.voice_cap, turn=turn)


ENCODER_SAG = 0.10  # extra clearance of the corner board below the daughterboard (mm)


def keys(p):
    make = {"click": click_key, "voice": voice_key}
    return tuple(make[kind](p, name, x, y, rot, turn) for name, kind, x, y, rot, turn in p.corner_keys)


def clicks(p):
    return tuple(k for k in keys(p) if k.kind != "voice")


def switch_turn(k):
    # Keep the wide cap horizontal. The square switch body can turn under its cross stem.
    return k.turn


def rig(p):
    """Datums of the encoder retainer: the dial axis x and the card datum y (crossbar and shoes)."""
    return p.dial_x, p.encoder_card_y


def mounts(p):
    """Retainer pin axes as (sign, x, y): y is the pin-head face. Left is -1, right +1."""
    return tuple(
        (sign, p.dial_x + sign * dx, p.dial_y + dy)
        for sign, dx, dy in zip((-1, 1), p.encoder_mount_x, p.encoder_mount_dy, strict=True)
    )


def mount(p, sign):
    return next(m for m in mounts(p) if m[0] == sign)[1:]


def mount_span(p):
    return sum(p.encoder_mount_x)


def shaft_key(p, gap=0.0, flat_gap=0.0):
    # Alps EC12E-085 STEP. The D bore at h=8.25 has R1.55 and a chord
    # between (±1.4491, +0.55). The last 0.20 mm is an entry chamfer.
    disk = CrossSection.circle(p.dial_socket_d / 2 - gap, 96)
    return disk - geom.rect(0, p.dial_flat_y - flat_gap + 2, 6, 4)


def outer_shaft(p, radial=0., flat=0.):
    circle = CrossSection.circle(p.dial_axle_d / 2 + radial, 192)
    return circle - geom.rect(0, p.dial_outer_flat_y + flat + 2, 8, 4)


def dial_print(p, solid):
    """Involution between assembly and printing. Both the skirt and key grow upwards."""
    return solid.mirror((0, 0, 1)).translate((0, 0, p.dial_t))


def dial(p):
    angles = np.arange(p.dial_teeth * 2) * np.pi / p.dial_teeth
    radii = p.dial_d / 2 - (np.arange(len(angles)) % 2) * p.dial_knurl
    rim = geom.section(
        np.column_stack((radii * np.cos(angles), radii * np.sin(angles)))
    )
    # The end of the shaft seats directly against the annulus at z=0.
    bore = outer_shaft(p, p.dial_radial_gap, p.dial_flat_gap)
    low = -p.dial_engagement
    ceiling = 0.
    skirt = CrossSection.circle(p.dial_hub_d / 2, 96)
    disk = geom.prism(rim, 0, p.dial_t) + geom.prism(skirt, low, 0.1)
    disk -= geom.prism(bore, low - 0.1, ceiling)
    return disk + geom.prism(shaft_key(p, p.dial_key_gap, p.dial_inner_flat_gap), low, ceiling + 0.05)


def encoder(p):
    """Separate upright printed gauge. Its horizontal daughterboard keys the pocket."""
    w, d, h = p.encoder_whd
    bw, bd, t = p.encoder_board
    # Chamfer the front two corners clear of the click terminals.
    x, y, c = bw/2, p.encoder_front, 2.8
    body = geom.prism(geom.section([(-x,y-bd), (x,y-bd), (x,y-c),
                                    (x-c,y), (c-x,y), (-x,y-c)]), 0, t)
    # Solid gauge fills the recess between the two feet, so its bottom
    # prints flat. Test the actual stepped package separately on the STL.
    body += f.patch(0, 0, w, d, t - 0.05, t + h)
    body += f.patch(0, 0, 14., 2., t - 0.02, t + 5.6)
    body += fasteners.shaft(6.70, t + 5, t + p.encoder_shoulder)
    body += geom.prism(outer_shaft(p), t + h, t + p.encoder_tip)
    return body - geom.prism(shaft_key(p), t + 2.3, t + p.encoder_tip + 0.05)


def dial_frame(p):
    # +z in the dial frame maps exactly to desk vertical.
    r = geom.rot_x(-(90.0 + p.facet_elev))
    depth = p.dial_d / 2 * np.cos(np.radians(p.facet_elev)) - p.dial_projection
    mid = np.array(
        [
            p.dial_x,
            p.dial_y - p.dial_register_drop,
            depth + p.dial_t / 2 * np.sin(np.radians(p.facet_elev)),
        ]
    )
    lift = p.encoder_tip - (p.encoder_whd[2] + p.encoder_neck)
    return r, mid + r[:, 2] * (lift - p.dial_t / 2)


def encoder_transform(p):
    r, o = dial_frame(p)
    return r, o - r[:, 2] * (p.encoder_board[2] + p.encoder_tip)


def encoder_leads(p):
    """Short flexible lead bundle from the edge of the horizontal card to the corner PCB."""
    r, o = encoder_transform(p)
    _, depth, thickness = p.encoder_board
    a = o + r @ [p.encoder_lead_x, p.encoder_front - depth, thickness / 2]
    start = np.arctan2(-r[2, 1], -r[1, 1])
    angles = np.linspace(start, 1.5 * np.pi, 64)
    arc = a + p.encoder_lead_radius * np.column_stack(
        (
            np.zeros_like(angles),
            np.sin(angles) - np.sin(start),
            np.cos(start) - np.cos(angles),
        )
    )
    b = arc[-1].copy()
    b[2] = p.corner_datum + p.pcb_t
    # A tangent S-bend offsets the landing pad past the turned voice socket.
    t = np.linspace(0, 1, 41)
    tail = arc[-1] + t[:, None] * (b - arc[-1])
    tail[:, 1] += p.encoder_lead_offset * (1 - np.cos(np.pi * t)) / 2
    b = tail[-1]
    path = np.vstack((arc, tail[1:]))
    tube = f.cable_tube(path, p.wire_d)
    # Only trim the ends, where the bundle lands on the two solder pads.
    for pos, normal in ((a, r[:, 1]), (b, np.array([0, 0, -1]))):
        trim = geom.convex([geom.Plane.through(-normal, pos)])
        tube -= trim ^ Manifold.cube((p.wire_d + 0.4,) * 3, True).translate(pos)
    return path, tube


def sockets(p):
    # Component face is +z. Rotating the physical key 180° about y reverses x.
    housing = f.socket_body(p).mirror((1, 0, 0)).translate((0, 0, -f.main_datum(p)))
    return geom.union_all(
        housing.rotate((0, 180, k.rot + switch_turn(k))).translate((k.u, k.v, p.corner_datum))
        for k in keys(p)
    )


def sk2_pad(p):
    key = clicks(p)[1]
    # Rev C pad 1, local (8.575, -3.75) on the B side.
    return geom.rect(key.u - 3.75, key.v - 8.575, 2.6, 2.6)


def board_outline(p):
    lands = [geom.rect(k.u, k.v, 15.6, 16.0) for k in keys(p)]
    hull = CrossSection.batch_hull(lands) + geom.grow(sockets(p).project(), 0.55, True)
    hull += geom.grow(sk2_pad(p), p.sk2_margin, True)
    for q in p.corner_screws:
        land = fasteners.disc(q, 10.6)
        hull += CrossSection.batch_hull([land, geom.rect(q[0] * .60, q[1] + 6., 4., 5.)])
    for q in p.corner_locators:
        hull += fasteners.disc(q, 4.)
    hull += geom.rect(*p.corner_fpc[:2], p.corner_fpc[2] + 1.1, p.corner_fpc[3] + 1.1)
    # Board area beside the solder pad where the encoder lead lands.
    lead, _ = encoder_leads(p)
    hull += geom.rect(lead[-1][0] - 4.5, lead[-1][1] - 5.5, 9, 4)
    # The PCB outline clears the encoder even at the end of its measured seating play.
    # Under the daughterboard it also leaves 0.10 mm down the bezel for the loaded retainer.
    enc = geom.move(encoder(p), *encoder_transform(p))
    near = enc ^ geom.box(
        -25, 25, -35, 40, p.corner_datum - 0.4, p.corner_datum + p.pcb_t + 0.4
    )
    near = Manifold.batch_hull([near, near.translate((0, -ENCODER_SAG, 0))])
    holes = geom.union_all(f.switch_holes(p).rotate(k.rot + switch_turn(k)).translate((k.u, k.v))
                           for k in keys(p))
    hull += geom.grow(holes, 1.05, True)
    for q in p.clamp_screws:
        hull -= fasteners.disc(q, p.insert_boss_d + .4)
    return hull - geom.grow(near.project(), .65, True)


def board_print(p):
    holes = geom.union_all(
        f.switch_holes(p).rotate(k.rot + switch_turn(k)).translate((k.u, k.v)) for k in keys(p)
    )
    holes += fasteners.mounting_holes(p, (), p.corner_locators)
    holes += geom.union_all(fasteners.disc(q, p.insert_boss_d + .4) for q in p.corner_screws)
    board = geom.prism(board_outline(p) - holes, 0, p.pcb_t)
    x, y, w, d, h = p.corner_fpc
    return board + f.patch(x, y, w, d, p.pcb_t - 0.02, p.pcb_t + h)



def encoder_saddle(p):
    """A removable crossbar with two broad seats under the daughterboard. Two socket screws load the side tabs."""
    # Drawn about the dial axis. The crossbar and shoes follow the card datum y0;
    # each lug follows its screw bearing surface.
    x0, y0 = rig(p)
    z = p.encoder_head_z - p.encoder_seat_gap
    bridge = geom.box(-9.2, 9.2, y0 - 5.6, y0 + p.encoder_bridge_top, 14.30, z)
    shoe = geom.box(5.3, 9.6, y0 - 10.8, y0 + 0.2, 7.0, z)
    saddle = bridge + shoe + shoe.mirror((1, 0, 0))
    for sign, x, yp in mounts(p):
        a, b = sorted((sign * 8.8, x - x0 + sign * 3.6))
        saddle += geom.box(a, b, yp - (6.5 if sign < 0 else 6.95), yp - .85, 10.5, z)
    # The lead exits through the open side of the bridge when the saddle is withdrawn.
    saddle -= geom.box(
        p.encoder_lead_x - 1.78,
        p.encoder_lead_x + 1.78,
        y0 - 20.3,
        y0 - 2.40 - p.dial_register_drop,
        0,
        32,
    )
    # Remove the tapered ends of the bridge and the feet beyond the bearing surfaces.
    saddle -= geom.box(-5.3, 5.3, y0 - 20.3, y0 - 4.65, 0, 15.9)
    for sign in (-1, 1):
        a, b = sorted((sign * 5.2, sign * 7.5))
        saddle -= geom.box(a, b, y0 - 3.3, y0 + 0.7, 0, 14.30)
    saddle = saddle.translate((x0, 0, 0))
    room = encoder(p).minkowski_sum(Manifold.cube((2 * p.encoder_seat_gap,) * 3, True))
    clearance = geom.move(room, *encoder_transform(p))
    for x, y in fasteners.saddle_sites(p):
        saddle -= fasteners.shaft(p.m2_clear_d, 10., z + .1, (x, y))
    # Clearance under the two banks of soldered leads, leaving the edges seated.
    r, o = encoder_transform(p)
    for x in (-6.6, 6.6):
        saddle -= geom.move(f.patch(x, 0, 3.2, 11, -2.2, .05), r, o)
    saddle -= geom.move(f.patch(0,-7.5, 8., 2.6,-2.2,.05),r,o)
    dial_room = Manifold.cylinder(p.dial_t + 2*p.dial_room, p.dial_d / 2 + .47, p.dial_d / 2 + .47, 96)
    saddle -= geom.move(dial_room.translate((0, 0, -p.dial_room)), *dial_frame(p))
    saddle -= Manifold.batch_hull([clearance, clearance.translate((0, 0, -32))])
    # Clear the solder banks through to the open end.
    for sign in (-1, 1):
        saddle -= f.patch(x0 + sign * 6.6, y0 - 6.2, 3.2, 9.5, 6.9, 16.0)
    saddle -= geom.box(x0-2.35,x0+5.65,y0-6.5,y0-4.,14.,18.9)
    # Chamfer the end nearest J4 on the way out through the bottom.
    clip = geom.Plane.through((1, 1.2, 1.), (x0+9.2, y0+2.55, z))
    tip = geom.box(x0+4, x0+10, y0, y0+6, 13, z+.1)
    return saddle - (tip - geom.convex([clip]))


def saddle_print(p, shape):
    return shape.rotate((180, 0, 0)).translate(
        (0, 0, p.encoder_head_z - p.encoder_seat_gap)
    )



def rear_channel(shape, gap):
    """Straight, open-backed pocket. All parts enter along the bezel normal."""
    cutter = shape.minkowski_sum(Manifold.cube((2 * gap, 2 * gap, 2 * gap), True))
    return Manifold.batch_hull([cutter, cutter.translate((0, 0, 48))])


@lru_cache(maxsize=8)
def module(p, lay):
    bezel = parts.ball_bezel_section(p)
    # Keep the validated snap arms, side ears and lower back ring at their original datums.
    flange = parts.ball_cup_flange_top_z(p)
    shape = parts.ball_arch_section(p, p.ball_flange)
    flare = geom.loft(bezel, p.wall, shape, p.wall + 3.0)
    rear = geom.prism(shape, p.wall + 2.98, flange)
    roof = geom.prism(parts._roof_section(p), -1, flange + 1)
    panel = geom.prism(bezel, 0, p.wall + 0.05) + ((flare + rear) ^ roof)
    panel = (
        panel + parts.ball_snap_detents(p) + f.cup_ears(p) - parts.flex_slot_cutters(p)
    )
    # Lower feet extend the back datum past the pin access and the switch-board recess.
    lx, ly, width, depth = p.corner_lower_land
    for x in (-lx, lx):
        panel += f.patch(x, ly, width, depth, flange - 0.15, parts.ball_cup_back_z(p))
    board = board_outline(p)
    x0, y0 = rig(p)
    panel -= geom.prism(geom.grow(board, p.card_gap, True), p.corner_datum, 50)
    # Open the upper rear notch up to the roof; the face and snap geometry stay seated in the window.
    panel -= geom.box(-41, 41, y0 - 2.3, 40, p.clip_t, 40)
    # Continue the brow into the recessed roof behind the silver window.
    # The back opens towards the case so the assembled dial can slide out.
    front = parts.ball_bezel_section(p)
    wider = geom.grow(front, p.brow_back_flare)
    throat = geom.grow(front, 0.13)
    brow = geom.loft(front, 0, throat, 1.0)
    brow += geom.prism(throat, 0.99, p.wall + 0.01)
    brow += geom.loft(throat, p.wall, wider, p.wall + 0.62)
    brow += geom.prism(wider, p.wall + 0.61, p.brow_depth)
    panel += brow ^ geom.box(-35, 35, y0 - 2.3, 40, 0, p.brow_depth)
    for sign, x, yp in mounts(p):
        panel += fasteners.shaft(7., 1., 10.5, (x, yp-3.9)) if sign<0 else f.patch(x, yp - 3.9, 7.0, 7.0, 1.0, 10.5)
    # Independent straight pockets preserve the full cross section of both pin bearings.
    # A convex hull around both shoes would remove the solid between the shoes and the ears.
    gap = p.card_gap
    pockets = geom.box(
        -9.2 - gap, 9.2 + gap, y0 - 5.6 - gap, y0 + p.encoder_bridge_top + gap, 14.30 - gap, 42
    )
    for sign in (-1, 1):
        lo, hi = sorted((sign * 5.3, sign * 9.6))
        pockets += geom.box(lo - gap, hi + gap, y0 - 10.8 - gap, y0 + 0.2 + gap, 7.0 - gap, 42)
    panel -= pockets.translate((x0, 0, 0))
    for sign, x, yp in mounts(p):
        lo, hi = sorted((x0 + sign * 8.8, x + sign * 4.6))
        panel -= geom.box(lo - gap, hi + gap, yp - 6.95 - gap, yp - .85 + gap, 10.5, 42)
    panel -= geom.prism(geom.grow(board, p.card_gap, True), p.corner_datum, 50)
    for k in keys(p):
        panel -= geom.prism(k.square(p.hole), -1, p.corner_datum + 1)
        for a in range(4):
            notch = geom.rect(0, p.hole / 2, p.clip_w, 2 * p.clip_d)
            panel -= geom.prism(
                notch.rotate(90 * a).translate((k.u, k.v)),
                p.clip_t,
                p.corner_datum + 0.05,
            )
    # Keep the clip seats on the other edges. Open only the encoder-facing
    # end of SK1 and remove the entire insertion sweep of the SK2 land.
    click = clicks(p)[0]
    panel -= geom.box(click.u - 7, click.u + 7, click.v + 6.9,
                      click.v + 7 + p.sk1_relief, -0.1, p.corner_datum + 0.1)
    panel -= geom.prism(geom.grow(sk2_pad(p), p.sk2_margin + p.sk2_fit, True),
                        p.corner_datum, 45)
    # The body and daughterboard register on their front edges. Side walls locate x and y.
    r, o = encoder_transform(p)
    enc = encoder(p)
    panel -= rear_channel(geom.move(enc, r, o), p.card_gap)
    w, d, height = p.encoder_whd
    t = p.encoder_board[2]
    cut = geom.box(-w/2 - .2, w/2 + .2, 5., d/2 + p.encoder_face_gap,
                   t, t + height + .20)
    relief = geom.move(cut, r, o)
    panel -= Manifold.batch_hull([relief, relief.translate((0, 0, 48))])
    r, o = dial_frame(p)
    # Round the swept clearance at the upper corners of the opening.
    actual = Manifold.cylinder(p.dial_t, p.dial_d / 2, p.dial_d / 2, 128)
    rounded = actual.minkowski_sum(Manifold.sphere(p.dial_gap, 64))
    swept = geom.move(rounded, r, o)
    panel -= Manifold.batch_hull([swept, swept.translate((0, 0, 45))])
    # Join the encoder recess, the board pocket under it and the key hole below it above the
    # 1.4 mm clip land, so no thin wall stands on the hole between them.
    below = max(k.v + p.hole / 2 for k in keys(p) if abs(k.u - x0) < 8.55 + p.hole / 2)
    panel -= geom.box(x0 - 8.55, x0 + 8.55, below - 1.5, y0 + 3.7, p.clip_t, 40)
    # Open the two narrow diagonal rims at the lower corners.
    for sign in (-1, 1):
        a, b = sorted((sign * 24, sign * 41))
        panel -= geom.box(a, b, -41, -17, p.corner_datum, 50)
    for x, y in p.corner_screws:
        panel -= fasteners.shaft(10.1, p.corner_datum, 42, (x, y))
        panel += fasteners.shaft(p.insert_boss_d, 1.6, 6.2, (x, y))
    # Clear the narrow lips between the PCB rim, the daughterboard and the clips.
    panel -= geom.box(x0-9.55, x0+9.55, 7.15, 9.75, p.corner_datum, 40)
    panel -= geom.box(14., 16.5, -3.2, -.65, p.corner_datum, 42)
    panel -= geom.box(14., 15.8, -13.5, -12., p.corner_datum, 42)
    x,y,w,d,_ = p.corner_fpc
    panel -= geom.box(x-w/2-.7,x+w/2+.7,y,y+d/2+p.sh_stroke+.7,3.1,35.)
    panel -= geom.box(x-2.8,x+7,y+3.,y+10.15,3.8,35.)
    # Join the two rear pockets and relieve the tip of the ear where it
    # passes the fitted thumb socket during withdrawal.
    panel -= geom.box(-7.5,-5.95,9.55,15.,3.75,38.)
    panel -= geom.box(27.45,31.,8.55,11.,25.45,28.)
    panel += fasteners.register(p, p.corner_locators).translate((0, 0, p.corner_datum))
    panel -= fasteners.repeated(fasteners.pilot(p,p.insert_depth),p.corner_screws,6.2)
    panel -= fasteners.repeated(fasteners.pilot(p,p.encoder_depth),fasteners.saddle_sites(p),10.5)
    return geom.weld(panel)


def corner_items(p, lay, press=0, tall=0):
    r, o = shell.ball_cup_frame(p, lay)
    world = lambda m: geom.move(m, r, o)

    def placed(k, m, travel=0, turn=0):
        return m.rotate((0, 180, k.rot + turn)).translate((k.u, k.v, travel))

    kk = keys(p)
    sw, low = parts.switch(p, tall)
    sw -= parts.stem(p).translate((0, 0, -3.0))
    r_w, o_w = dial_frame(p)
    return dict(
        corner_module=world(module(p, lay)),
        saddle=world(encoder_saddle(p)),
        **{k: world(m) for k, m in fasteners.corner_keepers(p, fasteners.washer(p),
                                                          fasteners.clamp(p)).items()},
        corner_pcb=world(board_print(p).translate((0, 0, p.corner_datum))),
        corner_sockets=world(sockets(p)),
        encoder_leads=world(encoder_leads(p)[1]),
        encoder=world(geom.move(encoder(p), *encoder_transform(p))),
        wheel=world(geom.move(dial(p), r_w, o_w)),
        voice_cap=world(
            geom.union_all(placed(k, parts.keycap(p, k), press) for k in kk if k.kind == "voice")
        ),
        click_caps=world(
            geom.union_all(placed(k, parts.keycap(p, k), press) for k in kk if k.kind != "voice")
        ),
        corner_switch=world(geom.union_all(placed(k, sw + low, turn=switch_turn(k)) for k in kk)),
        corner_legs=world(
            geom.union_all(placed(k, geom.union_all(parts.legs(p)), turn=switch_turn(k)) for k in kk)
        ),
    )
