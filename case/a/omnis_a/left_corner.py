"""Left controls. The printable bezel lies face down, with +z pointing into the case."""

from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, Manifold

from . import fixtures as f, geom, parts, shell
from .layout import Key


def keys(p):
    voice_w = p.speech_w * p.pitch - (p.pitch - p.cap)
    return (
        Key(
            "speech",
            "thumb",
            0,
            p.corner_voice_y,
            rot=180.0,
            cap_w=voice_w,
            cap_d=p.cap,
        ),
        *(
            Key(
                f"macro{i + 1}",
                "alpha",
                (i - 1) * p.macro_pitch,
                p.macro_y,
                rot=180.0 if i == 0 else 0.0,
                cap_w=p.cap,
                cap_d=p.cap,
            )
            for i in range(3)
        ),
    )


def switch_turn(k):
    # Keep the wide cap horizontal. The square switch body can turn under its cross stem.
    return -90.0 if k.name == "speech" else 0.0


def dial(p):
    angles = np.arange(p.dial_teeth * 2) * np.pi / p.dial_teeth
    radii = p.dial_d / 2 - (np.arange(len(angles)) % 2) * p.dial_knurl
    rim = geom.section(
        np.column_stack((radii * np.cos(angles), radii * np.sin(angles)))
    )
    bore = CrossSection.circle(p.dial_axle_d / 2 + p.dial_radial_gap, 64)
    return geom.prism(rim - bore, 0, p.dial_t)


def encoder(p):
    """Separate upright printed gauge. Its horizontal daughterboard keys the pocket."""
    w, d, h = p.encoder_whd
    bw, bd, t = p.encoder_board
    body = f.patch(0, 0, bw, bd, 0, t)
    base = t + h
    body += f.patch(0, 0, w, d, t - 0.05, base)
    body += Manifold.cylinder(p.encoder_neck + 0.05, 4.8, 4.8, 64).translate(
        (0, 0, base - 0.05)
    )
    return body + Manifold.cylinder(
        p.dial_t - 0.4, p.dial_axle_d / 2, p.dial_axle_d / 2, 64
    ).translate((0, 0, base + p.encoder_neck - 0.05))


def dial_frame(p):
    # +z in the dial frame maps exactly to desk vertical.
    r = geom.rot_x(-(90.0 + p.facet_elev))
    depth = p.dial_d / 2 * np.cos(np.radians(p.facet_elev)) - p.dial_projection
    mid = np.array(
        [
            0,
            p.dial_y - p.dial_register_drop,
            depth + p.dial_t / 2 * np.sin(np.radians(p.facet_elev)),
        ]
    )
    return r, mid - r[:, 2] * p.dial_t / 2


def encoder_transform(p):
    r, o = dial_frame(p)
    return r, o - r[:, 2] * (p.encoder_board[2] + p.encoder_whd[2] + p.encoder_neck)


def encoder_leads(p):
    """Short flexible lead bundle from the edge of the horizontal card to the four-key PCB."""
    r, o = encoder_transform(p)
    _, depth, thickness = p.encoder_board
    a = o + r @ [p.encoder_lead_x, -depth / 2, thickness / 2]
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


def board_outline(p):
    lands = [geom.rect(k.u, k.v, 15.6, 16.0) for k in keys(p)]
    hull = CrossSection.batch_hull(lands) + geom.grow(sockets(p).project(), 0.55, True)
    x, y = p.corner_pin_xy
    # The pin head overlaps this tongue. The stationary catch stands to its right.
    hull += geom.rect(x - 1.0, y + 2.1, 3.2, 7.0)
    hull += geom.rect(*p.corner_fpc[:2], p.corner_fpc[2] + 1.1, p.corner_fpc[3] + 1.1)
    hull += geom.rect(-8.5, p.corner_voice_y, 9, 4)
    # The PCB outline clears the encoder even at the end of its measured seating play.
    enc = geom.move(encoder(p), *encoder_transform(p))
    near = enc ^ geom.box(
        -25, 25, -35, 40, p.corner_datum - 0.4, p.corner_datum + p.pcb_t + 0.4
    )
    return hull - geom.grow(near.project(), 0.65, True)


def board_print(p):
    holes = geom.union_all(
        f.switch_holes(p).rotate(k.rot + switch_turn(k)).translate((k.u, k.v)) for k in keys(p)
    )
    board = geom.prism(board_outline(p) - holes, 0, p.pcb_t)
    x, y, w, d, h = p.corner_fpc
    return board + f.patch(x, y, w, d, p.pcb_t - 0.02, p.pcb_t + h)


def mount_pin(p, sign, pin):
    return pin.translate((sign * p.encoder_mount_x, p.encoder_mount_y, p.encoder_pin_z))


def encoder_saddle(p):
    """A removable crossbar with two broad seats under the daughterboard. Pins bridge its side tabs."""
    z = p.encoder_pin_z - p.encoder_seat_gap
    bridge = geom.box(-9.2, 9.2, 14.7, 22.4, 15.1, z)
    shoe = geom.box(5.3, 9.2, 9.5, 20.5, 7.0, z)
    lug = geom.box(
        8.8,
        p.encoder_mount_x + 3.6,
        p.encoder_mount_y - 5.75,
        p.encoder_mount_y - 2.05,
        10.5,
        z,
    )
    side = shoe + lug
    saddle = bridge + side + side.mirror((1, 0, 0))
    room = encoder(p).minkowski_sum(Manifold.cube((2 * p.encoder_seat_gap,) * 3, True))
    clearance = geom.move(room, *encoder_transform(p))
    # The lead exits through the open side of the bridge when the saddle is withdrawn.
    saddle -= geom.box(
        p.encoder_lead_x - 1.3,
        p.encoder_lead_x + 1.3,
        0,
        17.3 - p.dial_register_drop,
        0,
        32,
    )
    # Remove the tapered ends of the bridge and the feet beyond the bearing surfaces.
    saddle -= geom.box(-5.3, 5.3, 0, 15.65, 0, 15.9)
    for sign in (-1, 1):
        x0, x1 = sorted((sign * 5.2, sign * 7.65))
        saddle -= geom.box(x0, x1, 17.0, 21, 0, 15.1)
    return saddle - Manifold.batch_hull([clearance, clearance.translate((0, 0, -32))])


def saddle_print(p, shape):
    return shape.rotate((180, 0, 0)).translate(
        (0, 0, p.encoder_pin_z - p.encoder_seat_gap)
    )


def pin_pose(p, pin):
    x, y = p.corner_pin_xy
    return pin.rotate((0, 0, 90)).translate(
        (x, y, p.corner_datum + p.pcb_t + p.card_gap)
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
    panel -= geom.prism(geom.grow(board, p.card_gap, True), p.corner_datum, 50)
    # Open the upper rear notch up to the roof; the face and snap geometry stay seated in the window.
    panel -= geom.box(-41, 41, 18.0, 40, p.clip_t, 40)
    # Continue the brow into the recessed roof behind the silver window.
    # The back opens towards the case so the assembled dial can slide out.
    front = parts.ball_bezel_section(p)
    wider = geom.grow(front, p.brow_back_flare)
    throat = geom.grow(front, 0.13)
    brow = geom.loft(front, 0, throat, 1.0)
    brow += geom.prism(throat, 0.99, p.wall + 0.01)
    brow += geom.loft(throat, p.wall, wider, p.wall + 0.62)
    brow += geom.prism(wider, p.wall + 0.61, p.brow_depth)
    panel += brow ^ geom.box(-35, 35, 18, 40, 0, p.brow_depth)
    for sign in (-1, 1):
        x = sign * p.encoder_mount_x
        pillar = f.patch(
            x, p.encoder_mount_y - 5.6, 8.0, 11.2, 1.0, p.encoder_pin_z + 6.0
        )
        panel += pillar
    # Independent straight pockets preserve the full cross section of both pin bearings.
    # A convex hull around both shoes would remove the solid between the shoes and the ears.
    gap = p.card_gap
    panel -= geom.box(-9.2 - gap, 9.2 + gap, 14.7 - gap, 22.4 + gap, 15.1 - gap, 42)
    for sign in (-1, 1):
        lo, hi = sorted((sign * 5.3, sign * 9.2))
        panel -= geom.box(lo - gap, hi + gap, 9.5 - gap, 20.5 + gap, 7.0 - gap, 42)
        lo, hi = sorted((sign * 8.8, sign * 18))
        panel -= geom.box(
            lo - gap,
            hi + gap,
            p.encoder_mount_y - 5.75 - gap,
            p.encoder_mount_y - 2.05 + gap,
            10.5 - gap,
            42,
        )
    for sign in (-1, 1):
        panel -= mount_pin(p, sign, f.pin_print(p, 0.15))
        x = sign * p.encoder_mount_x
        panel -= geom.box(
            x - 4.0,
            x + 4.0,
            p.encoder_mount_y - 0.22,
            41,
            p.encoder_pin_z - 0.2,
            p.encoder_pin_z + 4.0,
        )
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
    # The body and daughterboard register on their front edges. Side walls locate x and y.
    r, o = encoder_transform(p)
    enc = encoder(p)
    panel -= rear_channel(geom.move(enc, r, o), p.card_gap)
    r, o = dial_frame(p)
    # Round the swept clearance at the upper corners of the opening.
    actual = Manifold.cylinder(p.dial_t, p.dial_d / 2, p.dial_d / 2, 128)
    rounded = actual.minkowski_sum(Manifold.sphere(p.dial_gap, 64))
    swept = geom.move(rounded, r, o)
    panel -= Manifold.batch_hull([swept, swept.translate((0, 0, 45))])
    # Join the encoder recess and the voice relief above the 1.4 mm clip land.
    panel -= geom.box(
        -8.55, 8.55, p.corner_voice_y + p.hole / 2 - 0.2, 24.0, p.clip_t, 40
    )
    x, y = p.corner_pin_xy
    # Open the two narrow diagonal rims behind the outer macro sockets.
    for sign in (-1, 1):
        x0, x1 = sorted((sign * 24, sign * 41))
        panel -= geom.box(x0, x1, -41, -17, p.corner_datum, 50)
    # Pin head retains the PCB. Enclose the spring arms in a keyed, pitched tunnel.
    # The entrance remains open behind the board tongue.
    panel -= geom.box(x - 16.8, x + 1.0, -42, y + 5.6, p.corner_datum, 48)
    panel -= pin_pose(p, f.pin_print(p, 0.18))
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
        saddle_pins=world(
            geom.union_all(mount_pin(p, sign, f.pin_print(p)) for sign in (-1, 1))
        ),
        corner_pcb=world(board_print(p).translate((0, 0, p.corner_datum))),
        corner_sockets=world(sockets(p)),
        encoder_leads=world(encoder_leads(p)[1]),
        encoder=world(geom.move(encoder(p), *encoder_transform(p))),
        wheel=world(geom.move(dial(p), r_w, o_w)),
        voice_cap=world(placed(kk[0], parts.keycap(p, kk[0]), press)),
        macro_caps=world(
            geom.union_all(placed(k, parts.keycap(p, k), press) for k in kk[1:])
        ),
        corner_switch=world(geom.union_all(placed(k, sw + low, turn=switch_turn(k)) for k in kk)),
        corner_legs=world(
            geom.union_all(placed(k, geom.union_all(parts.legs(p)), turn=switch_turn(k)) for k in kk)
        ),
        corner_pin=world(pin_pose(p, f.pin_print(p))),
    )
