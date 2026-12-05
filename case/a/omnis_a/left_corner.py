"""Left controls. The printable bezel lies face down, with +z pointing into the case."""

from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, Manifold

from . import fixtures as f, geom, parts, shell
from .layout import Key


def keys(p):
    voice_w = p.space_w * p.pitch - (p.pitch - p.cap)
    return (
        Key("speech", "thumb", 0, p.corner_voice_y, rot=180.0, cap_w=voice_w, cap_d=p.cap),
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


def dial(p):
    angles = np.arange(p.dial_teeth * 2) * np.pi / p.dial_teeth
    radii = p.dial_d / 2 - (np.arange(len(angles)) % 2) * p.dial_knurl
    rim = geom.section(np.column_stack((radii * np.cos(angles), radii * np.sin(angles))))
    bore = CrossSection.circle(p.dial_axle_d / 2 + p.dial_radial_gap, 64)
    return geom.prism(rim - bore, 0, p.dial_t)


def encoder(p):
    """Separate upright printed gauge. Its horizontal daughterboard keys the pocket."""
    w, d, h = p.encoder_whd
    bw, bd, t = p.encoder_board
    body = f.patch(0, 0, bw, bd, 0, t)
    base = t + h
    body += f.patch(0, 0, w, d, t - 0.05, base)
    body += Manifold.cylinder(p.encoder_neck + 0.05, 3.15, 3.15, 64).translate((0, 0, base - 0.05))
    return body + Manifold.cylinder(p.dial_t - 0.4, p.dial_axle_d / 2, p.dial_axle_d / 2, 64).translate(
        (0, 0, base + p.encoder_neck - 0.05)
    )


def dial_frame(p):
    # +z in the dial frame maps exactly to desk vertical.
    r = geom.rot_x(-(90.0 + p.facet_elev))
    depth = p.dial_d / 2 * np.cos(np.radians(p.facet_elev)) - p.dial_projection
    mid = np.array([0, p.dial_y, depth + p.dial_t / 2 * np.sin(np.radians(p.facet_elev))])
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
        (np.zeros_like(angles), np.sin(angles) - np.sin(start), np.cos(start) - np.cos(angles))
    )
    b = arc[-1].copy()
    b[2] = p.corner_datum + p.pcb_t
    path = np.vstack((arc, np.linspace(arc[-1], b, 10)[1:]))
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
        housing.rotate((0, 180, k.rot)).translate((k.u, k.v, p.corner_datum)) for k in keys(p)
    )


def board_outline(p):
    lands = [geom.rect(k.u, k.v, 15.6, 16.0) for k in keys(p)]
    hull = CrossSection.batch_hull(lands) + geom.grow(sockets(p).project(), 0.55, True)
    x, y = p.corner_pin_xy
    # The pin head overlaps this tongue. The stationary catch stands to its right.
    hull += geom.rect(x - 1.0, y + 2.1, 3.2, 7.0)
    hull += geom.rect(*p.corner_fpc[:2], p.corner_fpc[2] + 1.1, p.corner_fpc[3] + 1.1)
    hull += geom.rect(-8.5, p.corner_voice_y, 9, 4)
    x, y = p.encoder_keeper_xy
    return hull + geom.rect(x, (y + p.corner_voice_y) / 2, 2.2, y - p.corner_voice_y + 3.0)


def board_print(p):
    holes = geom.union_all(f.switch_holes(p).rotate(k.rot).translate((k.u, k.v)) for k in keys(p))
    board = geom.prism(board_outline(p) - holes, 0, p.pcb_t)
    x, y, w, d, h = p.corner_fpc
    board += f.patch(x, y, w, d, p.pcb_t - 0.02, p.pcb_t + h)
    # A tapered finger from the removable PCB closes the daughterboard pocket at the back.
    x, y = p.encoder_keeper_xy
    enc = geom.move(encoder(p), *encoder_transform(p))
    top = enc.bounding_box()[5] - p.corner_datum
    stem = f.patch(x, y, 2.2, 3.0, p.pcb_t - 0.02, top + 1.4)
    hook = Manifold.batch_hull(
        [f.patch(x, y, 2.2, 3.0, top - 3.0, top - 2.95), f.patch(x - 1.7, y, 4.4, 3.0, top + 1.35, top + 1.4)]
    )
    occupied = enc.minkowski_sum(Manifold.cube((2 * p.card_gap,) * 3, True)).translate(
        (0, 0, -p.corner_datum)
    )
    front = Manifold.batch_hull([occupied, occupied.translate((0, 0, -30))])
    return (board + stem + hook - front) - occupied


def pin_pose(p, pin):
    x, y = p.corner_pin_xy
    return pin.rotate((0, 0, 90)).translate((x, y, p.corner_datum + p.pcb_t + p.card_gap))


def rear_channel(shape, gap):
    """Straight, open-backed pocket. All parts enter along the bezel normal."""
    cutter = shape.minkowski_sum(Manifold.cube((2 * gap, 2 * gap, 2 * gap), True))
    return Manifold.batch_hull([cutter, cutter.translate((0, 0, 48))])


@lru_cache(maxsize=8)
def module(p, lay):
    bezel = parts.ball_bezel_section(p)
    # Keep the validated snap arms, side ears and lower back ring at their original datums.
    frame = parts.ball_cup(p, shell.ball_cup_down(p, lay), nubs=False)
    flange = parts.ball_cup_flange_top_z(p)
    face = geom.prism(bezel, 0, flange) ^ geom.prism(parts._roof_section(p), -1, flange + 1)
    panel = (frame + face) - parts.flex_slot_cutters(p)
    # Lower feet extend the back datum past the pin access and the switch-board recess.
    lx, ly, width, depth = p.corner_lower_land
    for x in (-lx, lx):
        panel += f.patch(x, ly, width, depth, flange - 0.15, parts.ball_cup_back_z(p))
    board = board_outline(p)
    panel -= geom.prism(geom.grow(board, p.card_gap, True), p.corner_datum, 50)
    keeper = board_print(p).translate((0, 0, p.corner_datum))
    panel -= rear_channel(keeper ^ geom.box(4, 12, 12, 20, 3.4, 25), p.card_gap)
    for k in keys(p):
        panel -= geom.prism(k.square(p.hole), -1, p.corner_datum + 1)
        for a in range(4):
            notch = geom.rect(0, p.hole / 2, p.clip_w, 2 * p.clip_d)
            panel -= geom.prism(notch.rotate(90 * a).translate((k.u, k.v)), p.clip_t, p.corner_datum + 0.05)
    # The body and daughterboard register on their front edges. Side walls locate x and y.
    r, o = encoder_transform(p)
    enc = encoder(p)
    panel -= rear_channel(geom.move(enc, r, o), p.card_gap)
    r, o = dial_frame(p)
    envelope = Manifold.cylinder(
        p.dial_t + 2 * p.dial_gap, p.dial_d / 2 + p.dial_gap, p.dial_d / 2 + p.dial_gap, 96
    ).translate((0, 0, -p.dial_gap))
    # Cut a straight-through opening for fitting the wheel and encoder from the rear.
    swept = geom.move(envelope, r, o)
    panel -= Manifold.batch_hull([swept, swept.translate((0, 0, 45))])
    x, y = p.corner_pin_xy
    # Pin head retains the PCB. Enclose the spring arms in a keyed, pitched tunnel.
    # The entrance remains open behind the board tongue.
    panel -= geom.box(x - 14.0, x + 1.0, y - 4.5, y + 4.5, p.corner_datum, 48)
    panel -= pin_pose(p, f.pin_print(p, 0.18))
    return geom.weld(panel)


def corner_items(p, lay, press=0, tall=0):
    r, o = shell.ball_cup_frame(p, lay)
    world = lambda m: geom.move(m, r, o)

    def placed(k, m, travel=0):
        return m.rotate((0, 180, k.rot)).translate((k.u, k.v, travel))

    kk = keys(p)
    sw, low = parts.switch(p, tall)
    sw -= parts.stem(p).translate((0, 0, -3.0))
    r_w, o_w = dial_frame(p)
    return dict(
        corner_module=world(module(p, lay)),
        corner_pcb=world(board_print(p).translate((0, 0, p.corner_datum))),
        corner_sockets=world(sockets(p)),
        encoder_leads=world(encoder_leads(p)[1]),
        encoder=world(geom.move(encoder(p), *encoder_transform(p))),
        wheel=world(geom.move(dial(p), r_w, o_w)),
        voice_cap=world(placed(kk[0], parts.keycap(p, kk[0]), press)),
        macro_caps=world(geom.union_all(placed(k, parts.keycap(p, k), press) for k in kk[1:])),
        corner_switch=world(geom.union_all(placed(k, sw + low) for k in kk)),
        corner_legs=world(geom.union_all(placed(k, geom.union_all(parts.legs(p))) for k in kk)),
        corner_pin=world(pin_pose(p, f.pin_print(p))),
    )
