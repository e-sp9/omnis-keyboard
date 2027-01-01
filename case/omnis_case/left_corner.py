"""Left controls: two front clicks beside a scroll drum and a sloped voice key above.

Module frame: x towards the front of the case, y up the bezel, z into the case. The face of the
module (z = 0) lies on the bed. The switch seats are sunk by corner_sink, so the drum stands
proud of the caps although its axis is close to the bezel.
"""

from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, JoinType, Manifold

from . import control_frame, fasteners, fixtures as f, geom, parts, shell, upper_lock
from .layout import Key
from .params import HEIGHT


GUIDE_X, GUIDE_Y, GUIDE_DEPTH = .09, .065, 1.2


def keys(p):
    return tuple(Key(name, kind, x, y, rot, cap_w={"voice": 29.25, "macro": 34.66}.get(kind, p.cap), turn=turn)
                 for name, kind, x, y, rot, turn in p.corner_keys)


def clicks(p):
    return tuple(k for k in keys(p) if k.kind == "alpha")


def switch_turn(k):
    return k.turn


def cap_window(p, k, grow=0.0):
    """Mitred opening round one cap. The frame and the wells of the module share it."""
    y = p.cap / 2 + p.control_clearance + grow
    if k.kind == "macro":
        from .keycaps import macro_outline

        a, b, *rear = macro_outline(-p.control_clearance - grow)
        clip = 1.05 + (2 - np.sqrt(2)) * grow
        outline = [a + [clip, 0], b - [clip, 0], b + [0, clip], *rear, a + [0, clip]]
        return geom.section(outline).rotate(k.rot).translate((k.u, k.v))
    if k.kind == "voice":
        from .keycaps import voice_outline

        vertices = voice_outline(-p.control_clearance - grow)
        vertices[2:4, 1] -= 0.071
        vertices[3:5, 1] = y
        vertices[3, 0] -= 0.071
        vertices[4, 0] += 0.071
        vertices[5, 1] -= 0.071
        a, b = vertices[:2, 0]
        clip = 1.38 + (2 - np.sqrt(2)) * grow
        # Keep the shared rail above both neighbouring keys at least
        # 1 mm wide, including the small break on the entry lip.
        front = -y + .14
        points = [(a + clip, front), (b - clip, front), (b, clip + front), *vertices[2:], (a, clip + front)]
    else:
        b = 1.48 + (2 - np.sqrt(2)) * grow
        points = [
            (b - y, -y),
            (y - b, -y),
            (y, b - y),
            (y, y - b),
            (y - b, y),
            (b - y, y),
            (-y, y - b),
            (-y, b - y),
        ]
    return geom.section(points).translate((k.u, k.v))


# ---- Drum ----------------------------------------------------------------------------------------

def shaft_key(p, gap=0.0, flat_gap=0.0):
    # Alps EC12E-085 STEP. The D bore at h=8.25 has R1.55 and a chord
    # between (±1.4491, +0.55). The last 0.20 mm is an entry chamfer.
    disk = CrossSection.circle(p.dial_socket_d / 2 - gap, 96)
    return disk - geom.rect(0, p.dial_flat_y - flat_gap + 2, 6, 4)


def outer_shaft(p, radial=0., flat=0., facets=192):
    circle = CrossSection.circle(p.dial_axle_d / 2 + radial, facets)
    return circle - geom.rect(0, p.dial_outer_flat_y + flat + 2, 8, 4)


def dial_print(p, solid):
    """Involution between assembly and printing. The hub, the key and the rim grow upwards."""
    return solid.mirror((0, 0, 1)).translate((0, 0, p.dial_t))


RIB_ANGLES = (-90.0, -30.0, -150.0)  # opposite the outer D flat, so the ribs press the flat onto the bore
PAD_START = 0.8  # depth from the seating annulus, in print direction
PAD_LENGTH = 0.4


def crush_ribs(p, tip_d, z0, z1):
    """Three broad pads on the bore wall. A short axial land limits the contact area."""
    wall = p.dial_axle_d / 2 + p.dial_radial_gap
    tip = tip_d / 2
    high = min(z1, z0 + p.dial_engagement) - PAD_START
    low = high - PAD_LENGTH
    pad = geom.section([(tip, -.18), (wall+.08, -.51), (wall+.08, .51), (tip, .18)])
    return geom.union_all(geom.prism(pad.rotate(a), low, high) for a in RIB_ANGLES)


def rim_section(p, inset=0.0):
    """Flat tooth tips, the same feel as the REV.0 dial."""
    radius = p.dial_d / 2
    half = p.dial_tip_width / (2 * radius)
    pitch = 2 * np.pi / p.dial_teeth
    angles = np.arange(p.dial_teeth)[:, None] * pitch
    a = (angles + np.array([-half, half, pitch / 2])).ravel()
    radii = np.tile([radius - inset, radius - inset, radius - max(p.dial_knurl, inset)], p.dial_teeth)
    return geom.section(np.column_stack([np.cos(a), np.sin(a)]) * radii[:, None])


def dial(p, ribs=False, facets=144):
    """Drum. The web seats on the end of the shaft, the rim folds back over the encoder body."""
    c = p.dial_edge
    top, low = p.dial_t, p.dial_t - p.dial_w
    # Turned blank with a 45-degree break on both edges, cut by the teeth.
    r = p.dial_d / 2
    blank = geom.section([(0, low), (r - c, low), (r, low + c), (r, top - c), (r - c, top), (0, top)])
    solid = blank.revolve(4 * p.dial_teeth) ^ geom.prism(rim_section(p), low - 1, top + 1)
    # Leave a thicker web outside the shaft seat to resist side loads.
    solid -= geom.prism(CrossSection.circle(p.dial_bore / 2, 192), low - 1, -p.dial_web)
    # 45-degree fillet between the web and the rim, which carries the thumb load to the hub.
    r, h = p.dial_bore / 2, 1.2
    fillet = geom.section([(r - h, 0), (r, -h), (r + .05, -h), (r + .05, .02), (r - h, .02)])
    solid += fillet.revolve(192).translate((0, 0, -p.dial_web))
    hub = geom.prism(CrossSection.circle(p.dial_hub_d / 2, 96), -p.dial_engagement, 0.1)
    solid += hub
    solid -= geom.prism(outer_shaft(p, p.dial_radial_gap, p.dial_flat_gap, facets), -p.dial_engagement - 0.1, 0.0)
    if ribs:
        solid += crush_ribs(p, p.dial_rib_tip_d, -p.dial_engagement, 0.01)
    solid += geom.prism(shaft_key(p, p.dial_key_gap, p.dial_inner_flat_gap), -p.dial_engagement, 0.05)
    solid += fasteners.shaft(11.8, -2.6, -2.4) - fasteners.shaft(7.50, -2.61, -2.39)
    solid -= fasteners.shaft(4.30, 0.60, 1.50)
    solid -= geom.prism(
        outer_shaft(p, p.dial_radial_gap, p.dial_flat_gap) - shaft_key(p, p.dial_key_gap, p.dial_inner_flat_gap),
        -0.01,
        0.05,
    )
    r = p.dial_d / 2
    profile = geom.section([(0, low), (r - 1.60, low), (r, low + 1.60), (r, top + 0.1), (0, top + 0.1)])
    return geom.weld(solid ^ profile.revolve(4 * p.dial_teeth))


def dial_frame(p):
    """Drum axis along module x, seat of the shaft end at z = 0. The web faces the user."""
    r, o = encoder_transform(p)
    return r, o + r[:, 2] * (p.encoder_board[2] + p.encoder_tip)


def dial_centre(p):
    """Centre of the drum in the module frame."""
    r, o = dial_frame(p)
    return o + r[:, 2] * (p.dial_t - p.dial_w / 2)


# ---- Encoder card --------------------------------------------------------------------------------

def encoder_transform(p):
    """Card frame: x along the bezel, +y out of the case, +z along the shaft towards the drum web."""
    s = p.encoder_side
    r = np.array([[0., 0., -s], [s, 0., 0.], [0., -1., 0.]])
    centre = p.dial_t - p.dial_w / 2 + p.encoder_board[2] + p.encoder_tip
    return r, np.array([p.dial_x + s * centre, p.dial_y, p.dial_axis_z])


def on_side(p, solid):
    """Parts beside the drum are drawn with the card on +x and mirrored to its real side."""
    return solid if p.encoder_side > 0 else solid.mirror((1, 0, 0))


def ear_sites(p):
    """Centres of the two M2 holes at the back of the card (card frame)."""
    x, y = p.encoder_ear_xy
    return ((-x, y), (x, y))


def card_outline(p):
    """Plain rectangle. The front edge stops behind the well of the right click."""
    w, d, _ = p.encoder_board
    return geom.rect(0, p.encoder_front - d / 2, w, d)


ear_outline = card_outline


def solder_tails(p):
    """Mounting tabs and terminals behind the card (EC12E-085 STEP: 3.45 and 3.50 below the seat)."""
    t = p.encoder_board[2]
    tabs = geom.union_all(f.patch(s * 6.475, 0, 1.30, 2.04, t - 3.45, 0.02) for s in (-1, 1))
    pins = geom.union_all(fasteners.shaft(.96, t - 3.50, 0.02, (x, -7.5)) for x in (-2.5, 0, 2.5))
    joints = geom.union_all(f.patch(s * 5.77, 0, 2.60, 4.40, -.8, 0.02) for s in (-1, 1))
    joints += geom.union_all(fasteners.shaft(1.95, -.9, 0.02, (x, -7.5)) for x in (-2.5, 0, 2.5))
    return tabs + pins + joints


def encoder_core(p):
    """Card, EC12E body, shoulder and shaft, without the solder side."""
    w, d, h = p.encoder_whd
    t = p.encoder_board[2]
    body = geom.prism(card_outline(p), 0, t)
    body += f.patch(0, 0, w, d, t - 0.05, t + h)
    body += f.patch(0, 0, 14., 2., t - 0.02, t + 5.6)
    body += fasteners.shaft(6.70, t + 5, t + p.encoder_shoulder)
    body += geom.prism(outer_shaft(p), t + h, t + p.encoder_tip)
    return body - geom.prism(shaft_key(p), t + 2.3, t + p.encoder_tip + 0.05)


def encoder(p):
    t = p.encoder_board[2]
    holes = geom.union_all(fasteners.shaft(p.m2_clear_d, -1, t + 1, q) for q in ear_sites(p))
    return encoder_core(p) + solder_tails(p) - holes


def lead_pads(p):
    """(card, corner board) solder pads of the three leads in the module frame."""
    r, o = encoder_transform(p)
    s = p.encoder_side
    for y, x in zip(p.encoder_lead_y, p.corner_lead_x, strict=True):
        yield o + r @ [s * p.encoder_lead_x, y, -.4], np.array([s * x, p.corner_lead_y, p.corner_datum + p.pcb_t + .4])


def encoder_paths(p):
    """Three individual 0.56 mm leads, with 0.4 mm at each solder joint."""
    from scipy.interpolate import CubicSpline

    s = p.encoder_side
    for a, b in lead_pads(p):
        rise = max(a[2], b[2]) + 1.2
        pts = np.array([a, a + [1.0 * s, 0., .15], [(a[0] + b[0]) / 2 + 1.0 * s, (a[1] + b[1]) / 2, rise],
                        b + [0., 0., .8], b])
        ticks = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
        yield CubicSpline(ticks, pts, bc_type=((1, (s, 0., 0.)), (1, (0., 0., -1.))))


def encoder_leads(p):
    return geom.union_all(f.cable_tube(bend(np.linspace(0, bend.x[-1], 201)), .56)
                          for bend in encoder_paths(p))


# ---- Corner board --------------------------------------------------------------------------------

def sockets(p):
    # Component face is +z. Rotating the physical key 180° about y reverses x.
    housing = f.socket_body(p).mirror((1, 0, 0)).translate((0, 0, -f.main_datum(p)))
    return geom.union_all(
        housing.rotate((0, 180, k.rot + switch_turn(k))).translate((k.u, k.v, p.corner_datum))
        for k in keys(p)
    )


def board_outline(p):
    """Router centre offsets produce the inside radii at the tongue and encoder cutout."""
    return geom.section(p.corner_board)


def board_holes(p):
    holes = geom.union_all(
        f.switch_holes(p).rotate(k.rot + switch_turn(k)).translate((k.u, k.v)) for k in keys(p)
    )
    holes += fasteners.mounting_holes(p, (), p.corner_locators)
    return holes + geom.union_all(fasteners.disc(q, p.insert_boss_d + .4) for q in p.corner_screws)


def board_print(p):
    board = geom.prism(board_outline(p) - board_holes(p), 0, p.pcb_t)
    x, y, w, d, h = p.corner_fpc
    # Retain the housing envelope above the board. Allow hand-soldered
    # wire ends to stand proud of the opposite face.
    tails = f.patch(x, y, w, 1.1, -.60, .02)
    return board + tails + f.patch(x, y, w, d, p.pcb_t - 0.02, p.pcb_t + h)


# ---- Retainer ------------------------------------------------------------------------------------

def connected(body):
    solids = body.decompose()
    if len(solids) != 1:
        raise ValueError(f"Expected a single solid, got volumes {[v.volume() for v in solids]}")
    return body


def encoder_saddle(p):
    """Bar behind the card with two upright lugs. It prints on the face that carries the card.

    The thumb pushes in the plane of the card, so the bar works edge-on and the two card screws see
    shear only. The lugs stand on the solid rear of the module and leave an open slot for the driver.
    """
    r, o = encoder_transform(p)
    seat = abs(o[0])
    screws = [(p.encoder_side * x, y) for x, y in p.retainer_screws]
    back = seat + p.encoder_depth + p.encoder_boss_wall
    z0, z1 = p.retainer_z
    y0, y1 = p.retainer_y
    low = parts.ball_cup_flange_top_z(p)
    cut = 1.2
    bar = geom.section(
        [
            (y0 + cut, z0),
            (y1 - cut, z0),
            (y1, z0 + cut),
            (y1, z1 - cut),
            (y1 - cut, z1),
            (y0 + cut, z1),
            (y0, z1 - cut),
            (y0, z0 + cut),
        ]
    )
    along = lambda s, a, b: geom.move(
        geom.prism(s, a, b), np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]), np.zeros(3)
    )
    body = along(bar, seat, back)
    body += geom.box(seat, back, 3.8, 12.5, 16.8, 25.8)
    half = fasteners.HEAD_D / 2
    # Stay above the lower lands of the module, which reach the pillars of the foot.
    lx, ly, width, depth = p.corner_lower_land
    floor = -21.78
    for x, y in screws:
        w = half + p.retainer_cheek
        # Carry the upper cheek past the screw slot to resist sideways
        # thumb loads. The lower one must still clear the foot.
        lug = geom.box(seat, x + (3.5 if y > 0 else 2.6), max(y - w, floor), min(y + w, 19.1), low, z1)
        # Open the slot over the screw head to the back and to the outside.
        if y > 0:
            # 04L bridge screw and driver clearance. Limit the free edge to 45 degrees.
            lug -= geom.prism(geom.section([(6, 12.96), (15.80, 12.96), (22, 19.16), (6, 19.16)]), 12.0, 27.0)
        body += lug
        body -= geom.box(
            x - half - 0.25,
            x + 9,
            y - half - (0.55 if y < 0 else 0.10),
            y + half + 0.10,
            low + p.retainer_grip,
            z1 + 1,
        )
    for x, y in screws:
        # The bore prints on its side: a steep gable on its upper half only.
        r0, slope = p.retainer_clear_d / 2, 1.25
        t = r0 / np.hypot(1, slope)
        gable = geom.section([(x + t, y - t * slope), (x + r0 * np.hypot(1, slope), y), (x + t, y + t * slope)])
        body -= geom.prism(gable + fasteners.disc((x, y), p.retainer_clear_d), low - 1, low + p.retainer_grip + 0.5)
    body -= geom.box(lx - width / 2 - 0.18, 32, ly - 6, -21.80, low - 1, z1 + 1)
    # The solder joints, the tails and the leads pass below the bar.
    body -= geom.box(seat - 1, 33.0, -14.75, 3.30, 0, z0)
    # Deeper top flange, relieved around the three tails.
    body += geom.box(7.30, 22, -14.75, 6.20, 15.95, 17.30)
    body += geom.box(7.30, 23.3, 3.35, 11.1, 13.3, 25.8)
    # Leave 0.30 beyond the terminal solder gauge, including its ends.
    body -= geom.box(seat - .1, seat + 2.5, -15.1, -6.9, 12.7, 15.9)
    body = on_side(p, body)
    pilot = fasteners.pilot(p, p.encoder_depth)
    body -= geom.move(geom.union_all(pilot.translate((x, y, 0)) for x, y in ear_sites(p)), r, o)
    body -= geom.box(-32, -25.16, -16.1, -11.0, 13.0, 16.4)
    return geom.weld(connected(body).simplify(1e-5))


def saddle_print(p, shape):
    """Card face on the bed."""
    _, o = encoder_transform(p)
    return shape.rotate((0, -90 * p.encoder_side, 0)).translate((0, 0, -abs(o[0])))


def saddle_seat(p, printed):
    """Inverse of saddle_print."""
    _, o = encoder_transform(p)
    return printed.translate((0, 0, abs(o[0]))).rotate((0, 90 * p.encoder_side, 0))


# ---- Module --------------------------------------------------------------------------------------

def dial_channel(p):
    """Rotating envelope with rounded edges, open towards the back."""
    low, high = p.dial_t - p.dial_w, p.dial_t
    disk = Manifold.cylinder(round(high - low, 8), p.dial_d / 2, p.dial_d / 2, 192).translate((0, 0, low))
    rounded = disk.minkowski_sum(Manifold.sphere(p.dial_gap, 48))
    front = geom.move(rounded, *dial_frame(p))
    return Manifold.batch_hull([front, front.translate((0, 0, 42))])


def wells(p):
    cut = Manifold()
    for k in keys(p):
        mouth = cap_window(p, k)
        if k.kind == "voice":
            cut += voice_seat(k, mouth)
            continue
        if k.kind == "macro":
            # Under each overhanging end leave an island inside the skirt.
            # Close the annular channel with two self-supporting 45° ramps.
            inside = geom.grow(mouth, -2.4)
            channel = geom.prism(mouth - inside, -2., 1.3)
            crown = geom.grow(mouth, -1.2)
            channel += geom.loft(mouth, 1.29, crown, 2.61) - geom.loft(inside, 1.29, crown, 2.61)
            cut += channel
        pocket = p.cap + 2 * p.control_clearance
        low = p.corner_sink - (pocket - p.sw_flange - 0.08) / 2 * 1.15
        seat = geom.prism(k.square(pocket), -1, low)
        seat += geom.loft(k.square(pocket), low, k.square(p.hole), low + (pocket - p.hole) / 2 * 1.15)
        cut += seat ^ geom.prism(mouth, -2, p.corner_datum)
    return cut


def voice_seat(k, opening):
    # Leave a closed seat below the 15 mm flange. Taper over three layers
    # so the first 14 mm perimeter has support all the way round.
    seat = geom.prism(k.square(15.12), -1, 3.20)
    seat += geom.loft(k.square(15.12), 3.20, k.square(14.0), 3.80)
    core = geom.loft(k.square(17.20), 2.00, k.square(15.12), 3.20) + geom.prism(k.square(17.20), -1, 2.0)
    # At the two shoulders the skirt runs diagonally. Keep the inner
    # corners of that channel as the roots of the rear ribs.
    core -= geom.box(-11, 11, 24, 29.8, -2, 3.21) - geom.prism(k.square(15.2), -2, 4)
    cut = (core ^ geom.prism(opening, -1, 4.1)) + seat
    for s in (-1, 1):
        maxx = k.u * s + k.cap_w / 2 + 0.35
        start = 6.90
        a, b = sorted([s * start, s * (maxx + 0.08)])
        channel = geom.box(a, b, k.v - 8.60, 36.0, -1, 1.92)

        def lip(y):
            return geom.rect((a + b) / 2.0, (36.0 + y) / 2.0, b - a, 36.0 - y)

        channel += geom.loft(lip(k.v - 8.6), 1.91, lip(15.30), 4.38) + geom.box(a, b, 15.30, 36.0, 4.37, 5.48)

        def apron(x0, x1, y0, lim, lo):
            verts = [(x0, y0), (x1, y0), (x1, lim - x1), (lim - lo, lo), (x0, lo)]
            return geom.section([(s * x, y) for x, y in (verts if s > 0 else verts[::-1])])

        # Taper the shoulders from the second layer. Keep the switch
        # seat and the ribs behind it, clear the descending ends of SK3.
        shelf = apron(7.65, 11.50, 17.48, 34.10, 26.15)
        top = apron(5.16, 15.70, 13.30, 39.40, 31.42)
        arch = geom.loft(shelf, .40, top, 4.35) + geom.prism(shelf, -2.0, .41) + geom.prism(top, 4.34, 16.0)
        # Both ramps meet at the seat. The board pocket alone sets the
        # width of the rear walls above the clip relief.
        upper = geom.loft(geom.rect(0, 33.43, 13.8, 5.14), 1.65, geom.rect(0, 32.93, 17.08, 6.14), 3.20)
        upper += geom.box(-8.54, 8.54, 29.16, 36, 3.20, 5.5)
        cut += channel - arch - upper
    return cut


def encoder_pocket(p):
    """Body, card, solder side and the way out to the board pocket, drawn with the card on +x."""
    _, o = encoder_transform(p)
    seat = abs(o[0])
    gap = p.encoder_seat_gap + .15
    w, d, h = p.encoder_whd
    t = p.encoder_board[2]
    zf = o[2] - p.encoder_front - gap
    y0, y1 = o[1] - p.encoder_board[0] / 2 - gap, o[1] + p.encoder_board[0] / 2 + gap
    left = -p.dial_w / 2
    cut = geom.box(seat - t - h - gap, seat - t + gap, o[1] - w / 2 - gap, o[1] + w / 2 + gap, -1, 50)
    cut += geom.box(left + 1, seat + gap, y0, y1, zf, 50)
    cut += geom.box(seat - 1, p.corner_board_inner + .05, y0, y1, p.corner_datum, 50)
    # Fillets of the two mounting tabs. The upper one meets the clip notch of the click beside the card,
    # so take out the whole strip between them.
    clip = p.corner_sink + p.clip_t
    # Leave 0.15 mm beyond the 2.2 mm solder gauge and 0.10 around its footprint.
    for y in (o[1] - 5.77, o[1] + 5.77):
        cut += geom.box(seat - .1, seat + 2.35, y - 1.70, y + 1.70, o[2] - 2.60, 50)
    k = min(clicks(p), key=lambda k: abs(k.u - o[0]))
    cut += geom.box(seat - .1, abs(k.u) - p.hole / 2 - p.clip_d + .05, k.v - p.clip_w / 2, k.v + p.clip_w / 2, clip, 50)
    # Join the drum channel and the board pocket above it.
    return cut + geom.box(left - p.dial_gap, seat, p.dial_y, p.corner_bridge_y + .1, p.corner_datum, 50)


def macro_channel(p):
    """Taper the skirt recess to a ridge, deeper at the two ends of SK4."""
    key, = (k for k in keys(p) if k.name == "macro")
    window = cap_window(p, key)
    inner, mid = geom.grow(window, -2.96), geom.grow(window, -1.48)

    def channel(depth, tip):
        base = geom.prism(window - inner, -1., depth + .01)
        return base + (geom.loft(window, depth, mid, tip) - geom.loft(inner, depth, mid, tip))

    def stop(span):
        return geom.rect(key.u, key.v, 30, 2 * span)

    # Start the deeper cut before the two diagonals meet the taper.
    # A later transition leaves triangular fins narrower than two roads.
    guard = geom.loft(stop(10.50), 1.30, stop(11.15), 3.84) + geom.prism(stop(10.50), -1, 1.31)
    # End the side taper on a layer boundary to support the roof at Z=3.10.
    return channel(1.30, 3.00), channel(2.03, 3.80) - guard


@lru_cache(maxsize=8)
def module(p, lay):
    bezel = parts.ball_bezel_section(p)
    # Keep the side ears and the lower clamp lands on their original datums.
    flange = parts.ball_cup_flange_top_z(p)
    shape = parts.ball_arch_section(p, p.ball_flange)
    # The 45 degree flare is the outward stop behind the window. Start it 0.10 mm short of the edge.
    flare = geom.loft(geom.grow(bezel, .1, True), p.wall, shape, p.wall + 3.0)
    rear = geom.prism(shape, p.wall + 2.98, flange)
    roof = geom.prism(parts._roof_section(p), -1, flange + 1)
    panel = geom.prism(bezel, 0, p.wall + 0.05) + ((flare + rear) ^ roof)
    panel += f.cup_ears(p)
    # Lower feet extend the back datum past the pin access and the switch-board recess.
    lx, ly, width, depth = p.corner_lower_land
    for x in (-lx, lx):
        panel += f.patch(x, ly, width, depth, flange - 0.15, parts.ball_cup_back_z(p))
    datum = p.corner_datum
    # A 2 mm router leaves stock in re-entrant corners. Offset the tool
    # centreline back towards the board, leaving the same assembly clearance.
    tool = geom.grow(board_outline(p), 1., True)
    # Six chords per quadrant leave <0.008 mm of extra clearance and avoid
    # slivers at the tangent between the straight wall and the fillet.
    board = tool.offset(p.card_gap - 1., JoinType.Round, 2., 24)
    panel -= geom.prism(board, datum, 50)
    x, y = p.corner_fpc[:2]
    panel -= f.patch(x, y, p.corner_fpc[2]+.8, 2.0, datum - .90, datum + .1)
    for x, y in p.corner_screws:
        panel += fasteners.shaft(p.insert_boss_d, datum - .1, upper_lock.BOSS_TOP, (x, y))
    panel += fasteners.corner_pins(p).translate((0, 0, datum))
    # Seats and clips.
    panel -= wells(p)
    s = p.corner_sink
    for k in keys(p):
        panel -= geom.prism(k.square(p.hole), -1, datum + 1)
        for a in range(4):
            notch = geom.rect(0, p.hole / 2, p.clip_w, 2 * p.clip_d)
            panel -= geom.prism(notch.rotate(90 * a).translate((k.u, k.v)), s + p.clip_t, datum + 0.05)
    # Straight pockets for the drum, the body, the card and its solder side. All open to the back.
    panel -= dial_channel(p)
    panel -= geom.prism(control_frame.dial_window(p), -1, 1.0)  # square corners behind the slot
    panel -= on_side(p, encoder_pocket(p))
    for x, y in p.corner_screws:
        panel -= fasteners.pilot(p, p.insert_depth).translate((x, y, upper_lock.BOSS_TOP))
    for x, y in p.retainer_screws:
        panel -= fasteners.pilot(p, p.insert_depth).translate((x, y, flange))
    panel -= geom.box(27.45, 31.0, 8.55, 11.0, 25.45, 28.0)
    _, pocket = control_frame.latch_sections(p)
    # Register the bezel close to the face, leaving the locking
    # shoulders and the flexing lengths of all four arms unchanged.
    half = p.latch_w / 2 + GUIDE_Y
    land = p.latch_land + p.latch_clearance - GUIDE_X
    guide = geom.box(land, p.ball_win_hw + p.ball_flange + 1., -half, half, -1, GUIDE_DEPTH + .05)
    m = panel - (control_frame.pair(p, guide) + control_frame.pair(p, pocket.trim_by_plane((0, 0, 1), GUIDE_DEPTH)))
    # Clear the slide for the removable journal. Rear-loading to the same overtravel as the board.
    m -= geom.box(4.1, 6.60, -17.6, -4.4, 0.4, 48)
    # Leave room for the routed board at maximum material, including the front corners.
    front = p.dial_axis_z - p.encoder_front - .20 - .08
    for y in [-15.25, -6.75]:
        m += geom.box(-6.95, -5.825, y - 1.4, y + 1.4, 0, front)
    for y0, y1 in [(-24.9, -19.0), (-14.7, -7.3), (-3.0, 2.9)]:
        m += geom.box(-7.8, -5.85, y0, y1, 0, front)
    # 05L solder-side guide in the clear middle of the two mounting tabs.
    m += geom.box(-8.48, -7.38, -14.0, -8.0, 0, 5.38)
    for y in (-25.0, 3.0):
        side = np.sign(y + 11)
        a, b = sorted([y + side * 0.28, y + side * 0.8])
        m += geom.box(-7.20 if y > 0 else -7.33, -5.64, a, b, 0, 5.32)
    m += geom.box(-8.35, -7.33, -13.50, -8.50, 3.9, 5.2)
    m -= wells(p)
    # SK4 clips on ±Y. Open the unrestrained side into the solder
    # recess from its first layer to avoid a 0.53 mm sliver.
    m -= geom.box(-10.6, -9., -6.94, -3.52, 4.20, 5.41)
    # Relieve the lower click corner. The outer perimeter remains on the bezel.
    large = geom.rect(24.75, -22.30, 6.25, 5.1, -45)
    small = geom.rect(24.75, -22.30, 6.25, 0.04, -45)
    m -= geom.prism(large, -1, 1.40) + geom.loft(large, 1.38, small, 4.26)
    m -= geom.box(-13.54, -10.20, -20.32, -18.8, 5.4, 14.0)
    m -= geom.box(-10.6, -7.29, -21.0, 5.1, 5.40, 40)
    m -= geom.move(geom.prism(geom.grow(card_outline(p), .28), -.01, 1.77), *encoder_transform(p))
    m -= upper_lock.module_cut(p)
    sides, ends = macro_channel(p)
    return (geom.weld(connected(m)) - sides - ends).as_original().simplify(1e-5)


def axle(r, x1, x2, n=144):
    return Manifold.cylinder(x2 - x1, r, r, n).rotate((0, 90, 0)).translate((x1, -11, 6.8))


# Both slicing grids end on 1.80 and 2.60 mm (0.20*n or 0.12 + 0.08*n).
JOURNAL_BED = 6.36


def journal():
    """Print along -X. The board tongue locates the pin, the slide only guides it."""
    # Work in the bed plane (module Z, Y). Clip the two leading corners and
    # taper all four edges of the first 0.4 mm, including the insertion end.
    outline = geom.section([(.90, -16.8), (1.50, -17.40), (13.2, -17.40),
                            (13.2, -4.60), (1.50, -4.60), (.90, -5.2)])
    plate = geom.loft(geom.grow(outline, -.4), 0, outline, .4)
    plate += geom.prism(outline, .4, 1.40)
    tongue = geom.rect(6.28, -11, 2.12, 6.6)
    plate -= geom.loft(geom.grow(tongue, .24), -.04, tongue, .20)
    plate -= geom.prism(tongue, .19, .56)
    plate = plate.translate((0, 0, -JOURNAL_BED)).rotate((0, -90, 0))

    # Relieve the bore mouth at the root. Keep a full diameter bearing
    # land between the relief and the short entry taper on the pin.
    profile = geom.section([(0, 3.76), (1.83, 3.76), (2.02, 3.88), (2.02, 4.36),
                            (1.88, 4.46), (1.88, 4.60), (2.40, 4.60),
                            (2.40, 4.56), (3.25, 4.56), (3.25, 5.04), (0, 5.04)])
    hub = profile.revolve(144).rotate((0, 90, 0)).translate((0, -11, 6.8))
    return geom.weld(plate + hub)


def corner_items(p, lay, press=0, tall=0):
    r, o = shell.ball_cup_frame(p, lay)
    world = lambda m: geom.move(m, r, o)
    s = p.corner_sink

    def placed(k, m, travel=0, turn=0):
        return m.rotate((0, 180, k.rot + turn)).translate((k.u, k.v, travel + s))

    kk = keys(p)
    sw, low = parts.switch(p, tall)
    housing = (sw + low) - parts.stem(p, 3.0)
    return dict(
        control_frame=world(control_frame.control_frame(p).translate((0, 0, -HEIGHT))),
        corner_module=world(module(p, lay)),
        journal=world(journal()),
        saddle=world(encoder_saddle(p)),
        clamps=world(fasteners.clamps(p, fasteners.clamp(p))),
        corner_bridge=world(upper_lock.bridge(p)),
        corner_latch=world(upper_lock.key(p)),
        corner_pcb=world(board_print(p).translate((0, 0, p.corner_datum))),
        corner_sockets=world(sockets(p)),
        encoder_leads=world(encoder_leads(p)),
        encoder=world(geom.move(encoder(p), *encoder_transform(p))),
        wheel=world(geom.move(dial(p), *dial_frame(p))),
        voice_cap=world(
            geom.union_all(placed(k, parts.keycap(p, k), press) for k in kk if k.kind == "voice")
        ),
        click_caps=world(
            geom.union_all(placed(k, parts.keycap(p, k), press) for k in kk if k.kind != "voice")
        ),
        corner_switch=world(geom.union_all(placed(k, housing, turn=switch_turn(k)) for k in kk)),
        corner_legs=world(
            geom.union_all(placed(k, geom.union_all(parts.legs(p)), turn=switch_turn(k)) for k in kk)
        ),
    )
