"""Left controls: two upright clicks, a scroll drum between them and the voice key above.

Module frame: x towards the front of the case, y up the bezel, z into the case. The face of the
module (z = 0) lies on the bed. The switch seats are sunk by corner_sink, so the drum stands
proud of the caps although its axis is close to the bezel.
"""

from functools import lru_cache

import numpy as np
from manifold3d import CrossSection, JoinType, Manifold

from . import control_frame, fasteners, fixtures as f, geom, parts, shell
from .layout import Key, well_gap
from .params import HEIGHT


def click_key(p, name="click", u=0.0, v=0.0, rot=90.0, turn=180.0):
    """1.75u cap. On the corner its long side runs up the bezel."""
    w = p.click_w * p.pitch - (p.pitch - p.cap)
    return Key(name, "thumb", u, v, rot=rot, cap_w=w, cap_d=p.cap, turn=turn)


def voice_key(p, name="voice", u=0.0, v=0.0, rot=0.0, turn=0.0):
    """The 1u thumb slope rises towards +Y, away from the drum."""
    return Key(name, "voice", u, v, rot=rot, cap_w=p.cap, cap_d=p.cap, turn=turn)


def keys(p):
    make = {"click": click_key, "voice": voice_key}
    return tuple(make[kind](p, name, x, y, rot, turn) for name, kind, x, y, rot, turn in p.corner_keys)


def clicks(p):
    return tuple(k for k in keys(p) if k.kind != "voice")


def switch_turn(k):
    return k.turn


def cap_window(p, k, grow=0.0):
    """Mitred opening round one cap. The frame and the wells of the module share it."""
    voice = k.kind == "voice"
    m = well_gap(p, k) if voice else p.control_clearance
    w, d = (k.cap_d, k.cap_w) if round(k.rot) % 180 else (k.cap_w, k.cap_d)
    x, y = w / 2 + m + grow, d / 2 + m + grow
    # Preserve both diagonal webs at the face. A full 0.50 mm bevel on
    # both sides would remove 1 mm of each web. Break only 0.05 mm there.
    clip = 1.22 if voice else p.control_clip
    normal = clip + (2 - np.sqrt(2)) * grow
    web = (clip if voice else 2.05) + (2 - .10 * np.sqrt(2)) * grow
    bl = br = tl = tr = normal
    if voice:
        bl = br = web
    elif k.u > 0:
        tl = web
    else:
        tr = web
    points = [(-x + bl, -y), (x - br, -y), (x, -y + br), (x, y - tr),
              (x - tr, y), (-x + tl, y), (-x, y - tl), (-x, -y + bl)]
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


def rib_press(p, lay):
    """World space the crush ribs share with the encoder shaft on purpose (the interference fit)."""
    ribs = crush_ribs(p, p.dial_rib_tip_d, -p.dial_engagement, 0.01)
    return geom.move(geom.move(ribs, *dial_frame(p)), *shell.ball_cup_frame(p, lay))


def rim_section(p, inset=0.0):
    """Flat tooth tips, the same feel as the REV.0 dial."""
    radius = p.dial_d / 2
    half = p.dial_tip_width / (2 * radius)
    pitch = 2 * np.pi / p.dial_teeth
    angles = np.arange(p.dial_teeth)[:, None] * pitch
    a = (angles + np.array([-half, half, pitch / 2])).ravel()
    radii = np.tile([radius - inset, radius - inset, radius - max(p.dial_knurl, inset)], p.dial_teeth)
    return geom.section(np.column_stack([np.cos(a), np.sin(a)]) * radii[:, None])


def dial(p, ribs=True, facets=144):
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
    solid -= geom.prism(outer_shaft(p, p.dial_radial_gap, p.dial_flat_gap, facets), -p.dial_engagement - 0.1, 0.)
    if ribs:
        solid += crush_ribs(p, p.dial_rib_tip_d, -p.dial_engagement, 0.01)
    solid += geom.prism(shaft_key(p, p.dial_key_gap, p.dial_inner_flat_gap), -p.dial_engagement, 0.05)
    return geom.weld(solid)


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
    """Straight edges only: two legs under the clicks and a head under the voice key."""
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
    tails = f.patch(x, y, 10., 1.1, -.60, .02)
    return board + tails + f.patch(x, y, w, d, p.pcb_t - 0.02, p.pcb_t + h)


# ---- Retainer ------------------------------------------------------------------------------------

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
    c = 1.2
    bar = geom.section([(y0 + c, z0), (y1 - c, z0), (y1, z0 + c), (y1, z1 - c), (y1 - c, z1),
                        (y0 + c, z1), (y0, z1 - c), (y0, z0 + c)])
    along = lambda s, a, b: geom.move(geom.prism(s, a, b), np.array([[0., 0., 1.], [1., 0., 0.], [0., 1., 0.]]), np.zeros(3))
    body = along(bar, seat, back)
    half = p.m2_head_d / 2
    # Stay above the lower lands of the module, which reach the pillars of the foot.
    lx, ly, width, depth = p.corner_lower_land
    floor = ly + depth / 2 + .24
    for x, y in screws:
        w = half + p.retainer_cheek
        lug = geom.box(seat, x + 2.6, max(y - w, floor), y + w, low, z1)
        # Open the slot over the screw head to the back and to the outside.
        lug -= geom.box(x - half - .25, x + 9, y - half - .05, y + half + .05, low + p.retainer_grip, z1 + 1)
        body += lug
    for x, y in screws:
        # The bore prints on its side: a steep gable on its upper half only.
        r0, slope = p.m2_clear_d / 2, 1.25
        t = r0 / np.hypot(1, slope)
        gable = geom.section([(x + t, y - t * slope), (x + r0 * np.hypot(1, slope), y), (x + t, y + t * slope)])
        body -= geom.prism(gable + fasteners.disc((x, y), p.m2_clear_d), low - 1, low + p.retainer_grip + .5)
    body -= geom.box(lx - width / 2 - .4, lx + width / 2 + .4, ly - 6, floor, low - 1, z1 + 1)
    # The solder joints, the tails and the leads pass below the bar.
    body -= geom.box(seat - 1, seat + 12, *p.retainer_window, 0, z0)
    body = on_side(p, body)
    pilot = fasteners.pilot(p, p.encoder_depth)
    body -= geom.move(geom.union_all(pilot.translate((x, y, 0)) for x, y in ear_sites(p)), r, o)
    return body.simplify(1e-5)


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
    """Sunk seats. Every ceiling over the bed is a slope of 45 degrees or steeper."""
    s, slope, cut = p.corner_sink, 1.15, None
    for k in keys(p):
        mouth = cap_window(p, k)
        # The well of the voice key runs straight into the ring. A narrower pocket would leave a thin ceiling.
        pocket = np.ptp(np.array(mouth.bounds())[::2]) if k.kind == "voice" else p.sw_flange + .4
        # The rim of the housing (15 mm) centres on a tapered ring. Its underside stops on the
        # board at the same height, so the ring only has to stay out of its way.
        low = s - (pocket - p.sw_flange - .08) / 2 * slope
        seat = geom.prism(k.square(pocket), -1, low)
        seat += geom.loft(k.square(pocket), low, k.square(p.hole), low + (pocket - p.hole) / 2 * slope)
        if k.kind == "voice":
            body = seat ^ geom.prism(mouth, -2, p.corner_datum)
        else:
            # A moat for the skirt of the cap at full travel. Its roof is a 45 degree gable, and the
            # two islands inside the cap keep every span short.
            z0, half, end = p.click_well
            lo, hi = np.array(mouth.bounds()).reshape(2, 2) - [k.u, k.v]
            strips = [(sign * (half + hi[0]) / 2, 0, hi[0] - half, hi[1] - lo[1]) for sign in (-1, 1)]
            strips += [(0, sign * (end + hi[1]) / 2, hi[0] - lo[0], hi[1] - end) for sign in (-1, 1)]
            body = None
            for x, y, w, d in strips:
                run = min(w, d) / 2 - .01
                ridge = geom.rect(k.u + x, k.v + y, w - 2 * run if w < d else w, d - 2 * run if d < w else d)
                gable = Manifold.batch_hull([geom.prism(geom.rect(k.u + x, k.v + y, w, d), -1, z0),
                                             geom.prism(ridge, z0 + run - .01, z0 + run)])
                body = gable if body is None else body + gable
            body ^= geom.prism(mouth, -2, 20)
            body += seat
        cut = body if cut is None else cut + body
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
    panel -= f.patch(x, y, 10.8, 2.0, datum - .90, datum + .1)
    for x, y in p.corner_screws:
        panel += fasteners.shaft(p.insert_boss_d, datum - .1, datum + 4.0, (x, y))
    panel += fasteners.register(p, p.corner_locators).translate((0, 0, datum))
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
        panel -= fasteners.pilot(p, p.insert_depth).translate((x, y, datum + 4.0))
    for x, y in p.retainer_screws:
        panel -= fasteners.pilot(p, p.insert_depth).translate((x, y, flange))
    panel -= geom.box(27.45, 31., 8.55, 11., 25.45, 28.)
    _, pocket = control_frame.latch_sections(p)
    return geom.weld(panel - control_frame.pair(p, pocket))


def corner_items(p, lay, press=0, tall=0):
    r, o = shell.ball_cup_frame(p, lay)
    world = lambda m: geom.move(m, r, o)
    s = p.corner_sink

    def placed(k, m, travel=0, turn=0):
        return m.rotate((0, 180, k.rot + turn)).translate((k.u, k.v, travel + s))

    kk = keys(p)
    sw, low = parts.switch(p, tall)
    sw -= parts.stem(p).translate((0, 0, -3.0))
    return dict(
        control_frame=world(control_frame.control_frame(p).translate((0, 0, -HEIGHT))),
        corner_module=world(module(p, lay)),
        saddle=world(encoder_saddle(p)),
        **{k: world(m) for k, m in fasteners.corner_keepers(p, fasteners.washer(p),
                                                          fasteners.clamp(p)).items()},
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
        corner_switch=world(geom.union_all(placed(k, sw + low, turn=switch_turn(k)) for k in kk)),
        corner_legs=world(
            geom.union_all(placed(k, geom.union_all(parts.legs(p)), turn=switch_turn(k)) for k in kk)
        ),
    )
