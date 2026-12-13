"""Right-hand mechanical gauges. Coordinates are unmirrored until STL export."""

from functools import lru_cache
import math

import numpy as np
from manifold3d import CrossSection, Manifold

from . import fasteners, geom, parts, shell


def patch(cx, cy, width, depth, z0, z1):
    return geom.prism(geom.rect(cx, cy, width, depth), z0, z1)


def optical_frame(p):
    # x across the card, y horizontally into the case, z above the desk.
    return geom.rot_z(90 - p.facet_yaw - p.sensor_yaw_offset), np.array([p.ball_x, p.ball_y, 0.0])


def optical_world(p, m):
    return geom.move(m, *optical_frame(p))


def board_plane(p):
    return p.ball_d / 2 + p.working_distance + p.lens_height


def sensor_print(p):
    """Back face on the bed. The recessed optical axis remains visible through the window."""
    w, h = p.sensor_wh
    outline = geom.rect(0, 0, w, h) - geom.section(
        [(-w / 2 - 1, h / 2 + 1), (-w / 2 - 1, h / 2 - 4), (7 - w / 2, h / 2 + 1)]
    )
    board = geom.prism(outline, 0, p.pcb_t)
    lens = patch(0, 0, *p.lens_wh, p.pcb_t - 0.05, p.pcb_t + p.lens_height)
    cw, ch, ct = p.sensor_connector
    connector = patch(0, (h - ch) / 2, cw, ch, p.pcb_t - 0.05, p.pcb_t + ct)
    window = patch(0, 0, *p.sensor_window, -1, p.pcb_t + p.lens_height + 1)
    printed = board + lens + connector - window
    holes = fasteners.mounting_holes(p, p.optical_screws, p.optical_locators)
    return (printed - geom.prism(holes, -.1, p.pcb_t + .1)).mirror((1, 0, 0))


def package_print(p):
    w, h, t = p.sensor_package
    block = patch(0, 0, w, h, 0, t)
    wx, wy = p.sensor_window
    peg = patch(0, 0, wx - 2 * p.card_gap, wy - 2 * p.card_gap, t - 0.02, t + p.package_tongue)
    return block + peg - patch(0, 0, wx / 2, wy / 2, -1, t + p.package_tongue + 1)


def package_world(p, printed):
    t = p.sensor_package[2]
    return optical_world(p, printed.rotate((90, 0, 0)).translate((0, board_plane(p) + p.pcb_t + t, p.ball_z)))


def sensor_world(p, printed):
    return optical_world(
        p, printed.mirror((1, 0, 0)).rotate((90, 0, 0)).translate((0, board_plane(p) + p.pcb_t, p.ball_z))
    )




def stop_centres(p):
    d = p.ball_d / 2 + p.stop_gap + p.rib_radius
    return [
        (d * math.sin(a), d * math.cos(a))
        for a in np.radians([-p.rib_angle - p.sensor_yaw_offset, p.rib_angle - p.sensor_yaw_offset])
    ]


def foot_gusset(p, body):
    # Grow the root outward at 45 degrees, preserving the full loaded section.
    z = p.foot_h
    cross = body.slice(z + 0.02)
    if cross.is_empty():
        return body
    levels = [(z - p.weight_bay_d - 0.24, p.root_flare), (z, p.root_flare), (z + p.root_flare, 0)]
    rings = [geom.prism(geom.grow(cross, g, True) if g else cross, h, h + 0.01) for h, g in levels]
    return body + Manifold.batch_hull(rings[:2]) + Manifold.batch_hull(rings[1:])


def cell_clearance(p, lay):
    return geom.union_all([geom.box(*b, p.foot_h - p.weight_bay_d, 80) for b in shell.weight_bays(p, lay)])


def optical_stand(p):
    # Continuous cheeks and a recessed lip capture the optical flange against
    # the board. Insert from behind, before weights, battery or shell.
    from . import assembly
    lay = assembly.layout(p, "right")
    y, z = board_plane(p), p.ball_z
    bottom = p.foot_h - p.weight_bay_d - .25
    sides = []
    for x, cy in stop_centres(p):
        sign = math.copysign(1, x)
        a, b = sorted((sign * 5.5, sign * 14.45))
        root = geom.box(a, b, y - 5.65, y + 4.4, bottom, z - p.sensor_wh[1] / 2 - .25)
        # Front step 1.1 mm wide along each side of the flange.
        seat = geom.box(a, b, y - 5.65, y, bottom, z + p.rail_top)
        edge = p.lens_wh[0] / 2 + .20
        seat -= geom.box(-edge, edge, y - p.lens_height - .10, y + 1, z - 5, z + 6)
        rib = fasteners.shaft(2 * p.rib_radius, bottom, z + p.rail_top, (x, cy))
        web = geom.box(x - p.rib_radius, x + p.rib_radius, cy, y, bottom, z + p.rail_top)
        stand = foot_gusset(p, root + seat + web + rib)
        # A vertical relief splits the wide infill span below the card.
        channel = (8.85, y - 2.0) if x > 0 else (-8., y - 1.4)
        end = z - 9.30
        core = fasteners.shaft(2.2, bottom - .1, end, channel)
        roof = Manifold.cylinder(1.35, 1.1, 0, 64).translate((*channel, end - .01))
        # Vent each hollow to the open face. A gable keeps the short port printable.
        u, v = channel
        vent = geom.section([(v-.8, 10), (v+.8, 10), (v+.8, 11), (v, 12), (v-.8, 11)])
        start, end = sorted((u, 4*sign))
        duct = geom.move(geom.prism(vent, start, end), np.eye(3)[:, [1,2,0]], np.zeros(3))
        stand -= core + roof + duct
        lead = geom.convex([geom.Plane.through((0, -1, 1), (x, cy - p.rib_radius,
                                                          z + p.rail_top - p.lead_chamfer))])
        sides.append(stand ^ lead)
    # Local +z is directed toward the ball.
    # Loose dowels avoid unsupported horizontal pins in the printed rails.
    pins = fasteners.repeated(fasteners.shaft(p.dowel_d, -.1, 2.6), p.optical_locators)
    bores = fasteners.repeated(fasteners.pilot(p, p.insert_short_depth).mirror((0, 0, 1)),
                               p.optical_screws)
    stand = geom.union_all(sides) - geom.move(pins, *fasteners.optical_mount(p))
    # Teardrop crowns carry each horizontal bore without a flat roof.
    for sites, radius, depth in ((p.optical_screws, p.insert_hole_d / 2, p.insert_short_depth),
                                 (p.optical_locators, p.dowel_d / 2, 2.6)):
        t = radius / np.sqrt(2)
        crown = geom.section([(-t, t), (t, t), (0, 2*t + .08)])
        bores += fasteners.repeated(geom.prism(crown, -.01, depth), sites)
    stand -= geom.move(bores, *fasteners.optical_mount(p))
    deck, origin = shell.frame(p, lay)
    below = geom.Plane.through(deck[:, 2], origin + deck[:, 2] *
                               (main_datum(p) - p.pcb_t - p.socket_size[2] - .5))
    return (optical_world(p, stand) ^ geom.convex([below])) - cell_clearance(p, lay)


def cup_ears(p):
    z0, z1 = parts.ball_cup_flange_top_z(p), parts.ball_cup_back_z(p)
    ears = [geom.box(x - 2.1, x + 2.1, *p.cup_ear_y, z0 - 0.15, z1) for x in (-p.cup_ear_x, p.cup_ear_x)]
    return geom.union_all(ears) - parts.bowl_cutters(p)


def cup_towers(p, lay):
    rot, origin = shell.ball_cup_frame(p, lay)
    top = parts.ball_cup_back_z(p) + p.cheek_gap
    safe = shell._cavity_safe(p, lay, 0.35)
    # A prism under each ear, clipped to the rear datum plane and the base opening.
    out = []
    for sx in (-1, 1):
        points = [
            origin + rot @ np.array([sx * x, y, z])
            for x in p.cup_post_span
            for y in p.cup_ear_y
            for z in (top, top + 10)
        ]
        footprint = CrossSection.hull_points(np.array(points)[:, :2])
        post = geom.prism(footprint, p.foot_h - p.weight_bay_d - 0.25, max(q[2] for q in points))
        n = shell.facet_normal(p, lay)
        post ^= geom.convex([geom.Plane(n, n @ origin - top)])
        deck, trans = shell.frame(p, lay)
        below = geom.Plane.through(
            deck[:, 2], trans + deck[:, 2] * (main_datum(p) - p.pcb_t - p.socket_size[2] - 0.6)
        )
        # Widen the lower shank to resist off-axis bending, tapering back to
        # the original envelope below the ear. An upper bevel leads the ear in.
        mid = p.ball_z - 12
        wide = geom.grow(footprint, 2.4, True)
        post += Manifold.batch_hull(
            [geom.prism(wide, p.foot_h - 1, mid), geom.prism(footprint, mid + 5, mid + 5.05)]
        )
        post = foot_gusset(p, post)
        top_z = (post ^ safe ^ geom.convex([below])).bounding_box()[5]
        # n·q <= n·origin-top at the ear; additional diagonal cut on the upper edge.
        diag = n + np.array([0.0, 0.0, 1.0])
        bevel = geom.Plane(diag, (n @ origin - top + top_z - p.lead_chamfer) / np.linalg.norm(diag))
        upper = post ^ safe ^ geom.convex([below, bevel])
        # Extend the load-bearing section through the floor of any weight channel.
        root = geom.prism(upper.slice(p.foot_h + 0.02), p.foot_h - p.weight_bay_d - 0.25, p.foot_h + 0.05)
        out.append(upper + root)
    return geom.union_all(out) - cell_clearance(p, lay)




def main_datum(p):
    return -p.seat_t


def switch_holes(p, left=False):
    cs = CrossSection.circle(p.pcb_post_d / 2, 40)
    for x, y in parts.TERMINALS:
        cs += CrossSection.circle(p.pcb_pin_d / 2, 24).translate((-x, y))
    x, y = parts.LEG
    holes = cs + CrossSection.circle(p.pcb_leg_d / 2, 24).translate((-x, y))
    return holes.mirror((1, 0)) if left else holes


def key_turn(p, key, left=False):
    return 180.0 if key.name in (p.left_flip_keys if left else p.pcb_flip_keys) else 0.0


def on_board_key(p, key, solid, left=False):
    return parts.place_on_key(p, key, solid.rotate((0, 0, key_turn(p, key, left))))


def rev_c_socket(p, left):
    """Kailh CPG135001S30 Rev C, page 1. Return the socket and the two copper lands.

    https://www.kailhswitch.com/uploads/15927/files/CPG135001S30.pdf
    Keep the contact midpoint of the switch model (2.10 mm pitch vs 2.20 here).
    Use the full shoulders and terminal thickness for a conservative envelope.
    """
    z = main_datum(p) - p.pcb_t
    cx, cy = p.socket_xy
    shoulders, terminals, lands = [], [], []
    for sign in (-1, 1):
        y = cy + sign * 1.10
        # Overall widths: shoulders 9.95, terminals 13.45, land inner edges 9.55.
        shoulders.append(geom.rect(cx + sign * 2.475, y, 5.0, 4.65))
        terminals.append(patch(cx + sign * 5.75, y, 1.95, 1.68, z - 1.85, z))
        lands.append(patch(cx + sign * 6.075, y, 2.60, 2.60, z - 0.035, z))
    waist = geom.grow(geom.grow(geom.union_all(shoulders), 2.0, True), -2.0, True)
    body = geom.prism(waist, z - 1.85, z)
    for sign in (-1, 1):
        pos = (cx + sign * 2.5, cy + sign * 1.10)
        body += geom.prism(CrossSection.circle(1.45, 64).translate(pos), z - 0.2, z + 1.30)
        body -= geom.prism(CrossSection.circle(0.60, 48).translate(pos), z - 2.0, z + 1.40)
    socket = body + geom.union_all(terminals)
    pads = geom.union_all(lands)
    if left:
        return socket.mirror((1, 0, 0)), pads.mirror((1, 0, 0))
    return socket, pads


def controller(p, left):
    z = main_datum(p) - p.pcb_t
    w, d, h = p.mcu_size
    return patch(*(p.left_mcu_uv if left else p.mcu_uv), w, d, z - h, z + .02)


def main_ports(p, left):
    return [p.left_main_fpc if left else p.main_fpc, (37.5, -35.5, 10., 2.8, 2.8),
            (53.0, -34.45, 7., 2.8, 2.8)]


def main_board(p, lay):
    top = main_datum(p)
    bottom = top - p.pcb_t
    # Keep the front tongue for power and reset after moving the controller.
    outline = CrossSection.hull_points(
        np.vstack(
            [k.cap_poly((p.pcb_key_width - p.cap) / 2) for k in lay.keys]
            + [geom.rect_corners(15.0, -29.0, 23.0, 19.8)]
        )
    )
    left = lay.side == "left"
    if left:
        outline = CrossSection.batch_hull([outline, geom.rect(*p.left_board_toe)])
    holes = geom.union_all(
        [switch_holes(p, lay.side == "left").rotate(k.rot + key_turn(p, k, lay.side == "left")).translate((k.u, k.v)) for k in lay.keys]
    )
    rot, origin = shell.frame(p, lay)
    inside = geom.move(shell.cavity(p, lay), rot.T, -rot.T @ origin)
    allowable = geom.grow(inside.slice(bottom) ^ inside.slice(top) ^ inside.slice(top + 1.15), -0.90)
    outline = geom.grow(outline, 1.7, True) ^ allowable
    outline += geom.grow(holes, 0.98, True)
    lands = geom.move(socket_envelopes(p, lay), rot.T, -rot.T @ origin).project()
    outline += geom.grow(lands, 0.43, True)
    _, pads = rev_c_socket(p, left)
    copper = geom.union_all(on_board_key(p, k, pads, left).project() for k in lay.keys)
    outline += geom.grow(copper, 0.32, True)
    # Respect the narrowest part of the entire insertion opening.
    walls = geom.move(shell.base(p, lay), rot.T, -rot.T @ origin)
    rim = (walls ^ geom.box(-160, 160, -120, 120, bottom + 0.04, p.top + 1)).project()
    outline -= geom.grow(rim, 0.16, True)
    for u, v in p.plate_screws + p.plate_locators:
        outline += fasteners.disc((u, v), 6.)
    for u, v, w, d, _ in main_ports(p, left):
        outline += geom.rect(u, v, w + .8, d + .8)
    outline += geom.rect(*(p.left_mcu_uv if left else p.mcu_uv), 11., 15.8)
    for u, v in p.deck_screws:
        outline -= geom.rect(u - 5., v, 17.6, 7.6)
    outline += geom.grow(holes, 1.02, True) + geom.grow(lands, .45, True)
    holes += fasteners.mounting_holes(p, p.plate_screws, p.plate_locators)
    board = geom.prism(outline - holes, bottom, top)

    # Paired raised chevrons on the component face identify reversed keys.
    for key in lay.keys:
        if key_turn(p, key, lay.side == "left"):
            arrow = geom.section(
                [(-1, -0.65), (0, 0.55), (1, -0.65), (0.55, -0.95), (0, -0.30), (-0.55, -0.95)][::-1]
            )
            board += geom.prism(
                arrow.rotate(180).translate((key.u, key.v + 3.6)), bottom - 0.40, bottom + 0.02
            )
    board += controller(p, left)
    for u, v, w, h, d in main_ports(p, left):
        board += patch(u, v, w, h, bottom - d, bottom + 0.02)
    # Two guides on the component side keep the service loop away from the switch tails.
    centre = np.array([p.main_fpc[0] - p.wire_loop_radius, p.wire_fold_v])
    radius, start, end = p.wire_guide_arc
    posts = [
        CrossSection.circle(p.wire_guide_radius, 32).translate(
            centre + radius * np.array([np.cos(a), np.sin(a)])
        )
        for a in np.deg2rad(np.linspace(start, end, 8))
    ]
    if not left:
        board += geom.prism(CrossSection.batch_hull(posts), p.wire_fold_w - 1, bottom + 0.02)
    guide_xy = p.left_wire_guide_xy if left else p.wire_guide_xy
    root = CrossSection.circle(p.wire_guide_root, 64).translate(guide_xy)
    tip = CrossSection.circle(p.wire_guide_tip, 64).translate(guide_xy)
    board += Manifold.batch_hull(
        [geom.prism(root, bottom, bottom + 0.02), geom.prism(tip, p.wire_fold_w - 1, p.wire_fold_w - 0.98)]
    )
    return board


def main_print(p, lay):
    # Mirror for the actual right hand and turn the plate-facing face down.
    printed = main_board(p, lay).mirror((0, 0, 1)).translate((0, 0, main_datum(p)))
    return printed.mirror((1, 0, 0)) if lay.side == "left" else printed


def main_world(p, lay, printed):
    if lay.side == "left":
        printed = printed.mirror((1, 0, 0))
    return shell.to_world(p, lay, printed.mirror((0, 0, 1)).translate((0, 0, main_datum(p))))


def socket_body(p):
    w, d, h = p.socket_size
    z = main_datum(p) - p.pcb_t
    cx, cy = p.socket_xy
    collar_d, collar_h, bore = p.socket_collar
    tab_w, tab_h = p.socket_tab
    span = abs(parts.TERMINALS[1][0] - parts.TERMINALS[0][0])
    pad_w, pad_d = p.socket_housing_w - span, d - p.socket_pin_pitch_y
    pads = []
    for sign in (-1, 1):
        x, y = cx + sign * span / 2, cy + sign * p.socket_pin_pitch_y / 2
        pads.append(geom.rect(x, y, pad_w, pad_d))
    # The drawing has a stepped waist between the two contacts. Round its
    # inner corners while keeping the outside dimensions at the upper limit.
    outline = geom.grow(geom.grow(pads[0] + pads[1], 1.2, True), -1.2, True)
    housing = geom.prism(outline, z - h, z)
    for sign in (-1, 1):
        x, y = cx + sign * span / 2, cy + sign * p.socket_pin_pitch_y / 2
        tab_length = (w - span) / 2
        housing += patch(x + sign * tab_length / 2, y, tab_length, tab_w, z - tab_h, z)
        circle = CrossSection.circle(collar_d / 2, 32).translate((x, y))
        housing += geom.prism(circle, z - 0.1, z + collar_h)
        hole = CrossSection.circle(bore / 2, 32).translate((x, y))
        housing -= geom.prism(hole, z - h - 0.1, z + collar_h + 0.1)
    return housing


def socket_envelopes(p, lay):
    left = lay.side == "left"
    socket, pads = rev_c_socket(p, left)
    return shell.to_world(p, lay, geom.union_all(on_board_key(p, k, socket + pads, left)
                                                for k in lay.keys))


def aa_print(p):
    return fasteners.battery(p)


def accessory_gauges(p, lay):
    aa = aa_print(p).translate((*p.aa_xy, p.aa_floor))
    return aa, geom.move(fasteners.rear_board(p), *fasteners.rear_frame(p, lay))


def cubic(a, b, c, d):
    t = np.linspace(0, 1, 25)[:, None]
    return (1 - t) ** 3 * a + 3 * (1 - t) ** 2 * t * b + 3 * (1 - t) * t * t * c + t**3 * d


def wire_path(p, lay, lift=0.0):
    # The cable leaves the sensor connector sideways. In deck coordinates the
    # two tangential bends join one constant-radius half circle.
    deck, org = shell.frame(p, lay)
    if lay.side == "left":
        r, o = shell.ball_cup_frame(p, lay)
        x, y, _, _, height = p.corner_fpc
        start = o + r @ np.array([x, y, p.corner_datum + p.pcb_t + height])
        a = deck.T @ (start - org)
        direction = deck.T @ r[:, 2]
        u, v, _, d, h = p.left_main_fpc
        end = np.array([u, v + d / 2, main_datum(p) - p.pcb_t - h + 1 + lift])
        row = next(row for row in p.left_wire_service if row[0] == lift)
        _, mid, handle, lead_length, first, last = row
        mid, handle = np.array(mid), np.array(handle)
        lead = a + direction * lead_length
        points = np.vstack(
            [
                np.linspace(a, lead, 8)[:-1],
                cubic(lead, lead + direction * first, mid - handle, mid)[:-1],
                cubic(mid, mid + handle, end + np.array([0, last, 0]), end),
            ]
        )
        return org + points @ deck.T
    optical, o = optical_frame(p)
    cw, ch, ct = p.sensor_connector
    start = o + optical @ np.array([cw / 2, board_plane(p) - ct / 2 - .20, p.ball_z + (p.sensor_wh[1] - ch) / 2])
    a = deck.T @ (start - org)
    direction = deck.T @ optical[:, 0]
    u, v, w, d, h = p.main_fpc
    end = np.array([u, v + d / 2, main_datum(p) - p.pcb_t - h + 1.0 + lift])
    radius = p.wire_loop_radius
    left = np.array([u - 2 * radius, p.wire_fold_v, p.wire_fold_w])
    right = left + np.array([2 * radius, 0, 0])
    Y = np.array([0.0, 1.0, 0.0])
    if lift:
        # Same cable held by hand after lifting the board off the guides.
        _, mid, handle, lead_length, first_handle, last_handle = next(
            row for row in p.wire_service if row[0] == lift
        )
        mid = np.array(mid)
        handle = np.array(handle)
        lead = a + direction * lead_length
        points = np.vstack(
            [
                np.linspace(a, lead, 10)[:-1],
                cubic(lead, lead + direction * first_handle, mid - handle, mid)[:-1],
                cubic(mid, mid + handle, end + last_handle * Y, end),
            ]
        )
        return org + points @ deck.T
    angle = np.linspace(math.pi, 0, 41)
    arc = left + np.column_stack([radius * (1 + np.cos(angle)), radius * np.sin(angle), np.zeros_like(angle)])
    lead = a + direction * p.wire_lead
    path = np.vstack(
        [
            np.linspace(a, lead, 12)[:-1],
            cubic(lead, lead + direction * p.wire_tangent, left - 7 * Y, left)[:-1],
            arc[:-1],
            cubic(right, right - 8 * Y, end + 8 * Y, end),
        ]
    )
    return org + path @ deck.T


def cable_tube(points, diameter):
    from manifold3d import Mesh
    t = np.gradient(points, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = geom.unit(np.cross(t[0], [0, 0, 1]))
    rings = []
    sides = 24
    a = np.arange(sides) * 2 * math.pi / sides
    for pos, d in zip(points, t):
        u = geom.unit(u - d * (u @ d))
        v = np.cross(d, u)
        rings.extend(pos + diameter / 2 * (np.cos(a)[:, None] * u + np.sin(a)[:, None] * v))
    faces = []
    for k in range(len(points) - 1):
        for i in range(sides):
            j = (i + 1) % sides
            A = k * sides + i
            B = k * sides + j
            faces.extend([[A, B, B + sides], [A, B + sides, A + sides]])
    for i in range(1, sides - 1):
        faces.extend([[0, i + 1, i], [(len(points) - 1) * sides + j for j in (0, i, i + 1)]])
    return Manifold(Mesh(np.asarray(rings, dtype=np.float32), np.asarray(faces, dtype=np.uint32)))


def wire_envelope(p, lay, path=None):
    points = wire_path(p, lay) if path is None else path
    tube = cable_tube(points, p.wire_d)
    # Exact tangent planes at the two port mouths remove polygon end overshoot.
    deck, _ = shell.frame(p, lay)
    start_normal = -geom.unit(points[1] - points[0]) if lay.side == "left" else -optical_frame(p)[0][:, 0]
    topcut = geom.convex([geom.Plane.through(start_normal, points[0])])
    endcut = geom.convex([geom.Plane.through(deck[:, 1], points[-1])])
    for cut, pt in ((topcut, points[0]), (endcut, points[-1])):
        tube -= cut ^ Manifold.cube((2.1, 2.1, 2.1), True).translate(tuple(pt))
    return tube


@lru_cache(maxsize=8)
def foot_fixtures(p, lay):
    return (optical_stand(p) if lay.side == "right" else Manifold()) + cup_towers(p, lay)
