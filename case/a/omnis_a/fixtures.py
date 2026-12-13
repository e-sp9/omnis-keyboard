"""Right-hand mechanical gauges. Coordinates are unmirrored until STL export."""

from functools import lru_cache
import math

import numpy as np
from manifold3d import CrossSection, Manifold

from . import geom, parts, shell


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
        [(-w / 2 - 1, h / 2 + 1), (-w / 2 - 1, h / 2 - 4), (4 - w / 2, h / 2 + 1)]
    )
    board = geom.prism(outline, 0, p.pcb_t)
    lens = patch(0, 0, *p.lens_wh, p.pcb_t - 0.05, p.pcb_t + p.lens_height)
    cw, ch, ct = p.sensor_connector
    connector = patch(0, (h - ch) / 2, cw, ch, p.pcb_t - 0.05, p.pcb_t + ct)
    window = patch(0, 0, *p.sensor_window, -1, p.pcb_t + p.lens_height + 1)
    printed = board + lens + connector - window
    # Through-notch in the PCB: both bumps can pass, the rear rail retains
    # them at its rear throat. Generate the planar profile in board coordinates.
    g = 0.18
    half = 2.5 + g
    wide = half + p.pin_detent
    profile = geom.section(
        [
            (-wide, -g),
            (wide, -g),
            (wide, p.pin_arm_height + g),
            (half, p.pin_arm_height + g),
            (0, 4.5 + 2 * g),
            (-half, p.pin_arm_height + g),
            (-wide, p.pin_arm_height + g),
        ]
    )
    notch = geom.prism(profile.translate((p.card_pin_x, p.card_pin_z)), -0.1, p.pcb_t + 0.1)
    return (printed - notch).mirror((1, 0, 0))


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


def sensor_pin_origin(p):
    return (p.card_pin_x, board_plane(p) + p.card_pin_rear, p.ball_z + p.card_pin_z)


def sensor_pin_pose(p, pin):
    # Enter from behind the board. The gabled bore crosses the card and leaves
    # both load-bearing cheeks continuous fore to aft beside the printed key.
    return pin.translate(sensor_pin_origin(p))


def sensor_pin_local(p, gap=0):
    return sensor_pin_pose(p, pin_print(p, gap))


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
    w, h = p.sensor_wh
    g = p.card_gap
    y = board_plane(p)
    rear = y + p.pcb_t + g + p.stand_back_wall
    bottom = p.foot_h - p.weight_bay_d - 0.25
    top = p.ball_z + p.rail_top
    low = p.ball_z - h / 2
    sides = []
    for x, cy in stop_centres(p):
        sign = math.copysign(1, x)
        edge = p.lens_wh[0] / 2 + 0.6
        a, b = sorted((sign * edge, sign * (w / 2 + g + (p.optical_outer_wall if sign > 0 else 2.4))))
        r = p.rib_radius
        rib = CrossSection.circle(r, 96).translate((x, cy))
        plan = rib + geom.rect(x, (cy + rear) / 2, 2 * r, rear - cy)
        plan += geom.rect((a + b) / 2, (cy + 2 + rear) / 2, b - a, rear - cy - 2)
        # Keep the smooth rib full diameter throughout the ±3 mm running band.
        stand = geom.prism(plan, bottom, top)
        stand = foot_gusset(p, stand)
        lead = geom.convex([geom.Plane.through((0, -1, 1), (x, cy - r, top - p.lead_chamfer))])
        stand ^= lead
        a, b = sorted((sign * (edge - 0.15), sign * (w / 2 + g)))
        slot = geom.box(a, b, y - g, y + p.pcb_t + g, low, top + 2)
        keeper = p.sensor_package[0] / 2 - 1
        ka, kb = sorted((sign * keeper, sign * (edge + 0.2)))
        lip = geom.box(ka, kb, y + p.pcb_t + p.sensor_package[2] + g, rear, bottom, top)
        if sign > 0:
            # Carry the handle out behind the PCB. A 45-degree underside grows
            # the rear guide from the existing rail above the weight cells.
            x0, x1 = edge, w / 2 + g + p.optical_outer_wall
            outer = sensor_pin_origin(p)[1] - 0.20
            z0 = p.ball_z + p.card_pin_z - 1.0
            tail = geom.box(x0, x1, rear - 0.4, outer, z0 - (outer - rear), z0 + 6.1)
            tail ^= geom.convex([geom.Plane.through((0, 1, -1), (0, outer, z0))])
            stand += tail
        else:
            # The sloping deck clips the back lip near the top. End that lip
            # below the split; the front lead-in stays at its full height.
            stand -= geom.box(-w, 0, y + p.pcb_t + g, rear + 1, p.ball_z + 2.9, top + 1)
            lip -= geom.box(-w, 0, y, rear + 1, p.ball_z + 2.9, top + 1)
        sides.append(stand - slot + lip)
    stand = optical_world(p, geom.union_all(sides) - sensor_pin_local(p, 0.18))
    from . import assembly

    deck, origin = shell.frame(p, assembly.layout(p, "right"))
    below = geom.Plane.through(
        deck[:, 2], origin + deck[:, 2] * (main_datum(p) - p.pcb_t - p.socket_size[2] - 0.5)
    )
    return (stand ^ geom.convex([below])) - cell_clearance(p, assembly.layout(p, "right"))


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


def board_seats(p, lay):
    # Gussets grow inwards from the front/rear walls. The three top faces are
    # coplanar with the underside of the bare board.
    rot, origin = shell.frame(p, lay)
    w = main_datum(p) - p.pcb_t - p.board_seat_gap
    seats = []
    for u, inner, outer in p.board_seat_sites:
        points = []
        for i in (-1.15, 1.15):
            for v, drop in ((inner, 0), (outer, 0), (outer, abs(outer - inner) * 1.8 + 1)):
                q = origin + rot @ np.array([u + i, v, w])
                q[2] -= drop
                points.append(q)
        seats.append(Manifold.hull_points(np.array(points)))
    return geom.union_all(seats) ^ shell.corner_hull(p, lay)


def main_datum(p):
    return p.bottom - p.pcb_plate_gap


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
    """Space gauge on the component side, including the printable left supports."""
    z = main_datum(p) - p.pcb_t
    w, d, h = p.mcu_size
    if not left:
        # Stand the module on its short edge to clear the weight and battery.
        return geom.prism(geom.rect(*p.mcu_uv, d, h, -4.0), z - w, z + 0.02)
    # Offset the left gauge to clear the removable corner. The roots of its
    # supports fit between the sockets and flare out above the switch tails.
    gap = 6.6
    block = patch(*p.left_mcu_uv, w, d, z - gap - h, z - gap)
    rails = [(37.2, 47.8, -1.8, 1.0), (54.2, 58.2, -1.8, 1.8),
             (44.6, 47.8, 0, 8.95), (47.5, 54.1, 3.5, 8.95),
             (37.2, 44.4, 8.85, 16.0), (37.2, 48.0, 12.2, 16.0),
             (48.0, 57.6, 8.0, 12.25), (54.2, 57.6, 8.0, 16.0)]
    ribs = []
    for u0, u1, v0, v1 in rails:
        foot = geom.rect((u0 + u1) / 2, (v0 + v1) / 2, u1 - u0, v1 - v0)
        ribs.append(geom.prism(foot, z - 2.24, z + 0.02))
        ribs.append(geom.loft(geom.grow(foot, 4.0), z - gap - 0.05, foot, z - 2.22))
    limit = patch(*p.left_mcu_uv, w, d, z - gap - 0.1, z + 0.05)
    return block + (geom.union_all(ribs) ^ limit)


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
    for u, v, w, h, d in [p.left_main_fpc if left else p.main_fpc, p.power_switch, p.reset_switch]:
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
    housing = socket_body(p)
    if left:
        housing = housing.mirror((1, 0, 0))
    return shell.to_world(p, lay, geom.union_all([on_board_key(p, k, housing, left) for k in lay.keys]))


def aa_print(p):
    d, length = p.aa_size
    return Manifold.cylinder(length, d / 2, d / 2, 96)


def accessory_gauges(p, lay):
    """Solid max-size AA and USB gauges, sharing the desk orientation of the black base."""
    d, length = p.aa_size
    x, y = p.aa_xy
    aa = aa_print(p).rotate((90, 0, 0)).translate((x, y + length / 2, p.aa_floor + d / 2))
    usb_bounds = shell.cable_window(p, lay).bounding_box()
    x = (usb_bounds[0] + usb_bounds[3]) / 2
    w, depth, h = p.usb_size
    back = lay.v_back - 2.5
    z = p.foot_h + p.cable_sill + (p.cable_h - h) / 2
    usb = patch(x, back - depth / 2, w, depth, z, z + h)
    # Separate the support from the rear wall so the case lifts clear.
    usb += patch(x, back - depth / 2, w, depth, p.foot_h - p.weight_bay_d - 0.25, z + 0.05)
    mouth = patch(x, back - 0.35, w - 1.4, 1.0, z + 0.85, z + h - 0.85)
    return aa, usb - mouth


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
    start = o + optical @ np.array([cw / 2, board_plane(p) - ct / 2, p.ball_z + (p.sensor_wh[1] - ch) / 2])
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


def pin_bump(p, gap=0):
    # The short, steeper withdrawal flank bears inside a matching recess.
    x = 2.5
    y = -p.pin_bump_station
    # The withdrawal flank is towards the handle (+y).
    flank = p.pin_detent / p.pin_exit_run
    outline = geom.section(
        [
            (x - 0.10, y - 1.10 - gap),
            (x + p.pin_detent + gap, y - 0.15),
            (x + p.pin_detent + gap, y + 0.08 + gap),
            (x - 0.10, y + 0.08 + gap + (p.pin_detent + 0.10 + gap) / flank),
        ]
    )
    bump = geom.prism(outline, -gap, p.pin_arm_height + gap)
    if gap:
        # A pitched ceiling over each recess supports the perimeter above it.
        end = geom.prism(
            outline.translate((-2.0, 0)), p.pin_arm_height + gap + 1.49, p.pin_arm_height + gap + 1.50
        )
        bump += Manifold.batch_hull(
            [geom.prism(outline, p.pin_arm_height + gap - 0.01, p.pin_arm_height + gap), end]
        )
    return bump + bump.mirror((1, 0, 0))


def pin_print(p, gap=0, released=False):
    # The rigid centre guides the gable. Two independent, flat-topped arms
    # have two continuous walls even on their last deposited layer.
    hw = 2.5 + gap
    profile = geom.section([(-hw, -gap), (hw, -gap), (hw, 2 + gap), (0, 4.5 + 2 * gap), (-hw, 2 + gap)])
    shaft = geom.prism(profile, -0.1, 10.0 + gap).rotate((90, 0, 0))
    if gap:
        return shaft + pin_bump(p, gap)
    head = geom.box(-3.7, 3.7, -0.15, p.pin_head_len, 0, 3.2)
    nose = geom.convex(
        [
            geom.Plane.through((0, -1, -1), (0, -9, 0)),
            geom.Plane.through((0, -1, 1), (0, -9, 4.5)),
        ]
    )
    radius = p.pin_split_width / 2
    x = hw - p.pin_flex_t - radius
    slot = geom.rect(x, -5.85, 2 * radius, 10.90) + CrossSection.circle(radius, 48).translate((x, -0.40))
    slots = geom.prism(slot + slot.mirror((1, 0)), -1, 6)
    cap = geom.box(hw - p.pin_flex_t - radius, 4, -11, -0.15, p.pin_arm_height, 6)
    arms = (shaft ^ nose) - slots - cap - cap.mirror((1, 0, 0))
    return arms + head if released else arms + head + pin_bump(p)


def pin_sites(p, lay):
    return p.pin_sites_xy


def pin_projection(p, site, case):
    x, y, angle = site
    axis = geom.rot_z(angle)[:, 1]
    distances = []
    for side in (-3.9, 3.9):
        q = np.array([x + side, y, p.foot_h + 3.5])
        hit = case.ray_cast(q + axis * 8, q - axis * 17)[0].position
        distances.append(p.pin_head_len - (np.array(hit) - q) @ axis)
    return min(distances), max(distances)


def pins(p, lay, gap=0, dz=0):
    key = pin_print(p, gap).translate((0, 0, dz))
    if gap:
        key += pin_bump(p, gap)
    return [key.rotate((0, 0, a)).translate((x, y, p.foot_h + 2)) for x, y, a in pin_sites(p, lay)]


def case_pin_bores(p, lay):
    """Existing silver-shell interface, including the original inner relief."""
    g = 0.18
    hw = 2.5 + g
    profile = geom.section([(-hw, -g), (hw, -g), (hw, 2 + g), (0, 4.5 + 2 * g), (-hw, 2 + g)])
    shaft = geom.prism(profile, -0.1, 10 + g).rotate((90, 0, 0))
    relief = geom.prism(
        geom.section(
            [
                (2.4, -7.7 - 0.9 - g),
                (2.5 + 0.38 + g, -7.7 - 0.10),
                (2.5 + 0.38 + g, -7.7 + 0.12),
                (2.4, -7.7 + 0.67 + g),
            ]
        ),
        -g,
        1.8 + g,
    )
    cutter = (shaft + relief).translate((0, 0, p.case_pin_bore_lift)) + relief
    return [cutter.rotate((0, 0, a)).translate((x, y, p.foot_h + 2)) for x, y, a in pin_sites(p, lay)]


def pin_bosses(p, lay):
    z = p.foot_h
    pieces = []
    for x, y, a in pin_sites(p, lay):
        boss = geom.box(-4.8, 4.8, -10.8, -4.9, z - p.weight_bay_d - 0.25, z + 8.5)
        if a == 180 or lay.side == "left":
            boss ^= geom.convex([geom.Plane.through((0, 1, 1), (0, -4.9, z + 8.5 - 1.2))])
        pieces.append(boss.rotate((0, 0, a)).translate((x, y, 0)))
    return geom.union_all(pieces)


@lru_cache(maxsize=8)
def foot_fixtures(p, lay):
    _, usb = accessory_gauges(p, lay)
    return (
        (optical_stand(p) if lay.side == "right" else Manifold())
        + cup_towers(p, lay)
        + pin_bosses(p, lay)
        + usb
        - geom.union_all(pins(p, lay, 0.18, -p.foot_pin_bore_drop))
    )
