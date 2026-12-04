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
    pin = sensor_pin_local(p, gap=0.18)
    in_print = pin.translate((0, -board_plane(p) - p.pcb_t, -p.ball_z)).rotate((-90, 0, 0))
    # The assembly model is pre-mirror. With the rear face on the bed the
    # asymmetric notch must be reflected once for the physical right hand.
    return (printed - in_print).mirror((1, 0, 0))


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


def sensor_pin_pose(p, pin):
    # Key enters through the outside of the right rail, parallel to the card.
    return pin.rotate((0, 0, -90)).translate(
        (
            p.sensor_wh[0] / 2 + p.card_pin_head_offset,
            board_plane(p) - p.card_pin_front_offset,
            p.ball_z + p.card_pin_z,
        )
    )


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
        a, b = sorted((sign * edge, sign * (w / 2 + g + 2.4)))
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
        sides.append(stand - slot + lip)
    # Open the back half of the side keyway into the card slot above the pin.
    # This eliminates a suspended sliver where the gable previously met the slot.
    throat = geom.box(0, w, y - p.card_pin_front_offset - 0.30, y + g, p.ball_z + p.card_pin_z + 1.6, top + 1)
    stand = optical_world(p, geom.union_all(sides) - sensor_pin_local(p, 0.18) - throat)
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


def switch_holes(p):
    cs = CrossSection.circle(p.pcb_post_d / 2, 40)
    for x, y in parts.TERMINALS:
        cs += CrossSection.circle(p.pcb_pin_d / 2, 24).translate((-x, y))
    x, y = parts.LEG
    return cs + CrossSection.circle(p.pcb_leg_d / 2, 24).translate((-x, y))


def key_turn(p, key):
    return 180.0 if key.name in p.pcb_flip_keys else 0.0


def on_board_key(p, key, solid):
    return parts.place_on_key(p, key, solid.rotate((0, 0, key_turn(p, key))))


def main_board(p, lay):
    top = main_datum(p)
    bottom = top - p.pcb_t
    # A continuous board around all 17 switches and a tongue for the radio module.
    outline = CrossSection.hull_points(
        np.vstack(
            [k.cap_poly((p.pcb_key_width - p.cap) / 2) for k in lay.keys]
            + [geom.rect_corners(*p.mcu_uv, p.mcu_size[0] + 2, p.mcu_size[1] + 2)]
        )
    )
    holes = geom.union_all(
        [switch_holes(p).rotate(k.rot + key_turn(p, k)).translate((k.u, k.v)) for k in lay.keys]
    )
    rot, origin = shell.frame(p, lay)
    inside = geom.move(shell.cavity(p, lay), rot.T, -rot.T @ origin)
    allowable = geom.grow(inside.slice(bottom) ^ inside.slice(top) ^ inside.slice(top + 1.15), -0.90)
    outline = geom.grow(outline, 1.7, True) ^ allowable
    outline += geom.grow(holes, 0.98, True)
    lands = geom.move(socket_envelopes(p, lay), rot.T, -rot.T @ origin).project()
    outline += geom.grow(lands, 0.43, True)
    # Respect the narrowest part of the entire insertion opening.
    walls = geom.move(shell.base(p, lay), rot.T, -rot.T @ origin)
    rim = (walls ^ geom.box(-160, 160, -120, 120, bottom + 0.04, p.top + 1)).project()
    outline -= geom.grow(rim, 0.16, True)
    board = geom.prism(outline - holes, bottom, top)
    # Paired raised chevrons on the component face identify reversed keys.
    for key in lay.keys:
        if key_turn(p, key):
            arrow = geom.section(
                [(-1, -0.65), (0, 0.55), (1, -0.65), (0.55, -0.95), (0, -0.30), (-0.55, -0.95)][::-1]
            )
            board += geom.prism(
                arrow.rotate(180).translate((key.u, key.v + 3.6)), bottom - 0.40, bottom + 0.02
            )
    for u, v, w, h, d in [(*p.mcu_uv, *p.mcu_size), p.main_fpc, p.power_switch, p.reset_switch]:
        board += patch(u, v, w, h, bottom - d, bottom + 0.02)
    # Two guides on the component side keep the service loop away from the switch tails.
    centre = np.array([p.main_fpc[0] - p.wire_loop_radius, p.wire_fold_v])
    for radius, start, end in p.wire_guides:
        posts = []
        for a in np.deg2rad(np.linspace(start, end, 8)):
            xy = centre + radius * np.array([np.cos(a), np.sin(a)])
            posts.append(CrossSection.circle(p.wire_guide_radius, 32).translate(xy))
        guide = CrossSection.batch_hull(posts)
        board += geom.prism(guide, p.wire_fold_w - 1, bottom + 0.02)
    return board


def main_print(p, lay):
    # Mirror for the actual right hand and turn the plate-facing face down.
    return main_board(p, lay).mirror((0, 0, 1)).translate((0, 0, main_datum(p)))


def main_world(p, lay, printed):
    return shell.to_world(p, lay, printed.mirror((0, 0, 1)).translate((0, 0, main_datum(p))))


def socket_envelopes(p, lay):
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
    return shell.to_world(p, lay, geom.union_all([on_board_key(p, k, housing) for k in lay.keys]))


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


def wire_envelope(p, lay, path=None):
    from manifold3d import Mesh

    points = wire_path(p, lay) if path is None else path
    t = np.gradient(points, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = geom.unit(np.cross(t[0], [0, 0, 1]))
    rings = []
    sides = 24
    a = np.arange(sides) * 2 * math.pi / sides
    for pos, d in zip(points, t):
        u = geom.unit(u - d * (u @ d))
        v = np.cross(d, u)
        rings.extend(pos + p.wire_d / 2 * (np.cos(a)[:, None] * u + np.sin(a)[:, None] * v))
    faces = []
    for k in range(len(points) - 1):
        for i in range(sides):
            j = (i + 1) % sides
            A = k * sides + i
            B = k * sides + j
            faces.extend([[A, B, B + sides], [A, B + sides, A + sides]])
    for i in range(1, sides - 1):
        faces.extend([[0, i + 1, i], [(len(points) - 1) * sides + j for j in (0, i, i + 1)]])
    tube = Manifold(Mesh(np.asarray(rings, dtype=np.float32), np.asarray(faces, dtype=np.uint32)))
    # Exact tangent planes at the two port mouths remove polygon end overshoot.
    deck, _ = shell.frame(p, lay)
    topcut = geom.convex([geom.Plane.through(-optical_frame(p)[0][:, 0], points[0])])
    endcut = geom.convex([geom.Plane.through(deck[:, 1], points[-1])])
    for cut, pt in ((topcut, points[0]), (endcut, points[-1])):
        tube -= cut ^ Manifold.cube((2.1, 2.1, 2.1), True).translate(tuple(pt))
    return tube


def pin_bump(p, gap=0):
    # The short, steeper withdrawal flank bears inside a matching recess.
    x = 2.5
    y = -7.7
    cs = geom.section(
        [
            (x - 0.1, y - 0.9 - gap),
            (x + p.pin_detent + gap, y - 0.10),
            (x + p.pin_detent + gap, y + 0.12),
            (x - 0.1, y + 0.67 + gap),
        ]
    )
    return geom.prism(cs, -gap, 1.8 + gap)


def pin_print(p, gap=0, released=False):
    # Flat bottom, peaked roof for support-free matching horizontal passages.
    hw = 2.5 + gap
    profile = geom.section([(-hw, -gap), (hw, -gap), (hw, 2 + gap), (0, 4.5 + 2 * gap), (-hw, 2 + gap)])
    shaft = geom.prism(profile, -0.1, 10.0 + gap).rotate((90, 0, 0))
    head = geom.box(-3.7, 3.7, -0.15, p.pin_head_len, 0, 3.2)
    if gap:
        return shaft + pin_bump(p, gap)
    nose = geom.convex(
        [geom.Plane.through((0, -1, -1), (0, -9, 0)), geom.Plane.through((0, -1, 1), (0, -9, 4.5))]
    )
    slot_x = hw - p.pin_flex_t - 0.4
    slot = geom.rect(slot_x, -6.1, 0.8, 10.0) + CrossSection.circle(0.4, 40).translate((slot_x, -1.1))
    arm = (shaft ^ nose) - geom.prism(slot, -1, 6)
    return arm + head if released else arm + head + pin_bump(p)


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


def pin_bosses(p, lay):
    z = p.foot_h
    pieces = []
    for x, y, a in pin_sites(p, lay):
        boss = geom.box(-4.8, 4.8, -10.8, -4.9, z - p.weight_bay_d - 0.25, z + 8.5)
        pieces.append(boss.rotate((0, 0, a)).translate((x, y, 0)))
    return geom.union_all(pieces)


@lru_cache(maxsize=8)
def foot_fixtures(p, lay):
    _, usb = accessory_gauges(p, lay)
    return (
        optical_stand(p)
        + cup_towers(p, lay)
        + pin_bosses(p, lay)
        + usb
        - geom.union_all(pins(p, lay, 0.18, -p.foot_pin_bore_drop))
    )
