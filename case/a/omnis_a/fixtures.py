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
    board = patch(0, 0, w, h, 0, p.pcb_t)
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
    return optical_world(
        p, printed.rotate((90, 0, 0)).translate((0, board_plane(p) + p.pcb_t + t, p.ball_z))
    )


def sensor_world(p, printed):
    return optical_world(
        p, printed.mirror((1, 0, 0)).rotate((90, 0, 0)).translate((0, board_plane(p) + p.pcb_t, p.ball_z))
    )


def sensor_pin_pose(p, pin):
    # Withdraw toward the empty ball seat after lifting the case. The full
    # 180 g weight stack can stay in the foot during sensor service.
    y = board_plane(p) - 4.0
    return pin.rotate((0, 0, 180)).translate((p.sensor_wh[0] / 2 - 1.3, y, p.ball_z - 4.5))


def sensor_pin_local(p, gap=0):
    shaft = sensor_pin_pose(p, pin_print(p, gap))
    if not gap:
        return shaft
    # Recess open to the outside of the cheek for fingertip access to the head.
    x = p.sensor_wh[0] / 2 - 1.3
    y = board_plane(p) - 4.0
    z = p.ball_z - 4.5
    left = x - 3.7 - gap
    width = 11.8
    profile = geom.section(
        [
            (left, z - gap),
            (left + width, z - gap),
            (left + width, z + 3.2 + gap + width),
            (left, z + 3.2 + gap),
        ]
    )
    mouth = geom.prism(profile, 0, 14).rotate((90, 0, 0)).translate((0, y + 0.15 + gap, 0))
    passage = Manifold.batch_hull([shaft, shaft.translate((0, -13, 0))])
    return passage + mouth


def optical_stand(p):
    """Two solid cheeks straddle the optical window. Vertical faces release straight upwards."""
    w, h = p.sensor_wh
    r, g = p.ball_d / 2, p.card_gap
    y = board_plane(p)
    bottom = p.foot_h - p.weight_bay_d - 0.25
    edge = max(p.lens_wh[0], p.sensor_connector[0]) / 2 + 0.6
    front = math.sqrt((r + p.stop_gap) ** 2 - edge**2)
    low = p.ball_z - h / 2
    back = y + p.pcb_t + g + 3.4
    # The rail ends below the card's top edge, leaving a finger grip.
    sides = []
    for sign in (-1, 1):
        a, b = sorted((sign * edge, sign * (w / 2 + g + 2.4)))
        cheek = geom.box(a, b, front, back, bottom, p.ball_z + 2)
        gusset = Manifold.hull_points(
            np.array(
                [
                    (x, yy, zz)
                    for x in (a, b)
                    for yy, zz in ((front + 0.1, bottom), (front - 9, bottom), (front + 0.1, low))
                ]
            )
        )
        cheek += gusset
        a, b = sorted((sign * (edge - 0.1), sign * (w / 2 + g)))
        slot = geom.box(a, b, y - g, y + p.pcb_t + g, low, p.ball_z + h)
        keeper = p.sensor_package[0] / 2 - 1
        ka, kb = sorted((sign * keeper, sign * (edge + 0.2)))
        lip = geom.box(ka, kb, y + p.pcb_t + p.sensor_package[2] + g, back, bottom, p.ball_z + 2)
        sides.append(cheek - slot + lip)
    return optical_world(p, geom.union_all(sides) - sensor_pin_local(p, 0.18))


def cup_ears(p):
    z0, z1 = parts.ball_cup_flange_top_z(p), parts.ball_cup_back_z(p)
    ears = [geom.box(x - 2.1, x + 2.1, 2.5, 9.5, z0 - 0.15, z1) for x in (-27.7, 27.7)]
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
            for x in (24.8, 30.7)
            for y in (2.5, 9.5)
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
        upper = post ^ safe ^ geom.convex([below])
        # Extend the load-bearing section through the floor of any weight channel.
        root = geom.prism(upper.slice(p.foot_h + 0.02), p.foot_h - p.weight_bay_d - 0.25, p.foot_h + 0.05)
        out.append(upper + root)
    return geom.union_all(out)


def board_seats(p, lay):
    # Gussets grow inwards from the front/rear walls. The three top faces are
    # coplanar with the underside of the bare board.
    rot, origin = shell.frame(p, lay)
    w = main_datum(p) - p.pcb_t - 0.015
    seats = []
    for u, inner, outer in ((22.5, 38.5, 45), (59.5, 39.7, 45), (53, -34, -43)):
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
    holes = geom.union_all([switch_holes(p).rotate(k.rot).translate((k.u, k.v)) for k in lay.keys])
    rot, origin = shell.frame(p, lay)
    inside = geom.move(shell.cavity(p, lay), rot.T, -rot.T @ origin)
    allowable = geom.grow(inside.slice(bottom) ^ inside.slice(top), -0.90)
    board = geom.prism((outline ^ allowable) - holes, bottom, top)
    for u, v, w, h, d in [(*p.mcu_uv, *p.mcu_size), p.main_fpc, p.power_switch, p.reset_switch]:
        board += patch(u, v, w, h, bottom - d, bottom + 0.02)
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
    return shell.to_world(p, lay, geom.union_all([parts.place_on_key(p, k, housing) for k in lay.keys]))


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


def wire_path(p, lay):
    frame, origin = optical_frame(p)
    start = origin + frame @ np.array(
        (0.0, board_plane(p) - p.sensor_connector[2] / 2, p.ball_z + p.sensor_wh[1] / 2)
    )
    deck, _ = shell.frame(p, lay)
    end = shell.world_point(p, lay, (*p.main_fpc[:2], main_datum(p) - p.pcb_t - p.main_fpc[-1]))
    return np.array([start, start + (0, 0, 3.5), end - 4 * deck[:, 2], end])


def wire_envelope(p, lay):
    path = wire_path(p, lay)
    nodes = [Manifold.sphere(p.wire_d / 2, 32).translate(tuple(q)) for q in path]
    # Each span bounds a round harness, including its outside bend radius.
    deck, _ = shell.frame(p, lay)
    # Square-cut cable ends at the two connector faces.
    cut_start = geom.convex([geom.Plane.through((0, 0, -1), path[0])])
    # Clip only the endpoint segments; other segments can cross the planes.
    first = Manifold.batch_hull(nodes[:2]) ^ cut_start
    last = Manifold.batch_hull(nodes[-2:]) ^ geom.convex([geom.Plane.through(deck[:, 2], path[-1])])
    return first + Manifold.batch_hull(nodes[1:3]) + last


def pin_print(p, gap=0):
    # Flat bottom, peaked roof for support-free matching horizontal passages.
    hw = 2.5 + gap
    profile = geom.section([(-hw, -gap), (hw, -gap), (hw, 2 + gap), (0, 4.5 + 2 * gap), (-hw, 2 + gap)])
    shaft = geom.prism(profile, -0.1, 10.0 + gap).rotate((90, 0, 0))
    head = geom.box(-3.7, 3.7, -0.15, 2, 0, 3.2)
    if gap:
        return shaft
    nose = geom.convex(
        [geom.Plane.through((0, -1, -1), (0, -9, 0)), geom.Plane.through((0, -1, 1), (0, -9, 4.5))]
    )
    return (shaft ^ nose) + head


def pin_sites(p, lay):
    return [(33.0, lay.v_back + 0.25, 0.0), (50.0, -43.8, 180.0)]


def pins(p, lay, gap=0, dz=0):
    z = p.foot_h + 2.0 + dz
    return [pin_print(p, gap).rotate((0, 0, a)).translate((x, y, z)) for x, y, a in pin_sites(p, lay)]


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
