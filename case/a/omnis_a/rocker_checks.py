"""Mounted kit checks, independent of the production top-loading battery tests."""

import json
from itertools import product

import numpy as np
from manifold3d import Manifold

from . import (
    analysis,
    assembly,
    fasteners,
    fixture_checks,
    fixtures,
    left_checks,
    parts,
    pcb,
    shell,
)
from . import geom as g
from . import rocker as r
from .params import DEFAULT as p
from .rocker import TOP, X, Y


def envelope():
    # COMF 3211W-0320: overall length +/-1, width and height +/-0.50, jig error +/-0.13 per axis.
    # The upper face is registered: +/-0.10 Z, all height error toward lid.
    return {
        "box": g.box(X - 8.88, X + 8.88, Y - 29.13, Y + 29.13, TOP - 14.6, TOP + 0.1),
        "plus": g.box(X - 4.73, X + 4.73, Y + 27.97, Y + 36.28, TOP - 2.05, TOP + 0.45),
        "minus": g.box(X - 3.23, X + 3.23, Y - 31.58, Y - 27.52, TOP - 10.45, TOP + 0.45),
    }


def antenna(lay):
    u, v = pcb.snapshot(lay.side)["antenna_origin"]
    z = fixtures.main_datum(p) - p.pcb_t
    return shell.to_world(p, lay, g.box(u - 4, u + 4, v - 7.9, v - 4.4, z - 2.5, z + p.pcb_t)).translate(r.UP)


def probe(foot, lid, allowance=0.0):
    # A round-ended cylinder crossing this plane needs at least a disk.
    # Constrain the disk centre to the new opening, ignoring blind pad pockets.
    section = foot.slice(0.12) + lid.slice(0.12)
    domain = g.grow(r.profile(), 1.0, True) ^ g.rect(21, 0, 40, 70)
    return (domain - g.grow(section, 0.5 - allowance, True)).area()


def tipping(side, foot, lid, grams):
    # Replace only the foot estimate. Keep the original light dummy AA;
    # omit pin and consumables, all of which help about the inner edge.
    mass, cg = analysis.mass_and_cg(p, side)
    old, volume = analysis.centroid(assembly.foot_world(p, side))
    old_mass = volume * analysis.PLA * analysis.RIGHT_FILL["foot"]
    if side == "left":
        m, v = analysis.LEFT_PRINT_MASSES["left_foot"]
        old_mass = volume * m / v
    moment = cg * mass - old * old_mass
    # Move the original lightweight mock to the new seat. Z does not enter
    # the gravitational moment about a horizontal support edge.
    mock = assembly.half(p, side, knurl=False)["battery"]
    mock_centre, mock_volume = analysis.centroid(mock)
    mock_mass = mock_volume * analysis.PLA * analysis.RIGHT_FILL["battery"]
    if side == "left":
        m, v = analysis.LEFT_PRINT_MASSES[analysis.LEFT_STL["battery"]]
        mock_mass = mock_volume * m / v
    new_centre = analysis.centroid(fasteners.battery(p).rotate((0, 180, 0)).translate((X, Y, TOP)))[0]
    moment += (new_centre - mock_centre) * mock_mass
    mass -= old_mass
    for name, obj in [
        ("turn_" + side + "_foot", foot),
        ("turn_lid" if side == "left" else "turn_right_lid", lid),
        ("turn_lock" if side == "left" else "turn_right_lock", r.lock(r.SEAT)),
        ("turn_guide" if side == "left" else "turn_right_guide", r.guide()),
    ]:
        weight = grams[name]
        moment += analysis.centroid(obj)[0] * weight
        mass += weight
    lay = assembly.layout(p, side)
    rot, o = shell.frame(p, lay)
    push = -rot[:, 2]
    out = {}
    for support in analysis.PAD_CONTACTS:
        polygon, lift = analysis.support_polygon(p, lay, support)
        for label in ("centre", "box"):
            forces = []
            for key in lay.keys:
                z = parts.cap_heights(p, key)[1] - key.sink
                for i, j in [(0, 0)] if label == "centre" else product((-1, 0, 1), repeat=2):
                    xy = g.rot_z(key.rot) @ [i * key.cap_w / 2, j * key.cap_d / 2, 0]
                    point = o + rot @ (xy + [key.u, key.v, z])
                    forces.append(
                        analysis.tip_force(point, push, mass, moment / mass, polygon, lift + r.D)[0]
                    )
            out[support + "_" + label] = min(forces)
    return out


def contact(foot, lid, *, closing=False):
    lo, hi = (0.0, 3.0) if closing else (90.0, 115.0)
    for _ in range(14):
        a = (lo + hi) / 2
        if (foot ^ r.spin(lid, -a if closing else a)).volume() > 1e-6:
            hi = a
        else:
            lo = a
    return lo


def scan(foot, lid, fixed, step=0.5):
    # Unlock the positive stop before rotation. Restrict fixed
    # geometry to the full radial reach for inexpensive repeated booleans.
    region = g.box(-2, 43, -32, 32, -39, 12)
    obstacles = [foot ^ region] + [v ^ region for v in fixed]
    solid = g.union_all(v for v in obstacles if not v.is_empty())
    worst = (0.0, 0.0)
    for angle in np.arange(0.0, r.OPEN + 1e-7, step):
        moved = r.spin(lid, angle)
        worst = max(worst, (abs((moved ^ solid).volume()), float(angle)))
    return worst


def metrics(side, kit, grams):
    lay = assembly.layout(p, side)
    foot = kit["turn_" + side + "_foot"]
    if side == "right":
        foot = foot.mirror((1, 0, 0))
    lid = kit["turn_lid"] if side == "left" else kit["turn_right_lid"].mirror((1, 0, 0))
    body = assembly.half(p, side, knurl=False)
    del body["foot"], body["battery"]
    # Only one switch orientation is physically present, as in pose_parts.
    for idx, k in enumerate(("switch_pins", "switch_leg")):
        legs = parts.legs(p, 0, side == "right")[idx]
        body[k] = shell.to_world(
            p, lay, g.union_all(fixtures.on_board_key(p, key, legs, side == "left") for key in lay.keys)
        )
    body["packages"] = pcb.components(p, lay)
    body["weights"] = fixture_checks.stack_solid(p, side)
    jobs = fasteners.joints(p, lay)
    body["screws"] = g.union_all(j.screw() + j.brass(p) for j in jobs)
    body = {k: v.translate(r.UP) for k, v in body.items()}
    stock = assembly.foot_world(p, side).translate(r.UP)
    # Use the same float32 representation on both sides of the mating
    # plane. Report the raw mixed precision residual separately.
    mixed = abs(((foot - stock) ^ body["base"]).volume())
    stock = g.weld(stock)
    added = foot - stock
    body["base"] = g.weld(body["base"])
    out = {"added_hit": max((abs((added ^ obj).volume()), k) for k, obj in body.items())}
    out["seat_float"] = mixed
    body["foot"] = foot
    body["pin"] = r.pin()
    out["pin_hit"] = abs((foot ^ r.pin()).volume())

    def part(k):
        return kit["turn_" + k] if side == "left" else kit["turn_right_" + k].mirror((1, 0, 0))

    key = part("lock").translate((0, 0, r.LOCK_LOW))
    guide = r.guide_print(part("guide"))
    pins = r.cross_pin()
    released = key.translate((r.KEY, 0, 0))
    out["actuator_hit"] = max(
        (abs((key.translate((h, 0, 0)) ^ ob).volume()), k, h)
        for h in np.linspace(r.SEAT, r.KEY, 27)
        for k, ob in [
            ("guide", guide),
            ("cross", pins),
            ("foot", foot),
            ("door", lid),
            ("open", r.spin(lid, r.OPEN)),
        ]
    )
    out["latch_hit"] = max(
        (abs((m ^ v).volume()), n, k)
        for n, m in [
            ("key", key.translate((r.SEAT, 0, 0))),
            ("released", released),
            ("spring", r.spring()),
            ("guide", guide),
            ("cross", pins),
        ]
        for k, v in body.items()
    )
    out["tie_hit"] = max(
        (abs((tie ^ obj).volume()), k, height)
        for height in (TOP - 0.5, TOP, TOP + 0.5)
        for tie in [r.cords(height)]
        for k, obj in dict(body, door=lid, guide=guide).items()
    )
    out["mount_hit"] = max(
        (abs((r.bedding() ^ v).volume()), k) for k, v in dict(body, holder=r.holder(), door=lid).items()
    )
    out["seat_gaps_mm"] = [
        round(m.min_gap(r.holder(), 1), 5) for m in r.datum_x().decompose() + r.datum_yz().decompose()
    ]
    out["seated_box_hit"] = abs((r.holder() ^ (foot + guide + r.bedding())).volume())
    # Challenge even offsets that pass through the physical stops. Keep
    # those signed contacts in a separate number, never trim the swept lid.
    free = foot - g.weld(r.datum_yz() + r.datum_x())
    clear = guide
    body.update(key=released, spring=r.spring(), barrier=clear, cross=pins)
    body["foot"] = free
    gauges = envelope()
    out["forced_past_stop_mm3"] = abs((gauges["box"] ^ (guide + foot)).volume())
    out["holder_hit"] = max((abs((a ^ v).volume()), n, k) for n, a in gauges.items() for k, v in body.items())
    out["holder_gaps"] = {k: min((a.min_gap(b, 4.0), j) for j, b in body.items()) for k, a in gauges.items()}
    out["antenna"] = {k: a.min_gap(antenna(lay), 30.0) for k, a in gauges.items()}
    body.update(gauges)
    body.update(lands=r.bedding(), barrier=guide, foot=foot)
    for i, bundle in enumerate(r.harnesses(lay)):
        bundle = bundle.translate(r.UP)
        out["bundle_" + str(i)] = max((abs((bundle ^ v).volume()), name) for name, v in body.items())
        body["h" + str(i)] = bundle
    for negative in [False, True]:
        wire, path, radius = r.lead(lay, negative)
        steps, radii = left_checks.wire_metrics(path)
        name = "minus" if negative else "plus"
        out["lead_" + name] = {
            "length": sum(steps),
            "radius": min(min(radii), radius),
            "hit": max((abs((wire ^ obj).volume()), k) for k, obj in body.items() if k != name),
            "clearance": {
                k: wire.min_gap(body[k], 20.0)
                for k in ("weights", "screws", "sockets", "packages", "h1", "foot")
            },
        }
        out["lead_" + name]["terminal_gap"] = wire.min_gap(r.holder(), 1.0)
        body["wire_" + name] = wire
    out["antenna"].update(
        {k: body[k].min_gap(antenna(lay), 30.0) for k in ("pin", "wire_plus", "wire_minus")}
    )
    out["antenna"].update(
        {
            k: v.min_gap(antenna(lay), 30)
            for k, v in [
                ("spring", r.spring()),
                ("cross", r.cross_pin()),
            ]
        }
    )
    out["rear_gap"] = gauges["box"].min_gap(body["rear_pcb"], 4.0)
    out["wire_separation"] = body["wire_plus"].min_gap(body["wire_minus"], 5.0)
    # BB of the complete vertical translation, not just the end positions.
    stroke = g.box(X - 7.7, X + 7.7, Y - 25.88, Y + 25.88, -36, TOP - 0.7)
    opened = r.spin(lid, r.OPEN)
    out["cell_hit"] = max(
        (abs((stroke ^ obj).volume()), k) for k, obj in dict(body, door=opened).items() if k != "box"
    )
    out["finger_hit"] = max(
        (abs((g.box(X - 8, X + 8, Y - 12, Y + 12, -32, 0) ^ obj).volume()), k)
        for k, obj in [("foot", foot), ("door", opened)]
    )
    # Closed AA crown and pull film can shift with the holder in XY/Z.
    crown = r.cylinder(X, Y, TOP - 8.05, 50.5, 7.32)
    crown = crown.minkowski_sum(g.box(-0.38, 0.38, -0.63, 0.63, -0.1, 0.1))
    out["antenna"]["cell"] = crown.min_gap(antenna(lay), 30.0)
    out["seat_contact_deg"] = contact(foot + guide, lid, closing=True)
    out["cell_contact_deg"] = contact(crown, lid, closing=True)
    out["crown_gap"] = lid.min_gap(crown, 2.0)
    out["crown_hit"] = abs((lid ^ crown).volume())
    out["sweep"] = scan(
        foot,
        lid,
        [
            body[k]
            for k in (
                "base",
                "main_pcb",
                "screws",
                "barrier",
                "box",
                "minus",
                "plus",
                "pin",
                "wire_plus",
                "wire_minus",
                "key",
                "lands",
                "cross",
            )
        ]
        + [crown],
    )
    out["end_angle"] = contact(foot + body["key"], lid)
    out["released_stop"] = contact(foot + key, lid)
    out["worst_case"] = {
        "skin_high": abs((lid.translate((0, 0, 0.1)) ^ crown).volume()),
        "overclosure": abs((foot ^ lid.translate((0, 0, 0.1))).volume()),
        "pivot_offset": abs((foot ^ r.spin(lid.translate((0.1, 0, 0)), 90)).volume()),
        # Opposing +0.1 contour errors on both printed parts. These are
        # relative shifts to screen the two closing directions independently.
        "combined_z": abs((lid.translate((0, 0, 0.2)) ^ crown).volume()),
        "combined_xz": abs((foot ^ lid.translate((0.2, 0, 0.2))).volume()),
    }
    out["probe_open_area"] = [probe(foot, lid, x) for x in [0, 0.15]]
    out["tip"] = tipping(side, foot, lid, grams)
    # Separate challenge: +/-0.50 placement of the complete holder rather
    # than +/-0.50 on each overall dimension. Keep the size variations too.
    shift = g.box(-0.37, 0.37, -0.37, 0.37, -0.4, 0.4)
    shifted = {k: v.minkowski_sum(shift) for k, v in gauges.items()}
    out["forced_05_mm3"] = abs((shifted["box"] ^ (guide + foot)).volume())
    # The bottom, one long side and the negative end locate the holder.
    # All size error therefore accumulates at the opposite faces.
    out["located_box_hit"] = max(
        (
            abs(
                (
                    g.weld(g.box(X - 8.5, X + 8.5 + dx, Y - 28.5, Y + 28.5 + dy, TOP - 14, TOP + dz)) ^ ob
                ).volume()
            ),
            name,
            dx,
            dy,
            dz,
        )
        for dx, dy, dz in product((-0.5, 0.5), (-1.0, 1.0), (-0.5, 0.5))
        for name, ob in [
            ("frame", foot),
            ("guide", guide),
            ("base", body["base"]),
            ("pcb", body["rear_pcb"]),
            ("door", lid),
        ]
    )
    out["box_shift_05"] = {k: v.min_gap(antenna(lay), 30.0) for k, v in shifted.items()}
    out["shifted_case_hit"] = max(
        (abs((v ^ obj).volume()), k, j)
        for k, v in shifted.items()
        for j, obj in [("foot", free), ("pcb", body["rear_pcb"]), ("guard", clear), ("door", lid)]
    )
    out["shifted_crown_hit"] = abs((crown.minkowski_sum(shift) ^ lid).volume())
    # Worst contours on both facing surfaces. Inflate the fixed entities
    # once in world coordinates instead of testing only eight corner shifts.
    tol = g.box(-0.30, 0.30, -0.30, 0.30, -0.20, 0.20)
    region = g.box(-2, 43, -32, 32, -39, 12)
    wide_foot = (foot ^ region).minkowski_sum(tol)
    wide_guard = g.union_all(
        a.minkowski_sum(tol) for a in (guide - g.weld(r.stops()), released, pins, r.bedding(), r.spring())
    )
    wide_fixed = {**body}
    wide_fixed.update(foot=free, barrier=clear)
    for k in ("box", "minus", "plus", "lands"):
        del wide_fixed[k]
    out["free_mount_hit"] = max(
        (abs((a ^ v).volume()), n, k)
        for n, a in shifted.items()
        for k, v in wide_fixed.items()
        if not (n == "plus" and k == "wire_plus" or n == "minus" and k == "wire_minus")
    )
    out["print_fixed_hit"] = max(
        (abs((a.minkowski_sum(g.box(-0.15, 0.15, -0.15, 0.15, -0.1, 0.1)) ^ v).volume()), n, k)
        for n, a in shifted.items()
        for k, v in [("foot", free), ("base", body["base"]), ("barrier", clear)]
    )
    out["shifted_floor_hit"] = abs((crown.minkowski_sum(shift).translate((0, 0, -0.5)) ^ lid).volume())
    moving_target = [a.minkowski_sum(tol) for a in [*gauges.values(), crown]]
    out["print_sweep_hit"] = scan(wide_foot, lid, [*moving_target, wide_guard])
    out["shifted_sweep_hit"] = scan(
        wide_foot, lid, [a.minkowski_sum(shift) for a in moving_target] + [wide_guard]
    )
    aperture = wide_foot + opened.minkowski_sum(tol)
    out["print_cell_hit"] = abs((stroke ^ aperture).volume())
    out["shifted_cell_hit"] = abs((stroke.minkowski_sum(shift) ^ aperture).volume())
    # Fixed box vs as-printed wall, plus tolerance of the folded barrier.
    print_error = g.box(-0.15, 0.15, -0.15, 0.15, -0.1, 0.1)
    out["print_mount"] = {
        k: abs((gauges["box"].minkowski_sum(print_error) ^ obj).volume())
        for k, obj in (("foot", free), ("guard", clear))
    }
    # Printing and journal eccentricity act together. Sample the extreme
    # axial and radial offsets in addition to the nominal hinge line.
    out["offset_hit"] = max(
        (abs((r.spin(lid, a).translate((dx, dy, dz)) ^ foot).volume()), a, dx, dy, dz)
        for a in (0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 45.0, 60.0, 75.0, 85.0, 90.0)
        for dx, dy, dz in product((-0.3, 0.3), (-0.3, 0.3), (-0.2, 0.2))
    )
    out["thicker_floor_hit"] = abs((lid ^ crown.translate((0, 0, -0.5))).volume())
    out.update(motion(foot, lid, key, wide_foot, wide_guard))
    out["worst_antenna"] = shifted["minus"].minkowski_sum(print_error).min_gap(antenna(lay), 10)
    out["combined_sweep_hit"] = scan(
        wide_foot,
        lid,
        [
            *(a.minkowski_sum(tol) for a in shifted.values()),
            crown.minkowski_sum(shift).translate((0, 0, -0.5)).minkowski_sum(tol),
            wide_guard,
        ],
    )
    out["lock_fit"] = [
        key.translate((r.SEAT, 0, 0)).min_gap(lid, 1.0),
        released.min_gap(lid, 1.0),
        pins.min_gap(key, 1.0),
    ]
    from .rocker_plate import analyse

    plate = analyse(0.5)["cases"]
    out["centre_margin"] = plate["centre"]["margin_mm"]
    out["corner_margin"] = min(q["margin_mm"] for q in plate.values())
    out["peak_ear_N"] = max(abs(x) for q in plate.values() for x in q["eye_N"])
    out["pin_entry_hit"] = max(
        abs((moved ^ ob).volume())
        for pin, stroke in [(r.pin(), 11), (pins, 8.5)]
        for bit in pin.decompose()
        for delta in np.linspace(0, stroke, 17)
        for moved in [bit.translate((0, (1 if bit.bounding_box()[1] < 0 else -1) * delta, 0))]
        for ob in [foot, lid, guide, key, r.spring()]
    )
    out["desk"] = p.pad_lift + min(foot.bounding_box()[2], lid.bounding_box()[2])
    return out


def locking_angle(lid, key):
    # The corner can pass completely beyond a worn tooth before 6°.
    # Find the first contact interval instead of bisecting the full arc.
    lo, hi = 0.0, 12.0
    for angle in np.arange(0.125, 12.01, 0.125):
        if abs((r.spin(lid, angle) ^ key).volume()) > 1.0e-6:
            hi = angle
            break
        lo = angle
    for _ in range(15):
        a = (lo + hi) / 2
        if (r.spin(lid, a) ^ key).volume() > 1e-6:
            hi = a
        else:
            lo = a
    return lo


def oblique(foot, lid, extras=()):
    # Connectivity of an inscribed ball is conservative for straight
    # probes. Check the entire throat up to the box, including its ends.
    domain = g.box(-3, 43, -38, 37, -5, 10.68)
    crop = g.box(-4, 44, -39, 38, -6, 11.68)
    sphere = Manifold.sphere(0.35, 20)
    for obj in (foot, lid, *extras):
        part = obj ^ crop
        if not part.is_empty():
            domain -= part.minkowski_sum(sphere)
    target = (
        g.box(15.75, 34.25, Y - 29.5, Y + 29.5, 2.70, 10.68)
        + r.pin()
        + r.cross_pin()
        + r.spring(r.KEY)
        + g.box(6, 13, -14, 13, 5, 10.68)
        # Include the passages at both terminals, in front of the solder.
        + g.box(20.9, 29.1, -33.1, -28.5, 7.8, 10.68)
        + g.box(19.9, 30.1, 26.55, 35.5, 10.33, 10.68)
    )
    return any(q.bounding_box()[2] < -4.95 and abs((q ^ target).volume()) > 1e-5 for q in domain.decompose())


def finger(radius):
    # Chord bounded by the door return and the lower jamb, with 0.10
    # adverse vertical error at each boundary.
    span = (9.88 - 3.20 - 0.20) / 2
    reach = radius - np.sqrt(radius**2 - span**2)
    return {"radius_mm": radius, "reach": reach, "compression": max(0.0, r.KEY - reach)}


def wear(key, loss):
    for y in r.LUGS:
        # Remove both the leading and loaded faces, leaving the root.
        key -= g.box(7, r.NOSE + loss, y - 2.4, y + 2.4, 1.60, r.TIP + 0.1)
        key -= g.box(7, 9.19, y - 2.4, y + 2.4, r.TIP - loss, 4.15)
    return key


def latch_cases(lid, key):
    trials = []
    for loss in (0.0, 0.2, 0.5):
        button = wear(key, loss) if loss else key
        for dx, dz in product((-0.3, 0.3), (-0.2, 0.2)):
            shifted = button.translate((dx, 0, dz))
            seat = abs((lid ^ shifted).volume())
            angle = locking_angle(lid, shifted)
            trials.append(
                {
                    "loss": loss,
                    "dx": dx,
                    "dz": dz,
                    "angle_deg": angle,
                    "clearance": 4.39 - r.TIP + loss - dz,
                    "edge_lift": (r.AX - r.SIDE) * np.sin(np.radians(angle)),
                    "overlap": r.EDGE - r.NOSE - loss - dx,
                    "collision_mm3": seat,
                }
            )
    return trials


def press_curve(lid, key):
    # Minimum plunger depression for passage of the two eyes during
    # closure. Compute the slope from independent rigid positions.
    rows = []
    for a in np.arange(0, 12.01, 0.25):
        moved = r.spin(lid, a)
        lo, hi = 0.0, r.KEY
        if (moved ^ key).volume() < 1e-6:
            hi = 0.0
        else:
            for _ in range(13):
                t = 0.5 * (lo + hi)
                if (moved ^ key.translate((t, 0, 0))).volume() > 1e-6:
                    lo = t
                else:
                    hi = t
        rows.append((float(a), hi))
    return rows


def motion(foot, lid, key, wide_foot, wide_guard):
    # The complete cell plus tape is a cylinder. Expand the obstacles
    # in world coordinates, so eccentricity never rotates with the cell.
    out = {}
    film = r.cylinder(X, Y, TOP - 8.05, 50.5, 7.32)
    opened = r.spin(lid, r.OPEN)
    error = g.box(-0.75, 0.75, -1.0, 1.0, -1, 0.5)
    wall = (
        wide_foot + wide_guard + opened.minkowski_sum(g.box(-0.30, 0.30, -0.30, 0.30, -0.2, 0.2))
    ) ^ g.box(14, 36, -34, 31, -39, 14)
    sweep_wall = wall.minkowski_sum(g.box(-0.75, 0.75, -1.0, 1.0, -0.5, 1))
    poses = list(r.extraction())
    rotated = [r.draw_cell(film, pose) for pose in poses]
    out["spring_hit"] = max((abs((v ^ sweep_wall).volume()), i) for i, v in enumerate(rotated))
    out["socket_hit"] = max((abs((v ^ r.holder()).volume()), i) for i, v in enumerate(rotated))
    out["free_finger_hit"] = abs((g.box(17, 33, Y - 12, Y + 12, -32, 0) ^ wall).volume())
    out["cam"] = latch_cases(lid, key)
    out["raw_gate_interference"] = max(t["collision_mm3"] for t in out["cam"])
    out["min_bearing"] = min(t["overlap"] for t in out["cam"])
    out["max_angle"] = max(t["angle_deg"] for t in out["cam"])
    out["closure"] = press_curve(lid, key)
    out["jammed_lift"] = locking_angle(lid, key.translate((r.KEY, 0, 0)))
    worn = wear(key, 0.5).translate((0.30, 0, -0.2))
    out["probe_path"] = [oblique(foot, lid, (r.guide(), m)) for m in (key, worn)]
    out["gap_probe"] = [
        oblique(foot, r.spin(lid, a), (r.guide(), m))
        for a, m in [
            (locking_angle(lid, key), key),
            (out["max_angle"], worn),
            (5, key.translate((r.KEY, 0, 0))),
        ]
    ]
    out["fingers"] = [finger(rad) for rad in (6, 8, 10)]
    out["loaded_gap"] = lid.min_gap(film.minkowski_sum(error), 2)
    out["too_early"] = max(
        abs((v ^ r.spin(lid, 90).minkowski_sum(g.box(-1.05, 1.05, -1.30, 1.30, -0.70, 1.2))).volume())
        for v in rotated[::5]
    )
    short_travel = key.translate((r.KEY - 0.3, 0, 0)).minkowski_sum(
        g.box(-0.30, 0.30, -0.30, 0.30, -0.2, 0.2)
    )
    out["short_travel_hit"] = max(
        abs((r.spin(lid, a) ^ short_travel).volume()) for a in np.arange(0, 16, 0.25)
    )
    out["early_lock_hit"] = max(abs((r.spin(lid, a) ^ key).volume()) for a in range(12, 97))
    out["spring_guide_hit"] = max(
        abs((r.spring(h) ^ obj).volume()) for h in (0, r.KEY) for obj in (r.guide(), r.cross_pin(), lid)
    )
    out["return_stroke_hit"] = max(abs((r.lock(h) ^ r.spring(h)).volume()) for h in np.linspace(0, r.KEY, 27))
    return out


def inspect(folder, audit, report):
    kit = r.parts_in_place(folder)
    data = json.loads(audit.read_text())
    if data["fingerprint"] != r.identify(folder, kit):
        raise ValueError("The geometry and the slice do not match")
    grams = {k: row["grams"] for k, row in data["parts"].items()}
    results = {"fingerprint": data["fingerprint"]}
    failed = []
    for side in assembly.SIDES:
        row = metrics(side, kit, grams)
        print(side, json.dumps(row, indent=2), flush=True)
        tests = {
            k: (v[0] if isinstance(v, tuple) else v) < 1e-5
            for k, v in row.items()
            if k.endswith("_hit") or k.startswith("bundle_") or k == "sweep"
        }
        tests.update(
            print_mount=max(row["print_mount"].values()) < 1e-5,
            antenna=min(row["antenna"].values()) >= 6.524,
            shifted_antenna=min(row["box_shift_05"].values()) >= 6.524,
            desk=row["desk"] >= 1.60,
            tip=min(row["tip"].values()) > 4,
            probe=max(row["probe_open_area"]) < 1e-5,
            locked=row["min_bearing"] > 0 and row["max_angle"] < 5,
            corner=row["corner_margin"] > 0,
            backlash=not any(row["gap_probe"]),
            worst_antenna=row["worst_antenna"] >= 6.524,
            centre=row["centre_margin"] > 0,
            oblique=not any(row["probe_path"]),
            unfitted=row["raw_gate_interference"] < 1e-5,
            datum=len(row["seat_gaps_mm"]) == 7 and max(row["seat_gaps_mm"]) < 1e-4,
            tolerance=max(row["worst_case"].values()) < 1e-5,
            stop=r.OPEN < row["end_angle"] < 110 and r.OPEN < row["released_stop"] < 110,
            seat_before_cell=row["seat_contact_deg"] < row["cell_contact_deg"],
            leads=row["wire_separation"] > 0,
        )
        for name in ("lead_plus", "lead_minus"):
            rec = row[name]
            c = rec["clearance"]
            tests[name] = (
                rec["hit"][0] < 1e-5
                and rec["terminal_gap"] < 1e-5
                and rec["radius"] >= 2.5
                and c["weights"] >= 2.09
                and c["screws"] >= 2
                and min(c["sockets"], c["packages"]) >= 0.30
            )
        failed.extend(side + "_" + k for k, v in tests.items() if not v)
        results[side] = row
    results["failed"] = failed
    if report:
        report.write_text(json.dumps(results, indent=2) + "\n")
    if failed:
        raise SystemExit("Failed: " + ", ".join(failed))
