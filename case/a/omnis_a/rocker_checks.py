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
    # Outside dimensions +/-0.50 (total), jig error +/-0.13 per axis.
    # The upper face is registered: +/-0.10 Z, all height error toward lid.
    return {
        "box": g.box(X - 8.88, X + 8.88, Y - 28.88, Y + 28.88, TOP - 14.6, TOP + 0.1),
        "plus": g.box(X - 4.73, X + 4.73, Y + 28.22, Y + 36.03, TOP - 2.05, TOP + 0.45),
        "minus": g.box(X - 3.23, X + 3.23, Y - 31.33, Y - 27.77, TOP - 10.45, TOP + 0.45),
    }


def antenna(lay):
    u, v = pcb.snapshot(lay.side)["antenna_origin"]
    z = fixtures.main_datum(p) - p.pcb_t
    return shell.to_world(p, lay, g.box(u - 4, u + 4, v - 7.9, v - 4.4, z - 2.5, z + p.pcb_t)).translate(r.UP)


def probe(foot, lid, allowance=0.0):
    # A round-ended cylinder crossing this plane needs at least a disk.
    # Constrain the disk centre to the new opening, ignoring blind pad pockets.
    section = foot.slice(0.12) + lid.slice(0.12)
    domain = g.grow(r.profile(), 1.0, True)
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
        ("turn_lock" if side == "left" else "turn_right_lock", r.lock()),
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
    lo, hi = (0.0, 3.0) if closing else (90.0, 100.0)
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
    region = g.box(2, 38, -32, 32, -27, 12)
    obstacles = [foot ^ region] + [v ^ region for v in fixed]
    solid = g.union_all(v for v in obstacles if not v.is_empty())
    worst = (0.0, 0.0)
    for angle in np.arange(0.0, 90.0 + 1e-7, step):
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
    body["seal"] = r.pin_seal()
    out["seal_hit"] = abs((foot ^ body["seal"]).volume())
    out["pin_hit"] = abs((foot ^ body["pin"]).volume())
    body["barrier"] = r.guard()
    gauges = envelope()
    key = kit["turn_lock"] if side == "left" else kit["turn_right_lock"].mirror((1, 0, 0))
    key = r.lock_print(key) + r.liner()
    out["actuator_hit"] = max(
        (abs((key.translate((0, 0, h)) ^ ob).volume()), k, h)
        for h in np.linspace(0, r.KEY, 20)
        for k, ob in [
            ("foot", foot),
            ("lid", lid),
            ("rod", r.pin()),
            ("cover", r.spring_plate()),
            ("open", r.spin(lid, 90)),
        ]
    )
    out["latch_hit"] = max(
        (abs((m ^ body[k]).volume()), n, k)
        for n, m in [
            ("key", key),
            ("released", key.translate((0, 0, r.KEY))),
            ("spring", r.spring()),
            ("seat", r.spring_plate()),
        ]
        for k in body
    )
    out["mount_hit"] = max(
        (abs((m ^ v).volume()), n, k)
        for n, m in [("bands", r.mounts()), ("lands", r.shims())]
        for k, v in dict(body, holder=r.holder(), door=lid).items()
    )
    out["seat_gaps_mm"] = [
        round(max(m.min_gap(v, 3) for v in (foot, r.holder())), 4)
        for m in r.shims().decompose() + r.mounts().decompose()
    ]
    body.update(key=key.translate((0, 0, r.KEY)), spring=r.spring(r.KEY), plate_lock=r.spring_plate())
    out["holder_hit"] = max((abs((a ^ b).volume()), i, j) for i, a in gauges.items() for j, b in body.items())
    out["holder_gaps"] = {k: min((a.min_gap(b, 4.0), j) for j, b in body.items()) for k, a in gauges.items()}
    out["antenna"] = {k: a.min_gap(antenna(lay), 30.0) for k, a in gauges.items()}
    out["guard_hit"] = max(
        (abs((body["barrier"] ^ b).volume()), j) for j, b in body.items() if j != "barrier"
    )
    body.update(gauges)
    body.update(bands=r.mounts(), lands=r.shims())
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
                ("plate", r.spring_plate()),
                ("liner", r.liner().translate((0, 0, r.KEY))),
            ]
        }
    )
    out["rear_gap"] = gauges["box"].min_gap(body["rear_pcb"], 4.0)
    out["wire_separation"] = body["wire_plus"].min_gap(body["wire_minus"], 5.0)
    # BB of the complete vertical translation, not just the end positions.
    stroke = g.box(X - 7.7, X + 7.7, Y - 25.63, Y + 25.63, -36, TOP - 0.7)
    opened = r.spin(lid, 90)
    out["cell_hit"] = max(
        (abs((stroke ^ obj).volume()), k) for k, obj in dict(body, door=opened).items() if k != "box"
    )
    out["finger_hit"] = max(
        (abs((g.box(X - 8, X + 8, Y - 12, Y + 12, -32, 0) ^ obj).volume()), k)
        for k, obj in [("foot", foot), ("door", opened)]
    )
    # Closed AA crown and pull film can shift with the holder in XY/Z.
    crown = r.cylinder(X, Y, TOP - 8.05, 50.5, 7.32)
    crown = crown.minkowski_sum(g.box(-0.38, 0.38, -0.38, 0.38, -0.1, 0.1))
    out["antenna"]["cell"] = crown.min_gap(antenna(lay), 30.0)
    out["seat_contact_deg"] = contact(foot, lid, closing=True)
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
                "bands",
            )
        ]
        + [crown],
    )
    out["end_angle"] = contact(foot + body["key"], lid)
    out["pad_rest_angle"] = contact(foot + key, lid)
    out["worst_case"] = {
        "skin_high": abs((lid.translate((0, 0, 0.1)) ^ crown).volume()),
        "overclosure": abs((foot ^ lid.translate((0, 0, 0.1))).volume()),
        "pivot_offset": abs((foot ^ r.spin(lid.translate((0.1, 0, 0)), 90)).volume()),
        # Opposing +0.1 contour errors on both printed parts. These are
        # relative shifts to screen the two closing directions independently.
        "combined_z": abs((lid.translate((0, 0, 0.2)) ^ crown).volume()),
        "combined_xz": abs((foot ^ lid.translate((0.2, 0, 0.2))).volume()),
    }
    out["probe_open_area"] = [probe(foot, lid, x) for x in [0, 0.1]]
    out["tip"] = tipping(side, foot, lid, grams)
    # Separate challenge: +/-0.50 placement of the complete holder rather
    # than +/-0.50 on each overall dimension. Keep the size variations too.
    shift = g.box(-0.37, 0.37, -0.37, 0.37, -0.4, 0.4)
    shifted = {k: v.minkowski_sum(shift) for k, v in gauges.items()}
    out["box_shift_05"] = {k: v.min_gap(antenna(lay), 30.0) for k, v in shifted.items()}
    out["shifted_case_hit"] = max(
        (abs((v ^ obj).volume()), k, j)
        for k, v in shifted.items()
        for j, obj in [("foot", foot), ("pcb", body["rear_pcb"]), ("guard", r.guard()), ("door", lid)]
    )
    out["shifted_crown_hit"] = abs((crown.minkowski_sum(shift) ^ lid).volume())
    # Worst contours on both facing surfaces. Inflate the fixed entities
    # once in world coordinates instead of testing only eight corner shifts.
    tol = g.box(-0.20, 0.20, -0.20, 0.20, -0.20, 0.20)
    region = g.box(2, 38, -32, 32, -27, 12)
    wide_foot = (foot ^ region).minkowski_sum(tol)
    wide_guard = g.union_all(
        a.minkowski_sum(tol) for a in (r.guard(), key.translate((0, 0, r.KEY)), r.mounts(), r.shims())
    )
    wide_fixed = {**body}
    for k in ("box", "minus", "plus", "lands", "bands"):
        del wide_fixed[k]
    out["free_mount_hit"] = max(
        (abs((a ^ v).volume()), n, k)
        for n, a in shifted.items()
        for k, v in wide_fixed.items()
        if not (n == "plus" and k == "wire_plus" or n == "minus" and k == "wire_minus")
    )
    out["print_fixed_hit"] = max(
        (abs((a.minkowski_sum(g.box(-0.1, 0.1, -0.1, 0.1, -0.1, 0.1)) ^ v).volume()), n, k)
        for n, a in shifted.items()
        for k, v in [("foot", foot), ("base", body["base"]), ("barrier", r.guard())]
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
    print_error = g.box(-0.1, 0.1, -0.1, 0.1, -0.1, 0.1)
    out["print_mount"] = {
        k: abs((gauges["box"].minkowski_sum(print_error) ^ obj).volume())
        for k, obj in (("foot", foot), ("guard", r.guard()))
    }
    # Printing and journal eccentricity act together. Sample the extreme
    # axial and radial offsets in addition to the nominal hinge line.
    out["offset_hit"] = max(
        (abs((r.spin(lid, a).translate((dx, dy, dz)) ^ foot).volume()), a, dx, dy, dz)
        for a in (0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 45.0, 60.0, 75.0, 85.0, 90.0)
        for dx, dy, dz in product((-0.2, 0.2), repeat=3)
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
    out["liner_fit"] = [key.min_gap(lid, 0.3), key.min_gap(foot, 0.3)]
    from .rocker_audit import stack

    out["centre_margin"] = next(row["gap_mm"] for row in stack() if row["lift_mm"] == r.D)
    out["desk"] = p.pad_lift + min(foot.bounding_box()[2], lid.bounding_box()[2])
    return out


def locking_angle(lid, key):
    lo, hi = 0.0, 36.0
    for _ in range(15):
        a = (lo + hi) / 2
        if (r.spin(lid, a) ^ key).volume() > 1e-6:
            hi = a
        else:
            lo = a
    return lo


def oblique(foot, lid):
    # A sphere sweeps a superset of the paths open to an angled cylinder.
    # Erode its radius by 0.10 mm to allow for material missing on each wall.
    domain = g.prism(g.grow(r.profile(), 1.55, True), -8, 3.05)
    sphere = Manifold.sphere(0.40, 16)
    for obj in (foot, lid):
        crop = obj ^ g.box(2, 38, -32, 29, -8.5, 3.85)
        domain -= crop.minkowski_sum(sphere)
    return any(q.bounding_box()[2] < -7.91 and q.bounding_box()[5] > 3 for q in domain.decompose())


def finger(foot, radius):
    """Rigid fingertip tangent to the lever at mid-length, local X.
    After contact it follows the moving normal. Reserve .20 to fixed walls.
    """

    def room(x):
        ball = Manifold.sphere(radius, 48).translate((x, 0, -radius))
        return min(r.spin(ball, a).min_gap(foot, 2.0) for a in range(15))

    lo, hi = r.ROCKER.edges[0], r.AX
    for _ in range(11):
        mid = (lo + hi) * 0.5
        if room(mid) < 0.20:
            lo = mid
        else:
            hi = mid
    pad_ball = Manifold.sphere(radius, 64).translate((r.P, r.Q, r.KEY - p.pad_lift - radius))
    return {"radius_mm": radius, "first_x": hi, "lever_mm": r.AX - hi, "pad_gap": pad_ball.min_gap(foot, 3)}


def motion(foot, lid, key, wide_foot, wide_guard):
    # The complete cell plus tape is a cylinder. Expand the obstacles
    # in world coordinates, so eccentricity never rotates with the cell.
    out = {}
    film = r.cylinder(X, Y, TOP - 8.05, 50.5, 7.32)
    opened = r.spin(lid, 90)
    error = g.box(-0.75, 0.75, -0.75, 0.75, -1, 0.5)
    wall = (wide_foot + wide_guard + opened.minkowski_sum(g.box(-0.2, 0.2, -0.2, 0.2, -0.2, 0.2))) ^ g.box(
        14, 36, -34, 31, -22, 14
    )
    sweep_wall = wall.minkowski_sum(g.box(-0.75, 0.75, -0.75, 0.75, -0.5, 1))
    poses = list(r.extraction())
    rotated = [r.draw_cell(film, pose) for pose in poses]
    out["spring_hit"] = max((abs((v ^ sweep_wall).volume()), i) for i, v in enumerate(rotated))
    out["socket_hit"] = max((abs((v ^ r.holder()).volume()), i) for i, v in enumerate(rotated))
    out["free_finger_hit"] = abs((g.box(17, 33, Y - 12, Y + 12, -32, 0) ^ wall).volume())
    # Seated guide clearance .03 plus .04 total runout after fitting a
    # 2.20 shaft into 2.24 circular bores. Simulate loss on the contact face.
    out["latch_angles"] = [
        locking_angle(lid, key.translate((0.07 + wear, 0, 0))) for wear in (0, 0.1, 0.2, 0.5)
    ]
    out["probe_path"] = [oblique(foot, r.spin(lid, a)) for a in [0, *out["latch_angles"]]]
    out["lip_mm"] = [-r.spin(lid, a).bounding_box()[2] for a in out["latch_angles"]]
    out["raw_gate_interference"] = abs((key.translate((-0.2, 0, 0)) ^ lid).volume())
    out["lock_worn_overlap"] = abs((r.spin(lid, 22) ^ key.translate((0.57, 0, 0.2))).volume())
    out["drive_width"] = r.AX - r.ROCKER.edges[0]
    out["fingers"] = [finger(foot, radius) for radius in (6, 8, 10)]
    # A tilted 1 mm cylinder cuts a plane through its centre in an ellipse
    # containing a 1 mm disk. Include both ends of the moving pad bore.
    pad = fasteners.shaft(7.9, -1, 0.6, (r.P, r.Q))
    domain = g.CrossSection.circle(4.75, 96).translate((r.P, r.Q))
    out["pad_probe_mm2"] = (domain - g.grow(foot.slice(0.8) + key.slice(0.8), 0.40, True)).area()
    out["pad_hit"] = max(abs((pad.translate((0, 0, h)) ^ foot).volume()) for h in (0, r.KEY))
    out["loaded_gap"] = lid.min_gap(film.minkowski_sum(error), 2.0)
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
            probe=max(row["probe_open_area"] + [row["pad_probe_mm2"]]) < 1e-5,
            locked=row["lock_worn_overlap"] > 1.0,
            worst_antenna=row["worst_antenna"] >= 6.524,
            centre=row["centre_margin"] > 0,
            oblique=not any(row["probe_path"]),
            unfitted=row["raw_gate_interference"] < 1e-5,
            datum=len(row["seat_gaps_mm"]) == 14 and max(row["seat_gaps_mm"]) < 1e-4,
            touch=all(t["lever_mm"] > 0 and t["pad_gap"] > 0.2 for t in row["fingers"]),
            tolerance=max(row["worst_case"].values()) < 1e-5,
            stop=90 < row["end_angle"] < 99 and 90 < row["pad_rest_angle"] < 99,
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
