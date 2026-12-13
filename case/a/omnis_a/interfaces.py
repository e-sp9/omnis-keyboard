"""Clearance and restraint tests on installed meshes, with the foot removed for retention."""

from dataclasses import replace

import numpy as np

from . import fasteners as b, fixtures as f, geom as g, parts, shell, harness

EPS = 0.0005


def local(body, frame):
    r, o = frame
    return g.move(body, r.T, -r.T @ o)


def dimensions(body):
    lo, hi = np.array(body.bounding_box()).reshape(2, 3)
    return hi - lo


def plate_lock(p, lay, h):
    """Measure each independent, flat bearing surface on the two printed meshes."""
    frame = shell.frame(p, lay)
    plate, case = (local(h[k], frame) for k in ("plate", "base"))
    results = []
    for y in p.tongues:
        zone = g.rect(78.5, y, 2.5, 8)
        contact = plate.slice(-0.401) ^ case.slice(-0.199) ^ zone
        failure = (np.inf, np.inf, 0.0, 0.0, 0.0, 0.0)
        if contact.is_empty() or len(contact.decompose()) != 1:
            results.append(failure)
            continue
        a, b0, c, d = contact.bounds()
        depth, width = c - a, d - b0
        if contact.area() < depth * width - 0.001:
            results.append(failure)
            continue
        wedge, gaps, thickness = [], [], []
        for u in np.linspace(a + 0.02, c - 0.02, 6):
            for v in np.linspace(b0 + 0.02, d - 0.02, 9):
                roof = case.ray_cast([u, v, -0.30], [u, v, 6])
                lug = plate.ray_cast([u, v, -0.30], [u, v, -4])
                if len(roof) < 2 or len(lug) < 2:
                    gaps.append(np.inf)
                    continue
                gaps.append(roof[0].position[2] - lug[0].position[2])
                for face, sign in ((roof, -1), (lug, 1)):
                    wedge.append(np.degrees(np.arcsin(np.clip(sign * face[0].normal[2], -1, 1))))
                thickness.append(lug[0].position[2] - lug[1].position[2])
        # The lead face leans back ~0.1 mm. Measure the first full
        # section behind that bevel, before the thicker shell wall.
        for v in np.linspace(b0 + 0.02, d - 0.02, 9):
            nose = case.ray_cast([a + 0.105, v, -0.30], [a + 0.105, v, 6])
            if len(nose) < 2 or nose[1].position[2] - nose[0].position[2] < 0.65:
                gaps.append(np.inf)
        if not np.isfinite(max(gaps)):
            results.append(failure)
            continue
        # Raise about the actual line of low-side screws. Measure the lift
        # at the extreme edge when contact starts, not the hinge translation.
        axis = np.array([*p.deck_screws[0], -p.seat_t])
        direction = g.unit(np.subtract(p.deck_screws[1], p.deck_screws[0]))
        turn = g.rot_z(np.degrees(np.arctan2(-direction[0], direction[1])))
        pad = plate ^ g.box(a - 0.02, c + 0.01, b0, d, -2.22, -0.37)
        ceiling = case ^ g.box(a - 0.02, c + 0.15, b0, d, -0.24, 1.55)
        lo, hi = 0.0, 0.6
        for _ in range(15):
            mid = (lo + hi) / 2
            rot = turn @ g.rot_y(-mid) @ turn.T
            if abs((g.move(pad, rot, axis - rot @ axis) ^ ceiling).volume()) > 1.0e-7:
                hi = mid
            else:
                lo = mid
        rot = turn @ g.rot_y(-hi) @ turn.T
        rise = max(((rot - np.eye(3)) @ (np.array([c, v, -0.40]) - axis))[2] for v in (b0, d))
        # Conservative section screening, 10 MPa bending / 6 MPa shear,
        # load at the outer edge of the lug. Include the roof at its root.
        root = case.ray_cast([c + 0.18, y, -0.30], [c + 0.18, y, 6])
        roof_t = root[1].position[2] - root[0].position[2] if len(root) >= 2 else 0.0
        capacity = min(
            min(6 * width * t, 10 * width * t * t / (6 * arm))
            for t, arm in ((min(thickness), c - 77.15), (roof_t, depth + 0.18))
        )
        results.append((max(gaps), rise, width, depth, min(wedge), capacity))
    return results


def retained(results):
    return len(results) == 2 and all(
        0.18 <= dz <= 0.22 and 0 < turn <= 0.25 and w >= 4 and d >= 1.2 and angle >= 75 and force >= 15
        for dz, turn, w, d, angle, force in results
    )


def tilt_path(p, lay, h, jobs):
    # Detached foot, unplugged harnesses and removed ball. Main PCB hardware
    # moves with the deck. Corner hardware remains fixed to the shell.
    frame = shell.frame(p, lay)
    deck = {
        "plate",
        "keys",
        "main_pcb",
        "sockets",
        "switch_leg",
        "switch_pins",
        "switch_lower",
        "switch_upper",
        "stems",
        "caps",
    }
    fixed = (
        set(h)
        - deck
        - {"foot", "weights", "rear_pcb", "ball_pcb", "sensor_chip", "battery", "wire", "rear_wire", "ball"}
    )

    def group(names):
        return local(
            g.union_all(
                [h[k] for k in names] + [j.screw() for j in jobs if j.host in names and j.mate in names]
            ),
            frame,
        )

    plate, block = group(deck & set(h)), group(fixed)
    pivot = np.array([79.61, 0, 1.4])

    def overlap(angle, du, dw):
        rot = g.rot_y(angle)
        lifted = g.move(plate, rot, pivot - rot @ pivot + [du, 0, dw])
        return abs((lifted ^ block).volume())

    poses = [(t, -0.58 * max(t - 3.95, 0) / 2.05, 0) for t in np.linspace(0, 6, 61)]
    poses += [(6, x, 0) for x in np.linspace(-0.58, -2.12, 32)]
    poses += [(6, -2.12, z) for z in np.r_[np.arange(0.1, 3, 0.10), np.arange(3, 39, 0.5)]]
    return max(overlap(*pose) for pose in poses)


def corner_lock(p, lay, h):
    frame = shell.ball_cup_frame(p, lay)
    # Do not credit the old snap detents or the foot towers.
    panel = local(h["corner_module"], frame) - parts.ball_snap_detents(p, expand=0.3)
    inside = local(h["clamps"], frame)
    outside = local(h["base"], frame)
    return [
        abs((panel.translate((0, 0, delta)) ^ fixed).volume())
        for delta, fixed in ((0.2, inside), (-0.3, outside))
    ]


def closing_case(case, card):
    # The exact swept volume of a vertical translation, including the last
    # 15 mm of travel. The 1 µm XY expansion is conservative.
    sweep = card.minkowski_sum(g.box(-0.001, 0.001, -0.001, 0.001, -15, 0))
    return sweep.min_gap(case, 20)


def battery_shims(p):
    """PET strips fitted to the walls after lowering the complete holder."""
    x, y = p.aa_xy
    dx, dy = np.array(p.aa_size)/2 + p.aa_play + p.aa_shim/2
    strips = [g.rect(x+s*dx, 0, p.aa_shim, 4.) for s in (-1, 1)]
    strips += [g.rect(x-6.6, y+s*dy, 2., p.aa_shim) for s in (-1, 1)]
    return g.union_all(g.prism(strip, 2., 5.) for strip in strips)


def battery_play(h, p=None):
    from .params import DEFAULT
    p = DEFAULT if p is None else p
    box = h["battery"]
    shims = battery_shims(p)
    # Test the actual mesh at every height, including ribs above the wall
    # and simultaneous movement towards two walls. Keep the four stop readings.
    foot = h["foot"]
    stops = foot + shims
    x0, _, z0, x1, _, z1 = box.bounding_box()
    _, y0, _, y1 = box.slice(z1 - 0.5).bounds()
    x = (x0+x1)/2-6.6
    gaps = []
    for u, v, dx, dy in [(x0, 0, -1, 0), (x1, 0, 1, 0), (x, y0, 0, -1), (x, y1, 0, 1)]:
        hits = foot.ray_cast((u, v, z0+1), (u+dx*3, v+dy*3, z0+1))
        if not hits:
            raise ValueError("電池の受け壁がありません")
        gaps.append(np.linalg.norm(np.array(hits[0].position[:2]) - [u, v])-p.aa_shim)
    envelope = box.minkowski_sum(g.box(-.38, .38, -.38, .38, -.00001, .00001))
    if abs((shims ^ foot).volume()) > EPS or abs((envelope ^ stops).volume()) > EPS:
        raise ValueError("電池箱の全周で遊び0.38 mmを確保できません")
    return gaps, envelope


def battery_distances(h, jobs, body):
    heads = g.union_all(j.world(b.shaft(4.0, j.grip, j.grip + 2)) for j in jobs)
    return {
        k: body.min_gap(m, 50)
        for k, m in [
            ("ネジ頭", heads),
            ("ソケット", h["sockets"]),
            ("主基板", h["main_pcb"]),
            ("銀ケース", h["base"]),
            ("背面基板", h["rear_pcb"]),
        ]
    }


def clear_battery(distances):
    return all(d >= (1.0 if k == "ネジ頭" else 0.8) - 1e-5 for k, d in distances.items())


def pad_stiffness(p, lay, case, n):
    """Integrate beam bending, transverse shear and axial compliance in mm/N.

    Follow overlapping material from each PCB contact to the actual wall or
    floor. Only credit a narrow strip of the measured web. The axis of the
    lower support is vertical, that of the rear support is +Y and the high
    shelf runs along the inclined +u direction.
    """
    rot, o = shell.frame(p, lay)
    u, v = p.supports(lay.side)[n]
    xyz = o + rot @ [u, v, -p.seat_t - p.pcb_t]
    axes = (g.rot_x(180), g.rot_x(-90), rot @ g.rot_y(90))[n]
    length = (xyz[2] - p.foot_h - 0.12, 43.55 - v, 76.0 - u)[n]
    body = local(case, (axes, xyz))
    window = (g.rect(-1, 0, 13, 2.04), g.rect(0, 3.4, 5, 8), g.rect(4, 0, 8, 1.80))[n]
    previous = g.rect(0, 0, 1.8, 1.8)
    load = axes.T @ (-rot[:, 2])
    e = p.compression_modulus
    compliance = 0.0
    steps = int(np.ceil(length / 0.1))
    for z in (np.arange(steps) + 0.5) * length / steps:
        pieces = (body.slice(z) ^ window).decompose()
        cs = max(pieces, key=lambda q: (q ^ previous).area(), default=None)
        if not cs or (cs ^ previous).area() < 0.05:
            return 0.0
        previous = cs
        # Moment of inertia in the direction of the actual transverse force.
        loops = cs.to_polygons()
        a = np.concatenate(loops)
        d = np.concatenate([np.roll(q, -1, axis=0) for q in loops])
        cross = a[:, 0] * d[:, 1] - a[:, 1] * d[:, 0]
        area = cross.sum() / 2
        centre = ((a + d) * cross[:, None]).sum(axis=0) / (6 * area)
        axes2 = ((a.T * cross) @ a + (d.T * cross) @ d) / 12
        mixed = (a.T * cross) @ d / 24
        tensor = axes2 + mixed + mixed.T - area * np.outer(centre, centre)
        moment = load[:2] * z - load[2] * centre
        bending = moment @ np.linalg.solve(tensor, moment) / e
        shear = (load[:2] @ load[:2]) * 1.2 * 2.70 / (e * area)
        compliance += (bending + shear + load[2] ** 2 / (area * e)) * length / steps
    return 1.0 / compliance


def support_span(p, lay, h, jobs, rep=None):
    # Only credit a pad with real contact against the PCB, or a measured screw hole.
    from .joint_checks import radial

    r, o = shell.frame(p, lay)
    seats = local(h["base"] ^ h["main_pcb"].translate(-0.04 * r[:, 2]), (r, o))
    sites = []
    for n, (u, v) in enumerate(p.supports(lay.side)):
        area = abs((seats ^ f.patch(u, v, 2.4, 2.4, -4.0, -3.7)).volume()) / 0.04
        k = pad_stiffness(p, lay, h["base"], n)
        if rep:
            rep.add(
                f"- 受け {n + 1} は接触 {area:.3f} mm²、推定剛性 {k:.2f} N/mm、30 N で {30 / max(k, 0.0001):.3f} mm。"
            )
        if area >= 2.0 and k >= 150:
            sites.append((u, v))
    for j in jobs:
        if j.group == "主基板":
            q, radius = radial(j.local(h["main_pcb"]), j.grip - 0.8)
            if abs(2 * radius - p.m2_clear_d) < 0.01:
                sites.append((r.T @ (j.origin - o))[:2] + q)
    return len(sites), max(min(np.linalg.norm(np.array(q) - [k.u, k.v]) for q in sites) for k in lay.keys)


def socket_wall(plate, u, v, seat):
    # Keep the bevel and conical ceiling. A breakout joins the bore to
    # another cavity, so require a closed component around the axis.
    zone = g.box(u - 6, u + 6, v - 6, v + 6, seat + 0.0001, seat + 2.3)
    cavities = (zone - plate).decompose()
    for n, bore in enumerate(cavities):
        a, b0, z, c, d, top = bore.bounding_box()
        if a < u < c and b0 < v < d and max(u - a, c - u, v - b0, d - v) < 2 and top < seat + 2.3 - 1e-5:
            return min((bore.min_gap(other, 4) for other in cavities[:n] + cavities[n + 1 :]), default=4)
    return 0.0


def register_gap(p, lay, h):
    """Probe each cylindrical fit and the flat stop on separate meshes."""
    frame = shell.frame(p, lay)
    pin, plate, pcb = (local(h[k], frame) for k in ("keys", "plate", "main_pcb"))
    seat = pcb.bounding_box()[5]
    results = []
    for u, v in p.plate_locators:
        wall = socket_wall(plate, u, v, seat)
        for phi in range(0, 360, 5):
            direction = g.rot_z(phi)[:, 0]

            def radius(m, z):
                start = np.array([u, v, z + seat])
                hits = m.ray_cast(start, start + direction * 3.0)
                if not hits:
                    return np.nan
                return np.linalg.norm(np.array(hits[0].position) - start)

            def axial(m, r):
                pt = np.array([u, v, seat]) + direction * r
                return [hit.position[2] - seat for hit in m.ray_cast(pt - [0, 0, 1], pt + [0, 0, 3])]

            head = axial(pin, 1.0)
            stop = axial(plate, 1.0)
            face = axial(plate, 1.8)
            if len(head) != 2 or not stop or not face:
                return np.full((1, 6), np.nan)
            flank = [radius(plate, z) - radius(pin, z) for z in (0.25, 0.65, 1.15)]
            hole = radius(pcb, -0.75) - radius(pin, -0.75)
            results.append(
                (min(flank), max(flank), hole, wall, head[0], max(abs(stop[0] - head[1]), abs(face[0])))
            )
    return np.array(results)


def registration_ok(play):
    return (
        np.isfinite(play).all()
        and play[:, 0].min() > 0
        and play[:, 2].min() > 0
        and play[:, 1].max() + play[:, 2].max() <= 0.10001
        and play[:, 3].min() >= 1.2
        and play[:, 4].min() >= 0.15 - 1e-5
        and play[:, 5].max() < 0.0001
    )


def register_check(rep, p, lay, h):
    play = register_gap(p, lay, h)
    valid = registration_ok(play)
    offset = play[:, 1].max() + play[:, 2].max()
    rep.expect(valid, "段付きキーの周壁、座り、引っ込みと基板の横ずれ")
    if not valid:
        return
    # A switch follows the hole in the one-piece plate. Sweep its lower
    # geometry relative to the board and the Rev C bodies through a full
    # XY disk. Only its own electrical contacts may enter the socket.
    frame = shell.frame(p, lay)
    plate, board, sockets, keys = (local(h[k], frame) for k in ("plate", "main_pcb", "sockets", "keys"))
    delta = offset + 1.0e-4
    lower = parts.switch(p)[1] + parts.latch(p) + parts.latch(p, 1)
    left = lay.side == "left"
    pins, leg = parts.legs(p, 0, not left)

    def sweep(solid):
        rings = []
        for part in solid.decompose():
            z0, z1 = part.bounding_box()[2::3]
            rings.append(g.prism(g.grow(part.project(), delta, True), z0, z1))
        return g.union_all(rings)

    # Vertical slabs preserve the step from the housing to its centre post.
    slices = [
        g.box(-10, 10, -10, 10, a, c)
        for a, c in ((-12, -p.sw_below), (-p.sw_below, -p.sw_clip), (-p.sw_clip, 1))
    ]
    housing = g.union_all(sweep(lower ^ zone) for zone in slices)
    gauge = housing + sweep(leg)
    pins_sweep = sweep(pins)
    socket = g.union_all(f.rev_c_socket(p, left))

    def repeat(body):
        return g.union_all(f.on_board_key(p, k, body, left) for k in lay.keys)

    swept = repeat(gauge)
    leads = repeat(pins_sweep)
    worst = max(
        abs((repeat(lower) ^ plate).volume()),
        abs(((swept + leads) ^ board).volume()),
        abs((swept ^ sockets).volume()),
        abs(((leads ^ sockets) - repeat(pins_sweep ^ socket)).volume()),
        abs(((swept + leads) ^ keys).volume()),
    )
    rep.expect(worst < EPS, f"基板の遊び全域でスイッチが接触 {worst:.6f}")
    rep.add(
        f"- 段付きキーの最小周壁 {play[:, 3].min():.3f} mm、引っ込み {play[:, 4].min():.3f} mm。"
        f"片側の遊びは頭 {play[:, 1].max():.4f} mm、軸 {play[:, 2].max():.4f} mm、計 {offset:.4f} mm。"
        f"全{len(lay.keys)}キーの最大干渉 {worst:.3f} mm³。"
    )


def wall_clearance(p, lay, h):
    # Project only the shell outside the intended bearing pads. Evaluate
    # the actual lateral edge including all connector tabs and locating ears.
    frame = shell.frame(p, lay)
    card = local(h["main_pcb"], frame)
    top = card.bounding_box()[5]
    zone = g.box(-100, 120, -80, 80, top - 1.599, top - 0.001)
    rim = local(h["base"], frame) ^ zone
    edge = card ^ zone
    return edge.min_gap(rim, 10)


def connectors(rep, p, lay, h, jobs):
    frame = shell.frame(p, lay)
    rear = b.rear_frame(p, lay)
    spaces = []
    for idx, port in enumerate(f.main_ports(p, lay.side == "left")):
        spaces.append(
            (f"主基板 {idx + 1}", "main_pcb", g.move(f.sh_space(p, port, -p.seat_t - p.pcb_t, main=True), *frame))
        )
    for x, y, width, _ in b.rear_ports():
        space = f.sh_space(p, (x, y, width, 4.25, 2.95, 180), p.pcb_t + 2.95)
        spaces.append((f"背面 {int(width - 3)}極", "rear_pcb", g.move(space, *rear)))
    if lay.side == "left":
        port = (*p.corner_fpc, 0.0)
        volume = f.sh_space(p, port, p.corner_datum + p.pcb_t + port[4])
        spaces.append(("コーナー8極", "corner_pcb", g.move(volume, *shell.ball_cup_frame(p, lay))))
    else:
        w, d, t = p.sensor_connector
        # Direct-solder J1. Reserve the same access envelope for the six leads.
        volume = f.sh_space(p, (p.sensor_port_x, (p.sensor_wh[1] - d) / 2, w, d, t, 0), t)
        spaces.append(("光学6本のはんだ部", "ball_pcb", f.optical_world(p, g.move(volume, *b.optical_mount(p)))))
    for lift in (0, harness.OPEN):
        obstacles = service_parts(h, jobs, lift)
        located = [(label, mate, at_height(mate, solid, lift)) for label, mate, solid in spaces]
        for index, (label, mate, solid) in enumerate(located):
            other = {k: m for k, m in obstacles.items() if k != mate}
            other.update({k: q for k, _, q in located if k != label})
            gap, nearest = min((solid.min_gap(part, 12), k) for k, part in other.items())
            # PR #7 §9: use the actual plug and stroke. Test the fixed header
            # and external parts separately from the plug passing its own sockets.
            if mate == "main_pcb":
                u, v, w, d, t, angle = f.main_ports(p, lay.side == "left")[index]
                header = f.patch(0, 0, w, d, -p.seat_t-p.pcb_t-t, -p.seat_t-p.pcb_t)
                header = header.rotate((0, 0, angle)).translate((u, v, 0))
                fixed = at_height(mate, g.move(header, *frame), lift)
                rep.expect(fixed.min_gap(other["sockets"], 2) >= .60 - 1e-5,
                           f"{label} の固定ヘッダーとソケット")
                # PCB PR #7 DESIGN §9.4, PCB issue #8: a 1.30 mm lip plus
                # 3.20 mm stroke at left J3 clears its socket by 0.093 mm.
                # Keep that limit at 0.09 only for the moving plug vs the
                # board's sockets/legs, not the housing or any external body.
                rep.expect(gap >= .09, f"{label} のプラグ抜去 {lift} mm {nearest} {gap:.3f}")
                other = {k: v for k,v in other.items() if k not in ("sockets", "switch_leg")}
                outside, part = min((solid.min_gap(m, 12), k) for k,m in other.items())
                rep.expect(outside >= .60 - 1e-5, f"{label} の抜き差し {lift} mm {part} {outside:.3f}")
            else:
                rep.expect(gap >= 0.60 - 1.0e-5, f"{label} の抜き差し {lift} mm {nearest} {gap:.3f}")
            operation = "配線作業" if mate == "ball_pcb" else "抜き差し"
            rep.add(f"- 開き {lift} mm、{label} の{operation}で最も近い部品は {nearest}。距離は {gap:.3f} mm。")


def at_height(name, part, lift):
    # The silver case rises as a unit. The battery and optical board stay on the foot.
    if name in {"foot", "weights", "battery", "slider", "rear_pcb", "ball_pcb", "sensor_chip"}:
        return part
    return part.translate((0, 0, lift))


def service_parts(h, jobs, lift):
    obstacles = {name: at_height(name, m, lift) for name, m in h.items() if name not in ("wire", "rear_wire")}
    obstacles["ネジ"] = g.union_all(
        at_height(j.host, j.screw(), lift) for j in jobs if not lift or j.group != "底面"
    )
    return obstacles


# Unit vectors from the plug lips toward the operator, before mirroring.
APPROACH = {
    "left": (
        ((-0.8278164, 0.5242561, 0.1996888), (0.4834703, 0.3674563, -0.7945013)),
        ((-0.713789, -0.471708, 0.517684), (0.7449506, -0.4639431, -0.4793802)),
        ((-0.791756, -0.248749, 0.557895), (0.4928462, -0.3869935, -0.7793194)),
    ),
    "right": (
        ((-0.06503, 0.973129, 0.220889), (0.228158, 0.34560, -0.910222)),
        ((0.480747, -0.722178, 0.497333), (0.1550965, -0.8140982, -0.5596331)),
        ((-0.695473, -0.406605, 0.592444), (-0.09782, -0.744310, -0.660632)),
    ),
}


def tweezers(pt, t, approach):
    # A pair of fine tips straddles the wire at the housing face. Include
    # both shafts and follow them all the way out of the case.
    d = g.unit(approach)
    n = g.unit(np.cross(d, t))
    r = np.column_stack((n, g.unit(np.cross(d, n)), d))
    arm = b.shaft(0.60, 0, 45) + b.shaft(1.50, 45, 150)
    return g.move(arm.translate((1.35, 0, 0)) + arm.translate((-1.35, 0, 0)), r, pt + t * 0.42)


def cell_sweep(p):
    from manifold3d import Manifold

    x, y = p.aa_xy
    cell = (
        Manifold.cylinder(50.5, 7.25, 7.25, 64, True).rotate((90, 0, 0)).translate((x, y, p.aa_floor + 7.9))
    )
    up = cell.translate((0, 0, 17))
    fingers = g.box(x - 58, x + 8, y - 12, y + 12, 15.5, 43)
    return Manifold.batch_hull([cell, up]) + Manifold.batch_hull([up, up.translate((-50, 0, 0))]) + fingers


def service_overlap(p, obstacles):
    motion = cell_sweep(p)
    return max((abs((motion ^ m).volume()), k) for k, m in obstacles.items() if k != "battery")


def service_access(rep, p, lay, h, jobs, obstacles, routes):
    # The box mock is a filled gauge. Remove that envelope for the cell
    # operation only. After the vertical stroke the cell clears its top.
    worst, name = service_overlap(p, obstacles)
    rep.expect(worst < EPS, f"電池と指の通り道 {name} {worst:.5f}")
    rep.add(f"- 開口 {harness.OPEN:g} mm、電池と指の掃引で最大干渉 {worst:.3f} mm³。")
    for k, ends in enumerate(routes):
        for idx, direction in enumerate(APPROACH[lay.side][k]):
            tool = tweezers(*ends[idx * 2 : idx * 2 + 2], direction)
            fixed = obstacles
            if lay.side == "left" and k == idx == 0:
                # The inward-facing end of the 8-way harness is fitted
                # before the deck, and serviced after undoing its other end.
                removed = {
                    "plate",
                    "keys",
                    "main_pcb",
                    "sockets",
                    "switch_lower",
                    "switch_upper",
                    "switch_leg",
                    "switch_pins",
                    "stems",
                    "caps",
                    "背面7極",
                    "背面4極",
                    "実装部品",
                    "BAT+",
                    "BAT-",
                    "ネジ",
                }
                fixed = {key: v for key, v in obstacles.items() if key not in removed}
                fixed["ネジ"] = g.union_all(
                    at_height(j.host, j.screw(), harness.OPEN)
                    for j in jobs
                    if j.group != "底面" and j.host in fixed and j.mate in fixed
                )
            worst, name = max((abs((tool ^ m).volume()), key) for key, m in fixed.items())
            label = ("操作部", "背面7極", "背面4極")[k] + (" 主基板側" if idx else " 相手側")
            rep.expect(worst < EPS, f"{label} ピンセット {name} {worst:.6f}")
            rep.add(f"- {label}、ピンセットの直線経路の最大干渉 {worst:.3f} mm³。")


def harness_checks(rep, p, lay, h, jobs):
    from .left_checks import wire_metrics
    from . import satellite_checks, pcb

    for lift in (0, harness.OPEN):
        obstacles = service_parts(h, jobs, lift)
        from . import battery
        obstacles["結束ひも"] = g.union_all(loop for neg in (False, True) for loop in battery.laces(p, lay, neg))
        obstacles["実装部品"] = pcb.components(p, lay).translate((0, 0, lift))
        routes = []
        for idx, length in enumerate(harness.LENGTHS[lay.side]):
            label = ("操作部の線束", "背面7極", "背面4極")[idx]
            key = lift if idx else ("rear" if lift and lay.side == "right" else 0)
            move = np.array([0, 0, lift if not idx and lay.side == "left" else 0])
            ends = harness.ends(p, lay, idx, key)
            ends = (ends[0] + move, ends[1], ends[2] + move, ends[3])
            routes.append(ends)
            path = harness.path(p, lay, idx, key) + move
            wire = harness.tube(p, lay, idx, key).translate(move)
            runs = []
            for tail, origin, axis in ((path[:9], *ends[:2]), (path[:-10:-1], *ends[2:])):
                offsets = tail - origin
                straight = np.linalg.norm(np.cross(offsets, axis), axis=1).max() < 1e-6
                runs.append(float(offsets[-1] @ axis) if straight else 0.0)
            segments, radii = wire_metrics(path)
            arc, bend = harness.bend_limits(p, lay, idx, key)
            worst, name = max((abs((wire ^ m).volume()), key) for key, m in obstacles.items())
            ins = wire.min_gap(h["weights"], 12)
            # Keep the mesh broad phase local for the dense wire tube.
            gap = wire.min_gap(obstacles["sockets"], 3)
            if gap >= 3:
                gap = wire.min_gap(obstacles["sockets"], 100)
            if lay.side == "left" and idx == 2:
                rep.expect(gap >= 0.25, f"左4極線束とソケットのすき間 {gap:.3f}")
            rep.expect(
                abs(sum(segments) - length) < 0.04
                and abs(arc - length) < 0.04
                and min(bend, min(radii)) >= 2.5
                and min(runs) >= 3
                and ins >= 2.090
                and worst < EPS,
                f"{label} {lift:g} mm {name} {worst:.5f}",
            )
            rep.add(
                f"- {label}、開き {lift:g} mm。線束 {arc:.3f} mm、出口直線 {min(runs):.3f} mm、"
                f"最小曲げ半径 {bend:.3f} mm、ウエイトまで {ins:.3f} mm、"
                f"主基板のソケットまで {gap:.3f} mm、最大干渉 {worst:.3f} mm³。"
            )
            obstacles[label] = wire
        satellite_checks.wiring(rep, p, lay, lift, obstacles)
        if lift:
            service_access(rep, p, lay, h, jobs, obstacles, routes)


def inspect(rep, p, lay, h, jobs):
    from .joint_checks import isolation

    counts, distance = support_span(p, lay, h, jobs, rep)
    rep.expect(
        counts == len(p.supports(lay.side)) + len(p.plate_screws) and distance <= 26, "最寄りの基板支持点"
    )
    u, v = p.supports(lay.side)[2]
    start = shell.frame(p, lay)[1] + shell.frame(p, lay)[0] @ [u, v, -p.seat_t - p.pcb_t]
    shelf = h["base"] ^ g.box(start[0] - 2, 110, v - 0.925, v + 0.925, 25, start[2] + 4)
    clearance = min(
        shelf.min_gap(obstacle, 15.0)
        for obstacle in (h["wire"], h["sockets"], harness.rear(p, lay), h["switch_leg"], h["switch_pins"])
    )
    rep.expect(clearance >= 0.80 - 1e-5, f"高い側の受けと配線・ソケット {clearance:.3f}")
    rep.add(f"- 高い側の受けから配線・ソケット・端子まで最小 {clearance:.3f} mm。")
    locks = plate_lock(p, lay, h)
    rep.expect(retained(locks), "プレート高い側の舌片と受け")
    sweep = tilt_path(p, lay, h, jobs)
    rep.expect(sweep < EPS, f"プレートの傾け着脱経路 {sweep:.6f}")
    rep.add(
        f"- 支持点 {counts} か所、キー中心から最寄りの支持まで最大 {distance:.3f} mm。"
        f"傾け着脱の最大干渉 {sweep:.3f} mm³。"
    )
    for n, (gap, rise, width, depth, angle, capacity) in enumerate(locks, 1):
        rep.add(
            f"- 舌片 {n} の浮き量は並進 {gap:.3f} mm、回転 {rise:.3f} mm。"
            f"幅 {width:.3f} mm、掛かり {depth:.3f} mm、面の角度 {angle:.2f}°、推定耐力 {capacity:.2f} N。"
        )
    screws = g.union_all(j.screw() for j in jobs)
    gap = screws.min_gap(h["weights"], 20)
    rep.expect(gap >= 2.0, f"ネジとウエイトの絶縁 {gap:.3f}")
    rep.add(f"- ネジからウエイトまで {gap:.3f} mm。")
    if lay.side == "left":
        gap = closing_case(h["clamps"], h["foot"])
        rep.expect(gap >= 0.40, f"窓枠押さえと黒ベース {gap:.3f}")
        rep.add(f"- 窓枠押さえと黒ベースの最小すき間 {gap:.3f} mm。")
    register_check(rep, p, lay, h)
    edge = wall_clearance(p, lay, h)
    rep.expect(edge >= 0.40 - 1e-5, f"主基板外縁から銀ケース {edge:.3f}")
    left = lay.side == "left"
    frame = shell.frame(p, lay)
    socket = g.union_all(f.rev_c_socket(p, left))
    gaps = [
        (g.move(f.on_board_key(p, k, socket, left), *frame).min_gap(h["base"], 40), k.name) for k in lay.keys
    ]
    nearest, name = min(gaps)
    rep.expect(nearest >= 0.80 - 1e-5, f"全ソケット {name} と銀ケースの離隔")
    rep.add(
        f"- 主基板外縁から銀ケースまで {edge:.3f} mm。全{len(gaps)}キーの最小は {name} で {nearest:.3f} mm。"
    )
    uv = p.left_mcu_uv if left else p.mcu_uv
    radio = local(h["main_pcb"], frame) ^ f.patch(*uv, 11, 16, -12, -3.801)
    clear = min(
        g.move(radio, *frame).min_gap(h[k], 30) for k in ("base", "foot", "battery", "sockets", "weights")
    )
    rep.expect(
        clear > 0 and np.allclose(dimensions(radio), [10, 15, 2.499], atol=0.002), "無線モジュールの空間"
    )
    rep.add(f"- 無線モジュールから周囲まで {clear:.3f} mm。")
    play, envelope = battery_play(h, p)
    box = h["battery"]
    lo, hi = np.array(box.bounding_box()).reshape(2, 3)
    _, front, _, y = box.slice(hi[2] - 0.5).bounds()
    lug = box ^ g.box(-200, 200, y + p.lug_setback + 0.001, hi[1] + 0.1, 0, 25)
    rep.expect(
        np.allclose([hi[0] - lo[0], y - front, hi[2] - lo[2]], (17, 57, 14), atol=0.002)
        and np.allclose(dimensions(lug), (8, 6.35, 1.6), atol=0.002),
        "電池ボックスとラグの寸法",
    )
    d = battery_distances(h, jobs, envelope)
    rep.expect(np.allclose(play, .38, atol=.00001) and clear_battery(d), f"電池の最大変位 {d}")
    rep.add(
        f"- 電池の片側すき間 {min(play):.3f}〜{max(play):.3f} mm。最悪位置で"
        + "、".join(f"{k} {v:.3f} mm" for k, v in d.items())
        + "。"
    )
    for k in (
        "battery",
        "rear_pcb",
        "ball_pcb",
        "sensor_chip",
        "main_pcb",
        "sockets",
        "corner_pcb",
        "corner_sockets",
        "encoder",
        "encoder_leads",
    ):
        if k not in h:
            continue
        body = envelope if k == "battery" else h[k]
        gap = body.min_gap(h["weights"], 100.0)
        rep.expect(isolation(body, h["weights"]), f"{k} とウエイトの絶縁 {gap:.3f}")
        rep.add(f"- {k} とウエイトの最短距離 {gap:.3f} mm。")
    connectors(rep, p, lay, h, jobs)
    harness_checks(rep, p, lay, h, jobs)
    if not left:
        opt = local(h["sensor_chip"], f.optical_frame(p))
        y = f.board_plane(p)
        flange = opt ^ g.box(-7, 8, y - 6, y - 0.01, p.ball_z - 5, p.ball_z + 4.2)
        working = flange.bounding_box()[1] - p.ball_d / 2
        rep.expect(
            np.allclose(dimensions(flange)[[0, 2]], (12.9, 8.25), atol=0.002) and abs(working - 2.4) < 0.005,
            "レンズのフランジと作動距離",
        )
        rep.add(f"- レンズの基準面まで {working:.3f} mm。")


def corner(rep, p, lay, h):
    from . import left_corner

    face = shell.ball_cup_frame(p, lay)
    enc = left_corner.encoder_transform(p)
    card = local(local(h["encoder"], face), enc)
    width = dimensions(card)[0]
    reach = -card.bounding_box()[1]
    saddle = local(local(h["saddle"], face), enc)
    solder = g.union_all(f.patch(x, 0, 2.8, 2.5, -1.0, 0.0) for x in (-6.6, 6.6))
    solder += f.patch(0, -7.5, 7.0, 2.0, -1.0, 0.0)
    rep.expect(
        width >= 16.4 and reach >= 8.6 and (solder ^ saddle).volume() < EPS,
        "小基板の幅・端子側の奥行きとはんだ逃げ",
    )
    locks = corner_lock(p, lay, h)
    rep.expect(min(locks) > 0.1, "左モジュールの内外の拘束")
    rep.add(
        f"- 小基板の幅 {width:.3f} mm、端子側 {reach:.3f} mm。内外の拘束 {locks[0]:.3f}／{locks[1]:.3f} mm³。"
    )
    for j in b.joints(p, lay):
        if j.group in ("ファセット", "コーナー基板"):
            mate = j.local(h[j.mate])
            hit = mate.ray_cast([1.6, 0, -0.1], [1.6, 0, 4])
            rep.expect(hit and 0.249 <= hit[0].position[2] <= 0.301, j.group + "のボス上面の控え")


def boundaries(rep, p, lay, h):
    from .joint_checks import measure, isolation

    def detects(label, condition):
        rep.expect(condition, "境界試験で見逃し " + label)
        rep.add(f"- {label}  " + ("検出" if condition else "見逃し"))

    jobs = b.joints(p, lay)
    if lay.side == "left":
        j = next(j for j in jobs if j.group == "押さえ")
        detects("押さえネジの底突き", "ネジ長" in measure(p, replace(j, length=16), h)[0])
        missing = h | {"clamps": h["clamps"].translate(shell.ball_cup_frame(p, lay)[0][:, 2] * 2)}
        detects("窓枠押さえを浮かせる", min(corner_lock(p, lay, missing)) <= 0.1)
        return
    for group in ("光学", "主基板"):
        j = next(j for j in jobs if j.group == group)
        notch = j.world(g.box(p.insert_hole_d / 2 + 1.1, 5, -1, 1, -3, -0.5))
        detects(group + "の周壁を切削", "ボス壁" in measure(p, j, h | {j.host: h[j.host] - notch})[0])

    def cut(part, box):
        return h | {part: h[part] - shell.to_world(p, lay, g.box(*box))}

    detects("舌片を除く", not retained(plate_lock(p, lay, cut("plate", (77.2, 80, -40, 40, -3, 0)))))
    y = p.tongues[0]
    detects(
        "受け天井の中央を抜く",
        not retained(plate_lock(p, lay, cut("base", (77, 79.5, y - 2, y + 2, -0.25, 1.5)))),
    )
    web = cut("base", (73.8, 74.4, 17, 19.5, -22, -4.15))
    detects("高い側のリブを細くする", pad_stiffness(p, lay, web["base"], 2) < 150)
    wrong = h | {"keys": h["keys"].translate(shell.frame(p, lay)[0][:, 0] * 0.13)}
    detects("段付きキーの偏心", not registration_ok(register_gap(p, lay, wrong)))
    u, v = p.plate_locators[0]
    thin = cut("plate", (u - 3, u - 2.55, v - 0.5, v + 0.5, -3, 0))
    detects("くぼみの周壁を薄くする", not registration_ok(register_gap(p, lay, thin)))
    proud = h | {"keys": h["keys"].translate(-shell.frame(p, lay)[0][:, 2] * 0.10)}
    detects("キー頭の引っ込み不足", register_gap(p, lay, proud)[:, 4].min() < 0.15)
    wide = b.shaft(2.78, -3, -0.81, (u, v))
    loose = h | {"plate": h["plate"] - shell.to_world(p, lay, wide)}
    detects("頭と軸の遊びの合計超過", not registration_ok(register_gap(p, lay, loose)))
    # An oversized road in the first layer can block insertion even
    # when all of the final, registered layer pairs have clearance.
    from .plate_audit import fit

    outer = [1.22] + [1.30] * 5 + [0.80]
    inner = [1.33] * 7 + [0.73]
    fit(inner, outer, 0.20)
    try:
        fit([1.31] + inner[1:], outer, 0.20)
    except ValueError:
        detects("くぼみ入口の造形線が張り出す", True)
    else:
        detects("くぼみ入口の造形線が張り出す", False)
    blocked = service_parts(h, jobs, harness.OPEN)
    blocked["foot"] += g.box(3, 5, -3, 3, 0, 28)
    detects("電池の取り出し口を塞ぐ", service_overlap(p, blocked)[0] > EPS)
    bad = h["battery"].translate((-1.6, 0, 0))
    detects("電池をソケット側に寄せる", not clear_battery(battery_distances(h, jobs, bad)))
    detects("光学基板にウエイトを追加", not isolation(h["ball_pcb"], h["weights"] + h["ball_pcb"]))
    # Faults in the pressure zone must fail even if sparse roads fill it.
    from .insert_audit import section_audit

    zone = g.rect(0.0, 0.0, 1.2, 1.2)
    roads = [(np.array([-1.0, y]), np.array([1.0, y]), 0.42, "Inner wall") for y in (-0.4, 0.0, 0.4)]
    dense = section_audit(zone, roads)
    sparse = section_audit(zone, roads + [(roads[1][0], roads[1][1], 0.42, "Sparse infill")])
    empty = section_audit(zone, roads[:1])
    detects(
        "圧入部に疎充填と欠落を挿入",
        dense[0] == 0 and dense[1].is_empty() and sparse[0] > 0 and not empty[1].is_empty(),
    )
    shifted = h["rear_pcb"].translate((0, 0.6, 0))
    detects("背面基板の閉じすき間不足", (h["foot"] ^ shifted).volume() > EPS)
