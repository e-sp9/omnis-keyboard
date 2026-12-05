"""Measured fit, installation and rearward stops for the right-hand mock assembly."""

from itertools import combinations

import numpy as np

from . import alignment, analysis, assembly, fixtures as f, geom, parts, shell


def stack_solid(p, side="right"):
    pieces = []
    for col in analysis.weight_stack(p, side):
        for i, n in enumerate(col.layers):
            z = p.foot_h - p.weight_bay_d + i * p.weight_t
            pieces.append(analysis.weight_box(p, col.bay, n, z, z + p.weight_t))
    return geom.union_all(pieces)


def pose_parts(p, stl, files, read):
    lay = assembly.layout(p, "right")
    h = assembly.half(p, "right", knurl=False)
    solid = lambda name: read(stl / files[name])[1]
    r, o = shell.ball_cup_frame(p, lay)
    h.update(
        plate=shell.to_world(p, lay, solid("right_plate").mirror((1, 0, 0)).translate((0, 0, -p.plate_t))),
        base=solid("right_base").mirror((1, 0, 0)).translate((0, 0, p.foot_h)),
        foot=solid("right_foot").mirror((1, 0, 0)),
        ball_cup=geom.move(solid("right_ball_cup"), r, o),
        main_pcb=f.main_world(p, lay, solid("right_main_pcb_mock")),
        ball_pcb=f.sensor_world(p, solid("right_ball_pcb_mock")),
        sensor_chip=f.package_world(p, solid("right_sensor_mock")),
    )
    x, y = p.aa_xy
    d, length = p.aa_size
    h["battery"] = (
        solid("right_aa_mock").rotate((90, 0, 0)).translate((x, y + length / 2, p.aa_floor + d / 2))
    )
    pin = solid("right_lock_pin").mirror((1, 0, 0))
    pins = [pin.rotate((0, 0, a)).translate((x, y, p.foot_h + 2)) for x, y, a in f.pin_sites(p, lay)]
    # Same printed pin also traps the sensor board in its guide.
    h["card_pin"] = f.optical_world(p, f.sensor_pin_pose(p, pin))
    h["case_pins"] = geom.union_all(pins)
    del h["lock_pins"]
    # A real switch has one orientation. The legacy shell test separately checks
    # the union of all four possible pin orientations against the bare shell.
    legs = parts.legs(p, 0, True)
    for i, name in enumerate(("switch_pins", "switch_leg")):
        h[name] = shell.to_world(p, lay, geom.union_all([f.on_board_key(p, k, legs[i]) for k in lay.keys]))
    h["weights"] = stack_solid(p)
    h["wire"] = f.wire_envelope(p, lay)
    return h


def first_hit(moving, obstacle, motion, limit=2):
    if (motion(moving, limit) ^ obstacle).volume() < 1e-7:
        return limit
    lo, hi = 0.0, limit
    for _ in range(24):
        mid = (lo + hi) / 2
        if (motion(moving, mid) ^ obstacle).volume() > 1e-7:
            hi = mid
        else:
            lo = mid
    return hi


def load_island(section, anchor=None):
    """Only material connected in this layer can transmit bending to the contact."""
    islands = section.decompose()
    if anchor is None:
        if len(islands) != 1:
            raise ValueError("a split beam requires a load point")
        return islands[0]
    probe = geom.rect(*anchor, 0.04, 0.04)
    return next(island for island in islands if (probe ^ island).area() > 0.0001)


def section_stiffness(post, height, directions, force, modulus, root, anchor=None, track=False):
    """Two outer roads of the connected island; all horizontal load angles."""
    directions = np.asarray([geom.unit(d[:2]) for d in directions])
    delta = np.zeros(len(directions))
    peak = np.zeros(len(directions))
    # Include both sides of every change in topology, especially the pin floor.
    levels = np.r_[np.arange(root, height, 0.20), height]
    vertices = np.asarray(post.to_mesh().vert_properties)[:, 2]
    levels = np.unique(np.r_[levels, vertices[(vertices > root) & (vertices < height)]])
    # Follow the loaded island from the tip down through a sloping support.
    # A separated rear wall cannot carry load before the two paths join.
    previous = anchor if track else None
    intervals = list(zip(levels, levels[1:]))
    for za, zb in (reversed(intervals) if track else intervals):
        if zb - za < 0.0001:
            continue
        z = (za + zb) / 2
        layer = post.slice(z)
        if track:
            candidates = [(float((island ^ previous).area()), island) for island in layer.decompose()]
            overlap, cs = max(candidates, key=lambda pair: pair[0])
            if overlap <= 1e-9:
                raise ValueError(f"Load path disconnected at z={z:.4f}")
            previous = cs
        else:
            cs = load_island(layer, anchor)
        skin = cs - geom.grow(cs, -0.80)
        # Closed internal voids can produce a separate inner ring of roads.
        # Only the exterior skin is guaranteed to connect to the loaded face.
        wall = min(skin.decompose(), key=lambda island: island.bounds()[0])
        loops = wall.to_polygons()
        origin = loops[0][0]
        a = np.concatenate([loop - origin for loop in loops])
        b = np.concatenate([np.roll(loop, -1, axis=0) - origin for loop in loops])
        cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
        area = cross.sum() / 2
        centroid = ((a + b) * cross[:, None]).sum(axis=0) / (6 * area)
        second = ((a.T * cross) @ a + (b.T * cross) @ b) / 12
        mixed = (a.T * cross) @ b / 24
        tensor = second + mixed + mixed.T - area * np.outer(centroid, centroid)
        curvature = np.linalg.solve(tensor, directions.T).T * force / modulus
        delta += (curvature * directions).sum(axis=1) * (height - z) ** 2 * (zb - za)
        # Use the lever arm at the lower boundary of the integration interval.
        peak = np.maximum(peak, np.abs((a - centroid) @ curvature.T).max(axis=0) * (height - za))
    return float(max(delta)), float(max(peak))


def inspect(rep, p, stl, files, read, alternate=None):
    h = pose_parts(p, stl, files, read)
    lay = assembly.layout(p, "right")
    r, o = shell.ball_cup_frame(p, lay)
    normal = r[:, 2]
    new = (
        "main_pcb",
        "ball_pcb",
        "sensor_chip",
        "battery",
        "case_pins",
        "card_pin",
        "weights",
        "wire",
        "sockets",
    )
    fixed = ("base", "foot", "plate", "switch_lower", "switch_pins", "switch_leg", "ball_cup", "ball")
    rows = []
    for a, b in combinations((*new, *fixed), 2):
        if a not in new and (a, b) not in (("base", "foot"), ("ball_cup", "ball")):
            continue
        v = abs((h[a] ^ h[b]).volume())
        rep.expect(v < 0.0005, f"{a} × {b} = {v:.5f} mm³")
        if a in ("main_pcb", "ball_pcb", "wire") and b in fixed + ("sockets", "weights"):
            rows.append([a, b, f"{v:.3f}", f"{h[a].min_gap(h[b], 150):.3f}"])
    for a, b in (("wire", "weights"), ("wire", "battery"), ("wire", "sensor_chip")):
        rows.append([a, b, "0.000", f"{h[a].min_gap(h[b], 150):.3f}"])
    alignment.boards(rep, p, lay, h, read(stl / files["right_main_pcb_mock"])[1])
    # Check every real, rotated pin position in the delivered mesh.
    deck, deck_origin = shell.frame(p, lay)
    for key in lay.keys:
        for x, y in [(0, 0), *parts.TERMINALS, parts.LEG]:
            uv = geom.rot_z(key.rot + f.key_turn(p, key)) @ np.array([-x, y, 0.0])
            q = deck_origin + deck @ np.array([key.u + uv[0], key.v + uv[1], f.main_datum(p) + 0.1])
            hits = h["main_pcb"].ray_cast(tuple(q), tuple(q - deck[:, 2] * (p.pcb_t + 0.2)))
            rep.expect(not hits, f"{key.name} の脚穴 {x}, {y} が基板を貫通")
    rep.add("## 仮基板と背面受け")
    rep.table(["部品", "相手", "重なり mm³", "最短距離 mm"], rows)
    # Check assembly order: lower case onto populated foot, pin, then insert
    # board and switch plate normal to the deck. Disconnect wiring before removal.
    upper = h["base"] + h["ball_cup"] + h["ball"]
    lower = geom.union_all(
        [h[k] for k in ("foot", "card_pin", "ball_pcb", "sensor_chip", "weights", "battery")]
    )
    plate_set = geom.union_all([h[k] for k in ("plate", "switch_lower", "switch_pins", "switch_leg")])
    pcb_set = h["main_pcb"] + h["sockets"]
    deck = shell.frame(p, lay)[0][:, 2]
    moves = [
        ("ケースを持ち上げる", upper, lower, [0, 0, 1], 75),
        ("プレートを外す", plate_set, upper + lower + pcb_set, deck, 30),
        ("メイン基板を外す", pcb_set, upper + lower, deck, 35),
        (
            "カードを上へ抜く",
            h["ball_pcb"] + h["sensor_chip"],
            h["foot"] + h["weights"] + h["battery"],
            [0, 0, 1],
            50,
        ),
        ("球をカップから出す", h["ball"], h["ball_cup"], r @ geom.rot_x(-parts.ENTRY_DEG)[:, 2], 63),
    ]
    pin_block = upper + lower + pcb_set + plate_set
    for i, (x, y, a) in enumerate(f.pin_sites(p, lay)):
        pin = f.pin_print(p, released=True).rotate((0, 0, a)).translate((x, y, p.foot_h + 2))
        moves.append((f"ケース固定ピン{i + 1}を抜く", pin, pin_block, geom.rot_z(a)[:, 1], 12))
    opt, _ = f.optical_frame(p)
    released = f.optical_world(p, f.sensor_pin_pose(p, f.pin_print(p, released=True)))
    pin_obstacles = geom.union_all(
        [h[k] for k in ("foot", "ball_pcb", "sensor_chip", "battery", "weights", "wire")]
    )
    pin_obstacles += upper + pcb_set + plate_set
    free = released.translate(tuple(opt[:, 1] * p.card_withdraw))
    moves.append(("光学ピンを背面へ抜く", released, pin_obstacles, opt[:, 1], p.card_withdraw))
    moves.append(("抜いた光学ピンを外側へ移す", free, pin_obstacles, opt[:, 0], p.card_side_step))
    swept = geom.Manifold.batch_hull([free, free.translate(tuple(opt[:, 0] * p.card_side_step))])
    rep.expect(abs((swept ^ pin_obstacles).volume()) < 0.0005, "光学ピンの横移動の連続掃引")
    for name, m, block, distance, travel in moves:
        steps = np.arange(0, travel + 0.01, 0.5)
        worst = max(abs((m.translate(tuple(np.asarray(distance) * t)) ^ block).volume()) for t in steps)
        rep.add(f"- {name}（0〜{travel} mm、0.5 mm刻み） {worst:.3f} mm³")
        rep.expect(worst < 0.0005, f"{name}の経路 {worst:.4f} mm³")
    rise = lambda m, t: m.translate((0, 0, t))
    shell_lift = first_hit(h["base"], h["case_pins"], rise, 1)
    pin_lift = first_hit(h["case_pins"], h["foot"], rise, 1)
    rep.add(
        f"- 銀ケースの浮きはピン下面まで {shell_lift:.3f} mm、ピン上面から黒ベースまで {pin_lift:.3f} mm。"
    )
    rep.expect(shell_lift + pin_lift < 0.15, "前後のピンを通した後の浮き")
    alignment.retention(rep, p, lay, h, upper, lower)
    alignment.accessories(rep, p, lay, h)

    local = lambda body: geom.move(body, r.T, -r.T @ o)
    pivot = np.array([0.0, -p.ball_win_hw, p.wall])

    def tilt(m, a):
        rot = geom.rot_x(a)
        return geom.move(m, rot, pivot - rot @ pivot)

    lean = first_hit(local(h["ball_cup"]), local(h["foot"]), tilt, 4)
    push = first_hit(h["ball_cup"], h["foot"], lambda m, t: m.translate(tuple(normal * t)))
    rep.add(f"- カップが上下の支柱に当たるまで {push:.3f} mm、窓の下端まわり {lean:.3f}°。")
    rep.expect(push < 0.17 and lean < 0.25, "カップの法線・傾きの保持限界")
    # Measure aperture and board datum on the delivered card via axial rays.
    opt, origin = f.optical_frame(p)
    for name, x, want in (
        ("レンズ", p.sensor_window[0] / 2 + 0.6, p.working_distance),
        ("基板", p.lens_wh[0] / 2 + 1, p.working_distance + p.lens_height),
    ):
        q = origin + opt @ np.array([x, 0, p.ball_z])
        hits = h["ball_pcb"].ray_cast(tuple(q), tuple(q + opt[:, 1] * 60))
        got = float(np.dot(np.array(hits[0].position) - q, opt[:, 1])) - p.ball_d / 2
        rep.add(f"- 球の背面接平面から{name}の面まで {got:.3f} mm。")
        rep.expect(abs(got - want) < 0.005, f"{name}の基準面 {got:.3f} mm")
    c = shell.ball_centre(p)
    card = h["ball_pcb"]
    # Four radial rays in the machined window recover its actual centre.
    q = c + opt[:, 1] * (p.ball_d / 2 + p.working_distance + 0.5)
    gates = []
    for axis in (opt[:, 0], opt[:, 2]):
        points = [
            np.array(card.ray_cast(tuple(q), tuple(q + sign * 10 * axis))[0].position) for sign in (-1, 1)
        ]
        gates.append(float(((points[0] + points[1]) / 2 - q) @ axis))
    axis_error = np.linalg.norm(gates)
    rep.add(f"- 開口の両側から求めた光軸と球中心のずれ {axis_error:.3f} mm。")
    rep.expect(axis_error < 0.01, "光学窓の偏心")
    # 15 N on a single cheek (load shared in most directions). Ignore infill.
    opt, org = f.optical_frame(p)
    local_foot = geom.move(h["foot"], opt.T, -opt.T @ org)
    nominal = geom.move(f.optical_stand(p), opt.T, -opt.T @ org)
    cheeks = []
    for cx, cy in f.stop_centres(p):
        design = load_island(nominal.slice(p.ball_z), (cx, cy))
        side = next(m for m in nominal.decompose() if (m.slice(p.ball_z) ^ design).area() > 1)
        # Intersect the delivered foot with the side's envelope. Exclude the
        # other posts and the floor; extra material cannot inflate stiffness.
        cheek = local_foot ^ side
        cheeks.append((cheek, (cx, cy)))
        separate = 0
        widths = []
        levels = np.arange(30.01, p.ball_z + p.rail_top, 0.10)
        for z in levels:
            island = load_island(cheek.slice(z), (cx, cy))
            # Above the negative rail's cropped rear lip only the front web remains.
            rear = (
                f.board_plane(p) - 0.60
                if cx < 0 and z > p.ball_z + 2.9
                else f.board_plane(p) + p.pcb_t + 0.15
            )
            separate += island.bounds()[3] < rear
            pin_z = f.sensor_pin_origin(p)[2]
            if cx > 0 and pin_z - 0.18 <= z <= pin_z + 4.86:
                # Span of the loaded side outside the PCB. Measure right across
                # the slot and through the pair of detent recesses.
                inner = p.sensor_wh[0] / 2 + p.card_gap
                outer = inner + p.optical_outer_wall + 0.1
                for y in np.arange(
                    f.board_plane(p) - 0.10, f.board_plane(p) + p.pcb_t + p.card_gap + 1.01, 0.08
                ):
                    spans = (island ^ geom.rect((inner + outer) / 2, y, outer - inner, 0.001)).decompose()
                    widths.append(max((s.bounds()[2] - s.bounds()[0] for s in spans), default=0))
        rep.add(
            f"- 光学リブ x={cx:+.2f} mm、30.0 mmから上端まで{len(levels)}断面中、後方の壁と分かれる断面 {separate}。"
        )
        if widths:
            rep.add(f"- ピン通路の高さで基板溝の外側に残る連続壁は最小 {min(widths):.3f} mm。")
            rep.expect(min(widths) >= 0.84, "ピン通路の外側に外周2本分の壁が連続")
        rep.expect(not separate, f"光学リブ x={cx:.2f} mm と後方の壁の連結、未接続 {separate} 断面")
    for label, posts, z, axis in (
        ("光学受け", cheeks, p.ball_z, opt.T @ normal),
        ("カップ上側", [(m, None) for m in f.cup_towers(p, lay).decompose()], 45.0, normal),
    ):
        for angle in (0, 31.3):
            axes = [geom.rot_z(a) @ axis for a in np.linspace(-angle, angle, 253)] if angle else [axis]
            estimates = [
                section_stiffness(post, z, axes, 15, p.compression_modulus, p.foot_h, anchor)
                for post, anchor in posts
            ]
            deflect = max(v[0] for v in estimates)
            # Bound between neighbouring directions using the maximum of a sinusoid.
            strain = max(v[1] for v in estimates) / np.cos(np.deg2rad(angle / 252))
            rep.add(
                f"- {label}。荷重点と連続する外周0.80 mm、水平偏角±{angle:g}°、片側15 N。"
                f"変位 {deflect:.3f} mm、最大曲げ応力 {strain * p.compression_modulus:.2f} MPa、ひずみ {100 * strain:.3f}%。"
            )
            rep.expect(
                deflect < 0.65 and strain <= 0.005,
                f"{label}の15 N曲げ {deflect:.3f} mm / {100 * strain:.3f}%",
            )
    if alternate:
        alt = read(alternate)[1].mirror((1, 0, 0)).translate((0, 0, -p.plate_t))
        alt = shell.to_world(p, lay, alt)
        for k in (*new, "base", "foot", "ball_cup", "ball", "switch_lower", "switch_pins", "switch_leg"):
            v = abs((alt ^ h[k]).volume())
            rep.add(f"- 14.0 mmプレート × {k} {v:.3f} mm³")
            rep.expect(v < 0.0005, f"14.0 mmプレート × {k} {v:.3f} mm³")
