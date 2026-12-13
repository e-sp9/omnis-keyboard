"""Clearance and restraint tests on installed meshes, with the foot removed for retention."""

from dataclasses import replace

import numpy as np

from . import fasteners as b, fixtures as f, geom as g, parts, shell

EPS = 0.0005


def local(body, frame):
    r, o = frame
    return g.move(body, r.T, -r.T @ o)


def dimensions(body):
    lo, hi = np.array(body.bounding_box()).reshape(2, 3)
    return hi - lo


def plate_lock(p, lay, h):
    frame = shell.frame(p, lay)
    unit = local(h["plate"] + h["main_pcb"] + h["sockets"], frame)
    case = local(h["base"], frame)
    axis = np.array([unit.bounding_box()[0], 0.0, p.top])
    rotation = g.rot_y(-0.70)
    positions = [unit.translate((0, 0, 1)), g.move(unit, rotation, axis - rotation @ axis)]
    # Only count loads on the returns of the high tongues, never distant rubbing.
    return [
        abs((m ^ case ^ g.box(74, 78, y - 3.0, y + 3.0, -14, -10)).volume())
        for y in p.hook_centres
        for m in positions
    ]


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


def battery_play(h):
    box = h["battery"]
    x0, y0, z0, x1, _, z1 = box.bounding_box()
    xmid = (x0 + x1) / 2
    # The upper slice excludes the lug.
    _, _, _, y1 = box.slice(z1 - 0.5).bounds()
    gaps = []
    for x, y, dx, dy in [(x0, 0, -1, 0), (x1, 0, 1, 0), (xmid - 6, y0, 0, -1), (xmid - 6, y1, 0, 1)]:
        hit = h["foot"].ray_cast((x, y, z0 + 1), (x + dx * 3, y + dy * 3, z0 + 1))
        if not hit:
            raise ValueError("電池の受け壁がありません")
        gaps.append(np.linalg.norm(np.array(hit[0].position[:2]) - [x, y]))
    a, c, d, e = gaps
    # Full sweep rather than corners only. The tape thickness is included in z0.
    return gaps, box.minkowski_sum(g.box(-a, c, -d, e, -0.0001, 0.0001))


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


def support_span(p, lay, h, jobs):
    # Only credit a pad with real contact against the PCB, or a measured screw hole.
    from .joint_checks import radial

    r, o = shell.frame(p, lay)
    seats = local(h["base"] ^ h["main_pcb"].translate(-0.04 * r[:, 2]), (r, o))
    sites = []
    for u, v in p.supports(lay.side):
        area = abs((seats ^ f.patch(u, v, 2.4, 2.4, -4.0, -3.7)).volume()) / 0.04
        if area > 2.0:
            sites.append((u, v))
    for j in jobs:
        if j.group == "主基板":
            q, radius = radial(j.local(h["main_pcb"]), j.grip - 0.8)
            if abs(2 * radius - p.m2_clear_d) < 0.01:
                sites.append((r.T @ (j.origin - o))[:2] + q)
    return len(sites), max(min(np.linalg.norm(np.array(q) - [k.u, k.v]) for q in sites) for k in lay.keys)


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
            (f"主基板 {idx + 1}", "main_pcb", g.move(f.sh_space(p, port, -p.seat_t - p.pcb_t), *frame))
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
        volume = f.sh_space(p, (p.sensor_port_x, (p.sensor_wh[1] - d) / 2, w, d, t, 0), t)
        spaces.append(("光学6極", "ball_pcb", f.optical_world(p, g.move(volume, *b.optical_mount(p)))))
    for lift in (0, 12):
        obstacles = service_parts(h, jobs, lift)
        located = [(label, mate, at_height(mate, solid, lift)) for label, mate, solid in spaces]
        for label, mate, solid in located:
            other = {k: m for k, m in obstacles.items() if k != mate}
            other.update({k: q for k, _, q in located if k != label})
            gap, nearest = min((solid.min_gap(part, 12), k) for k, part in other.items())
            rep.expect(gap >= 0.60 - 1.0e-5, f"{label} の抜き差し {lift} mm {nearest} {gap:.3f}")
            rep.add(
                f"- 開き {lift} mm、{label} の抜き差しで最も近い部品は {nearest}。距離は {gap:.3f} mm。"
            )


def at_height(name, part, lift):
    # The silver case rises as a unit. The battery and optical board stay on the foot.
    if name in {"foot", "weights", "battery", "rear_pcb", "ball_pcb", "sensor_chip"}:
        return part
    return part.translate((0, 0, lift))


def service_parts(h, jobs, lift):
    obstacles = {
        name: at_height(name, m, lift) for name, m in h.items() if name not in ("wire", "rear_wire")
    }
    obstacles["ネジ"] = g.union_all(
        at_height(j.host, j.screw(), lift) for j in jobs if not lift or j.group != "底面"
    )
    return obstacles


def harness_checks(rep, p, lay, h, jobs):
    from . import harness
    from .left_checks import wire_metrics

    for lift in (0, 12):
        obstacles = service_parts(h, jobs, lift)
        if lay.side == "left":
            obstacles["操作部の線束"] = at_height("wire", h["wire"], lift)
        else:
            pos = "rear" if lift else 0
            lengths, radii = wire_metrics(harness.path(p, lay, 0, pos))
            wire = harness.tube(p, lay, 0, pos)
            common, name = max((abs((wire ^ shape).volume()), k) for k, shape in obstacles.items())
            rep.expect(
                abs(sum(lengths) - 74.45) < 0.04 and min(radii) >= 5 and common < EPS,
                f"光学基板の線束 {lift} mm {name} {common:.4f}",
            )
            obstacles["操作部の線束"] = wire
        for idx, length in ((1, 57 if lay.side == "left" else 60), (2, 80)):
            points = harness.path(p, lay, idx, lift)
            wire = harness.tube(p, lay, idx, lift)
            segments, radii = wire_metrics(points)
            qty = (7, 4)[idx - 1]
            worst, name = max((abs((wire ^ shape).volume()), k) for k, shape in obstacles.items())
            ins = wire.min_gap(h["weights"], 12.0)
            rep.expect(
                abs(sum(segments) - length) < 0.04 and min(radii) >= 1.5 and ins >= 2.0 and worst < EPS,
                f"背面{qty}極 線束 {lift} mm {name} {worst:.5f}",
            )
            rep.add(
                f"- 背面{qty}極、開き {lift} mm。線束 {sum(segments):.3f} mm、最小曲げ半径"
                f" {min(radii):.3f} mm、ウエイトまで {ins:.3f} mm、最大干渉 {worst:.3f} mm³。"
            )
            obstacles[f"背面{qty}極"] = wire


def rear_checks(rep, p, lay, h):
    rear = b.rear_frame(p, lay)
    case, board = (local(h[k], rear) for k in ("base", "rear_pcb"))
    tongue = board ^ g.box(-6, 6, -10, 1, 1.601, 8)
    height = (tongue.bounding_box()[2] + tongue.bounding_box()[5]) / 2 + rear[1][2]
    rep.expect(abs(height - 11.1) < 0.01, "USB-C の中心高さ")
    tip = (board ^ g.box(10, 18, 0.01, 6, 1.7, 5)).bounding_box()[4]
    outer = case.ray_cast([0, 8, -1.6], [0, 0, -1.6])
    recess = outer[0].position[1] - tip if outer else np.inf
    plug = g.box(-6.5, 6.5, 0, 16, -0.2, 6.8)
    finger = g.box(p.switch_x - 5, p.switch_x + 5, 2.0, 9.0, 0.7, 5.2)
    stroke = g.box(p.switch_x - 3, p.switch_x + 3, 0, 8, 2.0, 3.7)
    rep.expect(
        0 <= recess <= 0.5
        and max((shape ^ case).volume() for shape in (plug, finger, stroke)) < EPS
        and plug.min_gap(finger, 10) > 1.2,
        "USBプラグとスイッチの同時操作",
    )
    wall = []
    for y in np.arange(0.61, 2.41, 0.02):
        hits = case.ray_cast([0, y, 3.0], [p.switch_x, y, 3.0])
        if len(hits) >= 2:
            wall.append(hits[1].position[0] - hits[0].position[0])
    gap = closing_case(h["base"], h["rear_pcb"])
    rep.expect(wall and min(wall) >= 1.2 and gap >= 0.50 - 1e-5, "背面の開口間と閉じ経路")
    rep.add(
        f"- USB-C 中心 {height:.3f} mm。つまみの引っ込み {recess:.3f} mm、"
        f"開口間 {min(wall, default=0):.3f} mm、閉じ経路 {gap:.3f} mm。"
    )


def inspect(rep, p, lay, h, jobs):
    from .joint_checks import isolation

    counts, distance = support_span(p, lay, h, jobs)
    rep.expect(
        counts == len(p.supports(lay.side)) + len(p.plate_screws) and distance <= 26, "最寄りの基板支持点"
    )
    locks = plate_lock(p, lay, h)
    rep.expect(min(locks) > 0.01, "プレート高い側の浮き止め")
    rep.add(
        f"- 支持点 {counts} か所、キー中心から最寄りの支持まで最大 {distance:.3f} mm。"
        f"高い側の爪は並進と回転で最小 {min(locks):.3f} mm³ 当たる。"
    )
    edge = wall_clearance(p, lay, h)
    rep.expect(edge >= 0.40 - 1e-5, f"主基板外縁から銀ケース {edge:.3f}")
    left = lay.side == "left"
    frame = shell.frame(p, lay)
    socket = g.union_all(f.rev_c_socket(p, left))
    gaps = [
        (g.move(f.on_board_key(p, k, socket, left), *frame).min_gap(h["base"], 40), k.name)
        for k in lay.keys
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
    play, envelope = battery_play(h)
    box = h["battery"]
    lo, hi = np.array(box.bounding_box()).reshape(2, 3)
    y = box.slice(hi[2] - 0.5).bounds()[3]
    lug = box ^ g.box(-200, 200, y + 0.001, hi[1] + 0.1, 0, 25)
    rep.expect(
        np.allclose([hi[0] - lo[0], y - lo[1], hi[2] - lo[2]], (17, 57, 14), atol=0.002)
        and np.allclose(dimensions(lug), (8, 6, 1.6), atol=0.002),
        "電池ボックスとラグの寸法",
    )
    d = battery_distances(h, jobs, envelope)
    rep.expect(min(play) >= 0.3499 and max(play) <= 0.4001 and clear_battery(d), f"電池の最大変位 {d}")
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
    rear_checks(rep, p, lay, h)
    if not left:
        opt = local(h["ball_pcb"], f.optical_frame(p))
        y = f.board_plane(p)
        flange = opt ^ g.box(-7, 7, y - 6, y - 0.01, p.ball_z - 5, p.ball_z + 4.2)
        working = flange.bounding_box()[1] - p.ball_d / 2
        rep.expect(
            np.allclose(dimensions(flange)[[0, 2]], (12.9, 8.25), atol=0.002)
            and abs(working - 2.4) < 0.005,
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
    missing = h | {"plate": h["plate"] - shell.to_world(p, lay, g.box(73, 80, -40, 40, -17, -10))}
    detects("プレートの爪を除く", max(plate_lock(p, lay, missing)) < EPS)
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
    shifted = h["rear_pcb"].translate((0, 0.3, 0))
    detects("背面基板の閉じすき間不足", closing_case(h["base"], shifted) < 0.5)
