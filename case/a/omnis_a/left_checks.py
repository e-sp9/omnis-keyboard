"""Measurements on the physical left STL parts, transformed back from their print orientation."""

from itertools import combinations

import numpy as np
from manifold3d import CrossSection, Manifold

from . import alignment as al, analysis, assembly, fixture_checks as fc, fixtures as f
from . import geom, left_corner as c, parts, shell


def pose(p, stl, files, read):
    lay = assembly.layout(p, "left")
    h = assembly.half(p, "left")
    r, o = shell.ball_cup_frame(p, lay)

    def solid(name):
        return read(stl / files[name])[1]

    def corner(m):
        return geom.move(m, r, o)

    h.update(
        plate=shell.to_world(p, lay, solid("left_plate").translate((0, 0, p.bottom))),
        base=solid("left_base").translate((0, 0, p.foot_h)),
        foot=solid("left_foot"),
        main_pcb=f.main_world(p, lay, solid("left_main_pcb_mock")),
        corner_module=corner(solid("left_corner_module")),
        corner_pcb=corner(
            solid("left_corner_pcb_mock").translate((0, 0, p.corner_datum))
        ),
        encoder=corner(geom.move(solid("left_encoder_mock"), *c.encoder_transform(p))),
        wheel=corner(geom.move(solid("left_wheel"), *c.dial_frame(p))),
        saddle=corner(c.saddle_print(p, solid("left_encoder_retainer"))),
    )
    pin = solid("right_lock_pin")
    h["corner_pin"] = corner(c.pin_pose(p, pin))
    h["saddle_pins"] = corner(
        geom.union_all(c.mount_pin(p, sign, pin) for sign in (-1, 1))
    )
    h["lock_pins"] = geom.union_all(
        pin.rotate((0, 0, a)).translate((x, y, p.foot_h + 2))
        for x, y, a in f.pin_sites(p, lay)
    )
    x, y = p.aa_xy
    dia, length = p.aa_size
    h["battery"] = (
        solid("right_aa_mock")
        .rotate((90, 0, 0))
        .translate((x, y + length / 2, p.aa_floor + dia / 2))
    )
    for i, name in enumerate(("switch_pins", "switch_leg")):
        legs = parts.legs(p)[i]
        h[name] = shell.to_world(
            p, lay, geom.union_all(f.on_board_key(p, k, legs, True) for k in lay.keys)
        )
    h["weights"] = fc.stack_solid(p, "left")
    h["wire"] = f.wire_envelope(p, lay)
    return h


def pcb(rep, p, board, sockets, keys, mirrored, angle):
    loops = board.slice(p.pcb_t / 2).to_polygons()
    outer = [q for q in loops if al.signed_area(q) > 0]
    holes = [q for q in loops if al.signed_area(q) < 0]
    rep.expect(len(outer) == 1 and len(holes) == 4 * len(keys), "左基板の外周・穴数")
    centres = np.array([(q.max(axis=0) + q.min(axis=0)) / 2 for q in holes])
    # KiSwitch 75de7140, SW_Kailh_Choc_V2_1.00u. KiCad +Y points down on screen.
    # Convert to key-side +Y up. The drill diameters below include gauge clearance.
    reference = [
        (0, 0, p.pcb_post_d),
        (0, 5.9, p.pcb_pin_d),
        (5, 3.8, p.pcb_pin_d),
        (-5, -5.15, p.pcb_leg_d),
    ]
    error = 0
    webs = []
    assigned = set()
    for k in keys:
        rot = geom.rot_z(k.rot + angle(k))[:2, :2]
        for x, y, dia in reference:
            q = [k.u, k.v] + rot @ [mirrored * x, y]
            i = np.argmin(np.linalg.norm(centres - q, axis=1))
            assigned.add(i)
            err = np.linalg.norm(q - centres[i])
            radius = np.linalg.norm(holes[i] - q, axis=1).max()
            error = max(error, err, abs(radius - dia / 2))
            webs.append(min(al.edges(q, outer[0])) - dia / 2)
    radii = [
        max(np.linalg.norm(loop - centre, axis=1))
        for loop, centre in zip(holes, centres)
    ]
    for i, j in combinations(range(len(holes)), 2):
        webs.append(np.linalg.norm(centres[i] - centres[j]) - radii[i] - radii[j])
    outline = CrossSection(outer)
    area = (sockets - outline).area()
    lo, hi = 0, 3
    for _ in range(20):
        mid = (lo + hi) / 2
        if (geom.grow(sockets, mid, True) - outline).area() > 1e-7:
            hi = mid
        else:
            lo = mid
    rep.add(
        f"- 左{len(keys)}キー・{len(holes)}穴。KiCadとの最大誤差 {error:.5f} mm、穴縁 {min(webs):.3f} mm、ソケットの外形余白 {lo:.3f} mm、はみ出し {area:.3f} mm²。"
    )
    rep.expect(
        len(assigned) == 4 * len(keys)
        and error < 0.000005
        and min(webs) >= 0.85
        and area < 1e-7
        and lo >= 0.40,
        f"左{len(keys)}キーの穴とソケットの余白",
    )


def corner_caps(rep, p, stl, files, read):
    """The corner keys use the existing printed caps unchanged: keycap_space.stl and keycap_voice.stl."""
    for k in c.keys(p):
        name = "keycap_voice" if k.kind == "voice" else "keycap_space"
        z0, z1 = parts.cap_heights(p, k)
        printed = read(stl / files[name])[1].translate((0, 0, -z1)).rotate((180, 0, 0))
        model = parts.keycap(p, k)
        diff = abs((printed - model).volume()) + abs((model - printed).volume())
        # The stem slot is a cross, so a cap fits a switch body turned by any multiple of 90°.
        stem = Manifold.cylinder(p.stem_depth + 1, p.stem_post / 2 + 0.5, p.stem_post / 2 + 0.5, 64).translate(
            (0, 0, p.sw_stem - p.stem_depth - 0.5)
        )
        slot = printed ^ stem
        turned = slot.rotate((0, 0, c.switch_turn(k)))
        mismatch = abs((slot - turned).volume()) + abs((turned - slot).volume())
        rep.expect(diff < 0.001 and mismatch < 0.001, f"{k.name}のキャップが{name}.stlのまま載る")
        rep.add(
            f"- {k.name}：{name}.stl（{k.cap_w:.2f} × {k.cap_d:.2f} mm）を印刷向きから戻した形と組立の形の差 {diff:.4f} mm³。"
            f"スイッチ本体の向きはキャップに対して {c.switch_turn(k):+.0f}°、ファセットに対して {(k.rot + c.switch_turn(k)) % 360:+.0f}°で、"
            f"この回しに対する十字穴の差 {mismatch:.4f} mm³。"
            f"キャップの下端と天面はベゼル面から {z0:.2f}／{z1:.2f} mm。"
        )


def wire_metrics(path):
    ds = np.diff(path, axis=0)
    lengths = np.linalg.norm(ds, axis=1)
    # Circumradius of each consecutive three-point section of the centreline.
    doubled_area = np.linalg.norm(np.cross(ds[:-1], ds[1:]), axis=1)
    radii = lengths[:-1] * lengths[1:] * np.linalg.norm(ds[1:] + ds[:-1], axis=1)
    return lengths, radii / (2 * np.maximum(1e-14, doubled_area))


def inspect(rep, p, stl, files, read):
    h = pose(p, stl, files, read)
    lay = assembly.layout(p, "left")
    r, o = shell.ball_cup_frame(p, lay)
    deck, org = shell.frame(p, lay)
    local = lambda m: geom.move(m, r.T, -r.T @ o)
    on_deck = lambda m: geom.move(m, deck.T, -deck.T @ org)
    union = lambda names: geom.union_all(h[k] for k in names)
    rep.add("## 左手のコーナーと仮基板")
    main = on_deck(h["main_pcb"]).mirror((0, 0, 1)).translate((0, 0, f.main_datum(p)))
    al.rev_c_clearance(rep, p, lay, main)
    pcb(
        rep,
        p,
        main,
        on_deck(h["sockets"]).project(),
        lay.keys,
        1,
        lambda k: f.key_turn(p, k, True),
    )
    pcb(
        rep,
        p,
        local(h["corner_pcb"]).translate((0, 0, -p.corner_datum)),
        local(h["corner_sockets"]).project(),
        c.keys(p),
        -1,
        c.switch_turn,
    )
    # Separate threaded switch stems, which are intentionally seated in the keycap.
    obstacles = (
        "base",
        "foot",
        "plate",
        "switch_lower",
        "switch_pins",
        "switch_leg",
        "caps",
        "click_caps",
        "voice_cap",
        "corner_switch",
        "corner_legs",
        "corner_pin",
        "lock_pins",
        "wheel",
        "encoder",
        "encoder_leads",
        "saddle",
        "saddle_pins",
        "main_pcb",
        "sockets",
        "corner_module",
        "corner_pcb",
        "corner_sockets",
        "wire",
        "battery",
        "weights",
    )
    worst = 0
    for a, b in combinations(obstacles, 2):
        if {a, b} <= {"corner_switch", "corner_legs"} or {a, b} <= {
            "switch_lower",
            "switch_leg",
            "switch_pins",
        }:
            continue  # individual solids of the same purchased switch
        v = abs((h[a] ^ h[b]).volume())
        worst = max(worst, v)
        rep.expect(v < 0.0005, f"左 {a} × {b} {v:.5f} mm³")
    rep.add(f"- 組み付けた全組合せの最大干渉 {worst:.3f} mm³。")
    corner_caps(rep, p, stl, files, read)
    module = local(h["corner_module"])
    room = local(h["base"])
    encoder_loads(
        rep,
        p,
        r,
        {
            k: local(h[k])
            for k in ("corner_module", "corner_pcb", "encoder", "saddle", "saddle_pins")
        },
    )
    from . import left_sections

    left_sections.inspect(rep, read(stl / files["left_corner_module"])[1], p, True)
    left_sections.inspect(rep, read(stl / files["left_encoder_retainer"])[1], p, False)
    rep.expect(abs(module.bounding_box()[2]) < 0.0001, "ベゼル段差0.00 mm")
    # Visible face; measure both the outside web and the web to the moving snap slit.
    face = module.slice(p.clip_t / 2)
    face_webs = []
    kks = c.keys(p)
    cap_shapes = []
    for k in kks:
        contours = face.to_polygons()
        centre = np.array([k.u, k.v])
        index = min(
            range(len(contours)),
            key=lambda i: np.linalg.norm(
                (contours[i].min(axis=0) + contours[i].max(axis=0)) / 2 - centre
            ),
        )
        hole = contours[index]
        rep.expect(
            np.allclose(np.ptp(hole, axis=0), [p.hole, p.hole], atol=0.001),
            "コーナーの実スイッチ穴",
        )
        web = min(
            min(min(al.edges(q, other)) for q in hole)
            for i, other in enumerate(contours)
            if i != index
        )
        web = min(
            web,
            min(
                min(min(al.edges(q, hole)) for q in other)
                for i, other in enumerate(contours)
                if i != index
            ),
        )
        rep.expect(web >= 0.85, f"{k.name}の枠・段間橋・爪スリットまで {web:.3f} mm")
        face_webs.append(web)
        # Clip thickness on an actual planar column outside the switch hole.
        q = np.array([k.u + p.hole / 2 + 0.4, k.v, -1.0])
        hits = module.ray_cast(q, q + [0, 0, 3])
        t = hits[1].position[2] - hits[0].position[2] if len(hits) >= 2 else 0
        rep.expect(abs(t - p.clip_t) < 0.002 and p.sw_clip > t, "スイッチ爪の掛かり")
        cap_shapes.append(
            parts.keycap(p, k)
            .rotate((0, 180, k.rot))
            .translate((k.u, k.v, p.travel_max + p.sw_stem_tol))
        )
    rep.add(
        f"- スイッチ穴と隣の穴・爪スリット・外周との最短肉厚 {min(face_webs):.3f} mm。"
    )
    sw, _ = parts.switch(p, p.sw_height_tol)
    real_sw = geom.union_all(
        (sw - parts.stem(p).translate((0, 0, -3)))
        .rotate((0, 180, k.rot + c.switch_turn(k)))
        .translate((k.u, k.v, 0))
        for k in kks
    )
    caps = geom.union_all(cap_shapes)
    obstacle = real_sw + module + room + local(h["wheel"])
    spare = fc.first_hit(caps, obstacle, lambda m, t: m.translate((0, 0, t)), 2)
    min_caps = min(a.min_gap(b, 3) for a, b in combinations(cap_shapes, 2))
    rep.expect(
        spare >= p.cap_margin - 0.0001
        and min_caps >= p.cap_margin
        and abs((caps ^ obstacle).volume()) < 0.0005,
        f"押し切り余裕 {spare:.4f} mm、キャップ間 {min_caps:.4f} mm",
    )
    rep.add(
        f"- クリックの縦ピッチ {abs(np.subtract(*[k.v for k in c.clicks(p)])):.2f} mm、隣のキャップまで {min_caps:.3f} mm。公差端での押し切り余裕 {spare:.3f} mm。"
    )
    wheel_r, wheel_o = c.dial_frame(p)
    axis = r @ wheel_r[:, 2]
    cylinder = Manifold.cylinder(p.dial_t, p.dial_d / 2, p.dial_d / 2, 192)
    bore = Manifold.cylinder(
        p.dial_t + 2,
        p.dial_axle_d / 2 + p.dial_radial_gap,
        p.dial_axle_d / 2 + p.dial_radial_gap,
        64,
    )
    swept = geom.move(
        geom.move(cylinder - bore.translate((0, 0, -1)), wheel_r, wheel_o), r, o
    )
    rep.expect(
        np.allclose(axis, [0, 0, 1])
        and abs(
            (swept ^ union(("encoder", "corner_module", "base", "voice_cap"))).volume()
        )
        < 0.0005,
        "縦軸でのダイヤル全回転",
    )
    opening = swept.min_gap(union(("corner_module", "base", "voice_cap")), 3)
    residual = opening - p.dial_radial_gap - np.sqrt(2) * p.card_gap
    rep.add(
        f"- 円盤の回転包絡と開口の最短距離 {opening:.3f} mm。軸穴の片寄りとポケットの対角ずれを引いた残り {residual:.3f} mm。"
    )
    rep.expect(residual >= 0.22, "ダイヤルの最悪偏心時の回転すき間")
    lead, _ = c.encoder_leads(p)
    lead_gap, side_gap = lead_notch_gaps(h, r[:, 0])
    rep.expect(lead_gap >= 0.30, "短いリードと押さえ切欠きのすき間")
    rep.expect(side_gap >= 0.24, "横遊び端でリードが押さえに触れない")
    rep.add(f"- リードと押さえ切欠きの最短距離は設計位置で {lead_gap:.3f} mm、横遊び端で {side_gap:.3f} mm。")
    lead_length = np.linalg.norm(np.diff(lead, axis=0), axis=1).sum()
    for name, endpoint in (("encoder", lead[0]), ("corner_pcb", lead[-1])):
        target = geom.move(h[name], r.T, -r.T @ o)
        rep.expect(
            target.min_gap(Manifold.sphere(0.01).translate(endpoint), 1) < 0.001,
            f"エンコーダー短線の端が{name}に届く",
        )
    _, lead_radii = wire_metrics(lead)
    lead_radius = min(lead_radii)
    rep.expect(lead_radius >= 5, "エンコーダー短線の曲げ半径")
    rep.add(
        f"- エンコーダー小基板からコーナー基板までのリード線 {lead_length:.3f} mm、最小曲げ半径 {lead_radius:.3f} mm。"
    )
    aa_w = union(("base", "foot", "main_pcb", "sockets", "weights"))
    for dy in (-p.aa_contacts[0], p.aa_contacts[1]):
        rep.expect(
            abs(
                (
                    Manifold.batch_hull(
                        [h["battery"], h["battery"].translate((0, dy, 0))]
                    )
                    ^ aa_w
                ).volume()
            )
            < 0.0005,
            "単三両端の接点域",
        )
    board = union(("main_pcb", "sockets"))
    virtual = board.translate(deck[:, 2] * (-2.2 - f.main_datum(p)))
    # Relieve only the board footprint on the underside of the original 3.2 mm plate.
    board_outline = CrossSection(
        [
            loop
            for loop in main.slice(p.pcb_t / 2).to_polygons()
            if al.signed_area(loop) > 0
        ]
    )
    relief = geom.prism(
        geom.grow(board_outline, p.pcb_plate_gap, True), -10, -2.2 + p.pcb_plate_gap
    )
    plate = h["plate"] - geom.move(relief, deck, org)
    fixed_parts = union(
        tuple(n for n in obstacles if n not in ("plate", "main_pcb", "sockets", "wire"))
    )
    v = abs((virtual ^ (fixed_parts + plate)).volume())
    rep.expect(v < 0.0005, f"標準基板高さの左メイン干渉 {v:.4f} mm³")
    seats = f.board_seats(p, lay).decompose()
    rep.expect(
        max(s.min_gap(h["main_pcb"], 5) for s in seats) < 0.03, "左メイン基板の3点着座"
    )
    rep.add(
        f"- 標準高さへの移動量 {(-2.2 - f.main_datum(p)):.2f} mm、左メインの仮想干渉 {v:.3f} mm³。"
    )
    fixed = union(
        (
            "base",
            "foot",
            "weights",
            "encoder",
            "corner_module",
            "corner_pcb",
            "corner_sockets",
            "corner_pin",
            "battery",
            "saddle",
            "saddle_pins",
            "encoder_leads",
            "wheel",
        )
    )
    for lift, *_ in p.left_wire_service:
        path = f.wire_path(p, lay, lift)
        lengths, radii = wire_metrics(path)
        cable = f.wire_envelope(p, lay, path)
        gap = cable.min_gap(h["weights"], 20)
        wire_lead_gap = cable.min_gap(h["encoder_leads"], 20)
        rep.expect(wire_lead_gap >= 5.0, "線束とエンコーダーリードの離隔")
        rep.expect(gap >= 2, f"線束とウエイトの距離 {gap:.3f} mm")
        v = abs(
            (
                cable ^ (fixed + (board + h["plate"]).translate(deck[:, 2] * lift))
            ).volume()
        )
        rep.add(
            f"- 配線：持ち上げ {lift} mm、実長 {sum(lengths):.3f} mm、曲げ半径 {min(radii):.3f} mm、ウエイトまで {gap:.3f} mm、リードまで {wire_lead_gap:.3f} mm、干渉 {v:.3f} mm³。"
        )
        rep.expect(
            abs(sum(lengths) - 78) < 0.04 and min(radii) >= 5 and v < 0.0005,
            f"左配線 {lift} mm",
        )
    al.guide_strength(rep, p, lay, h)
    mechanics(rep, p, lay, h, stl, files, read)


def lead_notch_gaps(h, lateral_axis):
    """Displace the flexible lead with the encoder to either end of its lateral play."""
    lead, retainer = h["encoder_leads"], h["saddle"]
    gaps = []
    for sign in (-1, 1):
        axis = sign * lateral_axis
        move = lambda solid, t: solid.translate(t * axis)
        travel = fc.first_hit(h["encoder"], h["corner_module"], move, 1)
        gaps.append(move(lead, travel).min_gap(retainer, 2))
    return lead.min_gap(retainer, 2), min(gaps)


def encoder_loads(rep, p, rot, local):
    """Series clearances and conservative beam bounds for the load path in the delivered meshes."""
    enc, saddle, pins = (local[k] for k in ("encoder", "saddle", "saddle_pins"))
    module, board = local["corner_module"], local["corner_pcb"]
    force, E = 15.0, p.compression_modulus
    skin = 0.8
    # Crossbar spans the pin centres. Only its two outer roads are credited, including at the lead notch.
    x0, y0 = c.rig(p)
    b, h = p.encoder_bridge_top + 2.55, 4.7
    gauge = geom.box(x0 - 9.0, x0 + 9.0, y0 - 2.65, y0 - 2.65 + b, 15.15, 15.15 + h)
    rep.expect(
        abs((gauge - saddle).volume()) < 0.001, "押さえの横梁が配線切欠きでも連続する"
    )
    inertia = min(
        (b * h**3 - (b - 2 * skin) * (h - 2 * skin) ** 3) / 12,
        (h * b**3 - (h - 2 * skin) * (b - 2 * skin) ** 3) / 12,
    )
    span = c.pin_span(p)
    bar_stress = force * span / 4 * max(b, h) / 2 / inertia
    bar_delta = force * span**3 / (48 * E * inertia)
    # Each ear bears on the central rigid pin spine. Both cheeks support it in double shear.
    # The rim load may sit half a dial off the axis, towards the nearer pin.
    reaction = force * (max(p.encoder_mount_x) + p.dial_d / 2) / span
    web, height = 2 * (2.5 - p.pin_flex_t - p.pin_split_width) - 0.02, 3.96
    xl, yl = c.mount(p, -1)
    pin = min(pins.decompose(), key=lambda m: m.bounding_box()[0]).translate(
        (-xl, -yl, -p.encoder_pin_z)
    )
    core = geom.box(-web / 2, web / 2, -6.8, -1.1, 0.01, 0.01 + height)
    rep.expect(abs((core - pin).volume()) < 0.001, "共通ピンの中央に連続する有効断面")
    pin_span = 3.70 + 2 * p.card_gap + 2 * skin
    pin_i = web * height**3 / 12
    pin_stress = reaction * pin_span / 4 * height / 2 / pin_i
    pin_delta = reaction * pin_span**3 / (48 * E * pin_i)
    # The minor pin bearing is 1.71 mm deep, with two 45-degree sides above the bore.
    cheek = 2.05 - p.card_gap - 0.22
    roof_stress = reaction / (2 * skin * cheek * np.sin(np.pi / 4))
    # The mock shaft is hollow in the bound; the downward face load seats on the wider collar.
    rad = p.dial_axle_d / 2
    shaft_w = np.pi * (rad**4 - (rad - skin) ** 4) / (4 * rad)
    bend = force * p.dial_t / 2 / shaft_w
    torsion = force * p.dial_d / 2 / (2 * shaft_w)
    shaft_stress = np.hypot(bend, np.sqrt(3) * torsion)
    rep.add(
        f"- 15 Nで回転を止めた仮軸 {shaft_stress:.2f} MPa、押さえ横梁 {bar_stress:.2f} MPa、二面支持の押さえピン {pin_stress:.2f} MPa、45°受け壁 {roof_stress:.2f} MPa。横梁・ピンの弾性変位は {bar_delta + pin_delta:.3f} mm。"
    )
    # A 4 mm thumb contact on the rim, with the two skins of the disk carrying bending.
    strip = 4.0
    disk_i = (
        strip * p.dial_t**3 - (strip - 2 * skin) * (p.dial_t - 2 * skin) ** 3
    ) / 12
    reach = p.dial_d / 2 - 4.8
    disk_stress = force * reach * p.dial_t / (2 * disk_i)
    disk_delta = force * reach**3 / (3 * E * disk_i)
    shaft_lever = p.dial_t / 2
    shaft_delta = force * shaft_lever**3 / (3 * E * shaft_w * rad)
    # For a deliberately blocked dial also include rim travel due to shaft torsion (Poisson ratio 0.35).
    twist = force * (p.dial_d / 2) ** 2 * shaft_lever / (2 * shaft_w * rad * (E / 2.7))
    rep.add(
        f"- 外周の接触幅4 mm、PLAのポアソン比0.35で、円盤の曲げ {disk_stress:.2f} MPa。仮軸を固定したときのねじれによる外周移動 {twist:.3f} mm。"
    )
    detent_widths = []
    for sign, x, yp in c.mounts(p):
        for height in np.arange(p.encoder_pin_z + 0.1, p.encoder_pin_z + 2.31, p.layer):
            section = module.slice(height)
            for y in (
                np.arange(-0.5, 0.51, 0.05) + yp - p.pin_bump_station
            ):
                cheeks = section ^ geom.rect(x, y, 8.1, 0.01)
                detent_widths.extend(
                    a.bounds()[2] - a.bounds()[0] for a in cheeks.decompose()
                )
    rep.expect(min(detent_widths) >= 0.80, "押さえピンの突起受けの内壁0.80 mm以上")
    rep.add(f"- 押さえピンの突起受けは、内外の最小壁厚 {min(detent_widths):.3f} mm。")
    fixed = module + pins
    rep.add(
        "- 前版のレビューでは、突起縁の奥／水平奥を0.439／0.476 mm、突起と背骨の差を一律0.064 mmとした背骨基準を0.503／0.540 mmと見積もった。以下は現物形状の方向別の計算値。"
    )
    horizontal_in = rot.T @ geom.unit(np.r_[rot[:2, 2], 0.0])
    for label, direction in (
        ("奥", np.array([0, 0, 1.0])),
        ("水平奥", horizontal_in),
        ("下", rot.T @ [0, 0, -1]),
        ("接線正", np.array([1.0, 0, 0])),
        ("接線負", np.array([-1.0, 0, 0])),
    ):
        motion = lambda m, t: m.translate(t * direction)
        eplay = fc.first_hit(enc, saddle, motion)
        splay = fc.first_hit(saddle, fixed, motion)
        pplay = fc.first_hit(pins, module, motion, 0.5)
        direct = fc.first_hit(saddle, module, motion, 1)
        play = min(
            fc.first_hit(enc, module, motion, 1), eplay + min(direct, splay + pplay)
        )
        if label in ("奥", "水平奥"):
            spines = geom.union_all(
                c.mount_pin(p, sign, f.pin_print(p, released=True)) for sign in (-1, 1)
            )
            spine_play = fc.first_hit(spines, module, motion, 1)
            effective = min(
                fc.first_hit(enc, module, motion, 1),
                eplay + min(direct, splay + spine_play),
            )
            rep.add(
                f"- 押さえの{label}方向の遊びは、ばね腕突起の縁で {play:.3f} mm、ピン背骨で {effective:.3f} mm。"
            )
            rep.expect(play <= effective <= 0.55, "突起縁と背骨での奥行き遊び")
        board_play = fc.first_hit(enc, board, motion, 2)
        bearing = abs((motion(enc, eplay + 0.03) ^ saddle).volume()) / 0.03
        stress = max(
            disk_stress,
            shaft_stress,
            bar_stress,
            pin_stress,
            roof_stress,
            force / max(bearing, 1e-6),
        )
        delta = bar_delta + pin_delta + shaft_delta + disk_delta
        if label.startswith("接線"):
            delta += twist
        if label in ("下", "接線正", "接線負"):
            contact = motion(saddle, splay + 0.03) ^ module
            rep.expect(contact.volume() > 0.01, "側面の受けが小基板押さえに接触")
            z = analysis.centroid(contact)[0][2]
            load = reaction if label == "下" else force
            # Both posts, each with its own pin height; the worse one governs.
            posts = []
            for _, x, y in c.mounts(p):
                post = module ^ geom.box(
                    x - 4, x + 4, y - 11.2, y - 5.75 - p.card_gap, 1, 26
                )
                posts.append(fc.section_stiffness(
                    post,
                    z,
                    [[0, 1, 0], [1, 0, 0]],
                    load,
                    E,
                    1.1,
                    geom.rect(x, y - 8, 6, 4),
                    True,
                ))
            disp, strain = max(d for d, _ in posts), max(s for _, s in posts)
            delta += disp
            stress = max(stress, E * strain)
        if label == "下":
            seated = board_play - play
            small_load = seated - delta * 3 / force
            loaded = seated - delta
            rep.expect(loaded >= 0.25, f"真下15 Nでコーナー基板まで {loaded:.4f} mm")
            rep.add(f"- 小基板とコーナー基板の真下距離は設計位置 {board_play:.3f} mm、遊び消費後 {seated:.3f} mm、真下3 Nで {small_load:.3f} mm、15 Nで {loaded:.3f} mm。")
            # Superpose the measured angular end stops about the encoder centre
            # on the seated translation. Each angular extreme is tested separately.
            centre = np.asarray(enc.bounding_box()).reshape(2, 3).mean(axis=0)
            stops = module + saddle
            for name, rotate in (("x", geom.rot_x), ("y", geom.rot_y), ("z", geom.rot_z)):
                for sign in (-1, 1):
                    def turn(solid, angle):
                        rotation = rotate(sign * angle)
                        return geom.move(solid, rotation, centre - rotation @ centre)
                    angle = fc.first_hit(enc, stops, turn, 4)
                    extreme = motion(turn(enc, angle), play)
                    vertical = fc.first_hit(extreme, board, motion, 1)
                    shortest = extreme.min_gap(board, 1)
                    rep.expect(angle < 4 and min(vertical, shortest) >= 0.25,
                               "遊び消費後に傾けた小基板とコーナー基板の距離")
                    rep.add(f"- 遊び消費後、{name}軸 {sign*angle:+.3f}°の端で真下 {vertical:.3f} mm、最短 {shortest:.3f} mm。")
        rep.add(
            f"- ダイヤルを{label}へ押すと、保持遊び {play:.3f} mm、有効受け面 {bearing:.2f} mm²。5／15 Nの弾性変位上限 {delta / 3:.3f}／{delta:.3f} mm、最大応力 {stress / 3:.2f}／{stress:.2f} MPa。基板に当たるまで {board_play:.3f} mm以上。"
        )
        rep.expect(
            stress <= 10 and delta < 0.25 and play + delta < board_play,
            f"ダイヤル{label}の荷重経路・基板分離",
        )


def operating_forces(rep, p, lay):
    """Balance 3-D torques about each supporting edge. Check every azimuth, including upward pushes."""
    az = np.radians(np.arange(360))
    horizontal = np.column_stack((np.cos(az), np.sin(az), np.zeros_like(az)))
    for side in ("left", "right"):
        layout = assembly.layout(p, side)
        rot, origin = shell.ball_cup_frame(p, layout)
        normal = rot[:, 2]
        mass, cg = analysis.mass_and_cg(p, side)
        poly, lift = analysis.support_polygon(p, layout)
        state = mass, cg, poly, lift
        disk = horizontal[:, :2] @ rot[:, :2].T
        if side == "left":
            keys = [(k.name, origin + rot @ [k.u, k.v, -parts.cap_heights(p, k)[1]]) for k in c.keys(p)]
            wr, wo = c.dial_frame(p)
            centre = origin + rot @ (wo + wr[:, 2] * p.dial_t / 2)
            outward = geom.unit(np.r_[-normal[:2], 0.0])
            rim = centre + outward * p.dial_d / 2
        else:
            outward = geom.unit(np.r_[-normal[:2], 0.0])
            rim = shell.ball_centre(p) - normal * p.ball_d / 2
            keys = [("球", rim)]
        hand = "左" if side == "left" else "右"
        rep.add(
            f"- {hand}の質量 {mass:.2f} g、重心 ({cg[0]:.2f}, {cg[1]:.2f}, {cg[2]:.2f}) mm。"
        )
        for angle in (0, 15, 30):
            turns = np.radians(np.arange(angle + 1))
            dirs = (
                normal * np.cos(turns)[:, None, None]
                + disk * np.sin(turns)[:, None, None]
            ).reshape(-1, 3)
            loads = [analysis.min_tip(at, dirs, *state) for _, at in keys]
            slips = [min_slide(mass, dirs, mu) for mu in (0.4, 0.6, 0.8)]
            rep.add(
                f"- {hand}の押し角 0〜{angle}°、"
                + "／".join(f"{k} {force:.2f}" for (k, _), force in zip(keys, loads))
                + " N。滑り始め（μ=0.4／0.6／0.8）は "
                + "／".join(f"{v:.2f}" for v in slips)
                + " N。"
            )
            rep.expect(
                min(loads) >= (1.8 if side == "left" else 1.0) and min(slips) >= 1.0,
                "操作部の転倒・滑り余裕",
            )
        tangent = np.cross([0, 0, 1], outward)
        dirs = (tangent[None], -tangent[None], -outward[None], horizontal)
        loads = [analysis.min_tip(rim, d, *state) for d in dirs]
        slips = [min_slide(mass, horizontal, mu) for mu in (0.4, 0.6, 0.8)]
        rep.add(
            f"- {hand}の外周（接線正／負・奥・全水平方位）の転倒力 "
            + "／".join(f"{v:.2f}" for v in loads)
            + " N。水平滑り "
            + "／".join(f"{v:.2f}" for v in slips)
            + " N。"
        )
        rep.expect(
            min(loads) >= (1.45 if side == "left" else 1.0) and min(slips) >= 1.0,
            "外周の横荷重余裕",
        )
        if side == "left":
            loose = (
                *analysis.mass_and_cg(p, side, True),
                *analysis.support_polygon(p, layout, "seat"),
            )
            at = dict(keys)
            click = analysis.min_tip(at["click1"], normal[None], *loose)
            voice = analysis.min_tip(at["voice"], normal[None], *loose)
            dial = analysis.min_tip(rim, horizontal, *loose)
            main = min(analysis.stability(p, side, "seat").tip_force.values())
            rep.add(
                f"- 銀ケースが黒ベースから浮き始める力（ピンの遊びを使い切る前）は上のクリック法線 {click:.2f} N、音声キー法線 {voice:.2f} N、ダイヤル水平 {dial:.2f} N、主キー面 {main:.2f} N（A-5.4.4は音声キー0.23 N、主キー面0.42 N）。クリックトルク10 mN·mは外周で約1 N、キー作動は約0.5 Nと仮定した（実機未照合）。この操作でも上下遊び0.130 mmの範囲で動き得る。試刷りで揺れや音が気になる場合は黒ベースの穴遊びか押し付けリブを調整する。"
            )


def min_slide(mass, directions, mu):
    # Horizontal force balances friction with the direction-dependent normal reaction.
    denom = np.linalg.norm(directions[:, :2], axis=1) + mu * directions[:, 2]
    return mu * mass * 9.81e-3 / max(denom)


def mechanics(rep, p, lay, h, stl, files, read):
    r, o = shell.ball_cup_frame(p, lay)
    deck, _ = shell.frame(p, lay)
    n = r[:, 2]
    local = lambda m: geom.move(m, r.T, -r.T @ o)
    union = lambda names: geom.union_all(h[k] for k in names)
    module = local(h["corner_module"])
    foot = local(h["foot"])
    pivot = np.array([0, -p.ball_win_hw, p.wall])

    def tilt(body, angle):
        turn = geom.rot_x(angle)
        return geom.move(body, turn, pivot - turn @ pivot)

    play = fc.first_hit(module, foot, lambda m, t: m.translate((0, 0, t)))
    contact = module ^ foot.translate((0, 0, -play - 0.025))
    patches = sorted(
        q.project().area() for q in contact.decompose() if q.volume() > 1e-6
    )
    rep.expect(
        len(patches) == 4 and min(patches, default=0) >= 6.6, "背面4箇所の着座面"
    )
    if patches:
        rep.add(
            "- 背面4箇所の接触面積は小さい順に "
            + "／".join(f"{area:.2f}" for area in patches)
            + f" mm²。最小の足だけで15 Nを受ける面圧は {15 / min(patches):.2f} MPa。"
        )
    angle = fc.first_hit(module, foot, tilt, 4)
    rep.add(f"- 法線方向の遊び {play:.3f} mm、窓下端まわりの傾き {angle:.3f}°。")
    rep.expect(play < 0.17 and angle < 0.25, "左モジュールの揺れ")
    for az in np.radians(np.arange(0, 360, 15)):
        axis = np.r_[
            np.sin(np.pi / 6) * np.array([np.cos(az), np.sin(az)]), np.cos(np.pi / 6)
        ]
        travel = fc.first_hit(
            module, foot + local(h["base"]), lambda m, t: m.translate(t * axis), 0.5
        )
        rep.expect(travel < 0.2, "モジュールを30°から押したときの遊び")
    block = local(h["base"])
    from check import detent_wall

    wall, _ = detent_wall(p, block)
    rep.expect(wall >= 0.80, "左スナップ受け壁")
    rep.add(
        f"- 左右の爪の受け壁 {wall:.3f} mm、梁の厚み {parts.FLEX_BEAM:.2f} mm、根元半径 {parts.FLEX_SLOT / 2:.2f} mm。"
    )
    above = union(
        (
            "base",
            "corner_module",
            "corner_pcb",
            "corner_pin",
            "encoder",
            "encoder_leads",
            "saddle",
            "saddle_pins",
            "wheel",
            "voice_cap",
            "click_caps",
            "corner_switch",
            "corner_sockets",
            "corner_legs",
        )
    )
    below = union(("foot", "battery", "weights"))
    moving = union(
        ("plate", "switch_lower", "switch_leg", "switch_pins", "main_pcb", "sockets")
    )
    board = union(("corner_pcb", "corner_sockets"))

    def path(label, body, obstacle, axis, distance, step=0.5):
        peak = max(
            abs((body.translate(t * axis) ^ obstacle).volume())
            for t in np.linspace(0, distance, int(np.ceil(distance / step)) + 1)
        )
        rep.add(f"- {label}、{distance:g} mm移動で最大 {peak:.3f} mm³。")
        rep.expect(peak < 0.0005, f"{label} {peak:.4f} mm³")

    # With both case pins released, remove the weighted foot. The harness stays
    # with the silver case until unplugged; its four service poses are tested above.
    path(
        "前後ピンを外して黒ベースを下げる",
        below,
        above + moving + h["wire"],
        np.array([0, 0, -1]),
        65,
    )
    path("線束を外してプレートとメイン基板を抜く", moving, above, deck[:, 2], 30)
    hardware = (
        "corner_pcb",
        "corner_sockets",
        "corner_pin",
        "encoder",
        "encoder_leads",
        "wheel",
        "saddle",
        "saddle_pins",
        "corner_switch",
        "corner_legs",
    )
    attached = union(hardware)
    rigid = geom.move(module - parts.ball_snap_detents(p, expand=0.30), r, o)
    exit_axis = shell.cup_exit_direction(p, lay, shell.CUP_TILT)
    lifted = (h["corner_module"] + attached).translate(shell.CUP_PULL * n)
    path(
        "角のキャップを抜き、左右の爪を寄せ、スイッチと付属品付きのモジュールを窓から離す",
        rigid + attached,
        h["base"],
        n,
        shell.CUP_PULL,
        0.10,
    )
    path("モジュール一式を銀ケース底から取り出す", lifted, h["base"], exit_axis, 90)
    # The plate and the main board may stay in place once the harness is unplugged.
    path(
        "プレートとメイン基板を残したまま、モジュールを窓から離す",
        rigid + attached,
        moving,
        n,
        shell.CUP_PULL,
        0.10,
    )
    path("プレートとメイン基板を残したまま、モジュールを底から取り出す", lifted, moving, exit_axis, 90)
    clearance = min(
        [(rigid + attached).translate(t * n).min_gap(moving, 2.0) for t in np.arange(0, shell.CUP_PULL + 1e-9, 0.25)]
        + [lifted.translate(t * exit_axis).min_gap(moving, 2.0) for t in np.arange(0, 90.01, 1.0)]
    )
    rep.add(f"- 同じ経路で、プレート・メイン基板・ソケット・スイッチまでの最小すき間 {clearance:.3f} mm。")

    # Old orders: the harness must be unplugged first, and the corner caps must come off first.
    peak = max(
        abs((lifted.translate(t * exit_axis) ^ h["wire"]).volume())
        for t in np.arange(0, 12.1, 0.5)
    )
    rep.expect(peak > 0.01, "モジュールより先に線束を外す必要がある")
    rep.add(f"- 旧分解順序：線束を残してモジュールを底から抜くと最大 {peak:.3f} mm³ 干渉。")
    capped = union(("click_caps", "voice_cap"))
    peak = max(
        [abs(((rigid + attached + capped).translate(t * n) ^ h["base"]).volume()) for t in np.arange(0, shell.CUP_PULL + 1e-9, 0.10)]
        + [
            abs(((lifted + capped.translate(shell.CUP_PULL * n)).translate(t * exit_axis) ^ h["base"]).volume())
            for t in np.arange(0, 90.01, 0.5)
        ]
    )
    rep.expect(peak > 0.01, "モジュールより先に角のキャップを抜く必要がある")
    rep.add(f"- 角のキャップ3個を付けたままモジュールを取り出すと、銀ケースと最大 {peak:.3f} mm³ 干渉（先に抜く）。")

    # The following operations take place on the bench with the casing removed.
    loose_board = local(board)
    electronics = local(union(("encoder", "encoder_leads", "wheel")))
    saddle = local(h["saddle"])
    pcb_pin = local(h["corner_pin"])
    assembly_solid = module + electronics + loose_board + pcb_pin
    y_axis, x_out, back = np.eye(3)[1], -np.eye(3)[0], np.eye(3)[2]
    jaws = [
        geom.box(*sorted((sign * 3.71, sign * 5.21)), 0.20, 1.05, 2.0, 10.4)
        for sign in (-1, 1)
    ]
    for sign in (-1, 1):
        side = "左" if sign < 0 else "右"
        pin = c.mount_pin(p, sign, f.pin_print(p, released=True))
        obstacle = assembly_solid + saddle
        if sign == -1:
            obstacle += c.mount_pin(p, 1, f.pin_print(p))
        path(f"押さえピン（{side}）を頭の向きへ12 mm引く", pin, obstacle, y_axis, 12)
        jaw = c.mount_pin(p, sign, geom.union_all(jaws))
        path(
            f"押さえピン（{side}）の頭の左右に幅1.50 mmのピンセットを当てて引く",
            jaw,
            obstacle,
            y_axis,
            12,
        )
        old_obstacle = local(h["base"] + moving + h["wire"])
        peak = max(
            abs((pin.translate(t * y_axis) ^ old_obstacle).volume())
            for t in np.arange(0, 12.01, 0.25)
        )
        rep.add(
            f"- 旧分解順序：ケース内で押さえピン（{side}）を12 mm引くと最大 {peak:.3f} mm³ 干渉。"
        )
        rep.expect(peak > 0.01, "旧順序の押さえピン衝突を検出")
    path("押さえピン2本を外して押さえを抜く", saddle, assembly_solid, back, 32)
    released = c.pin_pose(p, f.pin_print(p, released=True))
    pin_obstacles = module + loose_board + electronics
    pull, stroke = c.pin_pull(p), p.corner_pin_pull
    path(f"基板ピンを頭の向きへ{stroke:g} mm引く", released, pin_obstacles, pull, stroke)
    path(
        "舌を離れた基板ピンを内側へ抜く",
        released.translate(pull * stroke),
        pin_obstacles,
        back,
        32,
    )
    path(
        "基板ピンの頭を幅1.50 mmのピンセットでつかむ",
        c.pin_pose(p, geom.union_all(jaws)),
        pin_obstacles,
        pull,
        stroke,
    )
    # Shortest stroke after which the shaft clears its bore and can come out of the back.
    def stuck(t):
        moved = released.translate(pull * t)
        return max(abs((moved.translate(back * z) ^ module).volume()) for z in np.arange(0.5, 6.01, 0.5))

    needed = next(t for t in np.arange(0.0, stroke + 0.01, 0.25) if stuck(t) < 0.0005)
    rep.add(f"- 基板ピンが受けの穴から出きる引き量は {needed:.2f} mm、設計の引き量 {stroke:g} mm。")
    rep.expect(needed > 5 and needed + 1.0 <= stroke, "基板ピンの抜く長さに1 mm以上の余裕")
    path(
        "基板と短いリード付きのエンコーダー・ダイヤルを抜く",
        loose_board + electronics,
        module,
        back,
        32,
    )
    old_board = max(
        abs((loose_board.translate(t * back) ^ saddle).volume())
        for t in np.arange(0, 32.01, 0.25)
    )
    rep.add(f"- 旧分解順序：押さえを残して基板を抜くと最大 {old_board:.3f} mm³ 干渉。")
    rep.expect(old_board > 0.01, "旧順序の基板と押さえの衝突を検出")
    retained = fc.first_hit(board, h["corner_pin"], lambda m, t: m.translate(n * t), 2)
    rep.expect(retained < 0.3, "基板ピンの遊び")
    xy = np.array([p.ball_x, p.ball_y, p.foot_h])
    worst = 0
    for a in np.arange(0, 360, 45):
        for sign in (-1, 1):
            rotation = geom.rot_z(a) @ geom.rot_x(sign) @ geom.rot_z(-a)
            pos = geom.move(
                above, rotation, xy - rotation @ xy + 0.30 * geom.rot_z(a)[:, 0]
            )
            worst = max(
                worst,
                max(
                    abs((pos.translate((0, 0, z)) ^ below).volume())
                    for z in (12, 18, 26, 40, 60)
                ),
            )
    rep.expect(worst < 0.0005, f"左ケース導入 横0.3 mm・傾き1° {worst:.4f} mm³")
    up = lambda m, t: m.translate((0, 0, t))
    case_play = fc.first_hit(h["base"], h["lock_pins"], up, 0.4)
    pin_play = fc.first_hit(h["lock_pins"], h["foot"], up, 0.4)
    rep.add(
        f"- 左ケースの上下遊びは銀ケースからピンまで {case_play:.3f} mm、ピンから黒ベースまで {pin_play:.3f} mm、合計 {case_play + pin_play:.3f} mm。"
    )
    rep.expect(case_play + pin_play < 0.15, "左ケース固定後の上下遊び")
    contact = analysis.seat_contact(p, lay)
    _, cg = analysis.mass_and_cg(p, "left", True)
    margin = analysis.cg_margin(cg, analysis.support_polygon(p, lay, "seat")[0])
    rep.add(f"- ピンなしの接触 {contact.area():.2f} mm²、重心余裕 {margin:+.2f} mm。")
    rep.expect(contact.area() >= 323 and margin > 0, "ピンなしの自重安定")
    for label, parts_list in (
        ("上側", f.cup_towers(p, lay).decompose()),
        ("下側", shell._ball_lock_pillars(p, lay).decompose()),
    ):
        for index, post in enumerate(parts_list):
            # Clip the actual STL to the load path. Include the 4 mm flare in that same island.
            root = f.foot_gusset(p, post)
            member = root ^ h["foot"]
            contact_patch = member ^ h["corner_module"].translate(n * (play + 0.025))
            rep.expect(
                contact_patch.volume() > 0.00001, f"左{label}支柱{index + 1}の着座"
            )
            if contact_patch.volume() <= 0.00001:
                continue
            near = np.array(contact_patch.bounding_box()[:3])
            centre = near + analysis.centroid(contact_patch.translate(-near))[0]
            z = centre[2]
            dirs = [geom.rot_z(a) @ n for a in np.linspace(-31.3, 31.3, 253)]
            delta, strain = fc.section_stiffness(
                member,
                z,
                dirs,
                15,
                p.compression_modulus,
                p.foot_h,
                contact_patch.project(),
                track=True,
            )
            strain /= np.cos(np.deg2rad(31.3 / 252))
            rep.add(
                f"- {label}支柱{index + 1}、荷重中心高さ {z:.2f} mm。片側15 Nで変位 {delta:.3f} mm、外周0.80 mmの層間引張 {p.compression_modulus * strain:.2f} MPa、ひずみ {100 * strain:.3f}%。"
            )
            rep.expect(strain <= 0.005, "左支柱の連結断面の剛性")
    fixed = h["foot"] + h["base"]
    sites = []
    for x, y, a in f.pin_sites(p, lay):
        loc = np.array([x, y, p.foot_h + 2])
        pin = min(
            h["lock_pins"].decompose(), key=lambda m: abs(m.bounding_box()[1] - y)
        )
        sites.append(
            ("左ケース" + ("前" if a else "後"), geom.rot_z(a), loc, pin, fixed)
        )
    x, y = p.corner_pin_xy
    origin = o + r @ [x, y, p.corner_datum + p.pcb_t + p.card_gap]
    sites.append(
        (
            "基板ピン",
            r @ geom.rot_z(p.corner_pin_turn),
            origin,
            h["corner_pin"],
            h["corner_module"] + board,
        )
    )
    for sign, pin in zip(
        (-1, 1),
        sorted(h["saddle_pins"].decompose(), key=lambda m: local(m).bounding_box()[0]),
    ):
        origin = o + r @ [*c.mount(p, sign), p.encoder_pin_z]
        sites.append(
            (
                "押さえピン" + ("左" if sign < 0 else "右"),
                r,
                origin,
                pin,
                h["corner_module"] + h["saddle"],
            )
        )
    al.pin_forces(rep, p, sites)
    case = union(("base", "foot", "plate"))
    ext = np.array(case.bounding_box()).reshape(2, 3)
    rh = assembly.half(p, "right")
    rhs = geom.union_all(rh[k] for k in ("base", "foot", "plate"))
    rep.expect(
        np.allclose(ext.ravel(), rhs.bounding_box(), atol=0.0001), "左右のケース外寸"
    )
    right_foot = read(stl / files["right_foot"])[1].mirror((1, 0, 0))
    for z in np.arange(0.1, p.foot_h, p.layer):
        left_outline = h["foot"].slice(z).hull()
        right_outline = right_foot.slice(z).hull()
        difference = (left_outline - right_outline).area() + (
            right_outline - left_outline
        ).area()
        rep.expect(difference < 0.001, "黒ベース外周の鏡面対称")
    right_base = (
        read(stl / files["right_base"])[1].mirror((1, 0, 0)).translate((0, 0, p.foot_h))
    )
    rep.expect(
        abs((h["base"] - right_base).volume()) + abs((right_base - h["base"]).volume())
        < 0.001,
        "左右の銀ケースの外形・窓・ピン穴の鏡面対称",
    )
    pin_box = (case + h["lock_pins"]).bounding_box()
    rep.add(
        f"- 左右外寸 {' × '.join(f'{v:.1f}' for v in ext[1] - ext[0])} mm、ピン込み奥行き {pin_box[4] - pin_box[1]:.2f} mm。"
    )
    operating_forces(rep, p, lay)
    stack = analysis.weight_stack(p, "left")
    z_floor = p.foot_h - p.weight_bay_d
    electrical = union(
        (
            "main_pcb",
            "sockets",
            "corner_pcb",
            "corner_sockets",
            "encoder",
            "encoder_leads",
            "wheel",
        )
    )
    for col, cell in zip(stack, p.cells("left")):
        x, y, _, count = cell
        a, b, d, e = col.bay
        slot = geom.rect(x, y, b - a, e - d)
        ring = geom.grow(slot, p.weight_wall - 0.01) - geom.grow(slot, 0.01)
        height = count * p.weight_t
        missing = max(
            (ring - h["foot"].slice(z_floor + height * fraction)).area()
            for fraction in (0.1, 0.3, 0.5, 0.60)
        )
        block = analysis.weight_box(p, col.bay, 1, z_floor, z_floor + height)
        extra = max(2.0, count * 0.25)
        taller = Manifold.batch_hull([block, block.translate((0, 0, extra))])
        overlap = abs((taller ^ (electrical + h["base"] + h["corner_module"])).volume())
        distance = block.min_gap(electrical, 80)
        rep.add(
            f"- ウエイトセル ({x:g}, {y:g}) は{count}枚、壁高 {height * p.weight_wall_fraction:.2f} mm。電子部品まで {distance:.3f} mm、厚さ公差 +{extra:.2f} mmで干渉 {overlap:.3f} mm³。"
        )
        rep.expect(
            col.pieces == count
            and missing < 0.001
            and overlap < 0.0005
            and distance >= 2,
            "左ウエイトセルの囲い・厚さ公差・部品余裕",
        )
    gap = min(col.headroom - len(col.layers) * p.weight_t for col in stack)
    near = h["weights"].min_gap(
        union(
            (
                "sockets",
                "main_pcb",
                "corner_pcb",
                "corner_sockets",
                "encoder",
                "wheel",
                "encoder_leads",
            )
        ),
        15,
    )
    rep.add(
        f"- ウエイト {sum(col.pieces for col in stack) * p.weight_unit_g:.0f} g、列ごとの厚み公差余裕 {gap:.3f} mm、基板・部品との最短距離 {near:.3f} mm。"
    )
    rep.expect(gap >= 2 and near >= 2, "左ウエイト余裕")
