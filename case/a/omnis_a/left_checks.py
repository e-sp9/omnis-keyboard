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
        corner_pcb=corner(solid("left_corner_pcb_mock").translate((0, 0, p.corner_datum))),
        encoder=corner(geom.move(solid("left_encoder_mock"), *c.encoder_transform(p))),
        wheel=corner(geom.move(solid("left_wheel"), *c.dial_frame(p))),
    )
    pin = solid("right_lock_pin")
    h["corner_pin"] = corner(c.pin_pose(p, pin))
    h["lock_pins"] = geom.union_all(
        pin.rotate((0, 0, a)).translate((x, y, p.foot_h + 2)) for x, y, a in f.pin_sites(p, lay)
    )
    x, y = p.aa_xy
    dia, length = p.aa_size
    h["battery"] = (
        solid("right_aa_mock").rotate((90, 0, 0)).translate((x, y + length / 2, p.aa_floor + dia / 2))
    )
    for i, name in enumerate(("switch_pins", "switch_leg")):
        legs = parts.legs(p)[i]
        h[name] = shell.to_world(p, lay, geom.union_all(f.on_board_key(p, k, legs, True) for k in lay.keys))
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
    reference = [(0, 0, p.pcb_post_d), (0, 5.9, p.pcb_pin_d), (5, 3.8, p.pcb_pin_d), (-5, -5.15, p.pcb_leg_d)]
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
    radii = [max(np.linalg.norm(loop - centre, axis=1)) for loop, centre in zip(holes, centres)]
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
        f"- 左{len(keys)}キー・{len(holes)}穴。KiCadとの最大誤差 {error:.4f} mm、穴縁 {min(webs):.3f} mm、ソケットの外形余白 {lo:.3f} mm、はみ出し {area:.3f} mm²。"
    )
    rep.expect(
        len(assigned) == 4 * len(keys)
        and error < 0.00005
        and min(webs) >= 0.85
        and area < 1e-7
        and lo >= 0.40,
        f"左{len(keys)}キーの穴とソケットの余白",
    )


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
    pcb(rep, p, main, on_deck(h["sockets"]).project(), lay.keys, 1, lambda k: f.key_turn(p, k, True))
    pcb(
        rep,
        p,
        local(h["corner_pcb"]).translate((0, 0, -p.corner_datum)),
        local(h["corner_sockets"]).project(),
        c.keys(p),
        -1,
        lambda k: 0,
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
        "macro_caps",
        "voice_cap",
        "corner_switch",
        "corner_legs",
        "corner_pin",
        "lock_pins",
        "wheel",
        "encoder",
        "encoder_leads",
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
    module = local(h["corner_module"])
    room = local(h["base"])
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
            key=lambda i: np.linalg.norm((contours[i].min(axis=0) + contours[i].max(axis=0)) / 2 - centre),
        )
        hole = contours[index]
        rep.expect(np.allclose(np.ptp(hole, axis=0), [p.hole, p.hole], atol=0.001), "コーナーの実スイッチ穴")
        web = min(
            min(min(al.edges(q, other)) for q in hole) for i, other in enumerate(contours) if i != index
        )
        web = min(
            web,
            min(min(min(al.edges(q, hole)) for q in other) for i, other in enumerate(contours) if i != index),
        )
        rep.expect(web >= 0.85, f"{k.name}の枠・段間橋・爪スリットまで {web:.3f} mm")
        face_webs.append(web)
        # Clip thickness on an actual planar column outside the switch hole.
        q = np.array([k.u + p.hole / 2 + 0.4, k.v, -1.0])
        hits = module.ray_cast(q, q + [0, 0, 3])
        t = hits[1].position[2] - hits[0].position[2] if len(hits) >= 2 else 0
        rep.expect(abs(t - p.clip_t) < 0.002 and p.sw_clip > t, "スイッチ爪の掛かり")
        cap_shapes.append(
            parts.keycap(p, k).rotate((0, 180, k.rot)).translate((k.u, k.v, p.travel_max + p.sw_stem_tol))
        )
    rep.add(f"- スイッチ穴と隣の穴・爪スリット・外周との最短肉厚 {min(face_webs):.3f} mm。")
    sw, _ = parts.switch(p, p.sw_height_tol)
    real_sw = geom.union_all(
        (sw - parts.stem(p).translate((0, 0, -3))).rotate((0, 180, k.rot)).translate((k.u, k.v, 0))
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
        f"- マクロのピッチ {p.macro_pitch:.2f} mm、隣のキャップまで {min_caps:.3f} mm。公差端での押し切り余裕 {spare:.3f} mm。"
    )
    wheel_r, wheel_o = c.dial_frame(p)
    axis = r @ wheel_r[:, 2]
    cylinder = Manifold.cylinder(p.dial_t, p.dial_d / 2, p.dial_d / 2, 192)
    bore = Manifold.cylinder(
        p.dial_t + 2, p.dial_axle_d / 2 + p.dial_radial_gap, p.dial_axle_d / 2 + p.dial_radial_gap, 64
    )
    swept = geom.move(geom.move(cylinder - bore.translate((0, 0, -1)), wheel_r, wheel_o), r, o)
    rep.expect(
        np.allclose(axis, [0, 0, 1])
        and abs((swept ^ union(("encoder", "corner_module", "base", "voice_cap"))).volume()) < 0.0005,
        "縦軸でのダイヤル全回転",
    )
    lead, _ = c.encoder_leads(p)
    lead_length = np.linalg.norm(np.diff(lead, axis=0), axis=1).sum()
    for name, endpoint in (("encoder", lead[0]), ("corner_pcb", lead[-1])):
        target = geom.move(h[name], r.T, -r.T @ o)
        rep.expect(
            target.min_gap(Manifold.sphere(0.01).translate(endpoint), 1) < 0.001,
            f"エンコーダー短線の端が{name}に届く",
        )
    rep.expect(p.encoder_lead_radius >= 5, "エンコーダー短線の曲げ半径")
    rep.add(
        f"- エンコーダー小基板からコーナー基板までのリード線 {lead_length:.3f} mm、曲げ半径 {p.encoder_lead_radius:.3f} mm。"
    )
    aa_w = union(("base", "foot", "main_pcb", "sockets", "weights"))
    for dy in (-p.aa_contacts[0], p.aa_contacts[1]):
        rep.expect(
            abs((Manifold.batch_hull([h["battery"], h["battery"].translate((0, dy, 0))]) ^ aa_w).volume())
            < 0.0005,
            "単三両端の接点域",
        )
    board = union(("main_pcb", "sockets"))
    virtual = board.translate(deck[:, 2] * (-2.2 - f.main_datum(p)))
    # Relieve only the board footprint on the underside of the original 3.2 mm plate.
    board_outline = CrossSection(
        [loop for loop in main.slice(p.pcb_t / 2).to_polygons() if al.signed_area(loop) > 0]
    )
    relief = geom.prism(geom.grow(board_outline, p.pcb_plate_gap, True), -10, -2.2 + p.pcb_plate_gap)
    plate = h["plate"] - geom.move(relief, deck, org)
    fixed_parts = union(tuple(n for n in obstacles if n not in ("plate", "main_pcb", "sockets", "wire")))
    v = abs((virtual ^ (fixed_parts + plate)).volume())
    rep.expect(v < 0.0005, f"標準基板高さの左メイン干渉 {v:.4f} mm³")
    seats = f.board_seats(p, lay).decompose()
    rep.expect(max(s.min_gap(h["main_pcb"], 5) for s in seats) < 0.03, "左メイン基板の3点着座")
    rep.add(f"- 標準高さへの移動量 {(-2.2 - f.main_datum(p)):.2f} mm、左メインの仮想干渉 {v:.3f} mm³。")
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
            "encoder_leads",
            "wheel",
        )
    )
    for lift, *_ in p.left_wire_service:
        path = f.wire_path(p, lay, lift)
        ds = np.diff(path, axis=0)
        lengths = np.linalg.norm(ds, axis=1)
        radii = (
            lengths[:-1]
            * lengths[1:]
            * np.linalg.norm(ds[1:] + ds[:-1], axis=1)
            / (2 * np.maximum(1e-14, np.linalg.norm(np.cross(ds[:-1], ds[1:]), axis=1)))
        )
        v = abs(
            (
                f.wire_envelope(p, lay, path) ^ (fixed + (board + h["plate"]).translate(deck[:, 2] * lift))
            ).volume()
        )
        rep.add(
            f"- 配線：持ち上げ {lift} mm、実長 {sum(lengths):.3f} mm、曲げ半径 {min(radii):.3f} mm、干渉 {v:.3f} mm³。"
        )
        rep.expect(abs(sum(lengths) - 78) < 0.04 and min(radii) >= 5 and v < 0.0005, f"左配線 {lift} mm")
    al.guide_strength(rep, p, lay, h)
    mechanics(rep, p, lay, h, stl, files, read)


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
    angle = fc.first_hit(module, foot, tilt, 4)
    rep.add(f"- 法線方向の遊び {play:.3f} mm、窓下端まわりの傾き {angle:.3f}°。")
    rep.expect(play < 0.17 and angle < 0.25, "左モジュールの揺れ")
    for az in np.radians(np.arange(0, 360, 15)):
        axis = np.r_[np.sin(np.pi / 6) * np.array([np.cos(az), np.sin(az)]), np.cos(np.pi / 6)]
        travel = fc.first_hit(module, foot + local(h["base"]), lambda m, t: m.translate(t * axis), 0.5)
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
            "wheel",
            "voice_cap",
            "macro_caps",
            "corner_switch",
            "corner_sockets",
            "corner_legs",
        )
    )
    below = union(("foot", "battery", "weights"))
    moving = union(("plate", "switch_lower", "switch_leg", "switch_pins", "main_pcb", "sockets"))
    board = union(("corner_pcb", "corner_sockets"))

    def path(label, body, obstacle, axis, distance, step=0.5):
        peak = max(
            abs((body.translate(t * axis) ^ obstacle).volume())
            for t in np.linspace(0, distance, int(np.ceil(distance / step)) + 1)
        )
        rep.add(f"- {label}、{distance:g} mm移動で最大 {peak:.3f} mm³。")
        rep.expect(peak < 0.0005, f"{label} {peak:.4f} mm³")

    path("銀ケースを持ち上げる", above, below, np.array([0, 0, 1]), 65)
    path("プレート・メイン基板を抜く", moving, above + below, deck[:, 2], 30)
    released = c.pin_pose(p, f.pin_print(p, released=True))
    local_pin_obstacles = local(board + h["corner_module"] + below + h["base"] + h["encoder"] + h["wheel"])
    path("基板ピンを抜く", released, local_pin_obstacles, np.array([-1, 0, 0]), 11)
    # With the case lifted from its weighted foot, pull the card out from inside.
    path(
        "短い線を付けたまま2枚の基板とホイールを抜く",
        board + union(("encoder", "encoder_leads", "wheel")),
        h["corner_module"],
        n,
        32,
    )
    path("コーナー基板をモジュールから抜く", board, h["corner_module"] + h["encoder"], n, 32)
    path("ダイヤルと軸を背面から組み込む", h["wheel"] + h["encoder"], h["corner_module"], n, 32)
    tip_clear = []
    for sign in (-1, 1):
        # 0.55 mm thick tweezer tips on either side of the 7.4 mm head.
        a, b = sorted((sign * 3.71, sign * 4.26))
        tip = c.pin_pose(p, geom.box(a, b, 0.20, 1.05, 0.6, 9))
        tip_clear.append(abs((tip ^ (module + local(board))).volume()))
    rep.expect(max(tip_clear) < 0.0005, "基板ピンの頭にピンセットが届く")
    retained = fc.first_hit(board, h["corner_pin"], lambda m, t: m.translate(n * t), 2)
    enc_play = fc.first_hit(h["encoder"], board, lambda m, t: m.translate(n * t), 2)
    rep.expect(retained < 0.3 and enc_play < 0.4, "基板ピンとエンコーダー背面の押さえ")
    # Remove keycaps/switches, encoder and card first. Release the two flexible teeth.
    rigid = module - parts.ball_snap_detents(p, expand=0.30)
    path("左右の爪を内へ寄せて窓から外す", geom.move(rigid, r, o), h["base"], n, shell.CUP_PULL, 0.10)
    path(
        "モジュールをケース底から出す",
        h["corner_module"].translate(shell.CUP_PULL * n),
        h["base"],
        shell.cup_exit_direction(p, lay, shell.CUP_TILT),
        90,
    )
    xy = np.array([p.ball_x, p.ball_y, p.foot_h])
    worst = 0
    for a in np.arange(0, 360, 45):
        for sign in (-1, 1):
            rotation = geom.rot_z(a) @ geom.rot_x(sign) @ geom.rot_z(-a)
            pos = geom.move(above, rotation, xy - rotation @ xy + 0.30 * geom.rot_z(a)[:, 0])
            worst = max(
                worst, max(abs((pos.translate((0, 0, z)) ^ below).volume()) for z in (12, 18, 26, 40, 60))
            )
    rep.expect(worst < 0.0005, f"左ケース導入 横0.3 mm・傾き1° {worst:.4f} mm³")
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
            rep.expect(contact_patch.volume() > 0.00001, f"左{label}支柱{index + 1}の着座")
            if contact_patch.volume() <= 0.00001:
                continue
            near = np.array(contact_patch.bounding_box()[:3])
            centre = near + analysis.centroid(contact_patch.translate(-near))[0]
            z = centre[2]
            dirs = [geom.rot_z(a) @ n for a in np.linspace(-31.3, 31.3, 253)]
            delta, strain = fc.section_stiffness(
                member, z, dirs, 15, p.compression_modulus, p.foot_h, contact_patch.project(), track=True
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
        pin = min(h["lock_pins"].decompose(), key=lambda m: abs(m.bounding_box()[1] - y))
        sites.append(("左ケース" + ("前" if a else "後"), geom.rot_z(a), loc, pin, fixed))
    x, y = p.corner_pin_xy
    origin = o + r @ [x, y, p.corner_datum + p.pcb_t + p.card_gap]
    sites.append(("左基板", r @ geom.rot_z(90), origin, h["corner_pin"], h["corner_module"] + board))
    al.pin_forces(rep, p, sites)
    case = union(("base", "foot", "plate"))
    ext = np.array(case.bounding_box()).reshape(2, 3)
    rh = assembly.half(p, "right")
    rhs = geom.union_all(rh[k] for k in ("base", "foot", "plate"))
    rep.expect(np.allclose(ext.ravel(), rhs.bounding_box(), atol=0.0001), "左右のケース外寸")
    right_foot = read(stl / files["right_foot"])[1].mirror((1, 0, 0))
    for z in np.arange(0.1, p.foot_h, p.layer):
        left_outline = h["foot"].slice(z).hull()
        right_outline = right_foot.slice(z).hull()
        difference = (left_outline - right_outline).area() + (right_outline - left_outline).area()
        rep.expect(difference < 0.001, "黒ベース外周の鏡面対称")
    right_base = read(stl / files["right_base"])[1].mirror((1, 0, 0)).translate((0, 0, p.foot_h))
    rep.expect(
        abs((h["base"] - right_base).volume()) + abs((right_base - h["base"]).volume()) < 0.001,
        "左右の銀ケースの外形・窓・ピン穴の鏡面対称",
    )
    pin_box = (case + h["lock_pins"]).bounding_box()
    rep.add(
        f"- 左右外寸 {' × '.join(f'{v:.1f}' for v in ext[1] - ext[0])} mm、ピン込み奥行き {pin_box[4] - pin_box[1]:.2f} mm。"
    )
    # Tip under the four corner keys as well as the original deck.
    mass, cg = analysis.mass_and_cg(p, "left")
    support, lift = analysis.support_polygon(p, lay)
    forces = []
    for key in c.keys(p):
        at = o + r @ np.array([key.u, key.v, -p.cap_top])
        forces.extend(
            analysis.tip_force(
                at,
                geom.unit(
                    n * np.cos(np.radians(t))
                    + (r[:, 0] * np.cos(a) + r[:, 1] * np.sin(a)) * np.sin(np.radians(t))
                ),
                mass,
                cg,
                support,
                lift,
            )[0]
            for t in (0, 30)
            for a in np.radians(np.arange(0, 360, 5))
        )
    stack = analysis.weight_stack(p, "left")
    z_floor = p.foot_h - p.weight_bay_d
    electrical = union(
        ("main_pcb", "sockets", "corner_pcb", "corner_sockets", "encoder", "encoder_leads", "wheel")
    )
    for col, cell in zip(stack, p.weight_cells):
        x, y, _, count = cell
        a, b, d, e = col.bay
        slot = geom.rect(x, y, b - a, e - d)
        ring = geom.grow(slot, p.weight_wall - 0.01) - geom.grow(slot, 0.01)
        height = count * p.weight_t
        missing = max(
            (ring - h["foot"].slice(z_floor + height * fraction)).area() for fraction in (0.1, 0.3, 0.5, 0.60)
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
            col.pieces == count and missing < 0.001 and overlap < 0.0005 and distance >= 2,
            "左ウエイトセルの囲い・厚さ公差・部品余裕",
        )
    gap = min(col.headroom - len(col.layers) * p.weight_t for col in stack)
    near = h["weights"].min_gap(
        union(("sockets", "main_pcb", "corner_pcb", "corner_sockets", "encoder", "wheel", "encoder_leads")),
        15,
    )
    rep.add(
        f"- ウエイト {sum(col.pieces for col in stack) * p.weight_unit_g:.0f} g、列ごとの厚み公差余裕 {gap:.3f} mm、基板・部品との最短距離 {near:.3f} mm。コーナー4キーの中央、法線から30°までの最小転倒力 {min(forces):.2f} N。"
    )
    rep.expect(gap >= 2 and near >= 2, "左ウエイト余裕")
