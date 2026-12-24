"""Measurements on the physical left STL parts, transformed back from their print orientation."""

from itertools import combinations
from . import fasteners

import numpy as np
from manifold3d import CrossSection, Manifold

from . import alignment as al, analysis, assembly, fixture_checks as fc, fixtures as f
from . import geom, left_corner as c, parts, shell
from .params import HEIGHT


def pose(p, stl, files, read):
    lay = assembly.layout(p, "left")
    h = assembly.half(p, "left")
    r, o = shell.ball_cup_frame(p, lay)

    def solid(name):
        return read(stl / files[name])[1]

    def corner(m):
        return geom.move(m, r, o)

    h.update(
        plate=shell.to_world(p, lay, solid("left_plate").translate((0, 0, -p.seat_t))),
        base=solid("left_base").translate((0, 0, p.foot_h)),
        foot=solid("left_foot"),
        main_pcb=f.main_world(p, lay, f.main_print(p, lay)),
        control_frame=corner(solid("left_control_frame").translate((0, 0, -HEIGHT))),
        corner_module=corner(solid("left_corner_module")),
        corner_pcb=corner(
            c.board_print(p).translate((0, 0, p.corner_datum))
        ),
        encoder=corner(geom.move(c.encoder(p), *c.encoder_transform(p))),
        wheel=corner(geom.move(c.dial_print(p, solid("left_wheel")), *c.dial_frame(p))),
        saddle=corner(c.saddle_print(p, solid("left_encoder_retainer"))),
    )
    h["keys"] = shell.to_world(p,lay,fasteners.keys_in_place(p,solid("plate_key")))
    h.update({k: corner(m) for k, m in fasteners.corner_keepers(
        p, solid("left_corner_washer"), solid("left_corner_clamp")).items()})
    h["rear_pcb"] = geom.move(fasteners.rear_board(p), *fasteners.rear_frame(p, lay))
    from . import battery
    h["battery"] = battery.gauge(f.aa_print(p))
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
    rep.expect(len(outer) == 1 and len(holes) == 4 * len(keys) + (6 if len(keys) == 18 else 4), "左基板の外周・穴数")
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
    from . import keycaps
    for k in c.keys(p):
        name = keycaps.FILES[keycaps.kind(k)]
        printed = read(stl / files[name])[1]
        model = Manifold(parts.keycap(p, k).to_mesh())
        diff = abs((printed - model).volume()) + abs((model - printed).volume())
        # Gauge the turned switch cross itself. The printed lead-in is directional.
        cross = geom.rect(0, 0, keycaps.ARM, 1.30) + geom.rect(0, 0, 1.30, keycaps.ARM)
        plug = geom.prism(cross.rotate(c.switch_turn(k)), keycaps.POST, keycaps.TIP)
        mismatch = abs((plug ^ printed).volume())
        rep.expect(diff < 0.001 and mismatch < 1e-5, f"{k.name}のキャップが{name}.stlのまま載る")
        rep.add(f"- {k.name} {name}.stl、組立との差 {diff:.4f} mm³、"
                f"スイッチを{c.switch_turn(k):+.0f}°回したときの軸との重なり {mismatch:.5f} mm³。")


def wire_metrics(path):
    ds = np.diff(path, axis=0)
    lengths = np.linalg.norm(ds, axis=1)
    # Circumradius of each consecutive three-point section of the centreline.
    doubled_area = np.linalg.norm(np.cross(ds[:-1], ds[1:]), axis=1)
    radii = lengths[:-1] * lengths[1:] * np.linalg.norm(ds[1:] + ds[:-1], axis=1)
    return lengths, radii / (2 * np.maximum(1e-14, doubled_area))


def dial_access(rep, p, wheel, frame, module):
    """Measure the delivered solids in the corner frame. The mounting face is z=0."""
    rot, origin = c.dial_frame(p)
    vertices = (wheel.to_mesh64().vert_properties[:, :3] - origin) @ rot
    radius = np.linalg.norm(vertices[:, :2], axis=1).max()
    top = vertices[:, 2].max()
    tip = radius * np.linalg.norm(rot[2, :2]) - top * rot[2, 2] - origin[2]
    face = frame.bounding_box()[2]
    projection = tip + face
    rep.expect(projection >= 3.40, f"ダイヤルの山先の出代不足 {projection:.3f} mm")
    rep.expect(abs(radius - p.dial_d / 2) < .001 and abs(top - p.dial_t) < .001,
               "ダイヤルの山先と厚さが設計値に一致する")

    def aperture(z):
        # A closed hole around the dial, excluding the adjacent key window.
        holes = (geom.rect(p.dial_x, 20, 26, 15.2) - frame.slice(z)).decompose()
        return max(holes, key=lambda h: h.area(), default=CrossSection())

    throat = aperture(-.00001)
    shelf = (throat ^ module.slice(.00001)).area()
    rep.expect(throat.area() > 100 and shelf < .0005, f"窓内に露出したモジュールの棚 {shelf:.5f} mm²")
    mouth = aperture(face + .00001)
    bounds = np.array(mouth.bounds())
    rep.expect(np.allclose(bounds[2:] - bounds[:2], [22.90, 9.95], atol=.001), "ダイヤル窓の表側寸法")
    # Locate the transition from the straight lip to the chamfer.
    lo, hi = 0., -face
    for _ in range(16):
        mid = (lo + hi) / 2
        if abs(aperture(-mid).area() - throat.area()) < .0001:
            lo = mid
        else:
            hi = mid
    rep.expect(abs(lo - p.dial_lip) < .001, f"ダイヤル窓のリップ厚 {lo:.3f} mm")
    rep.add(f"- 山先の出代は八角枠の外周面から {projection:.2f} mm、リップから {tip-lo:.2f} mm。"
            f"窓上縁の面取り幅 {bounds[3]-throat.bounds()[3]:.2f} mm、窓内の棚の露出 {shelf:.2f} mm²。")


def running_clearance(rep, p, gap):
    from .encoder_tilt import RIM_LIMIT

    residual = gap - p.dial_radial_gap - np.sqrt(2) * p.card_gap - RIM_LIMIT
    rep.add(f"- 回転時の最短距離 {gap:.3f} mm。軸穴の片寄り、基板の対角ずれ、"
            f"5 Nでの外周変位上限 {RIM_LIMIT:.2f} mmを引くと {residual:.3f} mm。")
    rep.expect(residual >= .45, f"公差と5 Nの荷重を含む回転すき間不足 {residual:.3f} mm")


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
        "washer",
        "clamps",
        "rear_pcb",
        "wheel",
        "encoder",
        "encoder_leads",
        "saddle",
        "main_pcb",
        "sockets",
        "corner_module",
        "control_frame",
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
        if {a, b} == {"switch_pins", "sockets"}:
            continue
        common = h[a] ^ h[b]
        if {a, b} == {"wheel", "encoder"}:
            common -= c.rib_press(p, lay)  # crush ribs on the shaft (satellite_checks)
        v = abs(common.volume())
        worst = max(worst, v)
        rep.expect(v < 0.0005, f"左 {a} × {b} {v:.5f} mm³")
    rep.add(f"- 組み付けた全組合せの最大干渉 {worst:.3f} mm³。")
    corner_caps(rep, p, stl, files, read)
    module = local(h["corner_module"])
    room = local(h["base"])
    stiffness = encoder_loads(
        rep,
        p,
        r,
        {
            k: local(h[k])
            for k in ("corner_module", "corner_pcb", "encoder", "saddle")
        },
    )
    from . import left_sections

    left_sections.inspect(rep, read(stl / files["left_corner_module"])[1], p, True)
    left_sections.inspect(rep, read(stl / files["left_encoder_retainer"])[1], p, False)
    rep.expect(abs(module.bounding_box()[2]) < 0.0001, "ベゼル段差0.00 mm")
    # Visible face; measure both the outside web and the web to the latch pockets.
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
            np.allclose(np.ptp(hole, axis=0), [p.hole, p.hole + (p.sk1_relief if k == kks[0] else 0)], atol=0.001),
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
        rep.expect(web >= 0.85, f"{k.name}の枠・段間橋・留め爪の座まで {web:.3f} mm")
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
        f"- スイッチ穴と隣の穴・留め爪の座・外周との最短肉厚 {min(face_webs):.3f} mm。"
    )
    sw, _ = parts.switch(p, p.sw_height_tol)
    real_sw = geom.union_all(
        (sw - parts.stem(p).translate((0, 0, -3)))
        .rotate((0, 180, k.rot + c.switch_turn(k)))
        .translate((k.u, k.v, 0))
        for k in kks
    )
    caps = geom.union_all(cap_shapes)
    obstacle = real_sw + module + room + local(h["wheel"]) + local(h["control_frame"])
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
    dial_access(rep, p, local(h["wheel"]), local(h["control_frame"]), module)
    # Circumscribe both rotating solids, independently of the indexed tooth position.
    obstacles = union(("corner_module", "control_frame", "base", "saddle", "voice_cap", "click_caps"))
    gaps, hits = [], []
    for diameter, low, high in ((p.dial_d, 0., p.dial_t), (p.dial_hub_d, -p.dial_engagement, 0.)):
        radius = diameter / (2 * np.cos(np.pi / 768))
        rotor = Manifold.cylinder(high - low, radius, radius, 768).translate((0, 0, low))
        swept = geom.move(geom.move(rotor, wheel_r, wheel_o), r, o)
        gaps.append(swept.min_gap(obstacles, 3))
        bore = Manifold.cylinder(high - low + 2, p.dial_axle_d / 2 + p.dial_radial_gap,
                                 circular_segments=64).translate((0, 0, low - 1))
        outside = geom.move(geom.move(rotor - bore, wheel_r, wheel_o), r, o)
        hits.append(abs((outside ^ h["encoder"]).volume()))
        # Include every angular position when withdrawing the rotor or cover.
        # With the tessellated sphere, .31 mm covers the .305 mm error budget.
        removal = geom.move(rotor.minkowski_sum(Manifold.sphere(.31, 48)), wheel_r, wheel_o)
        for distance, fixed in ((32, module), (90, local(h["control_frame"]))):
            path = Manifold.batch_hull([removal, removal.translate((0, 0, distance))])
            hits.append(abs((path ^ fixed).volume()))
    running_clearance(rep, p, min(gaps))
    rep.expect(np.allclose(axis, [0, 0, 1]) and max(hits) < .0005, "縦軸でのダイヤル全回転と着脱")
    rep.add(f"- 回転時と着脱経路での最大干渉 {max(hits):.3f} mm³。")
    from . import harness
    ear_screws = geom.union_all(j.screw() for j in fasteners.joints(p, lay) if j.group == "エンコーダー基板")
    lead_gap, side_gap = lead_notch_gaps(h, r[:, 0], ear_screws)
    rep.expect(lead_gap >= 0.30, "短いリードと押さえ切欠きのすき間")
    rep.expect(side_gap >= 0.24, "横遊び端でリードが押さえに触れない")
    rep.add(f"- リードと押さえ切欠きの最短距離は設計位置で {lead_gap:.3f} mm、横遊び端で {side_gap:.3f} mm。")
    for i, bend in enumerate(c.encoder_paths(p), start=1):
        length, radius = harness.limits(bend, 0)
        for name, endpoint in (("encoder", bend(0)), ("corner_pcb", bend(bend.x[-1]))):
            target = geom.move(h[name], r.T, -r.T @ o)
            distance = target.min_gap(Manifold.sphere(.01).translate(endpoint), 1)
            rep.expect(abs(distance - .39) < .01, f"短線{i}が{name}のはんだ付け位置に届く")
        rep.expect(radius > .9, f"エンコーダー短線{i}の曲げ半径")
        rep.add(f"- エンコーダー短線{i}は外径0.56 mm、長さ {length:.3f} mm、最小曲げ半径 {radius:.3f} mm。")
    board = union(("main_pcb", "sockets"))
    fixed = union(
        (
            "base",
            "encoder",
            "corner_module",
            "corner_pcb",
            "corner_sockets",
            "washer",
            "saddle",
            "encoder_leads",
            "wheel",
        )
    )
    for lift in (0, 5, 15, 25, harness.OPEN):
        arc,bend = harness.bend_limits(p,lay,0,lift)
        path = f.wire_path(p, lay, lift)
        lengths, radii = wire_metrics(path)
        cable = f.wire_envelope(p, lay, path)
        gap = cable.min_gap(h["weights"], 20)
        wire_lead_gap = cable.min_gap(h["encoder_leads"].translate((0, 0, lift)), 20)
        rep.expect(wire_lead_gap >= .15, "線束とエンコーダーリードの離隔")
        rep.expect(gap >= 2, f"線束とウエイトの距離 {gap:.3f} mm")
        v = abs(
            (
                cable ^ (union(("weights", "foot", "battery")) + (fixed + board + h["plate"]).translate((0, 0, lift)))
            ).volume()
        )
        rep.add(
            f"- 配線：持ち上げ {lift} mm、実長 {arc:.3f} mm、曲げ半径 {bend:.3f} mm、ウエイトまで {gap:.3f} mm、リードまで {wire_lead_gap:.3f} mm、干渉 {v:.3f} mm³。"
        )
        rep.expect(
            max(abs(arc-45), abs(sum(lengths)-45)) < 0.04 and min(bend,min(radii)) >= 2.5 and v < 0.0005,
            f"左配線 {lift} mm",
        )
    al.guide_strength(rep, p, lay, h)
    mechanics(rep, p, lay, h, stl, files, read)
    return stiffness


def lead_notch_gaps(h, lateral_axis, screws):
    """Displace the flexible lead with the encoder to either end of its lateral play."""
    lead, retainer = h["encoder_leads"], h["saddle"]
    gaps = []
    for sign in (-1, 1):
        axis = sign * lateral_axis
        move = lambda solid, t: solid.translate(t * axis)
        travel = fc.first_hit(h["encoder"], h["corner_module"] + retainer + screws, move, 1)
        gaps.append(move(lead, travel).min_gap(retainer, 2))
    return lead.min_gap(retainer, 2), min(gaps)


EAR_PRY = 3.5  # effective head-to-seat couple, shorter than the 5.1 mm edge-to-edge span
PRELOAD = 45.  # assumed residual clamping force per ear screw (N), verify on the bench


def encoder_loads(rep, p, rot, local):
    """Load path: dial, the card screwed to the two ear bosses, the retainer and its two M2 x 12.

    The elastic travel of the card mount is the FEM of encoder_tilt (retainer and module posts) at the
    worst of sixteen points on the top face of the dial. The dial disk and shaft use beam bounds. Each
    ear screw is pried about the far edge of its seat; the seat takes twice the screw tension on half
    of its annulus.
    """
    from . import encoder_tilt as et

    enc, saddle = (local[k] for k in ("encoder", "saddle"))
    module, board = local["corner_module"], local["corner_pcb"]
    force, E = 15.0, p.compression_modulus
    skin = 0.8
    re, oe = c.encoder_transform(p)
    card = lambda m: geom.move(m, re.T, -re.T @ oe)
    stiffness = et.elastic(p, card(saddle), et.module_bosses(p, card(module)))
    (C, _), x0 = stiffness
    rd, od = c.dial_frame(p)
    top = float((re.T @ (od + rd @ [0.0, 0.0, p.dial_t] - oe))[2])
    ring = [np.array([rad * np.cos(a), rad * np.sin(a), top])
            for rad in (p.dial_d / 2, p.dial_d / 2 - 1.2) for a in np.radians(np.arange(0, 360, 45))]
    ears = np.r_[np.asarray(c.ear_sites(p)).mean(axis=0), 0.0]
    gap = abs(np.diff(np.asarray(c.ear_sites(p))[:, 0])[0])
    seat = np.pi * (p.encoder_ear_r**2 - (p.insert_hole_d / 2 + p.insert_chamfer) ** 2) / 2
    span = c.mount_span(p)
    reaction = force * (max(p.encoder_mount_x) + p.dial_d / 2) / span
    # Each M2 x 12 head (Ø3.8) sits in a counterbore under a one-layer slit bridge (left_corner.carrier):
    # it bears only on the two caps of that layer beside the 2.30 mm slit.
    caps = CrossSection.circle(1.9, 128) - CrossSection.circle(p.m2_clear_d / 2, 128)
    caps -= geom.rect(0, 0, 4.0, p.m2_clear_d)
    bearing_stress = reaction / caps.area()
    # Approximate the hollow shaft by an annulus. The dial seats on its end face.
    rad = p.dial_axle_d / 2
    shaft_w = np.pi * (rad**4 - (rad - skin) ** 4) / (4 * rad)
    bend = force * p.dial_t / 2 / shaft_w
    # The same 4 mm thumb footprint carries the disk load and the blocked-dial torque.
    # Integrate R cos(s/R) over the arc at constant tangential force per unit length.
    # Keep the point load for the mount, travel bounds and a separate stress diagnostic.
    strip = 4.0
    half_angle = strip / p.dial_d
    point_torsion = force * p.dial_d / 2 / (2 * shaft_w)
    torsion = point_torsion * np.sin(half_angle) / half_angle
    shaft_stress = np.hypot(bend, np.sqrt(3) * torsion)
    point_stress = np.hypot(bend, np.sqrt(3) * point_torsion)
    disk_i = (
        strip * p.dial_t**3 - (strip - 2 * skin) * (p.dial_t - 2 * skin) ** 3
    ) / 12
    reach = (p.dial_d - p.dial_hub_d) / 2
    disk_stress = force * reach * p.dial_t / (2 * disk_i)
    disk_delta = force * reach**3 / (3 * E * disk_i)
    shaft_lever = p.dial_t / 2
    shaft_delta = force * shaft_lever**3 / (3 * E * shaft_w * rad)
    # For a deliberately blocked dial also include rim travel due to shaft torsion (Poisson ratio 0.35).
    twist = force * (p.dial_d / 2) ** 2 * shaft_lever / (2 * shaft_w * rad * (E / 2.7))
    rep.add(f"- 15 Nを外周の幅{strip:g} mmに均等にかけると仮軸 {shaft_stress:.2f} MPa（山先1点では {point_stress:.2f} MPa）、M2×12 の座面 {bearing_stress:.2f} MPa（頭が当たるスリット橋の両側 {caps.area():.2f} mm²、1本 {reaction:.1f} N）。")
    rep.add(
        f"- PLAのポアソン比0.35で、円盤の曲げ {disk_stress:.2f} MPa。仮軸を固定したときのねじれによる外周移動 {twist:.3f} mm。"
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
        # Under preload the ear surfaces cannot slide freely to the hole stops.
        # Check eccentric deflection of the board below and lift-off in encoder_tilt.
        board_play = fc.first_hit(enc, board, motion, 2)
        push = re.T @ direction * force
        mount = max(et.rim_response(C, x0, q, push)[0] for q in ring)
        # Prying about the ear line (x) needs the head-to-seat couple; tipping about y is taken by the
        # pair of screws; a pull along the axis is shared.
        tension = max(abs(np.cross(q - ears, push)[0]) / (2 * EAR_PRY) + abs(np.cross(q - ears, push)[1]) / gap
                      for q in ring) + max(push[2], 0.0) / 2
        seat_stress = (2 * tension + PRELOAD/2) / seat
        rep.expect(tension < PRELOAD, "耳のネジの残留軸力")
        stress = max(disk_stress, shaft_stress, bearing_stress, seat_stress)
        delta = mount + shaft_delta + disk_delta
        if label.startswith("接線"):
            delta += twist
        if label == "下":
            from scipy.spatial.transform import Rotation

            for load in (3., 15.):
                gaps = []
                for point in ring:
                    wrench = np.r_[push, np.cross(point - x0, push)]
                    q = (load / force) * C @ wrench
                    turn = Rotation.from_rotvec(q[3:]).as_matrix()
                    shifted = geom.move(card(enc), turn, x0 + q[:3] - turn @ x0)
                    gaps.append(geom.move(shifted, re, oe).min_gap(corner_relief(), 1))
                vertical = board_play - delta * load / force
                rep.expect(vertical >= .25 and min(gaps) > 0., f"真下{load:g} Nでコーナー基板と接触")
                rep.add(f"- 真下{load:g} Nで仮基板まで下向きに {vertical:.3f} mm。"
                        f"偏心荷重16点で並進と回転を合成すると実外形まで最短 {min(gaps):.3f} mm。")
        rep.add(
            f"- ダイヤルを{label}へ押すと、耳のネジ1本の引張 {tension / 3:.1f}／{tension:.1f} N、"
            f"耳の座面は初期軸力{PRELOAD:g} N込みで15 N時に {seat_stress:.2f} MPa。5／15 Nの弾性変位上限 {delta / 3:.3f}／{delta:.3f} mm"
            f"（取付部の有限要素 {mount / 3:.3f}／{mount:.3f} mm）、最大応力 {stress / 3:.2f}／{stress:.2f} MPa。基板に当たるまで {board_play:.3f} mm以上。"
        )
        rep.expect(
            stress <= 10 and delta < 0.25 and delta < board_play,
            f"ダイヤル{label}の荷重経路・基板分離",
        )

    return stiffness


def operating_forces(rep, p, lay, support="pads"):
    """Balance 3-D torques about each supporting edge. Check every azimuth, including upward pushes."""
    az = np.radians(np.arange(360))
    horizontal = np.column_stack((np.cos(az), np.sin(az), np.zeros_like(az)))
    for side in ("left", "right"):
        layout = assembly.layout(p, side)
        rot, origin = shell.ball_cup_frame(p, layout)
        normal = rot[:, 2]
        mass, cg = analysis.mass_and_cg(p, side)
        poly, lift = analysis.support_polygon(p, layout, support)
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
        if side == "left" and support == "centres":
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
                f"- 底面をネジで固定せずに載せたとき、アッパーケースが浮き始める力は、"
                f"上のクリックの法線方向で {click:.2f} N、音声キーの法線方向で {voice:.2f} N、"
                f"ダイヤルの水平方向で {dial:.2f} N、主キー面で {main:.2f} Nです。"
            )


def min_slide(mass, directions, mu):
    # Horizontal force balances friction with the direction-dependent normal reaction.
    denom = np.linalg.norm(directions[:, :2], axis=1) + mu * directions[:, 2]
    return mu * mass * 9.81e-3 / max(denom)


def corner_relief():
    """Left corner board Edge.Cuts in module coordinates.

    Only the top edge (y up to 9.50) can approach the encoder. Fill the rest of
    the 49 mm board width conservatively. The two KiCad arcs are mirror images.
    """
    start, mid, end = np.array([[9.02, 7.34], [9.650328, 7.555414], [10.017037, 8.111509]])
    centre = np.linalg.solve(2 * np.array([mid-start, end-start]),
                             [mid@mid - start@start, end@end - start@start])
    angles = np.arctan2(*((np.array([start, end]) - centre).T[::-1]))
    t = np.linspace(*angles, 96)
    arc = centre + np.linalg.norm(start-centre) * np.column_stack([np.cos(t), np.sin(t)])
    edge = np.vstack([arc, [10.377016, 9.5], [24.8, 9.5]])
    outline = np.vstack([[-23.8, -26.805], [24.8, -26.805], edge[::-1], edge * [-1, 1] + [5, 0]])
    return geom.prism(geom.section(outline), 2.2, 3.8)


def card_access(rep, p, enc, retainer, inserts):
    """In E, remove the board vertically on the bench, without the lead, wheel or screws."""
    from .rear_checks import travel

    outline = c.ear_outline(p)
    hole = geom.union_all(fasteners.disc(q, 2.3) for q in c.ear_sites(p))
    card = outline - hole
    actual = enc.slice(.8)
    error = (actual - card).area() + (card - actual).area()
    front = actual ^ geom.rect(0., 7., 24., .00004)
    width = front.bounds()[2] - front.bounds()[0]
    rep.expect(error < .001 and abs(width - 12.8) < .003
               and np.allclose(outline.bounds(), [-13.9, -11.4, 13.9, 7.], atol=.001),
               "小基板の耳・穴・前辺と面取り")
    fixed = retainer + inserts
    # A continuous prism for the bare card. Include the complete EC12E gauge
    # (on F) separately, raising its datum by the extra laminate thickness.
    populated = enc ^ geom.box(-15, 15, -12, 8, p.pcb_t, 20)
    sweep = travel(populated, 2, 1.44 - p.pcb_t, 25 + 1.85 - p.pcb_t)
    for label, body in (
        ("板厚上限1.76 mm", geom.prism(card, 0, 1.76 + 25)),
        ("板厚1.44〜1.85 mm・外形片側+0.30 mm・EC12E付き",
         geom.prism(geom.grow(outline, .30, True), 0, 1.85 + 25) + sweep),
    ):
        hit = abs((body ^ fixed).volume())
        rep.expect(hit < .0005, f"小基板の着脱 {label} {hit:.6f} mm³")
        rep.add(f"- インサートを入れた押さえから小基板をEの+Zへ25 mm連続掃引（{label}）。干渉 {hit:.3f} mm³。")
    gap = geom.move(enc, *c.encoder_transform(p)).min_gap(corner_relief(), 2.)
    rep.expect(.25 <= gap < 2., f"実基板の外形間距離 {gap:.4f} mm")
    rep.add(f"- 小基板の前辺 {width:.3f} mm（面取り2 mm）。コーナー基板の外形まで最短 {gap:.3f} mm。")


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
    from .control_frame import inspect
    frame = local(h["control_frame"])
    obstacles = union(("wheel", "voice_cap", "click_caps", "corner_switch", "corner_pcb", "saddle",
                       "foot", "clamps", "washer", "encoder", "corner_legs", "corner_sockets", "encoder_leads"))
    screws = geom.union_all(j.screw() for j in fasteners.joints(p, lay))
    inspect(rep, p, frame, module, local(h["base"]), local(obstacles + screws))
    # Under clamp load the ring bears on the outside of the window and
    # the panel bears directly on the two M2 keeper lands.
    contacts = [frame.min_gap(local(h["base"]), 1), frame.min_gap(module, 1)]
    contacts += [module.min_gap(clamp, 1) for clamp in local(h["clamps"]).decompose()]
    rep.expect(len(contacts) == 4 and max(contacts) < .001, "八角枠から左右の窓枠押さえまでの着座")
    rep.add(f"- 締結後の八角枠、モジュール、窓枠押さえ2個の座面間隔は最大 {max(contacts):.3f} mm。")
    above = union(
        (
            "base",
            "control_frame",
            "corner_module",
            "corner_pcb",
            "washer",
            "encoder",
            "encoder_leads",
            "saddle",
            "wheel",
            "voice_cap",
            "click_caps",
            "corner_switch",
            "corner_sockets",
            "corner_legs",
        )
    )
    below = union(("foot", "battery", "weights", "rear_pcb"))
    moving = union(
        ("plate", "switch_lower", "switch_leg", "switch_pins", "main_pcb", "sockets")
    )
    board = union(("corner_pcb", "corner_sockets"))

    def path(label, body, obstacle, axis, distance, step=0.5, *, tilt_out=False):
        peak = max(
            abs(((withdraw(body, t) if tilt_out else body.translate(t * axis)) ^ obstacle).volume())
            for t in np.linspace(0, distance, int(np.ceil(distance / step)) + 1)
        )
        rep.add(f"- {label}、{distance:g} mm移動で最大 {peak:.3f} mm³。")
        rep.expect(peak < 0.0005, f"{label} {peak:.4f} mm³")

    # With bottom screws released, remove the weighted foot. The harness stays
    # with the upper case until unplugged; its four service poses are tested above.
    path(
        "底面のネジを外してボトムベースを下げる",
        below,
        above + moving + h["wire"],
        np.array([0, 0, -1]),
        65,
    )
    hardware = (
        "corner_pcb",
        "corner_sockets",
        "washer",
        "encoder",
        "encoder_leads",
        "wheel",
        "saddle",
        "corner_switch",
        "corner_legs",
    )
    ear_joints = [j for j in fasteners.joints(p, lay) if j.group == "エンコーダー基板"]
    ears = geom.union_all(j.screw() for j in ear_joints)
    inserts = geom.union_all(j.brass(p) for j in ear_joints)
    attached = union(hardware) + ears + inserts
    rigid = h["corner_module"]
    exit_axis = shell.cup_exit_direction(p, lay, shell.CUP_TILT)
    # With the top-entry J4 fitted, remove the deck before tilting the module.
    centre = o + 5 * n

    def withdraw(obj, distance):
        turn = r @ geom.rot_x(p.corner_roll * distance / p.corner_pull) @ r.T
        return geom.move(obj, turn, centre - turn @ centre + distance * n)

    lifted = withdraw(h["corner_module"] + attached, p.corner_pull)
    rep.add(f"- 下端を先に引き込み、窓の中心から奥へ5 mmの水平軸で {-p.corner_roll:.1f}° 傾ける。")
    path(
        "八角枠と角のキャップを外し、スイッチと付属品付きのモジュールを窓から離す",
        rigid + attached,
        h["base"],
        n,
        p.corner_pull,
        0.10,
        tilt_out=True,
    )
    path("モジュール一式をアッパーケース底から取り出す", lifted, h["base"], exit_axis, 90)
    # Negative control. The assembled header now blocks the old service path.
    blocked = abs((lifted ^ moving).volume())
    rep.expect(blocked > .01, "上差しJ4と押さえが当たる旧手順を検出")
    rep.add(f"- メイン基板を残すと上差しJ4と押さえが {blocked:.3f} mm³ 干渉。先にプレートとメイン基板を外す。")

    # Old orders: the harness must be unplugged first, and the corner caps must come off first.
    peak = max(
        abs((lifted.translate(t * exit_axis) ^ h["wire"]).volume())
        for t in np.arange(0, 12.1, 0.5)
    )
    rep.expect(peak > 0.01, "モジュールより先に線束を外す必要がある")
    rep.add(f"- 旧分解順序：線束を残してモジュールを底から抜くと最大 {peak:.3f} mm³ 干渉。")
    capped = union(("click_caps", "voice_cap"))
    peak = max(
        [abs((withdraw(rigid + attached + capped, t) ^ h["base"]).volume()) for t in np.arange(0, p.corner_pull + 1e-9, 0.10)]
        + [
            abs(((lifted + withdraw(capped, p.corner_pull)).translate(t * exit_axis) ^ h["base"]).volume())
            for t in np.arange(0, 90.01, 0.5)
        ]
    )
    rep.expect(peak > 0.01, "モジュールより先に角のキャップを抜く必要がある")
    rep.add(f"- 角のキャップ3個を付けたままモジュールを取り出すと、アッパーケースと最大 {peak:.3f} mm³ 干渉（先に抜く）。")

    # The following operations take place on the bench with the casing removed.
    loose_board = local(board)
    electronics = local(union(("encoder", "encoder_leads", "wheel")))
    saddle = local(h["saddle"])
    back = np.array([0., 0., 1.])
    # REV.0: the card is screwed to the retainer, so they leave together.
    from .rear_checks import travel
    ears, inserts = local(ears), local(inserts)
    re, oe = c.encoder_transform(p)
    card = lambda m: geom.move(m, re.T, -re.T @ oe)
    card_access(rep, p, card(local(h["encoder"])), card(saddle), card(inserts))
    # Sweep the empty frame in reverse once. The keyed switches and the unplugged
    # 8-way lead are off the bench. Both ends of the 3-way lead travel together.
    fixed = travel(module, 2, -32, 0)
    stack = saddle + inserts + ears + electronics + loose_board
    hit = abs((stack ^ fixed).volume())
    rep.expect(hit < .0005, f"左モジュールの一式の連続着脱 {hit:.6f} mm³")
    rep.add(f"- 8極プラグ・線束とスイッチ3個、押さえのM2×12と基板押さえを外す。"
            f"押さえ・インサート・M2×5・小基板・EC12E・ダイヤル・3芯・コーナー基板・ソケットを"
            f"モジュールの+Zへ32 mm連続掃引。干渉 {hit:.3f} mm³。")
    old_board = max(
        abs(((loose_board + electronics).translate(t * back) ^ saddle).volume())
        for t in np.arange(0, 32.01, 0.25)
    )
    rep.add(f"- 旧分解順序：押さえを残して基板とエンコーダーだけを抜くと最大 {old_board:.3f} mm³ 干渉（耳の下のボス）。")
    rep.expect(old_board > 0.01, "旧順序の基板と押さえの衝突を検出")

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

    contact = analysis.seat_contact(p, lay)
    _, cg = analysis.mass_and_cg(p, "left", True)
    margin = analysis.cg_margin(cg, analysis.support_polygon(p, lay, "seat")[0])
    rep.add(f"- 締結前の接触 {contact.area():.2f} mm²、重心余裕 {margin:+.2f} mm。")
    rep.expect(contact.area() >= 323 and margin > 0, "締結前の自重安定")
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

    case = union(("base", "foot", "plate"))
    ext = np.array(case.bounding_box()).reshape(2, 3)
    rh = assembly.half(p, "right")
    rhs = geom.union_all(rh[k] for k in ("base", "foot", "plate"))
    rep.expect(
        np.allclose(ext.ravel(), rhs.bounding_box(), atol=0.0001), "左右のケース外寸"
    )
    right_foot = read(stl / files["right_foot"])[1].mirror((1, 0, 0))
    for z in np.arange(0.1, p.foot_h, p.layer):
        # Both rear panels have the same handedness in printer coordinates.
        l, r = h["foot"].slice(z), right_foot.slice(z)
        strip = geom.rect(p.rear_origin[0], 46.5, 43, 7.9)
        tail = (r ^ strip).mirror((1, 0)).translate((2 * p.rear_origin[0], 0))
        rep.expect(((l ^ strip) - tail).area() + (tail - (l ^ strip)).area() < .001, "背面ベゼル根元の一致")
        left_outline, right_outline = (l - strip).hull(), (r - strip).hull()
        difference = (left_outline - right_outline).area() + (
            right_outline - left_outline
        ).area()
        rep.expect(difference < 0.001, "ボトムベース外周の鏡面対称")
    right_base = (
        read(stl / files["right_base"])[1].mirror((1, 0, 0)).translate((0, 0, p.foot_h))
    )
    # The switch window and internal stops differ. The outer silhouette must agree.
    for z in (6., 15., 30., 50.):
        left = (h["base"] + (fasteners.bezel_notch(p,lay) ^ shell.monolith(p,lay))).slice(z).hull()
        rhs = assembly.layout(p,"right")
        right = (right_base + (fasteners.bezel_notch(p,rhs) ^ shell.monolith(p,rhs))).slice(z).hull()
        # Allow 1 µm for separate float32 triangulations of the two hulls.
        a, b = left.to_polygons()[0], right.to_polygons()[0]
        deviation = max(min(al.edges(point, target))
                        for source,target in ((a,b),(b,a)) for point in source)
        rep.expect(deviation < .001, f"アッパーケースの外形 {z} mm、偏差 {deviation:.6f} mm")
    rep.add(f"- 左右外寸 {' × '.join(f'{v:.1f}' for v in ext[1] - ext[0])} mm。")
    for support, label in analysis.PAD_CONTACTS.items():
        rep.add(f"### 操作部を押したときの転倒力と滑り始める力　{label}")
        operating_forces(rep, p, lay, support)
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
        # The leaf flexes into a shallow relief at the bottom of the first
        # bay. Require 0.93 mm there and the full wall everywhere else.
        missing = 0.
        for fraction in (0.1, 0.3, 0.5, 0.60):
            z = z_floor + height * fraction
            required = ring
            if 1.7 < z < 5.6:
                required -= geom.rect(34.19, 0, .46, 27.01)
            missing = max(missing, (required - h["foot"].slice(z)).area())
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
