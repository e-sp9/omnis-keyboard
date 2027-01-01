"""Measurements on the physical left STL parts, transformed back from their print orientation."""

from itertools import combinations
from . import fasteners, upper_lock

import numpy as np
from manifold3d import CrossSection, Manifold

from . import alignment as al, analysis, assembly, fixture_checks as fc, fixtures as f
from . import control_frame, geom, left_corner as c, parts, shell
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
        journal=corner(solid("left_wheel_journal").translate((0, 0, -c.JOURNAL_BED)).rotate((0,-90,0))),
        saddle=corner(c.saddle_seat(p, solid("left_encoder_retainer"))),
    )
    h["keys"] = shell.to_world(p,lay,fasteners.keys_in_place(p,solid("plate_key")))
    h["clamps"] = corner(fasteners.clamps(p, solid("left_corner_clamp")))
    installed = upper_lock.in_place(solid("left_corner_bridge"), solid("left_corner_latch"))
    h.update({k: corner(m) for k, m in installed.items()})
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


def macro_clearance(rep, p, lay, h, local, cap):
    """Gauge SK4 against the entire allowed card stack, not only nominal pin tails."""
    from .interfaces import encoder_solder
    from .rear_checks import travel
    import shapely as sh

    k, = (key for key in c.keys(p) if key.kind == "macro")
    module, frame = local(h["corner_module"]), local(h["control_frame"])
    bar = cap.rotate((0, 180, k.rot)).translate((k.u, k.v, p.corner_sink))
    a, b, _, u, v, _ = bar.bounding_box()
    rep.expect(np.allclose([a, b, u, v], [-24.161, -21.86, -8.64, 11.86], atol=.001), "マクロキーの外形")
    section = geom.planar_slice(frame, -.05)
    throat, = (sh.Polygon(q) for q in section.interiors if sh.Polygon(q).contains(sh.Point(k.u, k.v)))
    mouth = geom.section(np.asarray(sh.orient_polygons(throat).exterior.coords)[:-1])
    clearance = throat.exterior.distance(sh.Polygon(bar.project().to_polygons()[0]))
    visible = mouth - bar.project()
    shelf = (visible ^ module.slice(.00001)).area()
    sw, low = parts.switch(p, 0)
    fixed = sw + low - parts.stem(p, 3.) + geom.union_all(parts.legs(p))
    sk4 = fixed.rotate((0, 180, k.rot + k.turn)).translate((k.u, k.v, p.corner_sink))
    # The inclined rear wall uncovers a narrow strip along the switch seat.
    # Bound that strip separately and check for daylight past the fitted switch.
    opening = visible - module.project()
    holes = (opening - sk4.project()).area()
    rep.expect(opening.area() <= .02 * p.hole and (opening - k.square(p.hole)).area() < .0005,
               "マクロキーの裾とスイッチ座のすき間")
    rep.expect(clearance >= .82 - 1e-5 and shelf + holes < .0005 and throat.area > 500, "マクロ窓の余裕と棚・穴")
    rep.add(f"- マクロ窓の余裕 {clearance:.3f} mm、座の開口 {opening.area():.3f} mm²、"
            f"スイッチ装着後の棚と貫通穴の正面投影 {shelf:.2f} / {holes:.2f} mm²。")

    sk4 += c.sockets(p.with_(corner_keys=tuple(key for key in p.corner_keys if key[1] == "macro")))
    # The encoder seat stays fixed. The solder side moves along -X by 0.08 mm.
    q = p.with_(encoder_board=(*p.encoder_board[:2], 1.54))
    transform = c.encoder_transform(q)
    solder = travel(geom.move(encoder_solder(), *transform), 0, -.08, 0.)
    body = geom.move(f.patch(0, 0, 12.4, 13.2, 1.54, 7.34) + f.patch(0, 0, 14., 2., 1.54, 7.14), *transform)
    fillet, housing = sk4.min_gap(solder, 6), sk4.min_gap(body, 6)
    rep.expect(fillet >= .65 and housing >= 2., f"SK4とはんだ・EC12Eのすき間 {fillet:.3f} / {housing:.3f} mm")
    rep.add(f"- 05L厚1.54〜1.62 mmでSK4から高さ2.2 mmのはんだまで {fillet:.3f} mm、EC12Eまで {housing:.3f} mm。")

    card = h["corner_pcb"] + h["corner_sockets"]
    hooks = card.min_gap(h["control_frame"], 3.)
    rep.expect(hooks >= .35, "04Lと裏爪")
    rep.add(f"- 04Lと八角枠の爪のすき間 {hooks:.3f} mm。")
    # 01L MAIN, 20dd3477: bound both B.CrtYd rectangles about their origins.
    # Extend 12 mm below the board for the vertical plugs and strain relief.
    for name, x, y, angle, w, d in (("J1", 39.70, 10.90, 146, 9.01, 9.10),
                                    ("J4", 39.45, -11.30, 173, 11.80, 5.20)):
        plug = geom.prism(geom.rect(x, y, w, d, angle), -p.seat_t - p.pcb_t - 12, -p.seat_t)
        plug = shell.to_world(p, lay, plug)
        gap = card.min_gap(plug, 70)
        hit = abs((card ^ plug).volume())
        rep.expect(gap >= 15 and hit < .0005, f"04Lと01L {name}")
        rep.add(f"- 04Lと01L {name}のすき間 {gap:.3f} mm、干渉 {hit:.3f} mm³。")
    for sites, z in ((p.corner_screws, upper_lock.BOSS_TOP), (p.retainer_screws, 13.3)):
        for xy in sites:
            wall = fasteners.shaft(6.15, z-4.849, z-.001, xy) - fasteners.shaft(3.745, z-5, z, xy)
            rep.expect(abs((wall - module).volume()) < .0001, f"04aのボス {xy} の周壁が1.20 mm未満")


def voice_fit(rep, p, cap, frame, module):
    """Gauge the installed slope and the two webs from actual STL sections."""
    from . import keycaps, left_sections
    from .control_frame import LIP_BEVEL

    k, = (k for k in c.keys(p) if k.kind == "voice")
    rep.expect(keycaps.kind(k) == "voice" and (k.rot + k.turn) % 360 == 90, "SK3の向きとキャップ")
    installed = cap.rotate((0, 180, k.rot)).translate((k.u, k.v, p.corner_sink))
    face = frame.bounding_box()[2]
    # Locate the end of the entry chamfer by probing just outside the straight wall.
    x = k.u + k.cap_w/2 + p.control_clearance + .0001
    lip = frame.ray_cast((x, k.v, -3), (x, k.v, 0))
    heights = []
    for y in np.linspace(k.v - 7, k.v + 7, 29):
        hits = installed.ray_cast((k.u, y, -10), (k.u, y, 0))
        heights.append(-hits[0].position[2] if hits else -np.inf)
    rep.expect(np.all(np.diff(heights) > 0) and heights[0] + face >= p.travel_max + p.sw_stem_tol + .25, "音声キーの傾斜と出代")
    rep.expect(lip and abs(lip[0].position[2] - face - p.layer - LIP_BEVEL / .65) < .003,
               "音声キーの開口リップ")
    if lip:
        for title, z in (("外周面", face), ("開口リップ", lip[0].position[2])):
            rep.add(f"- 音声キーの{title}からの出代は奥 {heights[-1]+z:.3f}、中央 {heights[14]+z:.3f}、"
                    f"ドラム側 {heights[0]+z:.3f} mm（中央から前後7 mm）。")
    # A bounding rectangle alone would include the two nearby click windows.
    # 窓の内側の裏面は1層下がる。開口は残る板厚の中で測る。
    voids = (geom.rect(k.u, k.v, 32, 20) - frame.slice(-.05 - upper_lock.SEAT_RELIEF)).decompose()
    throat = max(voids, key=lambda q: q.area(), default=CrossSection())
    bounds = c.cap_window(p,k).bounds()
    shelf = ((throat - installed.project()) ^ module.slice(.00001)).area()
    rep.expect(np.allclose(throat.bounds(), bounds, atol=.001) and shelf < .0005, "音声キーの窓と棚")
    try:
        minimum = left_sections.bezel_layers(frame.translate((0, 0, HEIGHT)), p)
        rep.add(f"- マクロ・音声窓と外周、裏爪の全断面の最小肉厚 {minimum:.3f} mm。")
    except ValueError as error:
        rep.expect(False, str(error))
    webs, missing, lost, (neck, _) = left_sections.layer_webs(frame.translate((0, 0, HEIGHT)), p)
    width = min((w for w, z in webs), default=0)
    rep.expect(min(width, neck) >= .84 - 1e-5 and not missing and lost <= .05, "八角枠の肉厚")
    rep.add(f"- 音声キーの窓は {bounds[2]-bounds[0]:.2f} × {bounds[3]-bounds[1]:.2f} mm、棚の露出 {shelf:.2f} mm²。"
            f"八角枠の穴と外周・穴同士の最短距離 {width:.3f} mm、消失した独立片 {missing} 個。")


def voice_support(rep, p, module):
    """Check the STL in module coordinates, including both shoulders behind the PCB."""
    import shapely as sh

    key, = (k for k in c.keys(p) if k.kind == "voice")
    centre = sh.Point(key.u, key.v)
    # The entrance clears the 15 mm flange, then narrows over three print layers.
    # Require a closed ring even on the taper, and the full square at both clip gauges.
    depths = (.01, *np.arange(.1, p.clip_t, .1), p.clip_t / 2, p.clip_t - .05, p.clip_t - .01)
    for depth in np.unique(np.round(depths, 4)):
        z = p.corner_sink + depth
        section = geom.planar_slice(module, z)
        holes = [sh.Polygon(r) for part in sh.get_parts(section) for r in part.interiors]
        hole = next((h for h in holes if h.contains(centre)), None)
        half = p.hole / 2 + .56 * max(0, 1 - depth / .6)
        square = sh.box(key.u - half, key.v - half, key.u + half, key.v + half)
        rep.expect(hole is not None and hole.boundary.hausdorff_distance(square.boundary) < .001
                   and section.covers(square.buffer(.85).difference(square.buffer(.001))),
                   f"音声キーの穴と連続した枠 z={z:.2f} mm")

    # Follow the two sloping walls across the PCB pocket. Requiring the complete
    # volume prevents a slit between sampled planes from passing the width checks.
    rib = geom.section([(10.8, 25.6), (12.8, 25.6), (7.4, 31), (5.4, 31)])
    wall = geom.prism(rib, 3.9, 13.)
    for side in (-1, 1):
        target = wall if side > 0 else wall.mirror((1, 0, 0))
        rep.expect(abs((target - module).volume()) < .001, f"音声キーの斜めの補強壁 x側 {side:+d}")

    # At the front the cap skirt passes between the seat and each shoulder.
    # Behind it the centre and both sides must all carry material.
    y = key.v + 5.99
    widths = []
    for z in (1.7, 2.5, 3.21, 3.9, 4.55, 5.3, 5.5, 8.5, 12.9):
        section = geom.planar_slice(module, z)
        rep.expect(section.covers(sh.box(-6, 30.9 if z < p.corner_sink else 31, 6, upper_lock.LEDGE_Y - .01)), f"音声キー上側の中央 z={z:g} mm")
        front = z < p.corner_sink
        station = 26. if front else y
        for side in (-1, 1):
            line = sh.LineString([(side * 5, station), (side * 13, station)])
            width = max((q.length for q in sh.get_parts(section.intersection(line))), default=0.)
            rep.expect(width >= (1.2 if front else 2.), f"音声キーの肩 z={z:g} mm、幅 {width:.3f} mm")
            if not front:
                widths.append(width)
    cross = geom.planar_slice(module.rotate((90, 0, 0)), y)
    areas = []
    for side in (-1, 1):
        cut = cross.intersection(sh.box(0, -13.3, side * 12, 0))
        areas.append(max((part.area for part in sh.get_parts(cut)), default=0.))
    rep.expect(min(areas) >= 28., "音声キー上側の左右の連結断面積")
    rep.add(f"- 音声キー上側の連結断面（y={y:.2f} mm）は左右各 {areas[0]:.2f}／{areas[1]:.2f} mm²、"
            f"合計 {sum(areas):.2f} mm²。座面から背面までの測定点で最小幅 {min(widths):.2f} mm。")


def edge_press(rep, bar, key, obstacles):
    """Rock about the foot of the cross when pressing either end of the bar."""
    pivot = np.array([key.u, key.v, bar.bounding_box()[5]])
    worst = 0.
    for angle in (-3., 0., 3.):
        tilted = bar.translate(-pivot).rotate((0, angle, 0)).translate(pivot)
        for travel in np.linspace(-.15, 3.60, 26):
            cap = tilted.translate((0, 0, travel))
            worst = max(worst, *(abs((cap ^ part).volume()) for part in obstacles))
    rep.expect(worst < .0005, f"音声キー端押しで干渉 {worst:.5f} mm³")
    rep.add(f"- 音声キーの両端を押したとき（±3°、26段階）の最大干渉 {worst:.3f} mm³。")


def wire_metrics(path):
    ds = np.diff(path, axis=0)
    lengths = np.linalg.norm(ds, axis=1)
    # Circumradius of each consecutive three-point section of the centreline.
    doubled_area = np.linalg.norm(np.cross(ds[:-1], ds[1:]), axis=1)
    radii = lengths[:-1] * lengths[1:] * np.linalg.norm(ds[1:] + ds[:-1], axis=1)
    return lengths, radii / (2 * np.maximum(1e-14, doubled_area))


def dial_access(rep, p, wheel, frame, module):
    """Measure the delivered solids in the corner frame. The mounting face is z=0.

    The thumb needs the drum above the caps at rest, and clear of them when a click is held down.
    """
    rot, origin = c.dial_frame(p)
    vertices = (wheel.to_mesh64().vert_properties[:, :3] - origin) @ rot
    radius = np.linalg.norm(vertices[:, :2], axis=1).max()
    low, top = vertices[:, 2].min(), vertices[:, 2].max()
    tip = radius * np.linalg.norm(rot[2, :2]) - origin[2]
    face = frame.bounding_box()[2]
    projection = tip + face
    rep.expect(abs(radius - p.dial_d / 2) < .003 and np.allclose([low, top], [p.dial_t - p.dial_w, p.dial_t], atol=.001),
               "ドラムの山先と幅が設計値に一致する")
    rim = max(parts.keycap(p, k).bounding_box()[5] for k in c.clicks(p)) - p.corner_sink
    proud = tip - rim
    rep.expect(projection >= 6.0, f"ドラムの山先の出代不足 {projection:.3f} mm")
    # V1 raises the highest rim by 0.668 mm on the unchanged 35° module.
    rep.expect(abs(proud - 1.90) <= .01, f"クリックの縁とドラムの山先の段差 {proud:.3f} mm")

    def aperture(z):
        # The closed hole round the drum, excluding the key windows.
        holes = (geom.rect(p.dial_x, p.dial_y, 11.5, 34) - frame.slice(z)).decompose()
        return max(holes, key=lambda h: h.area(), default=CrossSection())

    # The shallow relief behind the slot is hidden, so take the throat in front of it.
    throat, mouth = aperture(-p.dial_body_relief - .05), aperture(face + .00001)
    shelf = (throat ^ module.slice(.00001)).area()
    rep.expect(throat.area() > 100 and shelf < .0005, f"窓内に露出したモジュールの棚 {shelf:.5f} mm²")
    # The frame passes over the widest chord, so the reveal is measured at the throat.
    chord = wheel.slice(-.00001).bounds()
    lip = np.array(throat.bounds())
    reveal = np.abs(lip - chord)
    rep.expect(reveal.min() >= .75 and reveal[[0, 2]].max() <= 1.101, f"ドラムと窓のすき間 {reveal.round(3)}")
    bevel = np.array(mouth.bounds()) - lip
    rep.expect(np.ptp(np.abs(bevel)) < .002 and abs(bevel[2] - control_frame.LIP_BEVEL) < .002, "窓の面取りの幅が四辺でそろう")
    rep.add(f"- ドラムの山先は八角枠の外周面から {projection:.2f} mm、クリックの縁から {proud:.2f} mm（押し切ると "
            f"{proud + p.sw_travel:.2f} mm）。窓とのすき間は左右 {reveal[[0, 2]].min():.2f} mm、窓内の棚の露出 {shelf:.2f} mm²。")


def running_clearance(rep, p, gap):
    from .encoder_tilt import RIM_LIMIT

    residual = gap - p.dial_radial_gap - np.sqrt(2) * p.card_gap - RIM_LIMIT
    rep.add(f"- 回転時の最短距離 {gap:.3f} mm。軸穴の片寄り、基板の対角ずれ、"
            f"5 Nでの外周変位上限 {RIM_LIMIT:.2f} mmを引くと {residual:.3f} mm。")
    rep.expect(residual >= .50, f"公差と5 Nの荷重を含む回転すき間不足 {residual:.3f} mm")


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
        "corner_bridge",
        "corner_latch",
        "clamps",
        "rear_pcb",
        "wheel",
        "encoder",
        "encoder_leads",
        "saddle",
        "journal",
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
        v = abs(common.volume())
        worst = max(worst, v)
        rep.expect(v < 0.0005, f"左 {a} × {b} {v:.5f} mm³")
    rep.add(f"- 組み付けた全組合せの最大干渉 {worst:.3f} mm³。")
    corner_caps(rep, p, stl, files, read)
    module = local(h["corner_module"])
    voice = read(stl / files["keycap_voice"])[1]
    voice_fit(rep, p, voice, local(h["control_frame"]), module)
    macro_clearance(rep, p, lay, h, local, read(stl / files["keycap_macro"])[1])
    key, = (k for k in c.keys(p) if k.kind == "voice")
    bar = voice.rotate((0, 180, key.rot)).translate((key.u, key.v, p.corner_sink))
    edge_press(rep, bar, key, [module, local(h["control_frame"]), local(h["corner_switch"]),
                               local(h["click_caps"]), local(h["base"])])
    room = local(h["base"])
    stiffness = encoder_loads(
        rep,
        p,
        r,
        {
            k: local(h[k])
            for k in ("corner_module", "corner_pcb", "encoder", "saddle", "wheel")
        },
    )
    from . import left_sections

    left_sections.inspect(rep, read(stl / files["left_corner_module"])[1], p, True)
    left_sections.inspect(rep, read(stl / files["left_encoder_retainer"])[1], p, False)
    rep.expect(abs(module.bounding_box()[2]) < 0.0001, "ベゼル段差0.00 mm")
    # Sunk seats. Measure the webs between the holes, the drum slot and the latch pockets.
    sink = p.corner_sink
    voice_support(rep, p, module)
    # The lower click has an open corner relief up to z=4.26. Measure
    # all three webs above it as well as the full voice seat checked above.
    face = module.slice(sink + p.clip_t - .05)
    face_webs = []
    kks = c.keys(p)
    cap_shapes = []
    for k in kks:
        # At SK4 the non-clipping X side opens into the solder pocket at
        # z=4.20. Gauge the closed ring just below, then both ±Y clips to full height.
        contours = (module.slice(4.15) if k.kind == "macro" else face).to_polygons()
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
        rep.expect(web >= 0.85, f"{k.name}の枠・段間橋・留め爪の座まで {web:.3f} mm")
        face_webs.append(web)
        # Follow the actual pair of clips. The clicks are rotated 90 degrees,
        # so their lateral wall beside the solder pocket is not a clip seat.
        for side in (-1, 1):
            offset = geom.rot_z(k.rot + c.switch_turn(k)) @ [side * (p.hole / 2 + .4), 0, 0]
            q = np.array([k.u, k.v, sink - 1.0]) + offset
            hits = module.ray_cast(q, q + [0, 0, 3])
            t = hits[1].position[2] - sink if len(hits) >= 2 else 0
            lip = hits[1].position[2] - hits[0].position[2] if len(hits) >= 2 else 0
            rep.expect(abs(t - p.clip_t) < .002 and p.sw_clip > t and lip >= 1., f"{k.name}の爪の掛かり")
        # The housing stops on the board, so the 45 degree ring must not hold it up.
        ring = geom.prism(k.square(p.sw_flange + .08), sink - .5, sink)
        rep.expect(abs((ring ^ module).volume()) < .0005, f"{k.name}の筐体が座の斜面に乗り上げる")
        cap_shapes.append(
            parts.keycap(p, k)
            .rotate((0, 180, k.rot))
            .translate((k.u, k.v, sink + p.travel_max + p.sw_stem_tol))
        )
    rep.add(
        f"- スイッチ穴と隣の穴・留め爪の座・外周との最短肉厚 {min(face_webs):.3f} mm。"
    )
    sw, _ = parts.switch(p, p.sw_height_tol)
    real_sw = geom.union_all(
        (sw - parts.stem(p).translate((0, 0, -3)))
        .rotate((0, 180, k.rot + c.switch_turn(k)))
        .translate((k.u, k.v, sink))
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
        f"- クリックの上下のピッチ {abs(c.clicks(p)[0].v-c.clicks(p)[1].v):.2f} mm、隣のキャップまで {min_caps:.3f} mm。公差端での押し切り余裕 {spare:.3f} mm。"
    )
    wheel_r, wheel_o = c.dial_frame(p)
    axis = r @ wheel_r[:, 2]
    dial_access(rep, p, local(h["wheel"]), local(h["control_frame"]), module)
    # Circumscribe both rotating solids, independently of the indexed tooth position.
    obstacles = union(("corner_module", "control_frame", "base", "saddle", "voice_cap", "click_caps",
                       "corner_pcb", "corner_sockets", "encoder_leads"))
    gaps, hits = [], []
    segments = 768
    cylinder = lambda d, low, high: Manifold.cylinder(
        high - low, d / (2 * np.cos(np.pi / segments)), circular_segments=segments).translate((0, 0, low))
    bottom = p.dial_t - p.dial_w
    for rotor, inner, low, high in ((cylinder(p.dial_d, bottom, p.dial_t), p.dial_bore, bottom, 0.),
                                    (cylinder(p.dial_hub_d, -p.dial_engagement, 0.),
                                     p.dial_axle_d + 2 * p.dial_radial_gap, -p.dial_engagement, 0.)):
        swept = geom.move(geom.move(rotor, wheel_r, wheel_o), r, o)
        gaps.append(swept.min_gap(obstacles, 3))
        bore = Manifold.cylinder(high - low + .01, inner / 2, circular_segments=64).translate((0, 0, low - .01))
        outside = geom.move(geom.move(rotor - bore, wheel_r, wheel_o), r, o)
        hits.append(abs((outside ^ h["encoder"]).volume()))
        # Include every angular position when withdrawing the rotor or cover.
        # With the tessellated sphere, .31 mm covers the .305 mm error budget.
        removal = geom.move(rotor.minkowski_sum(Manifold.sphere(.31, 48)), wheel_r, wheel_o)
        for distance, fixed in ((32, module), (90, local(h["control_frame"]))):
            path = Manifold.batch_hull([removal, removal.translate((0, 0, distance))])
            hits.append(abs((path ^ fixed).volume()))
    # The rim turns round the body of the encoder.
    rim = cylinder(p.dial_d, bottom, 0.) - Manifold.cylinder(p.dial_w + 1, p.dial_bore / 2, circular_segments=192).translate((0, 0, bottom - .5))
    body = geom.move(local(h["encoder"]), wheel_r.T, -wheel_r.T @ wheel_o)
    # The inner wall, fillet and annular web are surfaces of revolution.
    # Include the actual printed web outside the shaft seating boss.
    web = geom.move(local(h["wheel"]), wheel_r.T, -wheel_r.T @ wheel_o)
    web -= cylinder(p.dial_hub_d + .01, bottom - 1, p.dial_t + 1)
    inside = min(web.min_gap(body, 5), rim.min_gap(body, 5))
    rep.add(f"- ドラムの内面からエンコーダーの胴と小基板まで最短 {inside:.3f} mm。")
    running_clearance(rep, p, min(*gaps, inside))
    rep.expect(abs(axis[2]) < 1e-9 and max(hits) < .0005, "水平な軸でのドラムの全回転と着脱")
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
            "corner_bridge",
            "corner_latch",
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


PRELOAD = 45.  # assumed residual clamping force per screw (N), verify on the bench


def bearing_pressure(rep, label, body, z, sites, reaction, limit):
    # Intersect the underside of each actual head with the seat just below
    # it. This excludes the gabled bore and any missing edge material.
    section = body.slice(z - .001)
    area = min((section ^ fasteners.disc(xy, fasteners.HEAD_D)).area() for xy in sites)
    pressure = (PRELOAD + reaction) / area if area > 0 else np.inf
    rep.expect(pressure <= limit, f"{label}のねじ頭の面圧")
    rep.add(f"- {label}のねじ頭の最小座面 {area:.3f} mm²、軸力{PRELOAD:g} Nと反力{reaction:.2f} Nで"
            f"平均面圧 {pressure:.2f} MPa（上限{limit:.2f} MPa）。")


def encoder_loads(rep, p, rot, local):
    """Load path: drum web, shaft, card, bar of the retainer and its two M2 x 6.

    The thumb pushes radially into the case or along the teeth, both in the plane of the card. The
    travel is the FEM of the retainer plus the FEM of the drum (encoder_tilt). The web is a round
    plate clamped at the hub and tilted by the offset of the load.
    """
    from . import encoder_tilt as et

    enc, saddle, board = (local[k] for k in ("encoder", "saddle", "corner_pcb"))
    module = local["corner_module"]
    re, oe = c.encoder_transform(p)
    card = lambda m: geom.move(m, re.T, -re.T @ oe)
    stiffness = et.elastic(p, card(saddle)), et.drum_compliance(p)
    (C, x0, _), (D, point) = stiffness
    force = 15.0
    # Assume that the thumb sits up to 1.5 mm off the centre of the drum.
    arm = p.dial_w / 2 - p.dial_t / 2 + 1.5
    web = 6 * force * arm / (np.pi * p.dial_hub_d / 2) / p.dial_t ** 2
    # Hollow shaft (Alps STEP): bending at its shoulder and the torque of a blocked drum.
    rad, bore = p.dial_axle_d / 2, p.dial_socket_d / 2
    modulus = np.pi * (rad**4 - bore**4) / (4 * rad)
    lever = abs(p.dial_t - p.dial_w / 2 + p.encoder_tip - p.encoder_shoulder)
    bend, torque = force * lever / modulus, force * p.dial_d / 2 / (2 * modulus)
    shaft = np.hypot(bend, np.sqrt(3) * torque)
    rep.add(f"- 親指で15 Nをかけたとき、ドラムの円板の曲げ {web:.2f} MPa（幅の中心から1.5 mmずれた荷重）、"
            f"EC12Eの軸 {shaft:.2f} MPa。ドラムの駆動腕は {p.dial_d / 2:.1f} mm、1ノッチで {np.pi * p.dial_d / 24:.2f} mm。")
    # Short-term PLA reference 50 MPa / 3 for the web and printed seat.
    # Retain the stricter 10 MPa screen for the purchased shaft
    # (no assumption about the shaft material or its rated load).
    rep.expect(web <= 50 / 3 and shaft <= 10, "ドラムの円板と軸の応力")
    # One lug takes the direct load plus the couple at the two screws.
    mounts = np.asarray(p.retainer_screws)
    span = np.linalg.norm(mounts[1] - mounts[0])
    lever = np.linalg.norm(c.dial_centre(p)[:2] - mounts.mean(axis=0)) + p.dial_d / 2
    seat_z = parts.ball_cup_flange_top_z(p) + p.retainer_grip
    bearing_pressure(rep, "押さえ", saddle, seat_z, mounts, force * (1 + lever / span), 50 / 3)
    max_pull = 0.
    ears = np.asarray(c.ear_sites(p))
    centre = np.r_[ears.mean(axis=0), 0.]
    gap = abs(np.diff(ears[:, 0])[0])
    for label, direction in (("奥", (0, -1., 0)), ("回転の正", (1., 0, 0)), ("回転の負", (-1., 0, 0)),
                             ("手前（使う人の側）", (0, 0, 1.)), ("右（クリックの側）", (0, 0, -1.))):
        push = force * np.asarray(direction)
        axis = re @ np.asarray(direction)
        rim = point if direction[2] == 0 else point + [0., 0., np.sign(direction[2]) * (p.dial_w / 2 - 1)]
        mount, _ = et.rim_response(C, x0, rim, push)
        drum = float(np.linalg.norm(D @ push))
        delta = mount + drum
        play = min(fc.first_hit(enc, body, lambda m, t: m.translate(t * axis), 2) for body in (board,))
        room = fc.first_hit(local["wheel"], module, lambda m, t: m.translate(t * axis), 2)
        # In-plane pushes load the card screws in shear and friction. Sideways pushes pry the card.
        moment = np.cross(rim - centre, push)
        pull = abs(moment[1]) / gap + abs(moment[0]) / et.PRY / 2 + max(push[2], 0.) / 2
        max_pull = max(max_pull, pull)
        # Linear FEM: 15 N permits 3 times the 5 N operating travel.
        rep.expect(delta < min(play, room, et.RIM_LIMIT * force / et.FORCE), f"ドラム{label}の荷重で基板や受けに当たらない")
        rep.expect(pull / 5 < PRELOAD, "小基板のネジの残留軸力")
        rep.add(f"- ドラムを{label}へ押すと、5／15 Nの弾性変位 {delta / 3:.3f}／{delta:.3f} mm"
                f"（押さえ {mount:.3f} mm、ドラム {drum:.3f} mm）。基板まで {play:.3f} mm、受けまで {room:.3f} mm。"
                f"横に3 Nで押したときの小基板のネジ1本の引張は {pull / 5:.1f} N。" if direction[2] else
                f"- ドラムを{label}へ押すと、5／15 Nの弾性変位 {delta / 3:.3f}／{delta:.3f} mm"
                f"（押さえ {mount:.3f} mm、ドラム {drum:.3f} mm）。基板まで {play:.3f} mm、受けまで {room:.3f} mm。")
    # Use the same 50/3 MPa screen on the card as a design assumption,
    # not a material rating for the laminate.
    bearing_pressure(rep, "小基板", card(enc), p.encoder_board[2], ears, max_pull, 50 / 3)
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
            keys = [(k.name, origin + rot @ [k.u, k.v, p.corner_sink - parts.cap_heights(p, k)[1]]) for k in c.keys(p)]
            # Apex of the drum. The thumb pushes it into the case and along the bezel.
            outward = geom.unit(np.r_[-normal[:2], 0.0])
            rim = origin + rot @ (c.dial_centre(p) - [0., 0., p.dial_d / 2])
            keys.append(("ドラム", rim))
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
                f"左クリックの法線方向で {click:.2f} N、音声キーの法線方向で {voice:.2f} N、"
                f"ドラムの水平方向で {dial:.2f} N、主キー面で {main:.2f} Nです。"
            )


def min_slide(mass, directions, mu):
    # Horizontal force balances friction with the direction-dependent normal reaction.
    denom = np.linalg.norm(directions[:, :2], axis=1) + mu * directions[:, 2]
    return mu * mass * 9.81e-3 / max(denom)


def card_access(rep, p, enc, retainer, inserts, board):
    """In the card frame, remove the card from the bar on the bench, without the leads or the drum."""
    from .rear_checks import travel

    outline = c.card_outline(p)
    hole = geom.union_all(fasteners.disc(q, p.m2_clear_d) for q in c.ear_sites(p))
    card = outline - hole
    actual = enc.slice(.8)
    error = (actual - card).area() + (card - actual).area()
    w, d, _ = p.encoder_board
    lo, hi = np.array(outline.bounds()).reshape(2, 2)
    rep.expect(error < .001 and np.allclose(hi - lo, [w, d], atol=.001) and len(outline.to_polygons()[0]) == 4,
               "小基板が長方形で、穴の位置が設計値に一致する")
    edge = min(min(np.abs(np.r_[q - lo, hi - q])) for q in np.asarray(c.ear_sites(p))) - p.m2_clear_d / 2
    rep.expect(edge >= 1.0, f"小基板のねじ穴から縁まで {edge:.3f} mm")
    fixed = retainer + inserts
    populated = enc ^ geom.box(-15, 15, -30, 15, p.pcb_t, 20)
    sweep = travel(populated, 2, 1.44 - p.pcb_t, 25 + 1.85 - p.pcb_t)
    body = geom.prism(geom.grow(outline, .30, True), 0, 1.85 + 25) + sweep
    hit = abs((body ^ fixed).volume())
    rep.expect(hit < .0005, f"小基板の着脱 {hit:.6f} mm³")
    gap = enc.min_gap(board, 2.)
    rep.expect(.25 <= gap, f"小基板とコーナー基板の距離 {gap:.4f} mm")
    # The two front feet of the body overhang the front edge of the card.
    over = p.encoder_whd[1] / 2 - hi[1]
    rep.expect(over < 4.6, "EC12Eの胴が小基板の前縁から出る量")
    rep.add(f"- 小基板は {w:g} × {d:g} mm の長方形、ねじ穴から縁まで {edge:.3f} mm。インサートを入れた押さえから25 mm抜くとき"
            f"（板厚1.44〜1.85 mm、外形片側+0.30 mm）の干渉 {hit:.3f} mm³。コーナー基板まで最短 {gap:.3f} mm。"
            f"EC12Eの胴は小基板の前縁から {over:.2f} mm出る。")


def seating_order(rep, module, saddle, foot):
    def clearance(body):
        return fc.first_hit(body, foot, lambda m, t: m.translate((0, 0, t)))

    play, gap = clearance(module), clearance(saddle)
    # Reserve 0.15 mm per printed face for differential error after seating.
    rep.expect(gap - play >= .30, "03aの支柱にモジュールが先に着座する")
    rep.add(f"- 03aの支柱までモジュールは {play:.3f} mm、押さえは {gap:.3f} mm。"
            f"着座後に押さえと支柱の間に {gap - play:.3f} mm残る。")
    return play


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

    play = seating_order(rep, module, local(h["saddle"]), foot)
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
    obstacles = union(("wheel", "journal", "voice_cap", "click_caps", "corner_switch", "corner_pcb", "saddle",
                       "foot", "clamps", "corner_bridge", "encoder", "corner_legs", "corner_sockets", "encoder_leads"))
    screws = geom.union_all(j.screw() for j in fasteners.joints(p, lay))
    inspect(rep, p, frame, module, local(h["base"]), local(obstacles + screws), local(h["corner_latch"]))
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
            "corner_bridge", "corner_latch",
            "encoder",
            "encoder_leads",
            "saddle",
            "wheel",
            "journal",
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
        "corner_bridge",
        "encoder",
        "encoder_leads",
        "wheel",
        "journal",
        "saddle",
        "corner_switch",
        "corner_legs",
    )
    ear_joints = [j for j in fasteners.joints(p, lay) if j.group == "エンコーダー基板"]
    ears = geom.union_all(j.screw() for j in ear_joints)
    inserts = geom.union_all(j.brass(p) for j in ear_joints)
    # Release the tongue before removing the outer frame. The three screws
    # and their inserts stay with the module during withdrawal.
    bolts = [j for j in fasteners.joints(p, lay) if j.group in ("コーナー基板", "上部かんぬき")]
    lock = geom.union_all(j.screw() + j.brass(p) for j in bolts)
    opened = h["corner_latch"].translate(r[:, 1] * upper_lock.TRAVEL[0])
    attached = union(hardware) + ears + inserts + lock + opened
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
    blocked = max(abs((lifted.translate(t * exit_axis) ^ moving).volume()) for t in range(0, 91, 5))
    rep.expect(blocked > .01, "メイン基板を残した旧手順の干渉を検出")
    rep.add(f"- メイン基板を残すと取り出す途中で {blocked:.3f} mm³ 干渉。先にプレートとメイン基板を外す。")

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
    # The caps are sunk into the module, so they can stay on while it leaves the window.
    rep.expect(peak < .0005, f"角のキャップを付けたままのモジュールの取り出し {peak:.4f} mm³")
    rep.add(f"- 八角枠を外せば、角のキャップ4個を付けたままモジュールを取り出せる。アッパーケースとの最大干渉 {peak:.3f} mm³。")

    # The following operations take place on the bench with the casing removed.
    loose_board = local(board)
    electronics = local(union(("encoder", "encoder_leads", "wheel", "journal")))
    saddle = local(h["saddle"])
    back = np.array([0., 0., 1.])
    # REV.0: the card is screwed to the retainer, so they leave together.
    from .rear_checks import travel
    ears, inserts = local(ears), local(inserts)
    re, oe = c.encoder_transform(p)
    card = lambda m: geom.move(m, re.T, -re.T @ oe)
    card_access(rep, p, card(local(h["encoder"])), card(saddle), card(inserts), card(loose_board))
    # Sweep the empty frame in reverse once. The keyed switches and the unplugged
    # 8-way lead are off the bench. Both ends of the 3-way lead travel together.
    fixed = travel(module, 2, -32, 0)
    stack = saddle + inserts + ears + electronics + loose_board
    hit = abs((stack ^ fixed).volume())
    rep.expect(hit < .0005, f"左モジュールの一式の連続着脱 {hit:.6f} mm³")
    rep.add(f"- 8極線をよけ、スイッチ4個、押さえのM2×6と背当て板を外す。"
            f"押さえ・インサート・M2×5・小基板・EC12E・ドラム・手前軸受・3芯・コーナー基板・ソケットを"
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
