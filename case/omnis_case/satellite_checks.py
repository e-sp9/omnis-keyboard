"""Independent gauges for the production satellites and the Alps EC12E-085 drawing.

The gauges intentionally don't derive acceptance limits from generated parts.
All contacts are checked after converting printed STL meshes back to assembly.
"""

import numpy as np

from . import fasteners as b, fixtures as f, geom as g, harness, left_corner as c, pcb, shell
from .interfaces import EPS, local


def volume(a, b):
    return abs((a ^ b).volume())


def detects(rep, condition, label):
    rep.expect(condition, "衛星基板の境界試験で見逃し " + label)
    rep.add(f"- 境界試験　{label}　" + ("検出" if condition else "見逃し"))


def board_margins(p):
    """Minimum material to the routed contour, in each board's own frame.

    Use the actual Rev C drills here. The interference models have larger
    gauge holes and use the switch contacts instead of the collar centres.
    Points and line segments with a radius describe exact circles and slots.
    """
    from shapely import LineString, Point, Polygon, box

    outline = Polygon(c.board_outline(p).to_polygons()[0])
    card = Polygon(c.card_outline(p).to_polygons()[0])
    result = {}

    def measure(board, group, shape, radius=0.):
        edge = board.boundary.distance(shape) - radius if board.covers(shape) else -np.inf
        result[group] = min(edge, result.get(group, np.inf))

    def pad(x, y, w, d):
        return box(x-w/2, y-d/2, x+w/2, y+d/2)

    for key in c.keys(p):
        rot = g.rot_z(key.rot + c.switch_turn(key))[:2, :2]
        # F as viewed in the layout drawing: both axes reverse on the module.
        def centre(x, y):
            return [key.u, key.v] - rot @ [x, y]

        for x, y in ((8.575, -3.75), (-3.575, -5.95)):
            measure(outline, "socket", pad(*centre(x, y), 2.60, 2.60))
        for x, y, d in ((0, 0, 5.), (-5., 5.15, 1.6), (5., -3.75, 3.25), (0, -5.95, 3.25)):
            measure(outline, "switch", Point(centre(x, y)), d/2)
    for site in p.corner_screws:
        measure(outline, "clamp", Point(site), (p.insert_boss_d + .4)/2)
    for site in p.corner_locators:
        measure(outline, "locator", Point(site), p.dowel_d/2 + p.dowel_gap)

    # Eight through holes centred on the harness exit. Bound rounded pads by
    # their full rectangle so the check also covers the square first pad.
    x, y = p.corner_fpc[:2]
    for i in range(8):
        u = x + (i-3.5)*1.27
        measure(outline, "harness", pad(u, y, 1.1, 1.1))
        measure(outline, "harness_drill", Point(u, y), .30)
    for x, y in zip(p.corner_lead_x, p.encoder_lead_y, strict=True):
        measure(outline, "corner_lead", pad(p.encoder_side*x, p.corner_lead_y, 1.3, 2.))
        measure(card, "card_lead", pad(p.encoder_side*p.encoder_lead_x, y, 2., 1.3))

    for site in c.ear_sites(p):
        measure(card, "screw", Point(site), p.m2_clear_d/2)
    for x in (-5.77, 5.77):
        axis = LineString([(x, -.90), (x, .90)])
        measure(card, "tab", axis, 1.30)
        measure(card, "slot", axis, .85)
    for x in (-2.5, 0., 2.5):
        measure(card, "terminal", pad(x, -7.5, 1.95, 1.95))
        measure(card, "terminal_drill", Point(x, -7.5), .55)
    return result


def check_edges(rep, p):
    from shapely import Point, Polygon, get_parts

    # Sweep a 2 mm wide track from the encoder tongue to the eight-way
    # header. Erosion checks the whole path, including both inside corners.
    outline = Polygon(c.board_outline(p).to_polygons()[0])
    core = outline.buffer(-1.0 + 1e-6)
    tongue = (p.encoder_side * p.corner_lead_x[1], p.corner_lead_y)
    routes = any(piece.covers(Point(tongue)) and piece.covers(Point(p.corner_fpc[:2]))
                 for piece in get_parts(core))
    rep.expect(routes, "04Lのエンコーダー配線部の首幅が2.00 mm未満")
    gaps = board_margins(p)
    for name, lands, holes in (
        ("コーナー基板", ("socket", "corner_lead", "harness"),
         ("switch", "clamp", "locator", "harness_drill")),
        ("小基板", ("tab", "terminal", "card_lead"), ("slot", "terminal_drill", "screw")),
    ):
        for label, groups, limit in (("ランド", lands, 0.85), ("穴", holes, 1.00)):
            edge = min(gaps[k] for k in groups)
            msg = f"{name}の{label}から外形まで最小 {edge:.3f} mm"
            rep.expect(edge >= limit - 1e-6, msg)
            rep.add(f"- {msg}。")


def backup(wall):
    """Both front feet need a full stop behind them, with a small assembly gap."""
    for x in (-5., 5.):
        footprint = g.rect(x, 5.85, 1., 1.)
        if volume(wall, g.prism(footprint, -.099, 0.)) > EPS:
            return False
        stop = g.prism(footprint, -.80, -.40)
        if (stop - wall).volume() > EPS:
            return False
    return True


def solder_relief(p, module):
    x, y = p.corner_fpc[:2]
    # 0.6 mm of lead and solder plus 0.2 mm of seating allowance.
    return volume(module, f.patch(x, y, 10.4, 1.5, p.corner_datum - .8, p.corner_datum)) < EPS


def router_stock(p):
    """Material left by a 2 mm end mill inside concave corners of the board."""
    import shapely as sh

    outline = sh.Polygon(p.corner_board)
    extra = outline.buffer(1., 128).buffer(-1., 128).difference(outline)
    return g.union_all(
        g.prism(g.section(np.array(sh.orient_polygons(q).exterior.coords)[:-1]),
                p.corner_datum, p.corner_datum + p.pcb_t)
        for q in sh.get_parts(extra) if q.area > 1e-9
    )


def corner(rep, p, lay, parts):
    frame = shell.ball_cup_frame(p, lay)
    module, card, enc, dial = [local(parts[k], frame) for k in ("corner_module", "corner_pcb", "encoder", "wheel")]

    # Lands of the three sockets (CPG135001S30) stay on the board and out of the walls of its pocket.
    datum = p.corner_datum
    _, pads = f.rev_c_socket(p, False)
    lands = g.union_all(pads.project().rotate(k.rot + c.switch_turn(k)).translate((k.u, k.v))
                        for k in c.keys(p))
    check_edges(rep, p)
    stock = router_stock(p)
    hit = volume(stock, module + enc + dial)
    rep.expect(hit < EPS, f"基板の内角に残る材料との干渉 {hit:.4f} mm³")
    rep.add(f"- 直径2 mmの刃で基板の内角に残る材料は {stock.volume():.3f} mm³。"
            f"モジュール、エンコーダー、ドラムとの干渉は {hit:.4f} mm³。")
    rep.expect(solder_relief(p, module), "8極線のはんだとモジュールのすき間")
    pocket = g.prism(g.grow(lands, .25, True), datum + .1, 32)
    hit = volume(pocket, module)
    rep.expect(hit < EPS, f"ソケットの組立すき間 {hit:.4f} mm³")
    rep.add(f"- 3キーのランドを0.25 mm広げた挿入域とモジュールの干渉 {hit:.3f} mm³。")

    # The housings of the switches bear on the seats. The board stays 0.15 mm away from the encoder.
    pcb = card.min_gap(enc, 2)
    rep.expect(pcb >= .25, f"コーナー基板とエンコーダーのすき間 {pcb:.3f} mm")

    transform = c.encoder_transform(p)
    wall, shaft, hub = [local(obj, transform).translate((0, 0, -p.encoder_board[2]))
                        for obj in (module, enc, dial)]
    # EC12E-085 drawing: body 12.4 x 13.2 x 5.8, snap tabs on both sides, 0.20 mm assembly room.
    body = f.patch(0, 0, 12.4 + .4, 13.2 + .4, 0, 5.8 + .2) + f.patch(0, 0, 14 + .4, 2.4, 0, 5.8)
    clear = volume(wall, body)
    rep.expect(clear < EPS, f"EC12Eの胴と受けの組立すき間 {clear:.4f} mm³")
    detects(rep, volume(wall, body.translate((.20, 0, 0))) > EPS, "EC12Eの胴の受けを0.20 mm詰めると検出")
    # The two front feet of the body stand past the edge of the card. The wall behind them is a stop.
    foot = f.patch(0, 5.85, 12.4, 1.5, -.01, .10)
    rear = [w.position[2] for x in (-5., 5.) for w in wall.ray_cast([x, 5.85, 1.], [x, 5.85, -3.])[:1]]
    rep.expect(len(rear) == 2 and backup(wall), "EC12E前側の足の裏当て")
    if rear:
        rep.add(f"- EC12Eの前側の足2か所は小基板の前縁より外にある。裏の壁まで {-max(rear):.3f} mmで、傾いたときの止めになる。")
    detects(rep, volume(wall, foot.translate((0, 0, -.5))) > EPS, "前側の足が0.5 mm沈むと壁に当たる")

    seat = hub.ray_cast([2., 0., 5.8], [2., 0., 15.])[0].position[2]
    sleeve = hub ^ b.shaft(p.dial_hub_d + .2, 5.9, 30)
    bottom = hub.ray_cast([3.45,0.,5.8],[3.45,0.,8.5])[0].position[2]
    key = hub ^ g.box(-1.6, 1.6, -1.6, 1.6, 5.8, seat-.01)
    peg = key.bounding_box()[2]
    top = hub.bounding_box()[5]
    depth = 8.25 - bottom  # Exclude the STEP entry chamfer.

    def off_grid(z):
        return abs(z - round(z/p.layer)*p.layer) > .0001

    grid = not off_grid(top-seat+.05) and not off_grid(top-sleeve.bounding_box()[2])
    contact = (hub.slice(seat+.002) ^ shaft.slice(8.498)).area()
    rep.expect(grid and abs(seat-8.55) < .0001 and contact > 16 and
               abs(peg-bottom) < .001 and depth >= 2 and bottom >= 5.949, "軸先端の着座と積層高さ")
    detects(rep, off_grid(top-seat+.15), "穴天井を積層半ピッチずらす")

    # The opposing D faces limit backlash even with a displaced axis. If the
    # outer D rotates against its stop, the reverse corner of the inner D
    # moves against the other stop. Add both inequalities to cancel Y offset.
    # Calibration can change both diameters and both shaft flats. The gauge
    # and the measured hub must use the same calibrated shaft dimensions.
    axle, outer_flat = p.dial_axle_d/2, p.dial_outer_flat_y
    socket, inner_flat = p.dial_socket_d/2, p.dial_flat_y
    section = shaft.slice(7.)
    bore = g.rect(0, 0, 3.6, 3.6) - section
    rep.expect(np.allclose([*section.bounds()[2:], *bore.bounds()[2:]],
                           [axle, outer_flat, socket, inner_flat], atol=.001, rtol=0.),
               "試験軸の内外径とD面")

    def backlash(flat, inner, key_r, lateral):
        run = np.sqrt(axle**2 - outer_flat**2) + np.sqrt(key_r**2 - inner**2) - lateral
        rise = outer_flat + inner
        offset = flat-outer_flat + inner_flat-inner + .001  # allow for polygon chords
        return np.degrees(np.arcsin((rise+offset)/np.hypot(run, rise)) - np.arctan2(rise, run))

    outer_y = hub.ray_cast([0., 1., 7.], [0., 4., 7.])[0].position[1]
    outer_r = hub.ray_cast([2., 0., 7.], [5., 0., 7.])[0].position[0]
    key_r, inner_y = key.bounding_box()[3:5]
    radial = outer_r - axle
    # Even in the truncated sector the chord corners bound the eccentricity.
    eccentric = radial * axle/outer_flat + .004
    angle = backlash(outer_y, inner_y, key_r, eccentric)
    flat_fit = .001 < outer_y-outer_flat < .10 and .001 < inner_flat-inner_y < .10
    rep.expect(flat_fit and valid_key(p.dial_key_gap) and 0 < socket-key_r and radial > 0 and
               0 < angle <= 2 and volume(hub, shaft) < EPS, "内外のD面と回転遊び")
    # The tightest coupon can still pass with 0.03 mm extra clearance.
    # Force at least 0.13 mm total play across the two opposing flats.
    widened = max(outer_y+.03, outer_flat+.13-(inner_flat-inner_y))
    detects(rep, backlash(widened, inner_y, key_r, eccentric) > 2,
            f"外周D面を{widened-outer_y:.3f} mm広げる")
    detects(rep, not valid_key(0) and valid_key(p.dial_key_gap), "中空軸の丸面のすき間をゼロにする")

    journal = local(parts["journal"], frame)
    # Check the delivered tooth edges before using the swept, tilted gauge.
    # Backwards travel is still limited by the encoder. Extend only the
    # front of the swept gauge: 0.36 to the stop, up to 0.12 board float,
    # plus the previous allowance for tooth tilt and print error.
    def centred(m):
        return m.translate((-p.dial_x, 0, 0))

    rim = tilted_rim().translate((p.dial_x, 0, 0))
    sweep = tilted_rim(front=0.36 + 0.12 + 0.276).translate((p.dial_x, 0, 0))
    travel_gaps = []
    rep.expect(rim_contains(centred(dial)), "歯先とエンコーダー側の面取り")
    rep.expect(journal_fit(centred(dial), centred(journal)), "手前の固定軸とドラムの軸穴")
    bolts = [local(j.screw(), frame) for j in b.joints(p, lay) if j.group == "エンコーダー基板"]
    gaps, heads = [], []
    for hundredths in range(154, 163):
        t = hundredths / 100
        q = p.with_(encoder_board=(*p.encoder_board[:2], t))
        board = g.move(c.encoder(q), *c.encoder_transform(q)).translate((t - 1.6, 0, 0))
        fixed = [v.translate((t - 1.6, 0, 0)) for v in bolts]
        heads.extend(sweep.min_gap(v, 3) for v in fixed)
        travel_gaps.append(sweep.min_gap(board, 3))
        gaps.append(rim.min_gap(board, 3))
        rep.expect(max(volume(board, v) for v in (module, card, journal)) < EPS, f"小基板厚 {t:.2f} mmの組み込み")
    # The 05L stock changes the board and screw positions above. The
    # clamp and the maximum tilt gauge share the same 04a datum for all nine.
    clamps = local(parts["clamps"], frame)
    clamp_gap = rim.min_gap(clamps, 3)
    rep.expect(clamp_gap >= .75, f"傾いた歯先と窓枠押さえのすき間 {clamp_gap:.3f} mm")
    rep.add(f"- 小基板厚1.54〜1.62 mmで傾いた歯先から窓枠押さえまで {clamp_gap:.3f} mm。")
    travel_gaps.append(sweep.min_gap(clamps, 3))
    for name in (
        "corner_module",
        "control_frame",
        "saddle",
        "corner_pcb",
        "journal",
        "click_caps",
        "corner_switch",
        "corner_sockets",
    ):
        target = local(parts[name], frame)
        gaps.append(rim.min_gap(target, 3))
        travel_gaps.append(sweep.min_gap(target, 3))
        if name in ("corner_module", "control_frame"):
            rep.expect(volume(sweep, target) < EPS, f"軸方向に動かした歯先と{name}")
    rep.expect(len(heads) == 18 and min(heads) >= 0.74, "標準頭M2と歯先のすき間")
    rep.expect(min(travel_gaps) >= .30, "軸方向に動かしたドラムの歯先すき間")
    rep.expect(min(gaps) >= 0.72, f"両持ちドラムの傾き時の歯先すき間 {min(gaps):.4f} mm")
    rep.expect(volume(journal, dial) < EPS and volume(journal, card) < EPS, "手前の軸受と抜け止め")
    stop = hub.ray_cast((5.0, 0.0, 5.8), (5.0, 0.0, 7.0))[0].position[2]
    check_journal(rep, centred(dial), centred(journal), centred(module), stop - p.encoder_whd[2])
    rep.add(
        f"- D面の回転遊び上限 {angle:.3f}°。小基板厚1.54〜1.62 mmで傾いた歯先からネジ頭まで最小 {min(heads):.4f} mm、全体の最小値 {min(travel_gaps + heads):.4f} mm。"
    )


def check_journal(rep, dial, journal, module, rear):
    def face(m, r, start, end):
        return m.ray_cast((start, -11 + r, 6.8), (end, -11 + r, 6.8))[0].position[0]

    pin = face(journal, 0, 3, 6)
    collar = face(journal, 2.8, 4, 6)
    bottom = face(dial, 0, 5, 2)
    front = dial.bounding_box()[3]
    # Either the blind end or the collar can be the first axial stop.
    free = min(pin - bottom, collar - front) + rear
    # Assembly acceptance limits in mm, relative to the seated positions:
    # 05L high side, encoder/retainer seating, printed web growth, slide.
    residual = free - (.02 + .04 + .06 + .16)
    # On the other extreme the 04L tongue stops the bearing moving away.
    drift = 5.88 - face(journal, 0, 7, 5)
    overlap = front - rear - .06 - .04 - pin - drift
    rep.expect(.45 <= free <= .65 and residual >= .15 and overlap >= .15
               and .05 < drift <= .12 and abs(collar - 4.56) < .001,
               f"軸方向遊び {free:.3f} mm、最小 {residual:.3f} mm、軸の掛かり {overlap:.3f} mm")
    thick = g.box(5.88, 7.8, -14, -8, 5.4, 7.16)
    rep.expect(journal.min_gap(thick, 1) >= .05 and journal.min_gap(module, 1) >= .15
               and journal.bounding_box()[2] >= .80, "手前軸受の溝と基板突起")
    # The tongue must actually capture the bearing on both sides.
    for sign in (-1, 1):
        rep.expect(volume(thick.translate((0, 0, sign * .4)), journal) > .4, "基板突起の抜け止め")
    detects(rep, volume(journal.translate((-.40, 0, 0)), dial) > EPS, "手前の軸受を0.40 mm近づける")
    rep.add(f"- 軸方向遊び {free:.3f} mm、最悪条件で {residual:.3f} mm。固定軸の掛かりは最小 {overlap:.3f} mm。")


def journal_fit(dial, journal):
    # A section on the cylindrical land, past the lead-in.
    section = dial.rotate((0, -90, 0)).slice(3.9)
    pin = journal.rotate((0, -90, 0)).slice(3.9)
    hole = g.rect(-6.8, -11, 6, 6) - section
    return all(
        np.allclose(s.bounds(), [-6.8 - r, -11 - r, -6.8 + r, -11 + r], atol=0.001)
        and abs(s.area() - np.pi * r * r) < 0.025
        for s, r in ((hole, 2.15), (pin, 2.02))
    )


def rim_contains(dial):
    teeth = dial - c.axle(12.20, -5, 5)
    return teeth.volume() > 1400 and abs((teeth - tilted_rim(0, 0)).volume()) < EPS


def tilted_rim(dx=0.376, dr=0.215, *, front=None):
    front = dx if front is None else front
    # Bound all tooth angles, including bevels. Allow the edge to shift both axially and radially.
    r = 1 / np.cos(np.pi / 360)
    xy = [
        (12.19 - dr, 4.20 + front),
        ((14.60 + dr) * r, 4.2 + front),
        ((15.20 + dr) * r, 3.6 + front),
        ((15.20 + dr) * r, -2.60 - dx),
        ((13.6 + dr) * r, -4.2 - dx),
        (12.19 - dr, -4.2 - dx),
    ]
    return g.section(xy[::-1]).revolve(360).rotate((0, 90, 0)).translate((0, -11, 6.8))


def valid_key(gap):
    return 0 < gap < .2


def optical(rep, p, parts):
    def fixture(key):
        return local(local(parts[key], f.optical_frame(p)), b.optical_mount(p))

    foot, pcb, stack = map(fixture, ("foot", "ball_pcb", "sensor_chip"))
    window = g.box(-5.96, 11., -4.30, 4.30, -1.6, 0.)
    lens = g.box(-5.30, 7.60, -4.125, 4.125, -1.6, 3.4)
    size = np.subtract(pcb.bounding_box()[3:5], pcb.bounding_box()[:2])
    rep.expect(np.allclose(size, [30.1, 18]) and volume(window, pcb) < EPS, "PMW3610の開口と実基板外形")
    loc = (12.95, 2.60)
    pin = b.shaft(.6, -.8, -.1, loc)
    boss = b.shaft(p.insert_hole_d-.02, .05, 3.2, (14.2, -3.2))
    head = b.shaft(4, -3.6, -1.60, (14.2, -3.2))
    rep.expect(volume(pin, foot) > .15 and volume(pin, pcb) < EPS and volume(boss, foot) < EPS
               and volume(head, stack) < EPS, "移設した光学部のM2ボスと位置決めピン")
    detects(rep, volume(boss.translate((-3.60, 0, 0)), foot) > 1
               and volume(pin.translate((-3.45, 0, 0)), foot) < EPS, "旧ボスと旧ピンの残存を検出")
    pads = []
    for y, x0, pitch in ((-5.35, -3.18, 1.78), (5.35, 10.17, -1.78)):
        for index in range(8):
            pads.append(f.patch(x0 + index*pitch, y, 1.70, 1.70, 0, 1.20))
    relief = g.union_all(pads)
    solder_hit = volume(relief, foot)
    rep.expect(solder_hit < EPS, "PMW3610の16ランドのはんだ逃げ")
    detects(rep, volume(relief.translate((0, 0, .05)), foot) > EPS, "はんだ逃げの深さを0.05 mm減らすと検出")

    # The two side lips react against the flange in front of the window.
    # The sensor pin plane backs it up. Count actual contact on both sides.
    flange = foot.slice(3.401) ^ stack.slice(3.399)
    contacts = [(flange ^ g.rect(x, 0, 10., 12.)).area() for x in (-5., 5.)]
    gate = g.box(-5.65, 7.95, -4.125, 4.125, 0, 3.399)
    rep.expect(volume(gate, foot) < EPS and p.lens_gap >= .35, "レンズ長手両端のゲート逃げ")
    detects(rep, volume(gate.translate((.1, 0, 0)), foot) > EPS, "レンズゲート側を0.10 mm詰める")
    ball_to_face = f.board_plane(p) - p.ball_d/2 - stack.bounding_box()[5]
    ball_to_pcb = f.board_plane(p) - p.ball_d/2 - pcb.bounding_box()[2]
    interference = max(volume(lens, foot), volume(stack, foot), volume(lens, pcb))
    rep.expect(min(contacts) > 8 and interference < EPS and abs(ball_to_face-2.40) < .001
               and abs(ball_to_pcb-7.40) < .001, "LM18の押さえ両端、レンズ基準面と基板面")
    detects(rep, volume(lens.translate((0, 0, .025)), foot) > .35
               and volume(lens.translate((0, -.25, 0)), foot) > EPS, "レンズの前進と下ずれを検出")
    rep.add(f"- 光学基板は {size[0]:.2f} × {size[1]:.2f} mm。16ランドの逃げは周囲0.25 mm、"
            f"深さ1.20 mm、干渉 {solder_hit:.3f} mm³。球面からレンズまで {ball_to_face:.3f} mm、"
            f"センサー側の基板面まで {ball_to_pcb:.3f} mm。両端の受け面積 {contacts[0]:.3f}／{contacts[1]:.3f} mm²、"
            f"最大干渉 {interference:.3f} mm³。端子基準面8.35 mmでの密着は実物で確認する。")


def inspect(rep, p, lay, parts):
    rep.add(f"## {lay.side} 衛星基板と電池線の実寸検査")
    if lay.side == "left":
        corner(rep, p, lay, parts)
    else:
        optical(rep, p, parts)
    data = pcb.snapshot(lay.side)
    ports = ("J4" if lay.side == "left" else "J5", "J3", "J2")
    expected = [data["bodies"][key] for key in ports]
    rep.expect(np.allclose(data["pads"], p.battery_pads, atol=1e-5), "電池線のJ1パッド")
    swept = parts["battery"]
    packages = pcb.components(p, lay)
    rep.expect(swept.min_gap(packages, 4) >= 1.30 and volume(packages, parts["foot"]) < EPS,
               "全実装部品と単三、ボトムベース")
    # The courtyard centre differs from the antenna footprint origin by 0.125 mm.
    u, v = data["antenna_origin"]
    rep.expect(np.allclose((u, v), p.left_mcu_uv if lay.side == "left" else p.mcu_uv), "U5の配置原点")
    z = f.main_datum(p) - p.pcb_t
    antenna = shell.to_world(p, lay, g.box(u-4,u+4,v-7.9,v-4.4,z-2.5,z+p.pcb_t))
    gap = antenna.min_gap(swept, 30)
    rep.expect(gap >= 7.0, f"U5と単三の離隔 {gap:.3f} mm")
    rep.add(f"- メイン基板の部品は{len(data['bodies'])}点。U5の禁止域と単三の距離は {gap:.3f} mm。")
    board = local(parts["main_pcb"], shell.frame(p, lay))
    for target, port in zip(expected, f.main_ports(p, lay.side == "left"), strict=True):
        x, y, w, d, t, angle = port
        gauge = g.prism(g.rect(*target[:4], target[5]), -3.8-t, -3.8)
        rep.expect(np.allclose(target[:2]+target[5:], [x, y, angle], atol=.0001, rtol=0)
                   and (gauge-board).volume() < EPS, f"SHコネクターの取付位置 {target}")
        detects(rep, (gauge.translate(.1 * g.rot_z(angle)[:, 1])-board).volume() > EPS, f"SH {target} を0.10 mm移動")
    tip = p.left_wire_tip_xy if lay.side == "left" else p.wire_guide_xy
    probe = b.shaft(2.2, -18.95, -18.8, tip)
    rep.expect((probe - board).volume() < EPS, f"{lay.side} 操作部の線束ガイド先端")
    detects(rep, (probe - board.translate((0, .5, 0))).volume() > EPS, "ガイドを0.50 mm移動")
    if lay.side == "right":
        rear = harness.tube(p, lay, 2, 48)
        gap = rear.min_gap(parts["foot"], 3.)
        rep.expect(gap > .30, f"右J2とボトムベースの開放時のすき間 {gap:.3f} mm")
        rep.add(f"- 右J2とボトムベースのすき間は開口48 mmで {gap:.3f} mm。")
