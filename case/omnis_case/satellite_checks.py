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


def corner(rep, p, lay, parts):
    frame = shell.ball_cup_frame(p, lay)
    module, card, enc, dial = [local(parts[k], frame) for k in ("corner_module", "corner_pcb", "encoder", "wheel")]

    pad = g.rect(3.25, -24.975, 2.6, 2.6)
    pads_area = g.grow(pad, .50, True)
    pocket = g.prism(g.grow(pad, .75, True), 2.2, 32)
    seated = card.slice(2.21)
    missing = (pads_area - seated).area()
    hit = volume(pocket, module)
    # Distance from the opening to the outside, including the front flare.
    def skin(u):
        a = np.array([u, -27.025, 2.20])
        b = np.array([u, -28.18, 1.80])
        rays = module.ray_cast(a + .001*(b-a), a + 2*(b-a))
        return np.linalg.norm(rays[0].position - a) if rays else 0.

    residual = min(skin(u) for u in np.linspace(1.95, 4.55, 17))
    rep.expect(missing < EPS and hit < EPS and residual >= 1.222, "SK2の銅端、組立すき間、前縁の厚み")
    rep.add(f"- SK2 1番ランドの外周0.50 mmで基板からはみ出す面積 {missing:.5f} mm²。"
            f"さらに0.25 mm広げた挿入域との干渉 {hit:.3f} mm³、前縁の最短残肉 {residual:.3f} mm。")
    detects(rep, volume(pocket, module.translate((0, .05, 0))) > EPS, "SK2の壁を0.05 mm狭めると検出")

    # Keep the other three seating edges. Measure the upper edge separately
    # so the intended switch/clip contacts cannot mask a zero-clearance edge.
    upper = g.box(.001, 13.999, 8.45, 8.5, .01, 2.19)
    stop = module ^ g.box(.001, 13.999, 8.5, 12, 0, 2.2)
    sw = g.box(0, 14, -5.5, 8.5, 0, 2.2)
    gap = upper.min_gap(stop, 2)
    pcb = sw.min_gap(enc, 2)
    bearing = (sw.slice(1) ^ seated).area()
    rep.expect(volume(sw, module) < EPS and min(gap, pcb) >= .15 and bearing >= 140, "SK1の実支持と14 mm角上限")
    detects(rep, upper.min_gap(stop.translate((0, -.04, 0)), 2) < .15, "SK1の逃げを0.04 mm減らすと検出")
    rep.add(f"- SK1の14 mm角下面は切り欠き側の壁まで {gap:.3f} mm、小基板まで {pcb:.3f} mm。"
            f"穴と切り欠きを除いた支持面積は {bearing:.2f} mm²。")

    transform = c.encoder_transform(p)
    wall, shaft, hub = [local(obj, transform).translate((0, 0, -p.encoder_board[2]))
                        for obj in (module, enc, dial)]
    body = f.patch(0, 0, 12.4, 13.2, 1.2, 5.8) + f.patch(0, 0, 14, 2, 1.2, 5.6)
    for sign in (-1, 1):
        body += f.patch(0, 5.85 * sign, 12.4, 1.5, 0, 1.21)
    front = g.box(-6.2, 6.2, 5, 6.80, 3.48, 5.8)
    distances = []
    for x in np.linspace(-6.19, 6.19, 13):
        for z in np.linspace(3.48, 6, 20):
            profile = wall.ray_cast([x, 5, z], [x, 12, z])
            if len(profile) >= 2:
                first, last = [q.position[1] for q in profile[:2]]
                # Below the hub, only the rounded clearance can intersect
                # the 1.2 mm front wall. Bound it from the shaft drawing.
                dz = 6.10 - z
                radius = 7.0 + np.sqrt(.82**2 - dz**2) if dz < .82 else 0.
                relief = np.sqrt(max(0., radius**2 - x**2))
                cosine = np.cos(np.radians(p.facet_elev))
                distances.append([first, (last - first) * cosine, first - relief])
    face, thickness = np.min([row[:2] for row in distances] or [[0, 0]], axis=0)
    rep.expect(len(distances) == 260 and face >= 6.80 - 1e-5 and thickness >= .37
               and all(width >= 1.2 or excess <= .001 for _, width, excess in distances)
               and volume(wall, front + body) < EPS, "EC12Eの段付き正面と残肉")
    detects(rep, volume(wall, front.translate((0, .10, 0))) > EPS, "EC12E正面を0.10 mm詰めると検出")

    retainer = local(local(parts["saddle"], frame), transform).translate((0, 0, -p.encoder_board[2]))
    seat = hub.ray_cast([2., 0., 5.8], [2., 0., 15.])[0].position[2]
    bottom = hub.bounding_box()[2]
    key = hub ^ g.box(-1.6, 1.6, -1.6, 1.6, 5.8, seat-.01)
    peg = key.bounding_box()[2]
    top = hub.bounding_box()[5]
    depth = 8.25 - bottom  # Exclude the STEP entry chamfer.

    def off_grid(z):
        return abs(z - round(z/p.layer)*p.layer) > .0001

    grid = not any(off_grid(h) for h in (top-seat, top-peg, top-bottom))
    contact = (hub.slice(seat+.002) ^ shaft.slice(8.498)).area()
    rep.expect(grid and abs(seat-8.50) < .0001 and contact > 16 and
               abs(peg-bottom) < .001 and 2 <= depth and bottom >= 6.05, "軸先端の着座と積層高さ")
    detects(rep, off_grid(top-seat+.10), "穴天井を積層半ピッチずらす")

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

    from . import dial_fit

    # Read each land independently from the STL. Mask only the intentional pad/shaft contact.
    pads = [hub.slice(seat - c.PAD_START - t) for t in np.arange(p.layer/2, c.PAD_LENGTH, p.layer)]
    tips = [dial_fit.diameters(layer)[0] for layer in pads]
    sizes = dial_fit.shaft_sizes(p)
    force = [dial_fit.insertion_force(pads, d, p.layer) for d in sizes]
    mask = c.crush_ribs(p, p.dial_rib_tip_d, 8.5 - p.dial_engagement, 8.5)
    bite = volume(hub ^ mask, shaft)
    hub -= mask
    rep.expect(bite > EPS and np.allclose(tips, p.dial_rib_tip_d, atol=.002)
               and np.max(tips) < min(sizes), "ハブの圧入パッド3か所と締め代")
    rep.expect(0 < min(force) and max(force) < ALPS_PUSH / 2, "ダイヤルの押し込み力の見積もり")
    rep.add(f"- 圧入パッドの内接円 Ø{np.mean(tips):.3f} mm。軸径、片側の締め代、推定圧入力は "
            + "、".join(f"Ø{d:.2f} mmで {(d - np.mean(tips))/2:.3f} mm・{load:.1f} N"
                        for d, load in zip(sizes, force)) + "。")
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

    # Bound tilt over the common straight contact length. Each end can
    # translate toward one edge. Only one end can use the truncated sector.
    tilt = np.arctan2(eccentric + radial + .001, depth-.15)
    sine = np.sin(tilt)
    rep.expect(p.dial_axle_d*sine < seat-bottom-(depth-.15), "傾き計算に使う軸の有効長")

    def envelope(t, offset):
        # Circumscribed cylinders cover every azimuth, both shaft-tip
        # heights, lateral offset and rocking about the edge of the shaft.
        rim, skirt = p.dial_d/2, p.dial_hub_d/2
        def sweep(radius, lo, hi):
            return b.shaft(2*radius / np.cos(np.pi/64), lo, hi)
        wheel = sweep(rim+offset+(top-seat)*t, 8.45-rim*t, top+(rim+axle)*t)
        sleeve = sweep(skirt+offset+(seat-bottom)*t, bottom-.05-skirt*t, seat+(skirt+axle)*t)
        return wheel + sleeve

    fixed, tilted = envelope(0, 0), envelope(sine, eccentric)
    rim = local(local(parts["control_frame"], frame), transform).translate((0, 0, -p.encoder_board[2]))
    clearance = tilted.min_gap(rim, 3)
    rep.expect(clearance > .10 and volume(tilted, rim) < EPS, "傾いたダイヤルと八角枠のすき間")
    rep.add(f"- ダイヤルを全方位に傾けたときの八角枠までの最小距離 {clearance:.3f} mm。")
    near = [fixed.min_gap(q, 3) for q in (retainer, wall)]
    limits = [tilted.min_gap(q, 3) for q in (retainer, wall)]
    collisions = max(volume(tilted, retainer), volume(tilted, wall), volume(hub, shaft),
                     volume(hub.translate((0,0,-.05)), b.shaft(6.70, 5, 5.85)))
    rep.expect(min(near) >= .30 and min(limits) > .10 and collisions < EPS, "着座と最大傾きでの押さえ、窓と肩")
    for name, gauge, minimum in (("着座", fixed, .30), ("傾き", tilted, .10)):
        lip = g.box(-1, 1, -8., -7., 6.5, 8.45 - minimum + .10 - (p.dial_d/2*sine if gauge is tilted else 0))
        detects(rep, gauge.min_gap(retainer+lip, 2) < minimum, name+"時のすき間を下限から0.10 mm減らす")
    detects(rep, volume(hub.translate((0, 0, -.30)), b.shaft(6.70,5,5.85)) > EPS and depth-.20 < 2,
            "ハブを0.30 mm延ばすと肩に当たり、0.20 mm短くすると掛かり不足")
    rep.add(f"- EC12Eの受けは軸から {face:.3f} mm、前壁はハブの逃げを除き1.20 mm以上、逃げの縁で {thickness:.3f} mm。ハブ下端 h={bottom:.3f} mm、"
            f"掛かりは公称 {seat-bottom:.3f} mm、面取りを除き {depth:.3f} mm。"
            f"軸肩まで最小 {bottom-.05-5.85:.3f} mm。内外のD面による片側の回転遊び上限 {angle:.3f}°。")
    rep.add(f"- 軸先端に着座したときの押さえ／モジュールまでの距離 {near[0]:.3f}／{near[1]:.3f} mm。"
            f"傾き上限 {np.degrees(tilt):.3f}° の全方位包絡では {limits[0]:.3f}／{limits[1]:.3f} mm、"
            f"最大干渉 {collisions:.3f} mm³。")


ALPS_PUSH = 80.0  # N, push-pull strength of EC12E (Alps catalogue)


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
