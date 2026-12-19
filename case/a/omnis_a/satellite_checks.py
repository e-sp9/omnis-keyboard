"""Independent gauges from PCB e297799 and the Alps EC12E-085 drawing.

The gauges intentionally don't derive acceptance limits from generated parts.
All contacts are checked after converting printed STL meshes back to assembly.
"""

import numpy as np

from . import battery, fasteners as b, fixtures as f, geom as g, harness, left_corner as c, pcb, shell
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
    copper = g.grow(pad, .50, True)
    pocket = g.prism(g.grow(pad, .75, True), 2.2, 32)
    seated = card.slice(2.21)
    missing = (copper - seated).area()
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
                distances.append([first, (last - first) * np.cos(np.radians(p.facet_elev))])
    face, thickness = np.min(distances or [[0, 0]], axis=0)
    rep.expect(len(distances) == 260 and face >= 6.80 - 1e-5 and thickness >= 1.2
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
    # D-031 can change both diameters and both shaft flats. The gauge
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

    # A-5.7.8: three crush ribs grip the round part of the shaft. Everything else must still clear it.
    rib_zone = g.union_all(g.prism(g.rect(2.95 * np.cos(np.radians(a)), 2.95 * np.sin(np.radians(a)), .70, .80, a),
                                   0., 20.) for a in c.RIB_ANGLES)
    ribbed = volume(hub ^ rib_zone, shaft)
    rib_tips = [hub_rib_tip(hub, a) for a in c.RIB_ANGLES]
    hub = hub - rib_zone
    interference = [(lim / 2 - p.dial_rib_tip_d / 2) for lim in (5.9, p.dial_axle_d, 6.1)]
    rep.expect(ribbed > EPS and np.allclose(rib_tips, p.dial_rib_tip_d / 2, atol=.002) and interference[0] > 0,
               "ハブのつぶしリブ3本と締め代")
    force = [3 * RIB_FLOW * 2 * d * np.tan(np.radians(c.RIB_HALF)) * (p.dial_engagement - c.RIB_LEAD) * RIB_MU
             for d in interference]
    rep.expect(max(force) < ALPS_PUSH / 2, "ダイヤルの押し込み力の見積もり")
    rep.add(f"- ハブのリブ先端の円 Ø{2 * np.mean(rib_tips):.3f} mm。片側の締め代は軸 Ø5.90／{p.dial_axle_d:.2f}／6.10 で "
            + "／".join(f"{d:.3f}" for d in interference) + " mm。押し込み力の見積もり "
            + "／".join(f"{f:.1f}" for f in force) + f" N（リブ先端がつぶれた幅×掛かり長×圧縮の流動応力 {RIB_FLOW:g} MPa×"
            f"摩擦係数 {RIB_MU:g}、どちらも上限の仮定。Alps の押し引き強度 {ALPS_PUSH:g} N の半分未満）。")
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
    near = [fixed.min_gap(q, 3) for q in (retainer, wall)]
    limits = [tilted.min_gap(q, 3) for q in (retainer, wall)]
    collisions = max(volume(tilted, retainer), volume(tilted, wall), volume(hub, shaft),
                     volume(hub.translate((0,0,-.05)), b.shaft(6.70, 5, 5.85)))
    rep.expect(min(near) >= .30 and min(limits) > .10 and collisions < EPS, "着座と最大傾きでの押さえ、窓と肩")
    for name, gauge, minimum in (("着座", fixed, .30), ("傾き", tilted, .10)):
        lip = g.box(-1, 1, -8., -7., 6.5, 8.45 - minimum + .10 - (10.2*sine if gauge is tilted else 0))
        detects(rep, gauge.min_gap(retainer+lip, 2) < minimum, name+"時のすき間を下限から0.10 mm減らす")
    detects(rep, volume(hub.translate((0, 0, -.30)), b.shaft(6.70,5,5.85)) > EPS and depth-.20 < 2,
            "ハブを0.30 mm延ばすと肩に当たり、0.20 mm短くすると掛かり不足")
    rep.add(f"- EC12Eの受けは軸から {face:.3f} mm、前壁 {thickness:.3f} mm。ハブ下端 h={bottom:.3f} mm、"
            f"掛かりは公称 {seat-bottom:.3f} mm、面取りを除き {depth:.3f} mm。"
            f"軸肩まで最小 {bottom-.05-5.85:.3f} mm。内外のD面による片側の回転遊び上限 {angle:.3f}°。")
    rep.add(f"- 軸先端に着座したときの押さえ／モジュールまでの距離 {near[0]:.3f}／{near[1]:.3f} mm。"
            f"傾き上限 {np.degrees(tilt):.3f}° の全方位包絡では {limits[0]:.3f}／{limits[1]:.3f} mm、"
            f"最大干渉 {collisions:.3f} mm³。")


RIB_FLOW = 70.0   # MPa, assumed upper bound of the PLA flow stress at the crushed rib tips
RIB_MU = 0.4      # assumed upper bound of the friction between PLA and the EC12E shaft
ALPS_PUSH = 80.0  # N, push-pull strength of EC12E (Alps catalogue)


def hub_rib_tip(hub, angle):
    """Radius of the rib tip at mid-engagement, read along the rib azimuth."""
    u = np.array([np.cos(np.radians(angle)), np.sin(np.radians(angle))])
    z = 7.0
    cut = hub.slice(z) ^ g.rect(*(u * 2.95), .70, .004, angle)
    points = [q for poly in cut.to_polygons() for q in poly]
    return min(np.dot(q, u) for q in points) if points else np.inf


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


def insertion(rep, p, parts, positive, negative):
    """Each prism bounds one rigid part over the whole XY play and 35 mm stroke."""
    from .interfaces import battery_play

    x, y = p.aa_xy
    box, foot = parts["battery"], parts["foot"]
    holder = g.box(x-8.88, x+8.88, y-28.88, y+28.88, p.aa_floor, p.aa_floor+14.)
    assembly = holder + positive + negative
    play, envelope = battery_play(parts, p)
    seated = max(volume(assembly, foot), volume(envelope, foot))
    rep.expect(np.allclose(play, .38, atol=.00001) and seated < EPS,
               "電池箱の四辺と両端子の全高で遊び0.380 mm")
    rep.add(f"- 印刷壁だけで前後左右に各0.380 mm移動。全高での干渉 {seated:.3f} mm³。")
    for dx, dy in ((1,0),(-1,0),(0,1),(0,-1)):
        detects(rep, volume(box.translate((dx*.39,dy*.39,0)), foot) > EPS,
                f"電池箱を({dx}, {dy})方向へ0.39 mm移動")
    rib = g.box(x+5.5, x+7, y-29.3, y-28.8, 8, 10)
    detects(rep, volume(envelope, foot+rib) > EPS, "負極リブを前壁より0.08 mm出す")

    # These three independent boxes already include ±0.380 mm in both
    # axes. Contract XY only to recover the centred position. Never
    # contract the insulation allowance, manufacturing tolerance or Z.
    def stroke(body, travel):
        x0, y0, z0, x1, y1, z1 = body.bounding_box()
        inset = .38 - travel
        return g.box(x0+inset, x1-inset, y0+inset, y1-inset, z0, z1+35.)

    raw = (holder, positive, negative)
    centre = [stroke(obj, 0.) for obj in raw]
    gauge = g.union_all(stroke(obj, .20) for obj in raw)
    path = g.union_all(stroke(obj, .38) for obj in raw)
    nominal = volume(g.union_all(centre), foot)
    hit = volume(path, foot)
    # The floor under the insulation is closer in Z. Clip to each
    # prism's vertical range when reporting horizontal clearance.
    margins = []
    for sample in centre:
        lo, hi = np.array(sample.bounding_box()).reshape(2, 3)
        slab = foot ^ g.box(lo[0]-1, hi[0]+1, lo[1]-1, hi[1]+1, lo[2], hi[2])
        margins.append(sample.min_gap(slab, 1.))
    rep.expect(nominal < EPS and volume(gauge, foot) < EPS and min(margins) >= .20-1e-5,
               f"条件A　中心から35 mm垂直移動、水平すき間 {margins}")
    rep.expect(hit < EPS, "条件B　縦横の遊び全域で35 mm垂直移動")
    x0, y0 = centre[1].bounding_box()[:2]
    # A shelf above the seated lug first infringes the clearance gauge,
    # then only the outer travel, then the centred path itself.
    for dx in (-.10, -.30, .10):
        shelf = g.box(x0-.8, x0+dx, y0+1, y0+3, 9, 11)
        detects(rep, volume(path, shelf) > EPS and
                (volume(gauge, shelf) > EPS) == (dx > -.20) and
                (volume(centre[1], shelf) > EPS) == (dx > 0),
                f"ラグ直上の張り出しを中心位置の外周から{dx:+.2f} mmにする")
    rep.add(f"- 条件A　公称中心から35 mm垂直移動。干渉 {nominal:.3f} mm³。"
            f"水平すき間は本体 {margins[0]:.3f} mm、正極 {margins[1]:.3f} mm、負極 {margins[2]:.3f} mm。")
    rep.add(f"- 条件B　縦横の遊び各±0.380 mmの全域で35 mm垂直移動。干渉 {hit:.3f} mm³。")
    plus = g.box(x-4.38,x+4.38,y+28.5+p.lug_setback-.38,y+28.5+p.lug_setback+6.73,
                 p.aa_floor,p.aa_floor+1.6)
    tab = b.negative_tab(p).translate((x,y,p.aa_floor)).minkowski_sum(g.box(-.38,.38,-.38,.38,-1e-5,1e-5))
    silver = [obj.min_gap(parts["base"], 20) for obj in (holder, plus, tab, negative)]
    rep.expect(np.all(np.array(silver) >= [2.71, 2.58, 1.06, .71]), "電池各部から銀ケースまでの距離")
    rep.add(f"- 遊び込みの銀ケース離隔は箱本体 {silver[0]:.4f} mm、正極基板 {silver[1]:.3f} mm、"
            f"負極端子 {silver[2]:.3f} mm、負極の被覆と公差込み {silver[3]:.3f} mm。")
    return assembly


def lug(rep, p, lay, parts):
    foot = parts["foot"]
    x, y = p.aa_xy
    start = y + 28.5 + p.lug_setback
    end = start + 6.35
    # Bound translations in BOTH axes at once. The box and lug move together.
    wrap = .25 + p.lug_tolerance
    play = .38 + wrap
    swept = g.box(x-4-play, x+4+play, start-play, end+play,
                  p.aa_floor-wrap, p.aa_floor+1.6+wrap+1.7)
    insulation = swept.min_gap(parts["weights"], 50)
    clearance = swept.min_gap(foot, 3)
    floor = foot.ray_cast([x, start+2, p.aa_floor], [x, start+2, 0])
    recess = p.aa_floor - floor[0].position[2] if floor else 0
    forward = foot.ray_cast([x-3, end, 2], [x-3, end+3, 2])
    tip = forward[0].position[1] - end if forward else 0
    fit = volume(swept, foot)
    rep.expect(p.lug_tolerance >= .1 and p.lug_setback - wrap >= .09 and recess >= .30 and tip >= .85
               and fit < EPS and clearance > .04 and insulation >= 2.09, "被覆を含むラグ全周と電池箱の遊び")
    detects(rep, volume(swept.translate((0, 0, -.06)), foot) > EPS
               and volume(swept.translate((0, .30, 0)), foot) > EPS, "ラグの床と先端の不足を検出")
    rep.add(f"- ラグは床を {recess:.3f} mm、端面を {tip:.3f} mm逃がした。"
            f"全周の被覆0.25 mm、縦横の遊び0.38 mm、公差 {p.lug_tolerance:.2f} mmを含め、"
            f"干渉 {fit:.3f} mm³、最小すき間 {clearance:.3f} mm、ウエイトまで {insulation:.3f} mm。")

    front = y - 28.5
    # Allow the same insulation, tolerance and simultaneous XY travel as
    # on the positive side. Include the entire lower void under the terminal.
    w, reach, height = p.minus_tab
    minus = g.box(x-w/2-play, x+w/2+play, front-reach-play, front+play,
                  p.aa_floor-wrap, p.aa_floor+height+wrap)
    web = min(front-reach-.90 - (p.base_screws[0][1]+p.m2_head_d/2),
              front-reach-play - (p.base_screws[0][1]+p.m2_head_d/2))
    # Inspect the two physical walls as well as the nominal design.
    for z in np.arange(1.3, 2.61, .1):
        hits = foot.ray_cast([24., -36.6, z], [24., front, z])
        web = min(web, hits[1].position[1]-hits[0].position[1] if len(hits) >= 2 else 0.)
    spare = minus.min_gap(foot, 4)
    isolation = minus.min_gap(parts["weights"], 60)
    label = "負極ラグの被覆、底ねじの残肉と絶縁"
    rep.expect(volume(minus, foot) < EPS and spare > .04 and web >= 1.20 and isolation >= 2.09, label)
    detects(rep, volume(minus.translate((0, -.30, 0)), foot) > EPS, "負極の先端を0.30 mm延ばす")
    rep.add(f"- 負極の端子包絡から黒ベースまで {spare:.3f} mm、ウエイトまで {isolation:.3f} mm、"
            f"前側底ねじの最小残肉 {web:.3f} mm、干渉 {volume(minus, foot):.3f} mm³。")

    assembly = insertion(rep, p, parts, swept, minus)
    for negative in (False, True):
        anchors(rep, p, lay, parts, negative, assembly)


def bending(section, arm):
    """Peak tensile stress at a cut over all directions of a 5 N tip load."""
    loops = section.to_polygons()
    if not loops:
        return np.inf
    a = np.vstack(loops)
    b = np.vstack([np.roll(q, -1, axis=0) for q in loops])
    cross = a[:,0]*b[:,1] - a[:,1]*b[:,0]
    area = cross.sum()/2
    centre = ((a+b)*cross[:,None]).sum(axis=0)/(6*area)
    second = ((a.T*cross)@a + (b.T*cross)@b)/12
    mixed = (a.T*cross)@b/24
    tensor = second + mixed + mixed.T - area*np.outer(centre, centre)
    return np.linalg.norm(np.linalg.solve(tensor, (a-centre).T), axis=0).max()*5*arm


def opening_envelope(body):
    """Relative motion past the silver shell. Enclose the full stroke, including both endpoints."""
    z0, z1 = body.bounding_box()[2::3]
    return g.prism(body.project(), z0-harness.OPEN, z1)


def anchors(rep, p, lay, parts, negative, assembly):
    name = "BAT-" if negative else "BAT+"
    x, y, sign = b.battery_exit(p, lay, negative)
    foot, silver, rear = (parts[k] for k in ("foot", "base", "rear_pcb"))
    top = p.battery_clips[-1][1]
    heel = 6.25 if negative else 5.25
    ends = sorted((x-sign*p.tie_edge,x+sign*heel))
    zone = g.box(*ends, y-p.tie_depth, y+p.tie_depth, p.foot_h+.001, top)
    clip = foot ^ zone
    # Bound the root, the taper and the upper lip separately. Projecting
    # the widest root to the very top would fill in the screw relief.
    levels = (p.foot_h+.001, 9., p.battery_clips[1][0], top)
    sweep = g.union_all(opening_envelope(clip ^ g.box(x-8,x+8,y-5,y+5,a,z))
                        for a, z in zip(levels, levels[1:]))
    rib_gap = sweep.min_gap(silver, 10.)
    rear_gap = clip.min_gap(rear, 80.)
    rep.expect(rib_gap >= .80 and rear_gap >= .40, f"{name} リブと銀ケース・背面基板")
    rep.add(f"- {name} のリブから銀ケースまで開閉中も {rib_gap:.3f} mm以上、背面基板まで {rear_gap:.3f} mm。")

    if not negative:
        screws = g.union_all(j.screw() for j in b.joints(p, lay) if j.group == "プレート")
        clearance = sweep.min_gap(screws, 5.)
        rep.expect(clearance >= .40, f"正極リブの上端とプレートねじ {clearance:.3f} mm")
        detects(rep, sweep.translate((-.5,0,0)).min_gap(screws, 1.) < .40,
                "正極リブの上端をプレートねじ側へ0.5 mm出す")
        rep.add(f"- 正極リブの上端からプレートねじまで開閉中も {clearance:.3f} mm以上。")

    def held(body, sense, z0, z1):
        for level in (z0+.12, z1-.12):
            sec = body.slice(level)
            for dx, dy, width, depth in ((2.74, 2.20, 1.20, 2.74), (.0, 2.35, .6, 2.42)):
                probe = g.rect(x+dx*sign, y+sense*dy, width, depth)
                if (probe-sec).area() > .0001:
                    return False
        return True

    def fits(gaps):
        return np.all(np.array(gaps) >= [.50, .40, .40])

    for (low, high), lace in zip(p.battery_clips, battery.laces(p, lay, negative), strict=True):
        for sense in (-1,1):
            rep.expect(held(clip, sense, low, high), f"{name} 固定溝 {sense} {low:g} mm")
            cut = g.box(*ends,*sorted((y,y+4*sense)),low,high)
            detects(rep, not held(clip-cut, sense, low, high), f"{name} {low:g} mmの片側リブ {sense} を除去")
        opened = opening_envelope(lace)
        gaps = [opened.min_gap(silver, 10.), lace.min_gap(assembly, 10.), lace.min_gap(rear, 80.)]
        hit = max(volume(opened,silver), volume(lace,assembly), volume(lace,rear), volume(lace,foot))
        z = (low+high)/2-.1
        blocked = b.shaft(.5, z-.5, z+.5, (x+sign*p.tie_eye, y+2.))
        rep.expect(hit < EPS and fits(gaps)
                   and len(lace.decompose()) == 1, f"{name} 結び目とひも {z:g} mm {gaps} {hit:.6f}")
        detects(rep, volume(lace, foot+blocked) > EPS, f"{name} の結束穴を埋める {z:g} mm")
        # A gauge just outside the knot, clear in volume but short on gap.
        face = lace.bounding_box()[1 if negative else 4]
        direction = -1 if negative else 1
        for idx, (gap, label) in enumerate(((.50, "銀ケース"), (.40, "電池箱"), (.40, "背面基板"))):
            stop = g.box(x-2,x+2,*sorted((face+direction*(gap-.01),face+direction)),z-.2,z+.2)
            probe = opened if gap == .50 else lace
            reduced = gaps.copy()
            reduced[idx] = probe.min_gap(stop, 1.)
            detects(rep, reduced[idx] > 0 and not fits(reduced),
                    f"{name} {z:g} mmの結び目と{label}の余裕を0.01 mm不足させる")
        rep.add(f"- {name} 高さ {z:.2f} mm。結び目込みのひもから銀ケース（0〜48 mm）まで {gaps[0]:.3f} mm、"
                f"電池箱と両端子まで {gaps[1]:.3f} mm、背面基板まで {gaps[2]:.3f} mm。干渉 {hit:.3f} mm³。")

    stresses = []
    for sense in (-1, 1):
        # Each jaw takes the entire lateral load. At the through-hole
        # integrate both ligaments of that jaw, excluding the void itself.
        window = g.rect(x+sign*(heel-p.tie_edge)/2, y+sense*p.tie_depth/2, heel+p.tie_edge, p.tie_depth)
        for z in np.arange(p.foot_h+.05, top, .10):
            section = foot.slice(z) ^ window
            stresses.append(bending(section, top-z))
    worst = max(stresses)
    reach = p.tie_reach if negative else min(p.tie_reach, p.tie_upper_reach)
    wall = min(reach-p.tie_eye-.45, p.tie_depth-p.battery_wire_d/2-p.battery_channel_gap)
    rep.expect(wall >= 1.20 and p.battery_throat < 1.70 and worst <= 10.,
               f"{name} 固定部の壁と横荷重 {worst:.3f} MPa")
    thin = foot.slice(6.1) ^ g.rect(x+sign*1.7, y+2.4, 1.0, 2.2)
    detects(rep, bending(thin, top-6.1) > 10, name+" の根元を幅1 mmに削る")
    rep.add(f"- {name} の各リブを単独で上端から横に5 Nで押すと、断面の最大曲げ応力は {worst:.3f} MPa。")


def self_clear(path, steps, diameter):
    """Test non-adjacent segments of the return loop with a sampling allowance."""
    from scipy.spatial import cKDTree

    length = np.r_[0., steps.cumsum()]
    # Each endpoint is at most half a pitch from a sample, so add one
    # full pitch to the diameter when screening for self-intersections.
    pitch = .04
    arc = np.linspace(0., length[-1], int(np.ceil(length[-1]/pitch))+1)
    xyz = np.column_stack([np.interp(arc, length, coord) for coord in path.T])
    a, b = cKDTree(xyz).query_pairs(diameter+pitch, output_type="ndarray").T
    return np.all(arc[b]-arc[a] < 2*diameter-pitch)


def wiring(rep, p, lay, lift, obstacles):
    from .left_checks import wire_metrics

    for negative in (False, True):
        name = "BAT-" if negative else "BAT+"
        wire, path, length, continuous = battery.lead(p, lay, lift, negative)
        steps, radii = wire_metrics(path)
        bend = min(min(radii), continuous)
        insulation, screw, sockets, mounted = [
            wire.min_gap(obstacles[key], 30) for key in ("weights", "ネジ", "sockets", "実装部品")
        ]
        worst, near = max((volume(wire, part), key) for key, part in obstacles.items())
        lug_end, pad, ends = battery.fixed_ends(p, lay, lift, negative)
        slack = length - np.linalg.norm(ends[2]-ends[0])
        base, top, _ = battery.fixed_ends(p, lay, 0, negative)
        want = p.negative_free_length if negative else p.battery_free_length
        rep.expect(np.allclose(base, lug_end) and np.allclose(pad - [0,0,lift], top)
                   and self_clear(path, steps, p.battery_wire_d)
                   and abs(length-want) < .04 and slack > 12 and bend >= 2.50
                   and insulation >= 2.09 and screw >= 2.00 and sockets >= .30 and mounted >= .30
                   and worst < EPS and wire.min_gap(obstacles["battery"], 1.) < .001,
                   f"電池線 {name} {lift:g} mm {near} {worst:.6f}、ソケット {sockets:.3f}、実装 {mounted:.3f}")
        detects(rep, volume(wire.translate((0, 1., 0)), obstacles["foot"]) > EPS,
                name+" を溝から1 mmずらす")
        total = steps.sum() + (p.minus_terminal_bond if negative else 0.)
        rep.add(f"- {name}、開き {lift:g} mm。全長 {total:.2f} mm、自由長 {length:.3f} mm、"
                f"自由区間の直線距離に対する余長 {slack:.2f} mm。最小曲げ半径 {bend:.3f} mm、"
                f"ウエイトまで {insulation:.3f} mm、ネジまで {screw:.3f} mm、ソケットまで {sockets:.3f} mm、"
                f"実装部品まで {mounted:.3f} mm、最大干渉 {worst:.3f} mm³。")
        near_line = "BAT+" if negative else "背面7極"
        gap = wire.min_gap(obstacles[near_line], 30)
        rep.expect(gap > 0, f"{name} と{near_line}の被覆")
        rep.add(f"- {name} と{near_line}の被覆の間は開き {lift:g} mmで {gap:.3f} mm。")
        obstacles[name] = wire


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
    lug(rep, p, lay, parts)
    from .interfaces import battery_play
    _, swept = battery_play(parts, p)
    packages = pcb.components(p, lay)
    rep.expect(swept.min_gap(packages, 4) >= 1.30 and volume(packages, parts["foot"]) < EPS,
               "全実装部品と電池箱、黒ベース")
    # The courtyard centre differs from the antenna footprint origin by 0.125 mm.
    u, v = data["antenna_origin"]
    rep.expect(np.allclose((u, v), p.left_mcu_uv if lay.side == "left" else p.mcu_uv), "U5の配置原点")
    z = f.main_datum(p) - p.pcb_t
    antenna = shell.to_world(p, lay, g.box(u-4,u+4,v-7.9,v-4.4,z-2.5,z+p.pcb_t))
    box = parts["battery"]
    old, new, worst = [antenna.min_gap(obj, 30) for obj in (box.translate((0,1.80,0)), box, swept)]
    rep.expect(worst >= 6.52, f"U5と電池箱の離隔 {worst:.3f} mm")
    rep.add(f"- 主基板の部品 {len(data['bodies'])} 点。U5の禁止域と電池箱の距離は旧位置 {old:.3f} mm、"
            f"現位置 {new:.3f} mm、遊び込み {worst:.3f} mm。推奨10 mm未満のためD-022が必要。")
    board = local(parts["main_pcb"], shell.frame(p, lay))
    for target, port in zip(expected, f.main_ports(p, lay.side == "left"), strict=True):
        x, y, w, d, t, angle = port
        gauge = g.prism(g.rect(*target[:4], target[5]), -3.8-t, -3.8)
        rep.expect(np.allclose(target[:2]+target[5:], [x, y, angle], atol=.0001, rtol=0)
                   and (gauge-board).volume() < EPS, f"PR #7のSH実座標 {target}")
        detects(rep, (gauge.translate(.1 * g.rot_z(angle)[:, 1])-board).volume() > EPS, f"SH {target} を0.10 mm移動")
    tip = p.left_wire_tip_xy if lay.side == "left" else p.wire_guide_xy
    probe = b.shaft(2.2, -18.95, -18.8, tip)
    rep.expect((probe - board).volume() < EPS, f"{lay.side} 操作部の線束ガイド先端")
    detects(rep, (probe - board.translate((0, .5, 0))).volume() > EPS, "ガイドを0.50 mm移動")
    if lay.side == "right":
        rear = harness.tube(p, lay, 2, 48)
        gap = rear.min_gap(parts["foot"], 3.)
        rep.expect(gap > .30, f"右J2と黒ベースの開放時のすき間 {gap:.3f} mm")
        rep.add(f"- 右J2と黒ベースのすき間は開口48 mmで {gap:.3f} mm。")
