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
    def backlash(flat, inner, key_r, lateral):
        run = np.sqrt(3.025**2 - 2.20**2) + np.sqrt(key_r**2 - inner**2) - lateral
        rise = 2.20 + inner
        offset = flat-2.20 + .55-inner + .001  # allow for polygon chords
        return np.degrees(np.arcsin((rise+offset)/np.hypot(run, rise)) - np.arctan2(rise, run))

    outer_y = hub.ray_cast([0., 1., 7.], [0., 4., 7.])[0].position[1]
    outer_r = hub.ray_cast([2., 0., 7.], [5., 0., 7.])[0].position[0]
    key_r, inner_y = key.bounding_box()[3:5]
    radial = outer_r - 3.025
    # Even in the truncated sector the chord corners bound the eccentricity.
    eccentric = radial * 3.025/2.20 + .004
    angle = backlash(outer_y, inner_y, key_r, eccentric)
    flat_fit = .001 < outer_y-2.20 < .10 and .001 < .55-inner_y < .10
    rep.expect(flat_fit and valid_key(p.dial_key_gap) and 0 < 1.55-key_r and radial > 0 and
               0 < angle <= 2 and volume(hub, shaft) < EPS, "内外のD面と回転遊び")
    detects(rep, backlash(outer_y+.03, inner_y, key_r, eccentric) > 2, "外周D面を0.03 mm広げる")
    detects(rep, not valid_key(0) and valid_key(p.dial_key_gap), "中空軸の丸面のすき間をゼロにする")

    # Bound tilt over the common straight contact length. Each end can
    # translate toward one edge. Only one end can use the truncated sector.
    tilt = np.arctan2(eccentric + radial + .001, depth-.15)
    sine = np.sin(tilt)
    rep.expect(p.dial_axle_d*sine < seat-bottom-(depth-.15), "傾き計算に使う軸の有効長")

    def envelope(t, offset):
        # Circumscribed cylinders cover every azimuth, both shaft-tip
        # heights, lateral offset and rocking about the edge of the shaft.
        rim, skirt, axle = p.dial_d/2, p.dial_hub_d/2, 3.025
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
    detects(rep, volume(minus.translate((0, -.25, 0)), foot) > EPS, "負極の先端を0.25 mm延ばす")
    rep.add(f"- 負極の端子包絡から黒ベースまで {spare:.3f} mm、ウエイトまで {isolation:.3f} mm、"
            f"前側底ねじの最小残肉 {web:.3f} mm、干渉 {volume(minus, foot):.3f} mm³。")

    for negative in (False, True):
        anchors(rep, p, lay, parts, negative)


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


def anchors(rep, p, lay, parts, negative):
    name = "BAT-" if negative else "BAT+"
    x, y, sign = b.battery_exit(p, lay, negative)
    foot = parts["foot"]
    top = p.battery_clips[-1][1]
    # Limit the test to the new clip. The actual rear board seat is in
    # intentional contact with the board just outside this region.
    zone = g.box(x-2.90 if sign > 0 else x-2.38, x+2.38 if sign > 0 else x+2.90,
                 y-3.7, y+3.7, 7.46, top+.01)
    clip = foot ^ zone
    if not negative:
        rear = parts["rear_pcb"]
        gap = clip.min_gap(rear, 20)
        rep.expect(gap >= .30, "電池線の柱と背面基板のすき間")
        if lay.side == "left":
            detects(rep, clip.translate((.21,0,0)).min_gap(rear, 2.) < .30, "背面基板側へ柱を0.21 mm移動")
        rep.add(f"- プラス線の固定部から背面基板まで {gap:.3f} mm。")

    def held(body, sense, z0, z1):
        # An independent eye on each side of the wire. Check the full
        # thread path and both walls, not just the outside dimensions.
        z = (z0+z1)/2
        cord = b.shaft(.58, 0., 4.).rotate((-90*sense, 0, 0))
        if volume(cord.translate((x-1.23*sign, y, z-.10)), body) > EPS:
            return False
        for level in (z0+.12, z1-.12):
            sec = body.slice(level)
            for dx, dy, width, depth in ((-2.24, 2.22, 1.20, 2.78), (1.62, 2.22, 1.20, 2.78),
                                          (.0, 2.35, .6, 2.42)):
                probe = g.rect(x+dx*sign, y+sense*dy, width, depth)
                if (probe-sec).area() > .0001:
                    return False
        return True

    stresses = []
    for sense, (low, high) in zip((-1,1), p.battery_clips, strict=True):
        rep.expect(held(clip, sense, low, high), f"{name} 固定溝と結束穴 {low:g} mm")
        cut = g.box(x-3,x+3,*sorted((y, y+4*sense)),low,high)
        detects(rep, not held(clip-cut, sense, low, high), f"{name} {low:g} mmの独立したリブを除去")
        # No load sharing. At each height count only the connected rib
        # directly under the jaw, excluding the neighbouring board ledge.
        for z in np.arange(p.foot_h+.05, top, .10):
            reach = (6.4 if negative else 4.65) if z < (12. if negative else 7.45) else 2.37
            window = g.rect(x+sign*(reach-2.90)/2, y+1.85*sense, reach+2.90, 3.70)
            cuts = (foot.slice(z) ^ window).decompose()
            section = max(cuts, key=lambda s:s.area()) if cuts else window-window
            stresses.append(bending(section, top-z))
    worst = max(stresses)
    rep.expect(p.battery_channel_wall >= 1.20 and p.battery_throat < 1.70 and worst <= 10.,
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
    _, swept = battery_play(parts)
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
