"""Independent gauges from PCB e297799 and the Alps EC12E-085 drawing.

The gauges intentionally don't derive acceptance limits from generated parts.
All contacts are checked after converting printed STL meshes back to assembly.
"""

import numpy as np

from . import battery, fasteners as b, fixtures as f, geom as g, harness, left_corner as c, shell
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

    shoulder = b.shaft(6.70, 5, 5.85)
    bottom = hub.bounding_box()[2]
    depth = 8.25 - bottom  # Exclude the STEP entry chamfer, even at nominal tip 8.50.
    key = hub ^ g.box(-1.6, 1.6, -1.6, 1.6, 5.8, 8.25)
    keyed = min(volume(key.rotate((0, 0, a)), shaft) for a in (-20, 20))
    ring = b.shaft(p.dial_hub_d, bottom, 8.4) - b.shaft(p.dial_axle_d + 2*p.dial_radial_gap, 5, 9)
    collisions = max(volume(hub, shaft), volume(hub, shoulder), volume(ring, wall),
                     volume(ring, local(local(parts["saddle"], frame), transform).translate((0, 0, -p.encoder_board[2]))))
    rep.expect(2 <= depth and keyed > .05 and collisions < EPS and bottom >= 6.05, "D形の回り止め、軸掛かりと肩")
    detects(rep, volume(hub.translate((0, 0, -.30)), shoulder) > EPS and 8.25-(bottom+.20) < 2,
               "ハブを0.30 mm延ばすと肩に当たり、0.20 mm短くすると掛かり不足")
    rep.add(f"- EC12Eの受けは軸から {face:.3f} mm、前壁 {thickness:.3f} mm。ハブ下端 h={bottom:.3f} mm、"
            f"掛かりは公称 {8.5-bottom:.3f} mm、面取りを除き {depth:.3f} mm。"
            f"肩まですき間 {bottom-5.85:.3f} mm、最大干渉 {collisions:.3f} mm³。")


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
    contacts = []
    for x in (-4.675, 6.975):
        strip = g.rect(x, 0., 1.25, 8.25)
        contacts.append((foot.slice(3.41) ^ stack.slice(3.39) ^ strip).area())
    ball_to_face = f.board_plane(p) - p.ball_d/2 - stack.bounding_box()[5]
    ball_to_pcb = f.board_plane(p) - p.ball_d/2 - pcb.bounding_box()[2]
    interference = max(volume(lens, foot), volume(stack, foot), volume(lens, pcb))
    rep.expect(min(contacts) > 8 and interference < EPS and abs(ball_to_face-2.40) < .001
               and abs(ball_to_pcb-7.40) < .001, "LM18の押さえ両端、レンズ基準面と基板面")
    detects(rep, volume(lens.translate((0, 0, .025)), foot) > .35
               and volume(lens.translate((0, -.25, 0)), foot) > EPS, "レンズの前進と下ずれを検出")
    rep.add(f"- 光学基板は {size[0]:.2f} × {size[1]:.2f} mm。16ランドの逃げは周囲0.25 mm、"
            f"深さ1.20 mm、干渉 {solder_hit:.3f} mm³。球面からレンズまで {ball_to_face:.3f} mm、"
            f"センサー側の基板面まで {ball_to_pcb:.3f} mm。両端の受け面積 {contacts[0]:.2f}／{contacts[1]:.2f} mm²、"
            f"最大干渉 {interference:.3f} mm³。端子基準面8.35 mmでの密着は実物で確認する。")


# D2–D22 on B.Cu at e297799. X = 140 ± u, Y = 100 - v.
# The final flag selects the longitudinal axis of the SOD-323.
DIODES = {
    "left": (
        (7.5, -1.3, 0), (38.6, 12.8, 0), (-6.5, -8.0, 1), (10.5, -2.0, 1),
        (27.5, 6.0, 1), (57.5, -7.5, 1), (74.5, -7.0, 1), (-6.5, 8.0, 1),
        (4.6, 16.8, 1), (27.5, 23.0, 1), (46.5, 18.5, 0), (72.5, 13.5, 0),
        (-6.5, 26.0, 1), (12.8, 28.45, 0), (27.5, 40.0, 1), (55.5, 29.5, 0),
        (72.5, 30.5, 0), (37.5, -18.0, 1), (69.5, -32.0, 1), (12.1, 7.9, 0),
        (18.0, -20.5, 1),
    ),
    "right": (
        (2.0, -0.9, 0), (26.3, 24.8, 0), (-6.5, -20.0, 1), (23.5, -2.0, 1),
        (40.5, 6.0, 1), (44.5, -7.9, 1), (72.5, 2.5, 0), (2.8, 13.5, 1),
        (23.6, 15.0, 1), (27.5, 11.0, 1), (55.3, 18.4, 0), (73.0, 25.5, 0),
        (4.5, 23.0, 0), (10.5, 20.0, 1), (27.5, 28.0, 1), (58.0, 40.0, 0),
        (74.5, 39.0, 1), (50.5, -19.0, 1), (69.0, -23.5, 0), (12.2, 7.9, 0),
        (18.0, -32.5, 1),
    ),
}


def diodes(p, lay):
    z = f.main_datum(p) - p.pcb_t
    # Envelope includes solder tabs. Treat the entire span as 1.15 mm high.
    return shell.to_world(p, lay, g.union_all(
        g.prism(g.rect(u, v, 2.7, 1.3, 90*vertical), z - 1.15, z)
        for u, v, vertical in DIODES[lay.side]
    ))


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

    x, y, sign = b.battery_exit(p, lay)
    def seated(post, level):
        section = post.slice(level)
        return all((section ^ g.rect(x + sign*dx, y+dy, w, d)).area() >= w*d - 1e-4
                   for dx, dy, w, d in ((1.48, 0, .82, 3.7), (.2, 1.48, 1.6, .82), (.2, -1.48, 1.6, .82)))

    for z0, z1 in ((7, 9.5), (11.5, 14)):
        rep.expect(all(seated(foot, z) for z in np.arange(z0+.10, z1-.01, .20)), f"電池線の固定溝 {z0}〜{z1} mm")
        cut = g.box(x-2, x+2, y-2, y+2, z0, z1)
        detects(rep, not seated(foot-cut, (z0+z1)/2), f"固定溝 {z0} mmの欠損を検出")


def wiring(rep, p, lay, lift, obstacles):
    from .left_checks import wire_metrics

    wire, path, length, continuous = battery.lead(p, lay, lift)
    steps, radii = wire_metrics(path)
    bend = min(min(radii), continuous)
    insulation = wire.min_gap(obstacles["weights"], 20)
    worst, name = max((volume(wire, part), key) for key, part in obstacles.items())
    lug_end, pad, ends = battery.fixed_ends(p, lay, lift)
    slack = length - np.linalg.norm(ends[2] - ends[0])
    # Tangencies at the two solder pads are intentional. The jacket at
    # either end must remain fixed when lifting the case by 48 mm.
    base, top, _ = battery.fixed_ends(p, lay, 0)
    rep.expect(np.allclose(base, lug_end) and np.allclose(pad - [0, 0, lift], top)
               and abs(length - p.battery_free_length) < .04 and slack > 12 and bend >= 2.50
               and insulation >= 2.09 and worst < EPS, f"電池線 {lift:g} mm {name} {worst:.6f}")
    detects(rep, volume(wire.translate((0, 1., 0)), obstacles["foot"]) > EPS,
               "電池線を溝から1 mmずらすと検出")
    rep.add(f"- 電池線 J2–J1、開き {lift:g} mm。全長 {steps.sum():.2f} mm、自由長 {length:.3f} mm、"
            f"自由区間の直線距離に対する余長 {slack:.2f} mm。最小曲げ半径 {bend:.3f} mm、"
            f"ウエイトまで {insulation:.3f} mm、最大干渉 {worst:.3f} mm³。")
    obstacles["電池線"] = wire


def inspect(rep, p, lay, parts):
    rep.add(f"## {lay.side} 衛星基板と電池線の実寸検査")
    if lay.side == "left":
        corner(rep, p, lay, parts)
        expected = [(60.083, -16.431, 68), (6.231, 34.401, 184), (61.614, 38.318, 145)]
    else:
        optical(rep, p, parts)
        expected = [(62.053, 10.949, 43), (6.331, 34.521, 184), (61.200, 30.700, 180)]
    lug(rep, p, lay, parts)
    board = local(parts["main_pcb"], shell.frame(p, lay))
    for target, port in zip(expected, f.main_ports(p, lay.side == "left"), strict=True):
        x, y, w, d, t, angle = port
        gauge = g.prism(g.rect(*target[:2], w, d, target[2]), -3.8-t, -3.8)
        rep.expect(np.allclose(target, [x, y, angle], atol=.0001, rtol=0)
                   and (gauge-board).volume() < EPS, f"PR #7のSH実座標 {target}")
        detects(rep, (gauge.translate((.1, 0, 0))-board).volume() > EPS, f"SH {target} を0.10 mm移動")
    tip = p.left_wire_tip_xy if lay.side == "left" else p.wire_guide_xy
    probe = b.shaft(2.2, -18.95, -18.8, tip)
    rep.expect((probe - board).volume() < EPS, f"{lay.side} 操作部の線束ガイド先端")
    detects(rep, (probe - board.translate((0, .5, 0))).volume() > EPS, "ガイドを0.50 mm移動")
    if lay.side == "right":
        rear = harness.tube(p, lay, 2, 48)
        gap = rear.min_gap(parts["foot"], 3.)
        rep.expect(gap > .30, f"右J2と黒ベースの開放時のすき間 {gap:.3f} mm")
        rep.add(f"- 右J2と黒ベースのすき間は開口48 mmで {gap:.3f} mm。")
