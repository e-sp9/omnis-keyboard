"""Mechanical acceptance of the installed rear I/O, measured from STL solids."""

import numpy as np

from . import fasteners as f
from . import geom as g
from . import rear
from .interfaces import local

EPS = 0.0005
LIMIT = 1.55


def effective_stem_push(half_travel, half_play):
    """Subtract lost motion before the driving fork face reaches the stem."""
    return half_travel - half_play


def stroke_ok(push):
    return 1.31 - 1e-5 <= push <= 1.46 + 1e-5


def tolerance_margin(half_travel):
    # Narrowest stem, widest groove, longest required switch travel.
    return effective_stem_push(half_travel, (1.77 - 1.45) / 2) - 1.05


# Two fixed bearing pairs, one for each half of the travel. Even at the
# stop the nearer end of the apron extends 3.35 mm past the centre. The
# inner probes are 2.94 mm off centre and avoid the 0.27 mm corner bevel.
BEARINGS = ((8.76, 15.74), (9.86, 17.18))


def tilted_push(half_slot, points, y_gap, z_gap):
    """Lower bound for both directions, including simultaneous yaw and roll.

    For Rz(yaw) Ry(roll), the front face slopes by tan(yaw) along
    world X. A line along the apron at fixed local Y (near the front,
    over both rails) slopes vertically by tan(roll)/cos(yaw). The
    intercepted thickness cannot decrease. Use the shorter supported
    span and bound each slope independently, even if the two extreme
    angles cannot coexist. This also bounds intermediate orientations.
    """
    span = min(b - a for a, b in BEARINGS)
    yaw, roll = np.arctan(np.array([y_gap, z_gap]) / span)
    # A point on the driving face at y=-2.76, z=5.65 stays within the
    # 1.45 mm square stem through both angular and translational plays.
    # Bound the X separation of this point and every thumb vertex. Drop
    # cosine factors <= 1 and use absolute values for both signs of tilt.
    x, y, z = np.asarray(points).T
    dy, dz = abs(y + 2.76), abs(z - 5.65)
    # Allow up to 0.33 mm displacement at either end of the thumb.
    # Below 3.14 the corner is continuous. Above 5.14 only the last
    # 0.02 mm of the throat is rounded (the rest follows the gusset).
    corner = np.where((z <= 3.47001) | ((z >= 4.79999) & (y >= 1.27999)), 0.10, 0)
    play = (1.77 - 1.45) / 2

    def bound(a, b):
        return half_slot - play - np.max(abs(x) + dy * np.sin(a) + dz * np.sin(b) + corner)

    return {
        "yaw_deg": np.degrees(yaw),
        "roll_deg": np.degrees(roll),
        "yaw_push": bound(yaw, 0),
        "roll_push": bound(0, roll),
        "tilted_push": bound(yaw, roll),
    }


def dimensions(m):
    a = np.array(m.bounding_box())
    return a[3:] - a[:3]


def section(m, y):
    return m.rotate((-90, 0, 0)).slice(-y)


def opening(m, x, z):
    centre = np.array([x, 1.59, z])
    return np.array(
        [
            np.linalg.norm(m.ray_cast(centre, centre + d)[0].position - centre)
            for d in ([8, 0, 0], [-8, 0, 0], [0, 6e-6, 5], [0, 6e-6, -5])
        ]
    )


def shadows(slot, slider, x, overlap):
    # The rectangular skirt covers the intersection at every intermediate X.
    cover = section(slider, 0.13)
    common = cover.translate((x - LIMIT, 0)) ^ cover.translate((x + LIMIT, 0))
    return (g.grow(slot, overlap, True) - common).area()


def slot_light(foot, slide, x, slot):
    skirt = slide ^ g.box(x - 4.90, x + 4.90, -0.95, 0.135, 2.4, 7)
    wall = foot ^ g.box(x - 5, x + 5, -0.2, 1.6, 1, 8)
    wall += skirt.translate((-LIMIT, 0, 0)) ^ skirt.translate((LIMIT, 0, 0))
    areas = []
    for angle in (30, 45):
        for theta in np.arange(24) * (np.pi / 12):
            u, v = np.tan(np.radians(angle)) * np.array([np.cos(theta), np.sin(theta)])
            shear = [[1, u, 0, -1.59 * u], [0, 1, 0, 0], [0, v, 1, -1.59 * v]]
            blocking = wall.transform(shear).rotate((-90, 0, 0)).project()
            areas.append((slot - blocking).area())
    return max(areas)


def solder_space():
    return g.union_all(
        g.box(x - w / 2, x + w / 2, y - h / 2, y + h / 2, -0.70, 0)
        for sign in (-1, 1)
        for x, y, w, h in (
            (sign * 4.325, -1, 1.8, 2.8),
            (sign * 4.325, -5.18, 1.8, 2.8),
            (sign * 2.89, -4.68, 1.4, 1.4),
        )
    )


def front_gap(base, foot=None):
    # Project only the three seams and their returns, excluding both sockets.
    frame = g.rect(6.05, 3.16, 29.76, 10.8) - g.rect(6.05, 2.84, 29.2, 10.7)
    occupied = (base if foot is None else base + foot).rotate((-90, 0, 0)).project()
    return (frame - occupied).area()


def oblique_gap(case, foot):
    # Include the solid floor behind the foot of both vertical seams.
    areas = []
    # Retain the shallow 30° test. At 45° the ray can leave the narrow
    # crop before it reaches the inside of the inclined upper wall.
    for angle, crop in ((30, g.box(-19, 22, -1, 3, -7.9, 14)),
                        (45, g.box(-58, 65, -38, 3, -8, 52))):
        wall = (case ^ crop) + (foot ^ crop)
        for theta in np.arange(24) * (np.pi / 12):
            x, z = np.tan(np.radians(angle)) * np.array([np.cos(theta), np.sin(theta)])
            shear = [[1, x, 0, -2.4 * x], [0, 1, 0, 0], [0, z, 1, -2.4 * z]]
            areas.append(front_gap(wall.transform(shear)))
    return max(areas)


def travel(m, axis, low, high):
    # Expand in the two other axes by 0.01 micrometres for robust booleans.
    bounds = np.tile([-0.00001, 0.00001], (3, 1))
    bounds[axis] = [0, high - low]
    return m.translate(np.eye(3)[axis] * low).minkowski_sum(g.box(*bounds.ravel()))


def hit(a, b):
    return abs((a ^ b).volume())


def battery_web(foot):
    """Shortest remaining web from the counterbore to the battery recess."""
    gaps = []
    for z in (1.3, 1.5, 1.7, 1.9, 2.1, 2.3, 2.5):
        voids = (g.rect(26, 34, 14, 16) - foot.slice(z)).decompose()
        if len(voids) != 2:
            return 0.0
        pocket, bore = (g.prism(v, 0, 1) for v in voids)
        gaps.append(pocket.min_gap(bore, 15))
    return min(gaps)


def fork_entry(part, rail_z):
    """Check both ramps from the resting position through the first flat."""
    drop = part.bounding_box()[2] - rail_z
    # Worst switch body top: 1.70 board, 0.30 lift, 3.50 housing.
    rise = 5.50 - (5.55 - drop)
    if not 0 < rise < min(drop, 0.35):
        return False
    for sign in (-1, 1):
        x = sign * 1.6
        for y in np.linspace(-4.49, -4.10, 14):
            hits = part.ray_cast([x, y, 5], [x, y, 7])
            if not hits:
                return False
            bottom = hits[0].position[2]
            if abs(bottom - (5.55 + max(0, -4.15 - y))) > 0.001:
                return False
            # The body first touches the ramp at y = -4.15 - rise.
            lift = np.clip(y + 4.15 + rise, 0, rise)
            if bottom - drop + lift < 5.50 - 1e-5:
                return False
    return True


def inspect(rep, p, lay, h, stl, files, read, coupon_stl):
    web = battery_web(h["foot"])
    rep.expect(web >= 0.75, f"底ねじ座ぐりと電池室の間の壁厚 {web:.3f} mm")
    frame = f.rear_frame(p, lay)
    case, foot, board = [local(h[k], frame) for k in ("base", "foot", "rear_pcb")]
    # Sweep the entire foot, including the optical tower. Anything below
    # the lowest point of the closed shell can only move farther away.
    shell = case
    rising = foot ^ g.box(-200, 200, -200, 200, case.bounding_box()[2], 100)
    foot_hit = hit(shell, travel(rising, 2, -48, 0))
    oblique = oblique_gap(case, foot)
    zone = g.box(-19, 22, -16, 3, -2.3599, 10)
    case ^= zone
    foot ^= zone
    x = p.switch_x
    part = read(stl / files["rear_switch_slider"])[1].rotate((180, 0, 0)).translate((0, 0, 6.85))
    slide = part.translate((x, 0, 0))
    from . import power_checks
    power_checks.shoulder(part.slice(3.8))
    coupon = coupon_stl.translate((0, 0, -6.16))
    if lay.side == "left":
        power_checks.geometry(coupon_stl, "rear_fit_test", p)
    name = lay.side + "_foot"
    front, bed = power_checks.geometry(read(stl / files[name])[1], name, p)
    rep.add(f"- {name} の電源表示の O の島は背面 {front['island_mm2']:.3f} mm²、底面 {bed['island_mm2']:.3f} mm²。")
    common = g.box(-8.5, 20.6, 1.20, 2.5, -0.35, 9) + g.box(8.55, 17.45, -0.85, 2.5, -2.2, 6.39)
    rep.expect(hit(foot - coupon, common) + hit(coupon - foot, common) < EPS,
               "試験片と本体の開口とガイド上端の逃げ")

    def face(m, point):
        return m.ray_cast(point, np.array(point) - [0, 3, 0])[0].position[1]

    seams = []
    for height in (0, 4, 7):
        for sign in (-1, 1):
            point = np.array([6.05, 2.39, height])
            ray = point + np.array([18 * sign, 0, 0])
            outer = case.ray_cast(point, ray)[0].position[0]
            inner = foot.ray_cast(point, ray)[-1].position[0]
            seams.append(sign * (outer - inner))
    for u in (-8, 0, 7, 13, 20):
        a, b = [u, 2.39, 8], [u, 2.39, 9]
        seams.append(case.ray_cast(a, b)[0].position[2] - foot.ray_cast(a, b)[0].position[2])
    light = front_gap(case, foot)
    rep.expect(
        np.allclose(seams, 0.18, atol=0.02)
        and max(light, oblique) < EPS
        and abs(face(case, [-9, 3, 0]) - face(foot, [-8, 3, 0])) < 0.01,
        "面一と目地の遮光",
    )

    # The insertion tail and opening are both gauged in the PCB frame.
    tab = board ^ g.box(-6, 6, 0.001, 2, 0, 1.599)
    metal = board ^ g.box(-6, 6, 0.5, 2, 1.61, 6)
    tip = metal.bounding_box()[4]
    reach = tip - tab.bounding_box()[4]
    clearance = tab.min_gap(foot, 2)
    land = tab.bounding_box()[4] - (-4.68 + 3.68 + 1.90 / 2)
    sill = g.box(-4.8, 4.8, 0.60, 1.60, -0.15, 1.24)
    fillets = solder_space()
    for host in (foot, coupon):
        rep.expect((sill - host).volume() < EPS, "USB 下壁の厚み")
        rep.expect(hit(fillets, host) < EPS, "シールド脚とペグの逃げ")
    usb = opening(foot, 0, 3.24)
    slit = opening(foot, x, 4.14)
    us_gap = usb - np.array([4.47, 4.47, 1.63, 1.63])
    rep.expect(
        abs(reach - 1.30) <= 0.01
        and land >= 0.30
        and clearance >= 0.29999
        and np.allclose(dimensions(metal)[::2], [8.94, 3.26], atol=0.001)
        and abs(tip - face(foot, [5.3, 3, 3.24])) < 0.02
        and abs(tip - 1.6) < 0.001
        and min(us_gap) >= 0.32999
        and max(us_gap) <= 0.37001,
        "シェル先端と基板端",
    )
    rep.expect(
        np.allclose(slit, [2.55, 2.55, 1.1, 1.1], atol=0.001)
        and abs(face(foot, [x + 3, 3, 4.2]) - 1.6) < 0.001
        and abs(slide.bounding_box()[4] - 2.25) < 0.001,
        "つまみと指掛け寸法",
    )
    plug = rear.along_y(rear.rounded(0, 3.24, 12.6, 6.6, 2), 1.6, 25)
    plug += rear.along_y(rear.rounded(0, 3.24, 8.25, 2.4, 1.2), 1.6 - 6.65, 1.6)
    finger = rear.along_y(rear.rounded(x, 4.14, 10, 4.5, 1.3), 1.6, 12)
    sep = plug.min_gap(finger, 10)
    rep.expect(sep >= 1.49999 and hit(plug + finger, case + foot) < EPS, "プラグと指掛けの同時使用")
    housing = board ^ g.box(8, 19, -6, 0, 1.601, 5.1)
    peg = board ^ g.box(8, 19, -6, 0, 5.101, 8)
    rep.expect(
        np.allclose(dimensions(housing), [9, 3.6, 3.5], atol=0.002)
        and np.allclose(dimensions(peg), [1.5, 1.5, 2], atol=0.002),
        "上面スイッチ外形",
    )
    pads = g.union_all(
        g.box(x + i - 0.5, x + i + 0.5, rear.SW_Y + j - 0.8, rear.SW_Y + j + 0.8, 0.1, 1.5)
        for i in (-2.5, 0, 2.5)
        for j in (-1.2, 1.2)
    )
    rep.expect(
        (pads - board).volume() < EPS
        and (g.prism(g.grow(housing.slice(3), 0.4), 0.1, 1.5) - board).volume() < EPS,
        "ランドと基板縁",
    )

    # Supplement the chamfer on the printable mock with the full metal envelope.
    board += rear.metal(p)
    # Move the bare board in from the inside, then lower it onto the two pins.
    slider_in = hit(foot, travel(slide, 1, -4.8, 0))
    approach = board.translate((0, -4.8, 0))
    insertion = max(
        hit(foot + slide, m)
        for m in (
            travel(approach, 2, 0.21, 12),
            travel(board.translate((0, 0, 0.21)), 1, -4.8, 0),
            travel(board.translate((0, 0, 0.34)), 1, -4.8, 0),
            travel(board, 2, 0.00002, 0.34),
        )
    )
    screws = g.union_all(local(j.screw(), frame) for j in f.joints(p, lay) if j.group == "背面")
    lands = pads.translate((0, 0, 1.55))
    head_gap = screws.min_gap(lands, 2)
    rep.expect(0.72 <= head_gap < 2 and head_gap - 0.15 >= 0.55, "ねじ頭と電源ランド")
    rep.expect(hit(screws, board) < EPS, "背面ねじと基板部品")
    fixed = (board - g.box(8, 19, -6, 0, 5.1001, 8)) + screws + foot
    swept = travel(slide, 0, -LIMIT, LIMIT)
    worst = max(hit(fixed, swept), hit(slide, peg), hit(foot, board))
    lifted = travel(swept, 2, -48, 0)
    roof = lifted.min_gap(shell, 5)
    closed = max(foot_hit, hit(shell, travel(board, 2, -48, 0)), hit(shell, lifted))
    rep.expect(
        max(slider_in, insertion, worst, closed) < EPS and roof >= 0.35,
        f"差し込み {insertion:.5f}・動作 {worst:.5f}・開閉 {closed:.5f}・天井 {roof:.4f}",
    )
    slot = g.rect(x, 4.14, 6, 3) - section(foot, 1.59)
    exposed = max(shadows(slot, part, x, 0.60), slot_light(foot, slide, x, slot))
    rep.expect(abs(slot.area() - 11.211) < 0.01 and exposed < EPS, f"スリットの全周遮蔽 {exposed:.5f}")
    thumb = (part ^ g.box(-2, 2, 0.60, 1.60, 3, 7)).bounding_box()
    # Split at the two corner regions before taking the vertex maxima.
    # Each projected distance is convex within its own clipped region.
    tip = part ^ g.box(-2, 2, 0.18, 2.3, 3, 7)
    lower = tip ^ g.box(-2, 2, 0.18, 2.3, 3, 3.47)
    upper = tip ^ g.box(-2, 2, 1.28, 2.3, 4.80, 7)
    points = np.vstack([m.to_mesh().vert_properties[:, :3] for m in (tip, lower, upper)])
    # Check that the fork really has the two contact faces used in the bound.
    for sign in (-1, 1):
        contact = part.ray_cast([0, -2.76, 5.65], [sign * 2, -2.76, 5.65])
        rep.expect(bool(contact) and abs(contact[0].position[0]) <= 0.885, "フォークの押し面")
    # Probe the actual seats and underside of the retaining cap in the STL.
    gaps, floors = [], []
    apron = part ^ g.box(2.6, 4.6, -1.2, 0.2, 2, 7)
    for u in np.ravel(BEARINGS):
        front = foot.ray_cast([u, 0, 4], [u, 2, 4])[0].position[1]
        back = housing.ray_cast([u, 0, 4], [u, -3, 4])[0].position[1]
        floor = foot.ray_cast([u, -0.1, 4], [u, -0.1, 1])[0].position[2]
        cap = foot.ray_cast([u, -0.1, 4], [u, -0.1, 8])[0].position[2]
        floors.append(floor)
        gaps.append((front - back, cap - floor) - dimensions(apron)[1:])
    rep.expect(fork_entry(part, min(floors)), "二股の腕の下面にある導入面取り")
    rep.add(f"- 底ねじ横の最小壁厚 {web:.3f} mm。二股の腕は先端の下面を0.35 mm面取り。")
    yg, zg = np.max(gaps, axis=0)
    tilted = tilted_push(min(slit[:2]), points, yg, zg)
    # With these guides the whole thumb stays inside the displacement
    # allowance used above. The fork contact stays within the stem footprint.
    rep.expect(yg <= 0.341 and zg <= 0.401, "遮光板とガイドの総すき間")
    rep.expect(tilted["tilted_push"] >= 1.05, f"回転時の有効押し込み {tilted}")
    rep.expect(dimensions(part)[0] / 2 - LIMIT - max(slit[:2]) >= 0.79999, "遮光板の横の重なり")
    rep.add(
        f"- ヨー {tilted['yaw_deg']:.3f}°、ロール {tilted['roll_deg']:.3f}° までの押し込み下限は"
        f"各 {tilted['yaw_push']:.4f}／{tilted['roll_push']:.4f} mm、同時に傾けて {tilted['tilted_push']:.4f} mm。"
    )
    stem = peg.bounding_box()
    pushes, margins, plays = [], [], {}
    for sign in (-1, 1):
        # The opposite fork face drives the stem. Use the STL on each side,
        # including any asymmetry of the actual thumb and groove.
        edge = thumb[3 if sign > 0 else 0]
        fork = part.ray_cast([0, -3.1, 6], [-sign * 3, -3.1, 6])[0].position[0]
        play = sign * (stem[0 if sign > 0 else 3] - x - fork)
        plays[sign] = play
        half_travel = slit[0 if sign > 0 else 1] - sign * edge
        pushes.append(effective_stem_push(half_travel, play))
        margins.append(tolerance_margin(half_travel))
        rep.expect(stroke_ok(pushes[-1]) and margins[-1] >= 0.03999, "電源の有効押し込み量")
        # Relative stem displacement ranges from zero to fork contact.
        relative = travel(peg, 0, min(0, -sign * play), max(0, -sign * play))
        rep.expect(hit(slide, relative) < EPS, "フォークと突起の係合")
        rep.expect(
            hit(foot, slide.translate((sign * LIMIT, 0, 0))) < EPS
            and hit(foot, slide.translate((sign * 1.56, 0, 0))) > EPS,
            "つまみの終端",
        )
        for y, z, width in ((-3.1, 6, 0.87), (-4.48, 6, 1.17), (-3.1, 6.84, 1.06)):
            gap = part.ray_cast([0, y, z], [sign * 3, y, z])[0].position[0]
            rep.expect(abs(sign * gap - width) < 0.001, "フォーク幅と面取り")
    # Once locked, each attempted escape intersects the stop over at least
    # 0.50 mm in both transverse directions, even at either travel limit.
    stops = []
    for dx in (-LIMIT, 0, LIMIT):
        moving = slide.translate((dx, 0, 0))
        for axis, offset in ((0, 1.65 - dx), (0, -1.65 - dx), (1, 0.8), (1, -0.75), (2, 0.95), (2, -0.95)):
            obstruction = moving.translate(np.eye(3)[axis] * offset) ^ fixed
            stops.append(min(np.delete(dimensions(obstruction), axis)))
    rep.expect(min(stops) >= 0.5, f"抜け止め {min(stops):.3f}")
    rep.add(
        f"- 目地 {min(seams):.3f}〜{max(seams):.3f} mm、正面と斜め30°・45°各24方位の最大透過 {light:.3f}/{oblique:.3f} mm²。"
        f"基板端の余裕 {clearance:.3f} mm、シェル張り出し {reach:.3f} mm、プラグ挿入 6.65 mm、指まで {sep:.3f} mm。"
    )
    rep.add(
        f"- スライダー挿入 {slider_in:.3f}、基板挿入 {insertion:.3f}、スライダー {worst:.3f}、48 mm 開閉 {closed:.3f} mm³。"
        f"天井 {roof:.3f} mm、抜け止め {min(stops):.3f} mm、スリット露出 {exposed:.3f} mm²。"
    )
    rep.add(
        f"- 前側ランドから基板端まで {land:.3f} mm、ねじ頭から電源ランドまで {head_gap:.3f} mm"
        f"（偏心時 {head_gap - 0.15:.3f} mm）。はんだ逃げ 6 か所、基板の浮かせ高さ 0.21〜0.34 mm。"
    )
    rep.add(
        f"- つまみの片道 {LIMIT:.2f} mm、有効押し込み量 {min(pushes):.3f}〜{max(pushes):.3f} mm、"
        f"公称の余裕 {min(pushes) - 1:.3f} mm、公差込みの余裕 {min(margins):.3f} mm。"
    )
    if lay.side == "right":
        narrow = foot + g.box(x + 2.08, x + 2.5, 0.6, 1.6, 3, 5.3)
        shortened = opening(narrow, x, 4.14)[0] - thumb[3]
        for label, detected in [
            ("底ねじ横の壁を薄くする", battery_web(h["foot"] - g.box(28, 29, 34, 35.8, 1.2, 2.6)) < 0.75),
            ("腕の下面を直角に戻す", not fork_entry(part + g.box(1.3, 1.9, -4.5, -4, 5.55, 6), min(floors))),
            ("前後ガイドを広げる", tilted_push(slit[0], points, yg + 0.45, zg)["tilted_push"] < 1.05),
            ("上下ガイドを広げる", tilted_push(slit[0], points, yg, zg + 0.5)["tilted_push"] < 1.05),
            (
                "傾いたつまみと狭いスリット",
                tilted_push(shortened + thumb[3], points, yg, zg)["tilted_push"] < 1.05,
            ),
            ("USB 下壁を切削", (sill - (foot - g.box(-2, 2, 0, 1, 0, 1))).volume() > EPS),
            ("脚の下を埋める", hit(fillets, foot + g.box(4, 5, -6, -5, -1, 0)) > EPS),
            ("ねじを前に移動", screws.translate((0, 0.35, 0)).min_gap(lands, 2) < 0.72),
            ("下唇を下げる", hit(board.translate((0, 0, 0.34)), g.box(10, 15, -0.2, 0.2, 1.82, 2)) > EPS),
            ("スリットを狭める", not stroke_ok(effective_stem_push(shortened, plays[1]))),
            ("押し込み過ぎ", not stroke_ok(effective_stem_push(1.65, plays[1]))),
            (
                "スリットを広げる",
                hit(foot - g.box(14, 16, 0, 3, 3, 6.5), slide.translate((1.56, 0, 0))) < EPS,
            ),
            ("遮光板を短縮", shadows(slot, part - g.box(3, 6, -2, 1, 0, 8), x, 0) > EPS),
            ("目地の裏を切削", front_gap(case, foot - g.box(-9, -8, -2, 3, 0, 3)) > EPS),
            ("プラグを横にずらす", hit(plug.translate((1, 0, 0)), foot) > EPS),
            ("基板タブを延長", tab.translate((0, 0.1, 0)).min_gap(foot, 2) < 0.3),
            ("フォークを横にずらす", hit(slide.translate((0.2, 0, 0)), peg) > EPS),
            ("天井にリブを追加", hit(swept, case + g.box(12, 14, -4, 0, 6, 8)) > EPS),
            ("スリットを塞ぐ", opening(foot + g.box(14, 15, 1, 2, 4, 5), x, 4.14)[0] < 2),
        ]:
            rep.expect(detected, "境界試験で見逃し " + label)
            rep.add(f"- {label}  " + ("検出" if detected else "見逃し"))
