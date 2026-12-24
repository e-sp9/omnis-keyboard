"""Inspect the assembled STL meshes in each fastener's own frame."""

from itertools import combinations
import math

import numpy as np

from . import fasteners as b, fixtures as f, geom as g, parts, shell

EPS = .0005  # mm³, rounds to zero at 3 decimals


def installed(j, h):
    """Fastening order. The foot is on the bench until the very last step."""
    groups = {
        'メイン基板': ('plate', 'keys', 'main_pcb', 'sockets'),
        '光学': ('foot', 'ball_pcb', 'sensor_chip'),
        '背面': ('foot', 'ball_pcb', 'sensor_chip', 'rear_pcb'),
        'コーナー基板': ('corner_module', 'corner_pcb', 'corner_sockets', 'washer',
                     'encoder', 'encoder_leads', 'wheel'),
    }
    groups['押さえ'] = groups['コーナー基板'] + ('saddle',)
    # The two ear screws go in on the bench, before pressing the dial onto the shaft.
    groups['エンコーダー基板'] = ('saddle', 'encoder')
    groups['ファセット'] = groups['押さえ'] + ('base', 'clamps')
    groups['プレート'] = groups['ファセット'] + groups['メイン基板'] + ('ball_cup', 'ball', 'wire')
    return [k for k in groups.get(j.group, h) if k in h]


def radial(m, height, ray=8):
    points = []
    for axis in np.eye(2):
        for s in (-1, 1):
            hits = m.ray_cast([0, 0, height], [*(axis * s * ray), height])
            if not hits:
                return np.array([np.inf, np.inf]), 0.
            points.append(np.array(hits[0].position[:2]))
    # A horizontal bore can have a pitched crown. Use both sides at the
    # equator and the lower tangent for its centre in that case.
    x0, x1, y0, y1 = points
    radius = (x1[0] - x0[0]) / 2
    if x1[0] - x0[0] > 1.1 * (y1[1] - y0[1]):
        radius = (y1[1] - y0[1]) / 2
        return np.array([x0[0] + radius, (y0[1] + y1[1])/2]), radius
    y = (y0[1] + y1[1]) / 2
    if y1[1] - y0[1] > radius * 2.2:
        y = y0[1] + radius
    if -y0[1] > radius * 1.2:
        y = y1[1] - radius
    return np.array([(x1[0] + x0[0]) / 2, y]), radius


def blind_end(host, p, j):
    # Probe both the cone tip and the entire perimeter of the flat bottom.
    skin = math.inf
    depth = math.inf
    for r in (0., p.insert_hole_d / 2 - .012):
        for a in np.linspace(0, 2 * np.pi, 32, endpoint=False) if r else [0]:
            q = [r * np.cos(a), r * np.sin(a)]
            hits = host.ray_cast([*q, -.1], [*q, -40])
            if hits:
                hits = [hits[0]] + [hit for hit in hits[1:] if
                                    abs(hit.position[2]-hits[0].position[2]) > .00001]
            if len(hits) < 2:
                return 0., 0.
            skin = min(skin, hits[0].position[2] - hits[1].position[2])
            depth = min(depth, -hits[0].position[2])
    return skin, depth


def cutter(p, j):
    """Nominal cavity in the joint frame, including roofs and the blind tip."""
    if j.group == '光学':
        return b.crown(p, j.depth).mirror((0, 1, 0))
    if j.group == 'ファセット':
        return b.crown(p, j.depth, slope=b.facet_boss(p)[2])
    if j.group == 'エンコーダー基板':
        from .left_corner import ear_pilot
        return ear_pilot(p)
    void = b.pilot(p, j.depth)
    if j.group == '底面':
        void += b.pillar_tip(p).mirror((0, 0, 1))
    return void


def walls(host, p, j):
    # Measure Euclidean clearance to all other voids, including oblique faces
    # and neighbouring cuts. Exclude the open seating plane and seal just the
    # pilot (2 µm allowance for STL rounding at intersections of roof flanks).
    void = cutter(p, j)
    region = g.box(-7, 7, -7, 7, -j.depth-5, -.00005)
    tolerance = g.box(-.002, .002, -.002, .002, -.002, .002)
    air = (region - host) - void.minkowski_sum(tolerance)
    side = air ^ g.box(-7, 7, -7, 7, -j.depth, 0)
    return void.min_gap(side, 4), void.min_gap(air, 4)


def wall_thickness(host, p, j):
    return walls(host, p, j)[0]


def stack(j, grip):
    # Acceptance limits of each PCB. A printed load path has an assumed
    # ±0.10 mm stack error. The corner washer bears on the post, not FR4.
    low, high = {
        'メイン基板': (1.44, 1.76), '光学': (1.44, 1.76),
        '背面': (1.44, 1.70), 'エンコーダー基板': (1.54, 1.62),
    }.get(j.group, (grip - .10, grip + .10))
    return low, high, j.length - .20 - high, j.length + .20 - low


def capacity(p, depth, tip, diameter):
    """Upper bound on displacement, ignoring knurl valleys and gabled roofs.

    Integrate the guide and frustum on either side of the OD crossing.
    Inscribe a circle in the 64-gon. Reserve the entire region down to
    the longest screw tip, even the annulus outside the screw. This is
    a free-volume check, not a prediction of the direction of melt flow.
    """
    r = diameter / 2
    m = p.insert_mouth_d * np.cos(np.pi / 64) / 2
    n = p.insert_od / 2
    h = p.insert_relief - p.insert_land
    upper = h * (m - n) / (m - r)
    pocket = np.pi * (p.insert_land * (m*m - n*n) + upper * (m*m + m*n - 2*n*n) / 3)
    displaced = np.pi * ((p.insert_length - p.insert_relief) * (n*n - r*r)
                         + (h - upper) * (2*n*n - n*r - r*r) / 3)
    lower = np.pi * r*r * max(0, depth - max(p.insert_length, tip))
    return displaced, pocket, lower, max(0., displaced - pocket - lower)


def fit_errors(host, p, j, depth, grip):
    from .params import INSERT_DIAMETERS
    errors = []
    _, _, shortest, longest = stack(j, grip)
    # The last complete thread is limited by either the tip or the nut exit.
    effective = min(shortest - .20, p.insert_length - .20) - .20
    reserve = depth - longest
    if (abs(grip - j.grip) > .01 or j.length not in {5, 6, 12}
            or effective < 1.80 - 1e-5 or reserve < .85 - 1e-5):
        errors.append("ネジ長")
    if (p.insert_length != 3 or p.insert_od != 3.5 or p.insert_hole_d not in INSERT_DIAMETERS
            or not 3.65 <= p.insert_mouth_d <= 3.80
            or not .45 <= p.insert_relief <= .70 or p.insert_land < .20
            or p.insert_relief - p.insert_land < (p.insert_mouth_d - p.insert_hole_d) / 2):
        return errors + ["圧入寸法"], effective, reserve
    # Include the straight guide and full taper, independent of any extra gable.
    gauge = b.pilot(p, j.depth) ^ g.box(-3, 3, -3, 3, -j.depth, -.001)
    if abs((gauge ^ host).volume()) >= EPS:
        errors.append("圧入リリーフ")
    # Budget for another 0.10 mm diametral contraction beyond the CAD polygon.
    d = p.insert_hole_d * np.cos(np.pi / 64) - .10
    displaced, pocket, lower, overflow = capacity(p, depth, longest, d)
    if pocket < .25 or overflow or lower < displaced:
        errors.append("樹脂逃げ容積")
    return errors, effective, reserve


def measure(p, j, h):
    host, mate = j.local(h[j.host]), j.local(h[j.mate])
    # The flat floor at the mouth of an ear pilot runs 1.61 deep; probe the round bore under it.
    centre, radius = radial(host, -2. if j.group == 'エンコーダー基板' else -1.)
    offsets = []
    slot = j.group == "押さえ" and j.local(h["encoder"]).bounding_box()[0] > 0
    for z in (.30*j.grip, .66*j.grip):
        if slot:
            # Left lug opens to +X. The end arc and parallel walls locate
            # the shank. The complete upper bore locates the head.
            rays = [mate.ray_cast([0, 0, z], [x, y, z]) for x, y in ((-2, 0), (0, 2), (0, -2))]
            if not all(rays):
                offsets.append(np.inf)
                continue
            end, top, bottom = (hits[0].position for hits in rays)
            r = (top[1] - bottom[1]) / 2
            q = np.array([end[0] + r, (top[1] + bottom[1])/2])
        else:
            q, r = radial(mate, z)
        offsets.append(np.linalg.norm(centre - q) if abs(2*r - p.m2_clear_d) < .012 else np.inf)
    if slot:
        q, r = radial(mate, j.grip - .7)
        opening = g.box(0, 1.55, -1.14, 1.14, .01, j.grip - 1.01)
        seat = mate.slice(j.grip - .01) ^ b.disc((0, 0), 3.8)
        if abs((opening ^ mate).volume()) > EPS or seat.area() < 3.1:
            offsets.append(np.inf)
        offsets.append(np.linalg.norm(centre - q) if abs(2*r - p.m2_clear_d) < .012 else np.inf)
    floor, depth = blind_end(host, p, j)
    wall, skin = walls(host, p, j)
    driver = j.driver()
    clash = max((abs((driver ^ h[k]).volume()) for k in installed(j, h)), default=0.)
    errors = []
    if max(offsets) >= .01 or abs(radius*2 - p.insert_hole_d) > .012:
        errors.append("同軸度・径")
    if min(floor, skin) < 1.2 - 1e-4:
        errors.append("残肉")
    if depth < p.insert_length + .8 - 1e-4 or abs(depth-j.depth) > .04:
        errors.append("下穴深さ")
    if wall < 1.25 - .001:
        errors.append("ボス壁")
    if clash >= EPS:
        errors.append("工具")
    # Measure the furthest bearing plane in the STL, including slit bridges.
    bearings = []
    for angle in np.arange(0,360,15):
        a = np.deg2rad(angle)
        x,y = 1.70*np.array([np.cos(a),np.sin(a)])
        hit = mate.ray_cast([x,y,j.grip+.5],[x,y,.02])
        if hit:
            bearings.append(hit[0].position[2])
    grip = max(bearings,default=np.inf)
    reasons, engagement, reserve = fit_errors(host, p, j, depth, grip)
    errors.extend(reasons)
    if j.group == "底面":
        # Determine the first bearing road on the stepped shoulder and
        # measure the bottom plane of the printed part, independent of Params.
        bearings = []
        for sign in (-1, 1):
            for x, y in ((sign*1.70, 0), (0, sign*1.70)):
                hits = mate.ray_cast([x, y, 8], [x, y, .1])
                if hits:
                    bearings.append(hits[0].position[2])
        if not bearings or mate.bounding_box()[5] - max(bearings) - 2 < .4 - 1e-4:
            errors.append("頭の沈み")
        if abs((b.shaft(4.49, j.grip+.01, p.foot_h) ^ mate).volume()) >= EPS:
            errors.append("頭の径")
    return errors, (max(offsets), floor, wall, skin, clash, engagement, reserve)


def coupon(rep, p, m):
    from .params import INSERT_DIAMETERS
    for i, diameter in enumerate(INSERT_DIAMETERS):
        side = m.translate((-1-8.2*i,10.8,-4.25)).rotate((-90,0,0))
        _, radius = radial(side, -1)
        bottom = side.ray_cast([0,0,1], [0,0,-10])
        peak = side.ray_cast([0,0,-1],[0,4,-1])
        rep.expect(bottom and abs(bottom[0].position[2]+p.insert_depth) < .001
                   and abs(2*radius-diameter)<.003 and peak and peak[0].position[1]>1.35*radius,
                   f"涙滴穴 Ø{diameter:g} 深さ{p.insert_depth}")
        for row, depth in enumerate((p.insert_depth,p.encoder_depth)):
            local = m.translate((-1 - 8.2*i, -8*row, 0))
            _, r = radial(local, 2.)
            _, entry = radial(local, depth + 1.19)
            bottom = local.ray_cast([0,0,8], [0,0,-1])
            rep.expect(bottom and abs(bottom[0].position[2]-1.2) < .001
                       and abs(2*r-diameter) < .003
                       and abs(entry-p.insert_mouth_d/2) < .003,
                       f"圧入試験片 Ø{diameter:g} 深さ{depth}")


def inspect(rep, p, lay, h):
    side = lay.side
    jobs = b.joints(p, lay)
    rep.expect(len(jobs) == (19 if side == "left" else 13), f"{side} インサート数")
    rep.add(f"## {side} M2 インサートと工具の経路")
    rows = []
    clear = min(np.linalg.norm(q - np.asarray(s)) - .5*(p.pad_d+p.m2_head_d)
                for q in shell.pad_centres(p, lay) for s in p.base_screws)
    rep.expect(clear > 0, "底のざぐりとゴム足の距離")
    rep.add(f"- 底のざぐりからゴム足まで {clear:.3f} mm。")
    gaps = list(locator_gaps(p, lay, h))
    main = 4 * len(p.plate_locators)
    rep.expect(.03999 <= min(gaps[:main]) and max(gaps[:main]) <= .05001, "段付きキー軸の片側すき間")
    rep.expect(.07999 <= min(gaps[main:]) and max(gaps[main:]) <= .10001, "位置決めピンの片側すき間")
    rep.add(f"- 位置決めの片側すき間 {min(gaps):.3f}〜{max(gaps):.3f} mm。")
    for i, j in enumerate(jobs):
        errors, result = measure(p, j, h)
        # Previously installed screws on the bench or inside the shell.
        other = max((abs((j.driver() ^ k.screw()).volume()) for k in jobs
                     if k is not j and k.host in installed(j,h) and k.mate in installed(j,h)
                     and (j.group == '底面' or k.group != '底面')), default=0.)
        if other >= EPS:
            errors.append("工具と取付済みのネジ")
        rep.expect(not errors, f"{side} {i+1} {j.group} " + "・".join(errors))
        rows.append([j.group, i+1, j.length, j.depth, *(f"{n:.4f}" for n in result)])
    rep.table(["取付部","番号","ネジ長","深さ","偏心","底の残肉","周壁","最短3D","工具干渉 mm³","有効かかり","公差込み底余裕"], rows)
    # All hardware installed. Check each body against all the others, including
    # the tapped host. Springs and stem contact inside the same switch are intentional.
    objects = dict(h)
    left = side == 'left'
    socket, pads = f.rev_c_socket(p, left)
    pins = parts.legs(p, 0, not left)[0]
    # Each switch may only enter the contacts belonging to that same switch.
    contacts = shell.to_world(p, lay, g.union_all(
        f.on_board_key(p, k, pins ^ (socket + pads), left) for k in lay.keys))
    objects.update({f"M2-{i+1}": j.screw() for i,j in enumerate(jobs)})
    maximum = 0.
    count = 0
    for x, y in combinations(objects, 2):
        if {x,y} <= {'switch_lower','switch_leg','switch_pins'} or {x,y} in (
                {'corner_switch','corner_legs'}, {'stems','caps'}, {'stems','switch_lower'},
                {'stems','switch_upper'}, {'switch_upper','switch_lower'}):
            continue
        common = objects[x] ^ objects[y]
        if {x, y} == {'switch_pins','sockets'}:
            common -= contacts
        if {x, y} == {'wheel', 'encoder'}:
            from .left_corner import rib_press
            common -= rib_press(p, lay)  # crush ribs on the shaft (satellite_checks)
        v = abs(common.volume())
        maximum = max(maximum, v)
        count += 1
        rep.expect(v < EPS, f"{side} {x} × {y} {v:.5f} mm³")
    rep.add(f"- 全{count}組の最大干渉 {maximum:.3f} mm³。")
    rot, org = shell.frame(p, lay)
    deck = g.move(h['main_pcb'], rot.T, -rot.T @ org)
    rep.expect(board_height(p, deck), "基板座面とスイッチ底面の一致")
    def seating(holder, card, frame, keys, datum, width, sign):
        # Loaded face area of each seat within one key pitch. This is a
        # geometric check and average pressure, not a pull-out strength rating.
        r, o = frame
        common = h[holder] ^ h[card].translate(.04*sign*r[:,2])
        areas = {}
        for key in keys:
            region = g.move(g.prism(key.square(width), datum-.08, datum+.08), r, o)
            area = abs((common ^ region).volume())/.04
            areas[key.name] = area
            rep.expect(area > 0, f"{card} {key.name} の受け座")
        minimum = min(areas.values())
        rep.add(f"- {card} のキー周囲 {len(keys)} か所で最小の受け面積 {minimum:.2f} mm²。"
                f"30 Nをその面で均等に受けた場合の平均面圧 {30/max(minimum,.001):.3f} MPa。")
        return areas

    seating("plate", "main_pcb", (rot,org), lay.keys, -p.seat_t, 17, 1)
    for y in (-20., 20.):
        region = g.move(g.box(74,80,y-4,y+4,-2.2,1.4), rot, org)
        contact = ((h["plate"].translate(-.05*rot[:,2]) ^ h["base"]) ^ region).volume()/.05
        rep.add(f"- 高い側の差し込み段差 v={y:g} の受け面積 {contact:.2f} mm²。")
        rep.expect(contact > 8, "高い側の差し込み段差")
    from . import interfaces
    interfaces.inspect(rep,p,lay,h,jobs)
    if side == 'right':
        opt, org = f.optical_frame(p)
        lip = g.move(h['foot'], opt.T, -opt.T @ org)
        y = f.board_plane(p)
        flange = f.patch(p.lens_x, 0, 12.9, 8.25, 0, p.lens_height).rotate((90,0,0)).translate((0,y,p.ball_z))
        stop = abs((flange.translate((0,-.2,0)) ^ lip).volume())
        rep.expect(abs((flange ^ lip).volume()) < EPS and stop > .1, "レンズの段付き保持")
        rep.add(f"- レンズを球側へ0.2 mm移動すると段に {stop:.3f} mm³ 当たる。")
    else:
        from . import left_corner
        r, o = shell.ball_cup_frame(p, lay)
        bearing = seating("corner_module", "corner_pcb", (r,o), left_corner.keys(p),
                          p.corner_datum, 19, -1)
        rep.add(f"- 音声入力キー周囲の受け面積 {bearing['voice']:.2f} mm²。")
        for q in p.corner_screws:
            region = g.move(b.shaft(10.4, 2., 2.4, q), r, o)
            area = ((h["corner_pcb"].translate(-.05*r[:,2]) ^ h["corner_module"]) ^ region).volume() / .05
            rep.add(f"- コーナー基板 {q} の支持面積 {area:.2f} mm²。")
            rep.expect(area > 10, f"コーナー基板の両側支持 {q}")
        interfaces.corner(rep,p,lay,h)
        for clamp in h['clamps'].decompose():
            rep.expect(abs(clamp.min_gap(h['base'], 10)-.30) < .01 and
                       clamp.min_gap(h['corner_module'], 10) < .01, "押さえと窓枠の着座")


def board_height(p, deck):
    return (abs(deck.bounding_box()[5] + 2.2) < .001 and abs(p.pcb_t - 1.60) < .001
            and abs(p.sw_below - 2.2) < .001)


def isolation(board, weights):
    return board.min_gap(weights, 50.) >= 2. - .00001


def locator_gaps(p, lay, h):
    """Measure both sides of each fit in the actual bore at half board thickness."""
    cases = [('main_pcb', 'keys', shell.frame(p, lay), p.plate_locators, -p.seat_t, -1),
             ('rear_pcb', 'foot', b.rear_frame(p, lay), p.rear_locators, 0., 1)]
    if lay.side == 'left':
        cases.append(('corner_pcb', 'corner_module', shell.ball_cup_frame(p, lay),
                      p.corner_locators, p.corner_datum, 1))
    else:
        r, o = f.optical_frame(p)
        m, v = b.optical_mount(p)
        cases.append(('ball_pcb', 'foot', (r @ m, r @ v + o), p.optical_locators, 0., -1))
    for board, holder, (r, o), sites, datum, sign in cases:
        for u, v in sites:
            origin = o + r @ [u, v, datum + sign * (.1 if board == "rear_pcb" else p.pcb_t/2)]
            axes = r[:,:2]
            if board == 'ball_pcb':
                axes = (r @ g.rot_z(45))[:,:2]
            for d in (*axes.T, *-axes.T):
                edge, post = [h[k].ray_cast(origin, origin + 4*d) for k in (board, holder)]
                if not edge or not post:
                    yield np.inf
                else:
                    yield d @ (np.array(edge[0].position) - post[0].position)


def boundaries(rep, p, lay, h):
    """Exercise the production checks with faulty solids, without writing new STLs."""
    from . import alignment, interfaces
    interfaces.boundaries(rep,p,lay,h)
    if lay.side == "left":
        return

    def detects(name, condition):
        rep.expect(condition, "境界試験で見逃し " + name)
        rep.add(f"- {name}  " + ("検出" if condition else "見逃し"))

    rep.add("## 形状を変えた境界試験")
    base = b.joints(p, lay)[0]

    def faulty(label, error, key, solid):
        reasons, _ = measure(p, base, h | {key: solid})
        detects(label, error in reasons)

    faulty("軸を 0.02 mm 移動", "同軸度・径", "foot", h["foot"].translate((.02,0,0)))
    z = -base.depth - .25
    faulty("下穴の底に空洞", "残肉", "base", h["base"] - base.world(b.shaft(p.insert_hole_d+.1, z-.4, z)))
    notch = base.world(g.box(p.insert_hole_d/2 + 1.1, 4, -1, 1, -3, -.5))
    faulty("ボスの壁を 1.1 mm に切削", "ボス壁", "base", h["base"] - notch)
    ring = base.world(b.shaft(p.m2_head_d+.1, base.grip, base.grip+.25)
                      - b.shaft(p.m2_clear_d, 0, 10))
    faulty("ネジ頭が 0.25 mm しか沈まない", "頭の沈み", "foot", h["foot"] + ring)
    for d, radius in ((25, 1.5), (95, 2.7)):
        block = base.world(b.shaft(.8, d, d+1, (radius, 0)))
        faulty(f"工具の経路に突起 {d} mm", "工具", "foot", h["foot"] + block)
    r, o = shell.frame(p, lay)
    deck = g.move(h["main_pcb"], r.T, -r.T @ o)
    detects("基板を 0.02 mm 下げる", not board_height(p, deck.translate((0,0,-.02))))
    enlarged = b.shaft(p.dowel_d+.24, -6, 0, p.plate_locators[0])
    wrong = h | {'main_pcb': h['main_pcb'] - g.move(enlarged, r, o)}
    detects("位置決め穴の片側に 0.12 mm の遊び", max(locator_gaps(p, lay, wrong)) > .1001)
    block = g.box(0, 1, 0, 1, 0, 1)
    detects("絶縁距離 1.99 mm", not isolation(block, block.translate((0,0,2.99))))
    printed = deck.translate((0,0,p.seat_t)).mirror((0,0,1))
    # Cut through a real land and put a screw on its centre.
    pads = f.on_board_key(p, lay.keys[0], f.rev_c_socket(p, False)[1])
    land = pads.decompose()[0]
    x, y = np.array(land.bounding_box()).reshape(2,3).mean(axis=0)[:2]
    test = type(rep)()
    alignment.rev_c_clearance(test, p.with_(plate_screws=((x,y),)), lay,
                              printed - g.box(x, 140, -100, 100, -2, 20))
    detects("ランドの位置で基板を切断", any("ランドから基板端" in s for s in test.failures))
    detects("ランド上にネジ座面を配置", any("ネジ座面と位置決め穴" in s for s in test.failures))
