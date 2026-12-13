"""Inspect the assembled STL meshes in each fastener's own frame."""

from itertools import combinations
import math

import numpy as np

from . import fasteners as b, fixtures as f, geom as g, parts, shell

EPS = .0005  # mm³, rounds to zero at 3 decimals


def installed(j, h):
    """Fastening order. The foot is on the bench until the very last step."""
    groups = {
        '主基板': ('plate', 'dowels', 'main_pcb', 'sockets'),
        '光学': ('foot', 'ball_pcb', 'optical_dowels', 'sensor_chip'),
        '背面': ('foot', 'ball_pcb', 'optical_dowels', 'sensor_chip', 'rear_pcb'),
        'コーナー基板': ('corner_module', 'corner_pcb', 'corner_sockets', 'washer',
                     'encoder', 'encoder_leads', 'wheel'),
    }
    groups['押さえ'] = groups['コーナー基板'] + ('saddle',)
    groups['ファセット'] = groups['押さえ'] + ('base', 'clamps')
    groups['プレート'] = groups['ファセット'] + groups['主基板'] + ('ball_cup', 'ball', 'wire')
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


def wall_thickness(host, p, j):
    # Test a continuous annulus, with the conical mouth included. Compare
    # against the as-built void to catch slots as well as thin outer walls.
    r = p.insert_hole_d / 2
    void = b.pilot(p, j.depth + .01, 2*r + .01)
    if j.group == '光学':
        t = (r + .006) / np.sqrt(2)
        void += g.prism(g.section([(-t, -t), (0, -2*t - .08), (t, -t)]), -j.depth-.01, .02)
    def missing(w):
        # Include the full-depth cylindrical wall plus the flared entry.
        outer = b.shaft(2*(r+w), -j.depth+.005, -.005)
        c = p.insert_chamfer
        outer += g.Manifold.cylinder(c-.005, r+w, r+w+c-.005, 64).translate((0, 0, -c))
        if j.group == '光学':
            outer += g.prism(g.grow(void.slice(-1), w, True), -j.depth+.005, -.005)
        return abs(((outer - void) - host).volume()) > .00005
    lo, hi = 0., 3.
    for _ in range(12):
        mid = (lo + hi) / 2
        if missing(mid):
            hi = mid
        else:
            lo = mid
    return lo


def measure(p, j, h):
    host, mate = j.local(h[j.host]), j.local(h[j.mate])
    centre, radius = radial(host, -1.)
    offsets = []
    for frac in (.30, .66):
        q, r = radial(mate, j.grip * frac)
        offsets.append(np.linalg.norm(centre - q) if abs(2*r - p.m2_clear_d) < .012 else np.inf)
    floor, depth = blind_end(host, p, j)
    wall = wall_thickness(host, p, j)
    driver = j.driver()
    clash = max((abs((driver ^ h[k]).volume()) for k in installed(j, h)), default=0.)
    errors = []
    if max(offsets) >= .01 or abs(radius*2 - p.insert_hole_d) > .012:
        errors.append("同軸度・径")
    if floor < 1.2 - 1e-4:
        errors.append("残肉")
    if depth < int(j.depth) + .8 - 1e-4 or abs(depth-j.depth) > .04:
        errors.append("下穴深さ")
    if wall < 1.25 - .001 or p.insert_boss_d < max(5.5, p.insert_hole_d + 2.5):
        errors.append("ボス壁")
    if clash >= EPS:
        errors.append("工具")
    if not 2.5 <= j.length - j.grip <= j.depth - .2:
        errors.append("ネジ長")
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
    return errors, (max(offsets), floor, wall, clash)


def coupon(rep, p, m):
    for i, diameter in enumerate((2.8, 2.9, 3., 3.1, 3.2)):
        for row, depth in enumerate((5, 4)):
            local = m.translate((-1 - 8.2*i, -8*row, 0))
            _, r = radial(local, 2.)
            _, entry = radial(local, depth + 1.19)
            bottom = local.ray_cast([0,0,7], [0,0,-1])
            rep.expect(bottom and abs(bottom[0].position[2]-1.2) < .001
                       and abs(2*r-diameter) < .003
                       and abs(entry-r-p.insert_chamfer+.01) < .003,
                       f"圧入試験片 Ø{diameter:g} 深さ{depth}")


def inspect(rep, p, lay, h):
    side = lay.side
    jobs = b.joints(p, lay)
    rep.add(f"## {side} M2 インサートと工具の経路")
    rows = []
    clear = min(np.linalg.norm(q - np.asarray(s)) - .5*(p.pad_d+p.m2_head_d)
                for q in shell.pad_centres(p, lay) for s in p.base_screws)
    rep.expect(clear > 0, "底のざぐりとゴム足の距離")
    rep.add(f"- 底のざぐりからゴム足まで {clear:.3f} mm。")
    gaps = list(locator_gaps(p, lay, h))
    rep.expect(.07999 <= min(gaps) and max(gaps) <= .10001, "位置決めピンの片側すき間")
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
    rep.table(["取付部","番号","ネジ長","深さ","偏心","底の残肉","周壁","工具干渉 mm³"], rows)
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
        v = abs(common.volume())
        maximum = max(maximum, v)
        count += 1
        rep.expect(v < EPS, f"{side} {x} × {y} {v:.5f} mm³")
    rep.add(f"- 全{count}組の最大干渉 {maximum:.3f} mm³。")
    rot, org = shell.frame(p, lay)
    deck = g.move(h['main_pcb'], rot.T, -rot.T @ org)
    top = deck.bounding_box()[5]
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
    radio = g.move(f.controller(p, left), rot, org)
    clear = min(radio.min_gap(h[k], 30.) for k in ('base','foot','battery','sockets','weights'))
    rep.expect(clear > 0 and np.allclose(p.mcu_size,(10.,15.,2.5)), "無線モジュールの空間")
    rep.add(f"- 無線モジュールの外形から周囲まで {clear:.3f} mm。")
    for k in ('battery', 'rear_pcb'):
        gap = h[k].min_gap(h['weights'], 50.)
        rep.expect(isolation(h[k], h["weights"]), f"{k} 導電ウエイトとの距離 {gap:.3f}")
        rep.add(f"- {k} とウエイトの最短距離 {gap:.3f} mm。")
    rep.add("- 電池ボックスとラグからの距離 " + "、".join(
        f"{k} {h['battery'].min_gap(h[k], 100):.3f} mm" for k in ('main_pcb','sockets','base')))
    # Straight unplugging space, measured beyond the housing.
    main = [f.patch(x,y,w,d,top-p.pcb_t-height-4,top-p.pcb_t-height)
            for x,y,w,d,height in f.main_ports(p,side == 'left')]
    main_space = g.move(g.union_all(main), rot, org)
    rear_space = g.move(b.rear_parts(p, True), *b.rear_frame(p, lay))
    for name, envelope in [('主基板',main_space),('背面',rear_space)]:
        near = min(envelope.min_gap(h[k], 100) for k in
                   ('base','foot','battery','weights','corner_module','ball_cup','sockets') if k in h)
        rep.add(f"- {name}のコネクタを抜く空間から周囲まで {near:.3f} mm。")
        rep.expect(near > 0, name + "のコネクタ抜き差し")
    frame = b.rear_frame(p, lay)
    rep.expect(np.allclose(p.aa_size, (17, 57)) and p.aa_height == 14
               and np.allclose(p.aa_lug, (8,6,1.6)), "電池ボックスとラグの寸法")
    rep.expect(abs(p.rear_origin[2]+p.pcb_t+p.usb_size[2]/2-11.1) < .01,
               "USB-C の中心高さ")
    plug = g.move(g.box(-6.25,6.25,0,16,.05,6.55), *frame)
    travel = g.move(g.box(8.,14.,0,6,1.8,3.9), *frame)
    rep.expect(max(abs((m ^ h["base"]).volume()) for m in (plug,travel)) < EPS
               and plug.min_gap(travel, 10) > 0, "USBプラグとスイッチの同時操作")
    if side == 'right':
        socket, pads = f.rev_c_socket(p, False)
        inner = g.move(f.on_board_key(p, lay.key("c4r2"), socket + pads), rot, org)
        distance = inner.min_gap(h['base'], 20)
        rep.add(f"- 右 c4r2 と銀ケースまで {distance:.3f} mm。")
        rep.expect(distance >= .8, "右 c4r2 のソケットと銀ケースの離隔")
        rep.expect(np.allclose(p.lens_wh, (12.90, 8.25)) and p.working_distance == 2.40
                   and abs(p.sensor_yaw_offset) == 5, "光学系の寸法")
        opt, org = f.optical_frame(p)
        card = g.move(h['ball_pcb'], opt.T, -opt.T @ org)
        lip = g.move(h['foot'], opt.T, -opt.T @ org)
        y = f.board_plane(p)
        flange = f.patch(0, 0, 12.9, 8.25, 0, p.lens_height).rotate((90,0,0)).translate((0,y,p.ball_z))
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
        rep.expect(p.encoder_board[0] >= 16.4, "エンコーダー小基板の幅")
        for clamp in h['clamps'].decompose():
            rep.expect(clamp.min_gap(h['base'], 10) < .01 and
                       clamp.min_gap(h['corner_module'], 10) < .01, "押さえと窓枠の着座")


def board_height(p, deck):
    return (abs(deck.bounding_box()[5] + 2.2) < .001 and abs(p.pcb_t - 1.60) < .001
            and abs(p.sw_below - 2.2) < .001)


def isolation(board, weights):
    return board.min_gap(weights, 50.) >= 2. - .00001


def locator_gaps(p, lay, h):
    """Measure both sides of each fit in the actual bore at half board thickness."""
    cases = [('main_pcb', 'dowels', shell.frame(p, lay), p.plate_locators, -p.seat_t, -1),
             ('rear_pcb', 'foot', b.rear_frame(p, lay), p.rear_locators, 0., 1)]
    if lay.side == 'left':
        cases.append(('corner_pcb', 'corner_module', shell.ball_cup_frame(p, lay),
                      p.corner_locators, p.corner_datum, 1))
    else:
        r, o = f.optical_frame(p)
        m, v = b.optical_mount(p)
        cases.append(('ball_pcb', 'optical_dowels', (r @ m, r @ v + o), p.optical_locators, 0., -1))
    for board, holder, (r, o), sites, datum, sign in cases:
        for u, v in sites:
            origin = o + r @ [u, v, datum + sign * p.pcb_t/2]
            for d in (r[:, 0], r[:, 1], -r[:, 0], -r[:, 1]):
                edge, post = [h[k].ray_cast(origin, origin + 4*d) for k in (board, holder)]
                if not edge or not post:
                    yield np.inf
                else:
                    yield d @ (np.array(edge[0].position) - post[0].position)


def boundaries(rep, p, lay, h):
    """Exercise the production checks with faulty solids, without writing new STLs."""
    from . import alignment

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
    faulty("下穴の底に空洞", "残肉", "base", h["base"] - base.world(b.shaft(3.1, z-.4, z)))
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
    # Cut through a real copper land and put a screw on its centre.
    pads = f.on_board_key(p, lay.keys[0], f.rev_c_socket(p, False)[1])
    land = pads.decompose()[0]
    x, y = np.array(land.bounding_box()).reshape(2,3).mean(axis=0)[:2]
    test = type(rep)()
    alignment.rev_c_clearance(test, p.with_(plate_screws=((x,y),)), lay,
                              printed - g.box(x, 140, -100, 100, -2, 20))
    detects("ランドの位置で基板を切断", any("ランドから基板端" in s for s in test.failures))
    detects("ランド上にネジ座面を配置", any("ネジ座面と位置決め穴" in s for s in test.failures))
