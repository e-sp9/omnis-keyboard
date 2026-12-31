"""Checks in common assembly coordinates, including negative controls."""

from functools import cache
from itertools import combinations, product

import numpy as np
from manifold3d import JoinType
from manifold3d import Manifold as M

from . import analysis, battery_wires, fasteners, harness, pcb, shell
from . import geom as g
from .battery import (
    BOLTS,
    CS,
    B,
    Z,
    aperture,
    bore,
    cell,
    contacts,
    coupon,
    flip,
    guides,
    join,
    leaf,
    lid,
    lug,
    marks,
    motion,
    pin,
    place,
    pos,
    roof,
    screw_head,
    screws,
)

# The printed meshes have float32 coordinates. A coincident face can leave
# a few ten-thousandths of a mm³ after transforming back to assembly axes.
EPS = 0.0005
ALLOWANCE = 0.20 * np.sqrt(3) + 0.10
SEAT_TOLERANCE = .10
MIN_HEAD_GAP = .10


def hit(a, b):
    return abs((a ^ b).volume())


def catch():
    # X coordinate needed to separate the cam and the beam, directly from CAD.
    tongue = lid() ^ B(28, 34, -3, 3, 1.6, 6)
    blade = leaf() ^ B(31, 34, -2, 2, 1.7, 4.5)

    def delta(q):
        low, high = -0.7, 1.35
        m = flip(tongue, q)
        for _ in range(17):
            mid = (low + high) / 2
            if (m ^ blade.translate([mid, 0, 0])).volume() > 1e-10:
                low = mid
            else:
                high = mid
        return high

    return delta


def bent(t):
    # Mesh the fixed-fixed shape, with the two captured end keys stationary.
    # The 4.5 mm wide cam is a short nearly rigid central boss.
    bars = []
    for sign in [-1, 1]:

        def x(y):
            a = (20 - y) / 17.75
            return t * a * a * (3 - 2 * a)

        for y, z in zip(np.linspace(2.25, 20, 9), np.linspace(2.25, 20, 9)[1:]):
            pts = [
                (32.12 + x(y), y),
                (32.12 + x(z), z),
                (33.16 + x(z), z),
                (33.16 + x(y), y),
            ]
            bar = g.prism(CS([pts]), 2.00, 4.4)
            bars.append(bar.mirror([0, 1, 0]) if sign == -1 else bar)
    bars.append((leaf() ^ B(31, 34, -2.25, 2.25, 1.8, 5)).translate((t, 0, 0)))
    bars.append(leaf() - B(31, 34, -20, 20, 1.8, 6))
    out = join(bars)
    assert (
        out.status().name == "NoError" and abs(out.volume() - leaf().volume()) < 0.005
    )
    return out


def grow(q, r):
    return q.offset(r, JoinType.Round, 2, 48)


def probe(host, targets, closed=False, dz=0.15):
    crop = B(1, 41, -33, 36, -1, 25)
    ins = (host ^ crop) + roof() + leaf()
    ins += join(contacts().values())
    if closed:
        ins += lid()
    box = g.rect(21, 1.5, 38, 67)

    # Lower bound on excluded centres of a 1 mm sphere throughout each slab.
    # A disk at height u of radius r excludes any point within sqrt(r²-du²).
    @cache
    def sec(i):
        return ins.slice(0.01 + i * dz)

    def cap(i):
        return sum(
            (
                grow(sec(i + j), np.sqrt(0.5**2 - ((abs(j) + 0.5) * dz) ** 2) - 0.002)
                for j in range(-4, 5)
                if (abs(j) + 0.5) * dz < 0.5
            ),
            CS(),
        )

    reachable = aperture()
    for i in range(160):
        u = 0.01 + i * dz
        free = box - cap(i)
        reachable = sum(
            (piece for piece in free.decompose() if not (piece ^ reachable).is_empty()),
            CS(),
        )
        if reachable.is_empty():
            return ["clear", round(u, 2)]
        if closed and u > 1.0:
            return ["hole", round(u, 2), reachable.bounds()]
        if (reachable - g.rect(19, 1, 35, 61)).area() > 0.02:
            return ["escape", round(u, 2), np.round(reachable.bounds(), 3).tolist()]
        if not (reachable ^ grow(targets.slice(u), 0.6)).is_empty():
            return ["hit", u]
    return ["escapeAbove"]


def slope_test():
    # A rod that touches both expanded terminals must be shallower than
    # the shallowest approach through the opening at either end.
    high = (12 + 1) / (29 - 0.5 - (-17.1 + 0.5))
    low = min(
        (Z - 6 - 0.5) / (-25.6 + 0.5 + 26.7),
        (Z - 4.5 - 0.5) / (-17.1 + 0.5 + 26.7),
        (Z - 6 - 0.5) / 0.5,
    )
    return high < low


def door(frame, cover):
    delta = catch()
    worst = peak = 0.0
    gap = 5.0
    legends = marks()
    seated = cell(14.5, 50.5)
    rigid = [frame, roof(), screws(), seated, *contacts().values()]
    for i in range(155 + 67):
        angle = min(i, 154) * 0.1
        travel = max(0, delta(angle) + 0.00005)
        blade = bent(travel) if travel else leaf()
        cap = flip(cover, angle, 0, max(0, i - 154) * 0.1)
        gap = min(gap, cap.min_gap(legends, 5))
        peak = max(peak, travel)
        worst = max(worst, *(hit(cap, m) for m in rigid + [blade]))
        if travel:
            worst = max(worst, *(hit(blade, m) for m in rigid))
    return worst, peak, gap


def cell_path(frame, d, length):
    blank = cell(d, length)
    fixed = (frame, roof(), leaf(), *contacts().values())
    poses = []
    worst = 0.0
    for angle, shift, run in motion(d, length):
        m = place(blank, d, length, angle, shift, run)
        poses.append(m)
        q = pos(angle, length, d / 2, shift)
        t = np.radians(angle)
        spring = min(9.70, q[1] + (Z - 4.5 - q[2]) * np.tan(t) + 26.8 + run / np.cos(t))
        worst = max(worst, hit(pin(-26.8, 4.5, spring), m), *(hit(m, v) for v in fixed))
    swept = M.batch_hull(poses[:100]) + M.batch_hull(poses[99:])
    return len(poses), worst, -poses[99].bounding_box()[2], swept


def slide(m, host, distance=25):
    return max(
        hit(m.translate((0, 0, i * 0.10)), host) for i in range(10 * distance + 1)
    )


def board_fit(foot, side):
    # Retention must survive a missing wall test, including at the end
    # opposite the tab. The solder joint rises above the top of the rails.
    board = lug(side)
    return (
        hit(board, foot) < EPS
        and all(
            hit(board.translate(d), foot) > EPS
            for d in ((0.36, 0, 0), (-0.36, 0, 0), (0, 0.36, 0), (0, -0.46, 0))
        )
        and (guides() - foot).volume() < EPS
    )


def screw_fit(foot, receiver, site):
    """Inspect the actual seat, taper, pilot and exterior around one AA screw."""
    from .battery import pilot_levels
    from .params import AA_LEAD, AA_MOUTH, AA_PILOT

    x, y, head = site
    floor, face = pilot_levels(x)
    base, seat = (m.translate((-x, -y, 0)) for m in (foot, receiver))
    errors = []
    bearing = seat.ray_cast((1.6, 0, head + 1), (1.6, 0, face - .1))
    if (len(bearing) != 2 or abs(bearing[0].position[2] - head) > .001
            or abs(bearing[1].position[2] - face) > .001
            or hit(seat, fasteners.shaft(2.35, face, head)) > EPS):
        errors.append("電池受け座面")
    # Intersect the entire printed wall, not just two axial chords. Bound both
    # diameters at every depth, including the first 0.4 mm of the guide.
    def limit(delta):
        r = AA_PILOT / 2 + delta
        taper = M.cylinder(AA_LEAD, r, AA_MOUTH / 2 + delta, 64)
        return (fasteners.shaft(2*r, floor, face) + taper.translate((0, 0, face - AA_LEAD)))

    region = fasteners.shaft(3.2, floor + .001, face - .001)
    if (not 1.76 <= AA_PILOT <= 1.80 or not 2.36 <= AA_MOUTH <= 2.45
            or not .35 <= AA_LEAD <= .50
            or not .70 <= (AA_MOUTH - AA_PILOT) / (2 * AA_LEAD) <= 1
            or hit(base, limit(-.003)) >= EPS or (region - base - limit(.003)).volume() >= EPS):
        errors.append("直締め下穴・導入")
    # Air below the complete bore disk includes angled skins and pad recesses.
    bottom = fasteners.shaft(AA_PILOT, floor, floor + .01)
    outside = B(-5, 5, -5, 5, -1, floor - .0001) - base
    skin = bottom.min_gap(outside, 4)
    if skin < 1.20 - .0001:
        errors.append("底面残肉")
    # Worst short flange (-0.10), longest screw (+0.20), measured blind end.
    hits = base.ray_cast((0, 0, face), (0, 0, -1))
    measured = bearing[0].position[2] if bearing else 0
    tip = measured - SEAT_TOLERANCE - 5.20
    clearance = tip - (hits[0].position[2] if hits else face)
    if not hits or abs(hits[0].position[2] - floor) > .001 or clearance < .15 - .0001:
        errors.append("電池受け底付き")
    # Shortest screw and thickest flange. Count only the straight pilot.
    engagement = 4.80 - (measured + SEAT_TOLERANCE - face) - AA_LEAD
    if engagement < 2.20 - .0001:
        errors.append("直締めかかり不足")
    return errors, clearance, skin, engagement


def inspect_screws(rep, lay, foot, printed):
    # Undo the export rotation (-90° about X) and the bed shift.
    if lay.side == "right":
        printed = printed.mirror((1, 0, 0))
    receiver = printed.translate((0, 0, -roof().bounding_box()[4])).rotate((90, 0, 0))
    rep.expect(len(set(BOLTS)) == 4, f"{lay.side} 電池受けの本数")
    for site in BOLTS:
        errors, clearance, skin, engagement = screw_fit(foot, receiver, site)
        rep.expect(not errors, f"{lay.side} {site} " + "・".join(errors))
        rep.add(f"- {lay.side} 電池受け {site} 底余裕 {clearance:.3f} mm、最短残肉 {skin:.3f} mm、"
                f"直線部のかかり {engagement:.3f} mm。")


def thick_board(p, lay, board):
    # Keep the seated face fixed. The KiCad edge around SK11 extends 0.0503 mm
    # beyond the printable gauge (0.50 vs 0.45 mm land margin plus tessellation).
    rot, origin = shell.frame(p, lay)
    local = g.move(board, rot.T, -rot.T @ origin)
    outline = local.slice(-p.seat_t - p.pcb_t / 2)
    slab = g.prism(grow(outline, .051), -p.seat_t - 1.76, -p.seat_t)
    return shell.to_world(p, lay, slab)


def head_clearance(site, board, plate):
    x, y, z = site
    head = screw_head(x, y, z + SEAT_TOLERANCE)
    gaps = head.min_gap(board, 60), head.min_gap(plate, 60)
    return min(gaps) >= MIN_HEAD_GAP, gaps


def assembled(rep, p, lay, h):
    # The rear PCB is already seated. Bring in the receiver and drive the
    # four screws before routing the free tails and installing the deck.
    foot = h["foot"]
    block = (foot + h["rear_pcb"]) ^ B(2, 40, -34, 41, 0, 65)
    coil = pin(-26.8, 4.5, 9.70)
    joints = B(11, 14, 29.8, 31.2, 8, 11) + B(11, 14, -27.65, -26.25, 8, 11)
    leads = list(battery_wires.leads(p, lay))
    wires = {k: m for k, m, _ in leads}
    board = lug(lay.side)
    shielding = join([board, joints, *wires.values()])
    terminals = contacts()
    pieces = dict(
        **terminals,
        lug=board,
        screws=screws(),
        **wires,
        roof=roof(),
        cap=lid(lay.side),
        leaf=bent(catch()(0) + 0.00005),
    )
    conductors = dict(
        **terminals,
        lug=board,
        screws=screws(),
        **wires,
        coil=coil,
        solder=joints,
        cell=cell(14.5, 50.5),
    )
    gaps = {k: m.min_gap(h["weights"], 60) for k, m in conductors.items()}
    u, v = pcb.snapshot(lay.side)["antenna_origin"]
    antenna = shell.to_world(p, lay, B(u - 4, u + 4, v - 7.9, v - 4.4, -6.3, -2.2))
    rf = min(v.min_gap(antenna, 60) for v in (conductors | pieces).values())
    rep.expect(
        min(gaps.values()) - ALLOWANCE >= 2.090 and rf >= 7,
        f"電池室の絶縁 {gaps}、アンテナ {rf}",
    )
    rep.add(f"## {lay.side} 底面の電池室")
    thick = thick_board(p, lay, h["main_pcb"])
    for i, site in enumerate(BOLTS, 1):
        ok, (pcb_gap, plate_gap) = head_clearance(site, thick, h["plate"])
        detail = (f"{lay.side[0].upper()}B{i} 電池受けネジ頭から板厚1.76 mmの基板まで"
                  f" {pcb_gap:.3f} mm、プレートまで {plate_gap:.3f} mm（受け +{SEAT_TOLERANCE:.2f} mm）")
        rep.expect(ok, f"{detail}、下限 {MIN_HEAD_GAP:.2f} mm")
        rep.add(f"- {detail}。")
    rep.add(
        "- ウエイトまでの公称距離（mm） "
        + "、".join(f"{k} {v:.4f}" for k, v in gaps.items())
    )
    rep.add(
        f"- 公差 {ALLOWANCE:.4f} mm を引いた最小値 {min(gaps.values()) - ALLOWANCE:.4f} mm。アンテナ禁止域まで {rf:.3f} mm。"
    )
    rep.add(
        "- 電池線の長さと最小曲げ半径（mm） "
        + "、".join(f"{k} {d:.2f} / {r:.3f}" for k, _, (d, r) in leads)
    )
    rep.expect(min(r for _, _, (_, r) in leads) >= 2.50, "電池線の曲げ半径")
    rep.expect(
        board_fit(foot, lay.side) and not board_fit(foot - guides(), lay.side),
        "小基板の保持とガイド壁の欠落",
    )
    rep.expect((marks() - roof()).volume() < EPS, "電池室の極性表示")
    shafts = join(bore(x, y, z - 5, 1.005, 5) for x, y, z in BOLTS)
    tools = join(bore(x, y, z, 1.75, 70) for x, y, z in BOLTS)
    obstacles = {
        k: m for k, m in h.items() if k not in ("foot", "wire", "rear_wire", "battery")
    }
    obstacles.update(
        packages=pcb.components(p, lay),
        fasteners=join(j.screw() for j in fasteners.joints(p, lay)),
    )
    obstacles.update({f"wire{i}": harness.tube(p, lay, i) for i in range(3)})
    largest = (0.0, "", "")
    for k, m in pieces.items():
        for n, v in obstacles.items():
            largest = max(largest, (hit(m, v), k, n))
    for (k, m), (n, v) in combinations(
        (pieces | dict(foot=foot, cell=cell(14.5, 50.5))).items(), 2
    ):
        # Deliberate tapping volume only inside the four M2 pilots.
        if k == "screws" and n == "foot":
            m = m - shafts
        largest = max(largest, (hit(m, v), k, n))
    rep.expect(largest[0] < EPS, f"電池室の静止干渉 {largest}")
    hosts = block + roof() + leaf() + join(terminals.values()) + shielding
    access = hit(tools, hosts)
    rep.expect(
        access < EPS and hit(tools, hosts + tools) > 1, f"ドライバー経路 {access}"
    )
    rep.add(
        f"- 静止干渉 {largest[0]:.3f} mm³、工具 {access:.3f} mm³。"
    )
    for closed in (True, False):
        result = probe(foot, shielding, closed)
        rep.expect(result[0] == "clear", f"直径1 mmの侵入 {closed} {result}")
    rep.expect(slope_test(), "両極への同時接触")
    reverse = pin(28.5 - 49.5, 6.85, 49.5).min_gap(terminals["plus"], 3)
    rep.expect(
        reverse >= 0.45
        and hit(pin(28.5 - 49.5, 6.85, 49.5).translate((0, 0.1, 0)), roof() + foot)
        > EPS,
        "逆挿し止め",
    )
    rep.add(
        f"- 逆挿しの公称離隔 {reverse:.3f} mm。直径1 mmの棒で閉鎖時の侵入、開放時の配線・はんだ・小基板への到達、両極の同時接触を検査。"
    )
    for k, m in terminals.items():
        env = m + coil if k == "minus" else m
        load = slide(env, block)
        close = slide(roof(), env)
        rep.expect(
            max(load, close) < EPS
            and all(
                hit(m.translate((0, 0, d)), foot + roof()) > EPS for d in (0.41, -0.11)
            ),
            f"{k} 挿入と抜け止め {load} {close}",
        )
        rep.add(f"- {k} 挿抜 {load:.3f} mm³、受け下降 {close:.3f} mm³。")
    entry = slide(roof(), block + leaf() + board + joints + wires["fuse_in"], 50)
    blade = slide(leaf(), block)
    rep.expect(max(entry, blade) < EPS, f"受けと板ばねの組立 {entry} {blade}")
    rep.add(f"- 受け下降 {entry:.3f} mm³、板ばね挿入 {blade:.3f} mm³。")
    # The full frames have the same mechanism. Prove that the coupon is
    # a superset in the sweep zone before reusing its dense pose analysis.
    # Bound the cell, lid and moving blade separately. The weight wall
    # behind the leaf is higher on the full case than on the coupon.
    zone = (
        B(16, 31.5, -27, 29, 0, 16.6)
        + B(3, 34, -26.5, 29, 0, 5.99)
        + B(31, 34.5, -20, 20, 1.9, 4.5)
    )
    rep.expect(((foot ^ zone) - coupon()).volume() < EPS, "原寸試験片と本体の掃引範囲")
    force = min(analysis.stability(p, lay.side, "centres", "box").tip_force.values())
    rep.expect(force > 4.0, f"電池と機構なしでの転倒 {force}")
    rep.add(f"- 電池と交換機構を除いた転倒開始力 {force:.4f} N。")
    return obstacles | wires | {"antenna": antenna}


def inspect(rep, p, halves, left_cap):
    surroundings = [assembled(rep, p, lay, h) for lay, h in halves]
    frame = coupon()
    worst, peak, gap = door(frame, left_cap)
    rep.expect(gap >= 0.30, f"蓋と極性表示のすき間 {gap}")
    rep.expect(
        worst < EPS and 0.9 < peak < 1.3, f"蓋と板ばねの干渉 {worst}、たわみ {peak}"
    )
    rep.add(
        f"- 蓋の回転155姿勢と引き上げ67姿勢。最大干渉 {worst:.3f} mm³、板ばねの最大たわみ {peak:.3f} mm、極性表示との最小すき間 {gap:.3f} mm。"
    )
    rep.expect(hit(lid(), frame + B(16, 25, -5, 5, 0, 2)) > EPS, "蓋の閉鎖を妨げる異物")
    for d, length in product((13.7, 14.5), (49.5, 50.5)):
        count, worst, rise, swept = cell_path(frame, d, length)
        for obs in surroundings:
            rep.expect(
                swept.min_gap(obs["antenna"], 25) >= 7
                and swept.min_gap(obs["weights"], 25) - ALLOWANCE >= 2.09,
                "取り出し中の離隔",
            )
            worst = max(worst, *(hit(swept, m) for m in obs.values()))
        rep.expect(
            count == 215 and worst < EPS and rise > 15,
            f"単三 {d}×{length} {count}姿勢 {worst}",
        )
        rep.add(
            f"- 単三 {d} × {length} mm、{count}姿勢の干渉 {worst:.3f} mm³、正極側の突出 {rise:.2f} mm。"
        )
