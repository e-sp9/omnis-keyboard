"""Clearance in yaw, cross play, and full-stroke fit of the six finished caps."""

from __future__ import annotations

import math

import numpy as np
from manifold3d import CrossSection, Manifold

from . import keycaps, assembly, geom, layout as lay_mod, left_corner as c, parts, plate as plate_mod, shell
from .params import HEIGHT, Params

YAW_LIMIT = 8.0         # これより大きく回しても当たらなければ「8° まで当たらない」
YAW_STEP = 0.25         # 当たる角度を探すときの刻み（度）。当たったら YAW_TOL まで詰める
YAW_TOL = 0.005
TOUCH = 1e-5            # 重なりとみなす体積（mm³）
THUMB_YAW_MIN = 3.0     # 親指キーが回ってくぼみの壁などに当たるまでの角度の下限
NARROW_YAW_MIN = 2.2    # くぼみが片側 0.10 mm 狭く刷れたときの下限
NARROW = 0.10
CLICK_GAP_MIN = 0.90    # 左手の クリック 2 個の間のすき間の下限
CLICK_YAW_MIN = 2.0     # クリック 2 個が逆向きに回ったとき、それぞれが回れる角度の下限
WEDGE_THIN_MAX = 0.02   # 親指のくぼみのまわりで幅 0.84 mm 未満になる面積の上限（mm²、層ごと）


def check_cap_sizes(p: Params, stl, files, read) -> int:
    """Compare both STL axes with the nominal skirt at each position, before merging wells."""
    sizes = {name: read(stl / files[part])[0].extents[:2] for name, part in keycaps.FILES.items()}
    positions = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        for key, (_, _, w, d, _) in zip(lay.keys, lay_mod.well_rects(p, lay), strict=True):
            gap = lay_mod.well_gap(p, key)
            positions.append((side, key, (w - 2 * gap, d - 2 * gap)))

    # The corner has four separate openings. Derive the nominal size from the role,
    # independently of both the assigned STL and the placement rectangle.
    expected = {"alpha": (p.cap, p.cap), "voice": (28.25, 15.627), "macro": (33.72, 15.521)}
    for key, spec in zip(c.keys(p), p.corner_keys, strict=True):
        positions.append(("left", key, expected[spec[1]]))

    keycaps.require(len(positions) == 40, "key count", len(positions))
    for side, key, target in positions:
        name = keycaps.kind(key)
        width, depth = sizes[name]
        if key.kind == "alpha":
            target = (target[0] - 0.16, target[1] - 0.23)
        # The 0.33 mm relief trims the tapered sides at the new bevel.
        if key.name in ("space", "enter"):
            target = (target[0] - 0.14, target[1] - 0.07)
        tolerance = (0.01, 0.01)
        if not np.allclose((width, depth), target, rtol=0, atol=tolerance):
            raise ValueError(f"{side} {key.name}: {keycaps.FILES[name]}.stl "
                             f"{width:.2f} × {depth:.2f} mm、想定 {target[0]:.2f} × {target[1]:.2f} mm")
    return len(positions)


def onset(make, obstacle: Manifold, limit: float = YAW_LIMIT) -> float | None:
    """make(角度) の形が obstacle と重なり始める角度（度）。limit まで当たらなければ None。"""
    if (make(0.0) ^ obstacle).volume() > TOUCH:
        return 0.0
    prev, a = 0.0, YAW_STEP
    while a <= limit + 1e-9:
        if (make(a) ^ obstacle).volume() > TOUCH:
            lo, hi = prev, a
            while hi - lo > YAW_TOL:
                mid = (lo + hi) / 2.0
                if (make(mid) ^ obstacle).volume() > TOUCH:
                    hi = mid
                else:
                    lo = mid
            return hi
        prev, a = a, a + YAW_STEP
    return None


def worst(values) -> float | None:
    hits = [v for v in values if v is not None]
    return min(hits) if hits else None


def deg(value: float | None) -> str:
    return f"{YAW_LIMIT:g}° まで当たらない" if value is None else f"{value:.2f}°"


def yaw_in_well(w: float, d: float, gap: float, r: float) -> float:
    """角の丸み r の w × d のキャップが、片側 gap だけ広い長方形のくぼみの中で回り、角が壁に届く角度（度）。"""
    lo, hi = 0.0, 45.0
    cx, cy = w / 2.0 - r, d / 2.0 - r
    for _ in range(60):
        mid = (lo + hi) / 2.0
        t = math.radians(mid)
        x = cx * math.cos(t) + cy * math.sin(t) + r
        y = cx * math.sin(t) + cy * math.cos(t) + r
        if x > w / 2.0 + gap or y > d / 2.0 + gap:
            hi = mid
        else:
            lo = mid
    return lo


def housing(p: Params) -> Manifold:
    """スイッチの上ハウジングと下ハウジング（軸の円柱は抜く。軸はキャップの十字穴に入る）。"""
    upper, lower = parts.switch(p)
    return upper + lower - parts.stem(p).translate((0.0, 0.0, -3.0))


def _plate_local(read, stl, files: dict, side: str, p: Params) -> Manifold:
    m = read(stl / files[f"{side}_plate"])[1]
    if side == "right":
        m = m.mirror((1.0, 0.0, 0.0))
    return m.translate((0.0, 0.0, -p.seat_t))


GAP_REACH = 3.0         # くぼみの壁を探す範囲（キャップの縁から外へ、mm）。この中に壁がなければ「壁なし」


def _well_gaps(section: CrossSection, key, cap_w: float, cap_d: float) -> list[float | None]:
    """キーの中心から 4 つの向き（+幅、-幅、+奥、-奥）に、くぼみの壁までの距離からキャップの半幅を引いた、片側のすき間。

    キャップの縁から外へ 0.01 mm 刻みで進み、最初に壁に入った所を詰める。GAP_REACH までに壁がなければ None
    （文字キーのように、隣のくぼみとつながっている向き）。
    """
    a = math.radians(key.rot)
    ux, uy = np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])
    centre = np.array([key.u, key.v])

    def solid(t, direction):
        q = centre + t * direction
        return (section ^ geom.rect(q[0], q[1], 0.002, 0.002)).area() > 1e-9

    out = []
    for direction, half in ((ux, cap_w / 2), (-ux, cap_w / 2), (uy, cap_d / 2), (-uy, cap_d / 2)):
        found = None
        for t in np.arange(half, half + GAP_REACH, 0.01):
            if solid(t, direction):
                found = t
                break
        if found is None:
            out.append(None)
            continue
        lo, hi = found - 0.01, found
        for _ in range(30):
            mid = (lo + hi) / 2.0
            if solid(mid, direction):
                hi = mid
            else:
                lo = mid
        out.append(lo - half)
    return out


def all_edges(rep, p, stl, files, read, caps):
    """Sweep the fixed seats backwards, once, to cover a continuous 3.20 mm stroke."""
    from itertools import product
    from . import analysis, cap_fit, rear_checks

    angles = ((0, 0, 0), (-3, 0, 0), (3, 0, 0), (0, -3, 0), (0, 3, 0))
    count, worst = 0, 0.
    solids = {k: caps[n] for k, n in keycaps.FILES.items()}
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        plate = _plate_local(read, stl, files, side, p)
        swept = rear_checks.travel(plate, 2, 0., 3.20)
        for key in lay.keys:
            cap = solids[keycaps.kind(key)]
            pivot = np.array([0., 0., cap.bounding_box()[2]])
            for angle in angles:
                rocked = cap.translate(-pivot).rotate(angle).translate(pivot)
                hit = abs((parts.place_on_key(p, key, rocked) ^ swept).volume())
                worst = max(worst, hit)
                rep.expect(hit < .0005, f"{side} {key.name} 端押し {angle} 干渉 {hit:.5f} mm³")
            count += 1
    module = read(stl / files["left_corner_module"])[1]
    frame = read(stl / files["left_control_frame"])[1].translate((0, 0, -HEIGHT))
    # Only the front 4 mm can meet the moving skirts or the end of the post.
    swept = rear_checks.travel((module + frame).trim_by_plane((0, 0, -1), -4.5), 2, -3.20, 0.)
    for key in c.keys(p):
        bar = solids[keycaps.kind(key)].rotate((0, 180, key.rot)).translate((key.u, key.v, p.corner_sink))
        pivot = np.array([key.u, key.v, bar.bounding_box()[5]])
        gaps = []
        for angle in angles:
            rocked = bar.translate(-pivot).rotate(angle).translate(pivot)
            hit = abs((rocked ^ swept).volume())
            worst = max(worst, hit)
            rep.expect(hit < .0005, f"{key.name} 端押し {angle} 干渉 {hit:.5f} mm³")
            if key.kind == "macro":
                gaps.append(rocked.min_gap(swept, 2))
        if gaps:
            rep.add(f"- マクロの端押しで04a・04bまで縦 {min(gaps[1:3]):.3f} mm、横 {min(gaps[3:]):.3f} mm。")
        count += 1
    rep.expect(count == 40, "端押し検査の対象数")
    rep.add(f"- 全{count}キーを前後左右に各3°傾けて0〜3.20 mm連続で押したとき、プレート・04a・04bとの最大干渉 {worst:.3f} mm³。")

    lay = assembly.layout(p, "left")
    support = (*analysis.mass_and_cg(p, "left"), *analysis.support_polygon(p, lay, "centres"))
    r, o = shell.ball_cup_frame(p, lay)
    forces = {}
    for key, installed in cap_fit.on_keys("left", solids, p):
        if key.kind == "macro":
            # Include the four virtual corners beyond the two 45 degree cuts.
            local = geom.move(installed, r.T, -r.T @ o)
            points = (r @ xyz + o for xyz in product(*zip(*np.reshape(local.bounding_box(), (2, 3)))))
        else:
            points = product(*zip(*np.reshape(installed.bounding_box(), (2, 3))))
        forces[key.name] = min(analysis.tip_force(np.array(q), [0, 0, -1], *support)[0] for q in points)
    rep.expect(len(forces) == 22 and min(forces.values()) > 4, "左キーの外接角での鉛直転倒荷重")
    rep.add(f"- ゴム足の中心で支持し、外接角を鉛直に押すと、転倒開始は左22キーで最小 {min(forces.values()):.3f} N、"
            f"マクロで {forces['macro']:.3f} N。")


def thumb_edge(rep, cap, plate, name):
    """Plate and delivered cap in switch coordinates. Pivot about the lower end of the post."""
    from .rear_checks import travel

    pivot = np.array([0.0, 0.0, cap.bounding_box()[2]])
    gaps = []
    for pitch, roll in ((0, 0), (0, -3), (0, 3), (-3, 0), (3, 0)):
        tilted = cap.translate(-pivot).rotate((pitch, roll, 0)).translate(pivot)
        swept = travel(tilted, 2, -3.60, 0.15)
        gaps.append(swept.min_gap(plate, 2.0))
    rep.expect(min(gaps) >= 0.30, f"{name} 端押しのプレート余裕 {min(gaps):.4f} mm")
    rep.add(
        f"- {name} のプレートとの最短距離は正立 {gaps[0]:.4f} mm、"
        f"左右3° {min(gaps[1:3]):.4f} mm、前後3° {min(gaps[3:]):.4f} mm。"
    )


def thumb_walls(rep, p: Params, lay, plate: Manifold) -> None:
    """面取りより下の各層で、幅 0.42 mm の線が 2 本入らない薄いひれを探す。"""
    region = geom.union_all(k.cap_section(lay_mod.well_gap(p, k) + 3.0) for k in lay.thumbs)
    lost = 0.0
    for z in np.arange(p.well_step + p.layer / 2, p.top - p.well_chamfer, p.layer):
        section = plate.slice(z)
        opened = geom.grow(geom.grow(section, -0.42), 0.42)
        lost = max(lost, ((section - opened) ^ region).area())
    rep.expect(lost <= WEDGE_THIN_MAX, f"{lay.side} 親指のくぼみに幅 0.84 mm 未満の壁が {lost:.4f} mm² ある")

    # 2 辺の角度の二等分線を縦にすると、くさびの平端は切り欠きの最も奥の水平な辺になる。
    joins = plate_mod.well_joins(p, lay)
    width = 0.0
    if joins is not None:
        angle = -(p.enter_rot + p.thumb2_rot) / 2
        x0, _, x1, y = joins.rotate(angle).bounds()
        z = (p.well_step + p.top - p.well_chamfer) / 2
        points = np.vstack(plate.slice(z).rotate(angle).to_polygons())
        xs = points[np.abs(points[:, 1] - y) < 1e-4, 0]
        edge = xs[(xs > x0) & (xs < x1)]
        if len(edge) >= 2:
            width = float(np.ptp(edge))
    rep.expect(abs(width - plate_mod.THIN_WALL) < 0.01,
               f"{lay.side} 主親指キーと第2親指キーの仕切りの先端幅が {width:.4f} mm")
    side = "左" if lay.side == "left" else "右"
    rep.add(f"- {side}プレートの主親指キーと第2親指キーの仕切りは先端幅 {width:.4f} mm。"
            f"親指3キーのくぼみから 3 mm 以内で、床から面取りの下までの各層を幅 0.84 mm で開閉した差は"
            f"最大 {lost:.4f} mm²。")


def wide_thumbs(rep, p: Params, stl, files: dict, read) -> None:
    rep.add("## 幅広キーが回ったときの余裕（ヨー）")
    rep.add()
    rep.add("キャップは軸 1 本に載るので、十字の遊びの範囲で上から見て回る。同じ角度でも、幅の広いキャップほど角が大きく"
            "動く。キャップのSTLを組み付け位置に置き、軸のまわりに回して、くぼみの壁・自分のスイッチの"
            "上ハウジング・隣のキャップに重なり始める角度を測った（左右どちらへ回しても、小さいほう）。"
            f"押し下げの位置は、押していないとき、公称のストローク {p.sw_travel:.1f} mm、公差の端 "
            f"{p.travel_max + p.sw_stem_tol:.2f} mm の 3 つ。押すほどキャップがくぼみに入るので、角度は公差の端で"
            "いちばん小さくなる。")
    rep.add(f"「片側 {NARROW:.2f} mm 狭く刷れたとき」は、STL で測ったくぼみの片側のすき間から {NARROW:.2f} mm 引いて、"
            f"角の丸み {p.cap_round:.1f} mm の長方形が回って壁に届く角度を計算した値。")
    rep.add()
    rows = []
    up = housing(p)
    presses = (0.0, p.sw_travel, p.travel_max + p.sw_stem_tol)
    caps_local = {name: read(stl / files[name])[1] for name in keycaps.FILES.values()}
    all_edges(rep, p, stl, files, read, caps_local)
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        plate = _plate_local(read, stl, files, side, p)
        thumb_walls(rep, p, lay, plate)
        section = plate.slice((p.well_step + p.top - p.well_chamfer) / 2.0)
        main = "space" if side == "left" else "enter"
        for key in (*lay.thumbs, lay.key("c2r1")):
            name = key.name
            cap_name = keycaps.FILES[keycaps.kind(key)]
            cap = caps_local[cap_name]
            box = geom.box(key.u - 25, key.u + 25, key.v - 25, key.v + 25, -10, 20)
            if name == main:
                well = (plate ^ box).translate((-key.u, -key.v, key.sink)).rotate((0, 0, -key.rot))
                thumb_edge(rep, cap, well, name)
            obstacle = (plate ^ box) + parts.place_on_key(p, key, up)
            rest = parts.place_on_key(p, key, cap)
            for other in lay.keys:
                if other is key or other.kind == "voice":
                    continue
                cap_o = parts.place_on_key(p, other, caps_local[keycaps.FILES[keycaps.kind(other)]])
                if rest.min_gap(cap_o, 8.0) < 8.0:
                    obstacle += cap_o
            angles = []
            for press in presses:
                angles.append(worst(onset(lambda a, s=s, t=press: parts.place_on_key(
                    p, key, cap.rotate((0.0, 0.0, s * a)), t), obstacle) for s in (1.0, -1.0)))
            gaps = _well_gaps(section, key, key.cap_w, key.cap_d)
            walled = [g for g in gaps if g is not None]
            gap = min(walled) if len(walled) == 4 else None
            calc = None if gap is None else yaw_in_well(key.cap_w, key.cap_d, gap, p.cap_round)
            narrow = None if gap is None else yaw_in_well(key.cap_w, key.cap_d, gap - NARROW, p.cap_round)
            label = {"space": f"主親指キー（左 Space、{p.enter_w:g}u）", "enter": f"主親指キー（右 Enter、{p.enter_w:g}u）",
                     "thumb2": "第2親指キー（1u）", "thumb3": "第3親指キー（1u）",
                     "c2r1": "文字キー（3 列めの 2 段め、1u）"}[name]
            rows.append([("左" if side == "left" else "右"), label, f"`{cap_name}.stl`",
                         " / ".join("壁なし" if g is None else f"{g:.3f}" for g in gaps)] + [deg(a) for a in angles]
                        + ["—" if calc is None else f"{calc:.2f}°", "—" if narrow is None else f"{narrow:.2f}°"])
            if key.kind == "thumb":
                least = worst(angles)
                rep.expect(least is None or least >= THUMB_YAW_MIN - 1e-6,
                           f"{side} {label}：回って当たるまで {deg(least)}（{THUMB_YAW_MIN:g}° 以上にする）")
                target = lay_mod.well_gap(p, key)
                rep.expect(gap is not None and all(abs(g - target) < 0.005 for g in walled),
                           f"{side} {label}：くぼみの片側のすき間が {gaps} mm（設計値 {target:.2f}）")
            if name == main:
                rep.expect(narrow is not None and narrow >= NARROW_YAW_MIN,
                           f"{side} {label}：くぼみが片側 {NARROW:.2f} mm 狭く刷れると {deg(narrow)} で当たる"
                           f"（{NARROW_YAW_MIN:g}° 以上にする）")
    rep.add()
    rep.table(["側", "キー", "キャップ", "くぼみの片側のすき間 +幅 / -幅 / +奥 / -奥（mm、STL）",
               "回って当たる角度：押していないとき", f"同：{p.sw_travel:.1f} mm 押したとき",
               f"同：公差の端 {p.travel_max + p.sw_stem_tol:.2f} mm", "同（計算）",
               f"片側 {NARROW:.2f} mm 狭く刷れたとき（計算）"], rows)


# ---- 左手の角の 1u クリック ---------------------------------------------------------

def corner_clicks(rep, p: Params, stl, files: dict, read) -> None:
    lay = assembly.layout(p, "left")
    r, o = shell.ball_cup_frame(p, lay)
    local = lambda m: geom.move(m, r.T, -r.T @ o)
    module = read(stl / files["left_corner_module"])[1]
    module += read(stl / files["left_control_frame"])[1].translate((0, 0, -HEIGHT))
    base = local(read(stl / files["left_base"])[1].translate((0.0, 0.0, p.foot_h)))
    wheel = geom.move(c.dial_print(p, read(stl / files["left_wheel"])[1]), *c.dial_frame(p))
    keys = {k.name: k for k in c.keys(p)}
    caps = {k.name: read(stl / files[keycaps.FILES[keycaps.kind(k)]])[1] for k in keys.values()}
    up = housing(p)

    def cap(name, angle=0.0, press=0.0):
        k = keys[name]
        shape = caps[name]
        return shape.rotate((0.0, 0.0, angle)).rotate((0.0, 180.0, k.rot)).translate((k.u, k.v, p.corner_sink + press))

    def switch(name):
        k = keys[name]
        return up.rotate((0.0, 180.0, k.rot + c.switch_turn(k))).translate((k.u, k.v, p.corner_sink))

    clicks = [k.name for k in c.clicks(p)]
    from .left_checks import edge_press

    for name in clicks:
        key = keys[name]
        bar = cap(name)
        throat = c.cap_window(p, key)
        actual = max(
            (geom.rect(key.u, key.v, 22.0, 17.4) - module.slice(-.4)).decompose(),
            key=lambda q: q.area(),
            default=CrossSection(),
        )
        error = (throat - actual).area() + (actual - throat).area()
        shelf = ((actual - bar.project()) ^ module.slice(0.00001)).area()
        rep.expect(error < 0.0005 and shelf < 0.0005, f"{name}の窓と棚 {error:.4f} / {shelf:.4f} mm²")
        rep.add(f"- {name} の窓と設計値の差 {error:.3f} mm²、露出した棚 {shelf:.3f} mm²。")
        edge_press(rep, bar, key, [module, base, wheel, switch(name), *(cap(n) for n in keys if n != name)])
    a, b = clicks
    pitch = abs(keys[a].v - keys[b].v)
    gap = cap(a).min_gap(cap(b), 20.0)
    edge = p.travel_max + p.sw_stem_tol
    rep.add(
        "左手のクリックパドル。上下のクリックのすき間と、回って当たる"
        "角度を、ファセットの上で測った。相手はもう一方のクリックのキャップ、コーナーモジュール、アッパーケース、ドラム、"
        "音声入力キーのキャップ、自分のスイッチ。「片方だけ」はもう一方を止めたまま回したとき、「逆向き」は 2 個が"
        "同じ角度だけ互いに近づく向きへ回ったとき（どちらの組み合わせでも、小さいほう）。"
    )
    rep.add()
    rows = []
    for name in clicks:
        obstacle = module + base + wheel + geom.union_all(cap(other) for other in keys if other != name) + switch(name)
        single = [worst(onset(lambda t, s=s, q=press: cap(name, s * t, q), obstacle) for s in (1.0, -1.0))
                  for press in (0.0, edge)]
        rows.append([name, f"({keys[name].u:g}, {keys[name].v:g})", deg(single[0]), deg(single[1])])
    # 2 個を同じ角度だけ逆向きに回し、キャップどうしが重なり始める角度
    both, space = [], Manifold.cube((400.0, 400.0, 400.0), True)
    for press in (0.0, edge):
        both.append(worst(onset(lambda t, s=s, q=press: cap(a, s * t, q) ^ cap(b, -s * t, q), space)
                          for s in (1.0, -1.0)))
    rep.table(["クリック", "位置（ファセットの座標）", "片方だけ回って当たる角度：押していないとき",
               f"同：公差の端 {edge:.2f} mm まで押したとき"], rows)
    rep.add(f"クリックの上下のピッチ {pitch:.2f} mm、キャップの間のすき間 {gap:.3f} mm（各キャップのSTL を、"
            "params.py の corner_keys の位置に置いて測った値。コーナーモジュールの STL の穴の位置は、「各 STL の形と外寸」の"
            f"検査で記録の寸法と照らしている）。2 個が逆向きに回ると、押していないときはそれぞれ {deg(both[0])}、2 個とも公差の端"
            f"まで押したときは {deg(both[1])} で触れる。")
    rep.add()
    rep.expect(gap >= CLICK_GAP_MIN - 1e-6, f"左手のクリックの間のすき間が {gap:.3f} mm（{CLICK_GAP_MIN:.2f} mm 以上にする）")
    least = worst(both)
    rep.expect(least is None or least >= CLICK_YAW_MIN - 1e-6,
               f"左手のクリック 2 個が逆向きに {deg(least)} 回ると触れる（{CLICK_YAW_MIN:g}° 以上にする）")


# ---- 十字軸の遊びと全ストローク ---------------------------------------------------------

def _cross(length: float, width: float, angle: float = 0.0) -> CrossSection:
    arms = geom.rect(0.0, 0.0, length, width) + geom.rect(0.0, 0.0, width, length)
    return arms.rotate(angle)


def stem_play(slot: tuple[float, float], cross: tuple[float, float]) -> float:
    """十字が十字穴の中で回れる角度（度）。十字が穴より太ければ 0（押し込み）。"""
    hole = _cross(*slot)
    if (_cross(*cross) - hole).area() > 1e-6:
        return 0.0
    lo, hi = 0.0, 20.0
    for _ in range(40):
        mid = (lo + hi) / 2.0
        if (_cross(*cross, mid) - hole).area() > 1e-6:
            hi = mid
        else:
            lo = mid
    return lo


def inspect(rep, p, stl, files):
    from . import cap_fit
    report = cap_fit.verify(p, stl, files)
    rep.add("## キーキャップの全ストロークと光源面の直視")
    for side, half in report["case"].items():
        light = report["light"][side]["source"]
        rep.add(f"- {side} {len(half['keys'])}キー、{report['swept_mm']} mm、"
                f"最大干渉 {max(half['overlap_mm3'].values()):.3f} mm³、"
                f"光源面の直視 {light['direct']}/{light['rays']} 本。")
    for k, v in report["caps"].items():
        rep.add(f"- {keycaps.FILES[k]} 公差端のハウジングとのすき間 {v['limit_gap_mm']:.4f} mm、"
                f"端押し時の最小すき間 {v['edge_gap_mm']:.4f} mm、"
                f"軸筒とリングのすき間 {v['post_in_ring_mm']:.3f} mm。")
    click = report["caps"]["c1"]
    gaps = report["case"]["left"]["clearance_mm"]
    rep.add(f"- クリックを逆向きに各 {click['play_deg']}° 回したときの最小すき間（mm）は、"
            f"相互 {gaps['turned_pair']}、八角枠 {gaps['turned_control_frame']}、"
            f"モジュール {gaps['turned_corner_module']}、音声入力 {gaps['turned_voice']}、"
            f"ドラム {gaps['turned_wheel']}、ハウジング {click['turned_gap_mm']}。")
