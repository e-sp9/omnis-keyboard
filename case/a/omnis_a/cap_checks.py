"""幅広キーが回ったときの余裕、キーキャップの柱と十字穴、嵌合試験片の検査。

回転の余裕は印刷用 STL を組み付けの向きに戻して測る。スイッチの上ハウジングは
parts.switch のモデル（図面 CPG135301D03 の寸法）を使う。柱と十字穴は印刷の向きで測る。
"""

from __future__ import annotations

import math
from itertools import combinations

import numpy as np
from manifold3d import CrossSection, Manifold

from . import assembly, geom, layout as lay_mod, left_corner as c, parts, plate as plate_mod, shell
from .params import HEIGHT, Params

YAW_LIMIT = 8.0         # これより大きく回しても当たらなければ「8° まで当たらない」
YAW_STEP = 0.25         # 当たる角度を探すときの刻み（度）。当たったら YAW_TOL まで詰める
YAW_TOL = 0.005
TOUCH = 1e-5            # 重なりとみなす体積（mm³）
THUMB_YAW_MIN = 3.0     # 親指キーが回ってくぼみの壁などに当たるまでの角度の下限
NARROW_YAW_MIN = 2.2    # くぼみが片側 0.10 mm 狭く刷れたときの下限
NARROW = 0.10
CLICK_GAP_MIN = 0.90    # 左手の 1.75u クリック 2 個の間のすき間の下限
CLICK_YAW_MIN = 2.0     # クリック 2 個が逆向きに回ったとき、それぞれが回れる角度の下限
WEDGE_THIN_MAX = 0.02   # 親指のくぼみのまわりで幅 0.84 mm 未満になる面積の上限（mm²、層ごと）
# Choc V2 の十字（腕の長さ × 幅）。図面 CPG135301D03 の 4.00 ± 0.05 × 1.30 ± 0.03（縦横とも同じ）。
STEM_CROSS = {"公称": (4.00, 1.30), "細い側": (3.95, 1.27)}
STEM_RING = 5.50        # 軸のリングの内径（図面）
FIT_TOL = 0.002         # 柱と十字穴の寸法・中心の、設計値との差の上限（mm）
MARK_TOL = 0.01         # 浮き彫りの 1 文字・1 つの目印ごとの欠けと、設計にない浮き彫りの上限（mm²）。小数点 1 個は 1.0 mm²


# ---- 共通 ------------------------------------------------------------------------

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


def printed_cap(read, stl, files: dict, name: str, z1: float) -> Manifold:
    """印刷の向きのキャップの STL を、キャップの座標（スイッチが載る面が 0、上が +z）に戻す。"""
    return read(stl / files[name])[1].translate((0.0, 0.0, -z1)).rotate((180.0, 0.0, 0.0))


# ---- 親指キー（プレートのくぼみ）---------------------------------------------------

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
            "動く。印刷用のキャップの STL を組み付けの向きに戻し、軸のまわりに回して、くぼみの壁・自分のスイッチの"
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
    caps_local = {name: printed_cap(read, stl, files, name, p.cap_top) for name in ("keycap_1u", "keycap_enter")}
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        plate = _plate_local(read, stl, files, side, p)
        thumb_walls(rep, p, lay, plate)
        section = plate.slice((p.well_step + p.top - p.well_chamfer) / 2.0)
        main = "space" if side == "left" else "enter"
        for key in (*lay.thumbs, lay.key("c2r1")):
            name = key.name
            cap_name = "keycap_enter" if key.cap_w > p.cap + 1e-9 else "keycap_1u"
            cap = caps_local[cap_name]
            box = geom.box(key.u - 25, key.u + 25, key.v - 25, key.v + 25, -10, 20)
            obstacle = (plate ^ box) + parts.place_on_key(p, key, up)
            rest = parts.place_on_key(p, key, cap)
            for other in lay.keys:
                if other is key or other.kind == "voice":
                    continue
                cap_o = parts.place_on_key(p, other, caps_local["keycap_enter" if other.cap_w > p.cap + 1e-9
                                                                  else "keycap_1u"])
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


# ---- 左手の角の 1.75u クリック ---------------------------------------------------------

def corner_clicks(rep, p: Params, stl, files: dict, read) -> None:
    lay = assembly.layout(p, "left")
    r, o = shell.ball_cup_frame(p, lay)
    local = lambda m: geom.move(m, r.T, -r.T @ o)
    module = read(stl / files["left_corner_module"])[1]
    module += read(stl / files["left_control_frame"])[1].translate((0, 0, -HEIGHT))
    base = local(read(stl / files["left_base"])[1].translate((0.0, 0.0, p.foot_h)))
    wheel = geom.move(c.dial_print(p, read(stl / files["left_wheel"])[1]), *c.dial_frame(p))
    keys = {k.name: k for k in c.keys(p)}
    click_cap = printed_cap(read, stl, files, "keycap_space", p.cap_top)
    voice = keys["voice"]
    voice_cap = printed_cap(read, stl, files, "keycap_voice", parts.cap_heights(p, voice)[1])
    up = housing(p)

    def cap(name, angle=0.0, press=0.0):
        k = keys[name]
        shape = voice_cap if k.kind == "voice" else click_cap
        return shape.rotate((0.0, 0.0, angle)).rotate((0.0, 180.0, k.rot)).translate((k.u, k.v, press))

    def switch(name):
        k = keys[name]
        return up.rotate((0.0, 180.0, k.rot + c.switch_turn(k))).translate((k.u, k.v, 0.0))

    clicks = [k.name for k in c.clicks(p)]
    a, b = clicks
    pitch = abs(keys[a].v - keys[b].v)
    gap = cap(a).min_gap(cap(b), 5.0)
    edge = p.travel_max + p.sw_stem_tol
    rep.add("左手の角の 1.75u クリック 2 個（`keycap_space.stl`）。上のクリックと下のクリックの間のすき間と、回って当たる"
            "角度を、ファセットの上で測った。相手はもう一方のクリックのキャップ、コーナーモジュール、銀ケース、ダイヤル、"
            "音声入力キーのキャップ、自分のスイッチ。「片方だけ」はもう一方を止めたまま回したとき、「逆向き」は 2 個が"
            "同じ角度だけ互いに近づく向きへ回ったとき（どちらの組み合わせでも、小さいほう）。")
    rep.add()
    rows = []
    for name in clicks:
        other = b if name == a else a
        obstacle = module + base + wheel + cap("voice") + cap(other) + switch(name)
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
    rep.add(f"クリックの縦ピッチ {pitch:.2f} mm、キャップの間のすき間 {gap:.3f} mm（印刷用のキャップの STL `keycap_space.stl` を、"
            "params.py の corner_keys の位置に置いて測った値。コーナーモジュールの STL の穴の位置は、「各 STL の形と外寸」の"
            f"検査で記録の寸法と照らしている）。2 個が逆向きに回ると、押していないときはそれぞれ {deg(both[0])}、2 個とも公差の端"
            f"まで押したときは {deg(both[1])} で触れる。")
    rep.add()
    rep.expect(gap >= CLICK_GAP_MIN - 1e-6, f"左手のクリックの間のすき間が {gap:.3f} mm（{CLICK_GAP_MIN:.2f} mm 以上にする）")
    least = worst(both)
    rep.expect(least is None or least >= CLICK_YAW_MIN - 1e-6,
               f"左手のクリック 2 個が逆向きに {deg(least)} 回ると触れる（{CLICK_YAW_MIN:g}° 以上にする）")


# ---- cap_fit_test.stl -------------------------------------------------------------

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


def _cell(section: CrossSection, cx: float, cy: float) -> CrossSection:
    return section ^ geom.rect(cx, cy, 8.0, 8.0)


def _outer_d(region: CrossSection, cx: float, cy: float) -> float:
    pts = np.vstack(region.to_polygons())
    return 2.0 * float(np.max(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy)))


def _bisect(test, lo: float, hi: float) -> float:
    """test(lo) が偽、test(hi) が真のとき、境目の高さ。"""
    for _ in range(30):
        mid = (lo + hi) / 2.0
        if test(mid):
            hi = mid
        else:
            lo = mid
    return (lo + hi) / 2.0


def keycap_stems(rep, p: Params, stl, files: dict, read) -> None:
    rep.add("## キーキャップの柱と十字穴")
    rep.add()
    rep.add(f"印刷用 STL の柱を頂点の高さで区切り、各区間の上下端近くと中央の断面を測る。"
            f"外径、腕4本の幅、縦横の長さ、深さの設計値との差は {FIT_TOL:g} mm 未満。"
            f"柱の中心から原点までと、十字穴の中心から柱の中心までのずれも、それぞれ {FIT_TOL:g} mm 未満。")
    rep.add()
    rows = []
    length, width = p.stem_slot
    reach = p.stem_post / 2 + 0.3
    expected_hole = _cross(length, width)
    for name in ("keycap_1u", "keycap_enter", "keycap_space", "keycap_voice"):
        filename = files[name]
        _, cap = read(stl / filename)
        # キャップの天井と外周を除き、柱だけを切り出す。印刷座標の柱の中心は原点。
        # Voice は他のキャップと天面高さが違うため、対応するキーの設計値を使う。
        cap_top = parts.cap_heights(p, c.voice_key(p))[1] if name == "keycap_voice" else p.cap_top
        tip = cap_top - p.sw_stem + p.stem_depth
        bottom = tip - p.stem_depth
        post = cap ^ geom.box(-reach, reach, -reach, reach, p.cap_roof + FIT_TOL, tip + 1.0)
        if post.is_empty():
            rep.expect(False, f"{filename}：柱がない")
            continue
        z_levels = np.unique(np.round(post.to_mesh().vert_properties[:, 2].astype(float), 6))
        top = float(z_levels[-1])
        rep.expect(abs(top - tip) < FIT_TOL, f"{filename}：柱の先の高さ {top:.4f} mm（設計値 {tip:.3f} mm）")
        diameters, widths, lengths, offsets, post_offsets = [], [], [], [], []
        open_levels = []
        for lo, hi in zip(z_levels[:-1], z_levels[1:]):
            open_sections = []
            for fraction in (0.001, 0.5, 0.999):
                section = post.slice(lo + (hi - lo) * fraction)
                if section.is_empty():
                    open_sections.append(False)
                    rep.expect(False, f"{filename}：柱の断面が途切れている（z = {lo:.4f}〜{hi:.4f} mm）")
                    continue
                x0, y0, x1, y1 = section.bounds()
                cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
                post_offsets.append(math.hypot(cx, cy))
                diameters.extend((x1 - x0, y1 - y0, _outer_d(section, cx, cy)))
                holes = [q for q in (section.hull() - section).decompose() if q.area() > 1e-6]
                open_sections.append(bool(holes))
                if not holes:
                    continue
                if len(holes) != 1:
                    rep.expect(False, f"{filename}：柱の断面に複数の穴がある（z = {lo:.4f}〜{hi:.4f} mm）")
                    continue
                hole = holes[0]
                hx0, hy0, hx1, hy1 = hole.bounds()
                hx, hy = (hx0 + hx1) / 2, (hy0 + hy1) / 2
                lengths.extend((hx1 - hx0, hy1 - hy0))
                offsets.append(math.hypot(hx - cx, hy - cy))
                mid = (length + width) / 4
                for arm in (-mid, mid):
                    h_arm = hole ^ geom.rect(hx + arm, hy, 0.1, length)
                    v_arm = hole ^ geom.rect(hx, hy + arm, length, 0.1)
                    if h_arm.is_empty() or v_arm.is_empty():
                        rep.expect(False, f"{filename}：十字穴の腕が欠けている（z = {lo:.4f}〜{hi:.4f} mm）")
                        continue
                    h, v = h_arm.bounds(), v_arm.bounds()
                    widths.extend((h[3] - h[1], v[2] - v[0]))
                    offsets.extend((abs((h[3] + h[1]) / 2 - cy), abs((v[2] + v[0]) / 2 - cx)))
                centred = hole.translate((-hx, -hy))
                rep.expect((centred - geom.grow(expected_hole, FIT_TOL)).area() < 1e-6
                           and (geom.grow(expected_hole, -FIT_TOL) - centred).area() < 1e-6,
                           f"{filename}：十字穴の輪郭が設計値と違う（z = {lo:.4f}〜{hi:.4f} mm）")
            if any(open_sections):
                open_levels.append((lo, hi))
        if post_offsets:
            offset = max(post_offsets)
            rep.expect(offset < FIT_TOL,
                       f"{filename}：柱の中心とキャップの原点のずれ {offset:.4f} mm（{FIT_TOL:g} mm 未満）")
        if not open_levels or not widths:
            rep.expect(False, f"{filename}：十字穴の幅と深さを測れない")
            continue
        floor = open_levels[0][0]
        depth = sum(hi - lo for lo, hi in open_levels)
        rep.expect(abs(floor - bottom) < FIT_TOL and abs(depth - p.stem_depth) < FIT_TOL,
                   f"{filename}：十字穴の底 {floor:.4f} mm、深さ {depth:.4f} mm（設計値 {bottom:.3f}、{p.stem_depth:.3f} mm）")
        for label, values, design in (("柱の外径", diameters, p.stem_post), ("十字穴の腕の幅", widths, width),
                                      ("十字穴の長さ", lengths, length), ("十字穴と柱の中心のずれ", offsets, 0.0)):
            rep.expect(all(abs(v - design) < FIT_TOL for v in values),
                       f"{filename}：{label} {min(values):.4f}〜{max(values):.4f} mm（設計値 {design:.3f} mm）")
        rows.append([f"`{filename}`", *[f"{min(v):.4f}〜{max(v):.4f}" for v in (diameters, widths, lengths)],
                     f"{depth:.4f}", f"{offset:.5f}", f"{max(offsets):.5f}"])
    rep.table(["STL", "柱の外径（mm）", "腕4本の幅（mm）", "縦横の長さ（mm）", "深さ（mm）",
               "柱と原点の最大のずれ（mm）", "十字穴と柱の最大のずれ（mm）"], rows)


def cap_fit(rep, p: Params, stl, files: dict, read) -> None:
    rep.add("## キャップの柱と十字穴の試し刷り `cap_fit_test.stl`")
    rep.add()
    mesh, m = read(stl / files["cap_fit_test"])
    width, depth = parts.cap_fit_size()
    z1 = p.cap_top
    tip = z1 - (p.sw_stem - p.stem_depth)
    bottom = z1 - p.sw_stem
    rep.add(f"板 {width:.0f} × {depth:.0f} mm、厚み {p.cap_roof:.1f} mm（キャップの天井と同じ）。柱は板の上面から {tip - p.cap_roof:.1f} mm"
            f"（キャップの天井の下面から柱の先までと同じ）立ち、十字穴は柱の先から {p.stem_depth:.1f} mm。印刷の向きは"
            "キャップと同じで、板を造形面に置き、柱が上を向く。上の見出しの数字が十字穴の幅、左の見出しの数字が柱の外径"
            f"（どちらも mm）。数字と角の目印は、線の幅 {parts.CAP_FIT_STROKE:.1f} mm、高さ {parts.CAP_FIT_MARK:.1f} mm の浮き彫り。"
            f"柱の中心の間隔は {parts.CAP_FIT_PITCH:.0f} mm。")
    rep.add("STL を測った。柱の外径は 48 角形の頂点の径、十字穴の幅は腕の中ほどで測った幅、深さは柱の先から穴の底まで。"
            f"「軸のリングとのすき間」は軸のリングの内径 {STEM_RING:.2f} mm との片側の差、「回れる角度」は図面の十字"
            "（公称 4.00 × 1.30 mm、細い側 3.95 × 1.27 mm）が、十字穴（長さ "
            f"{p.stem_slot[0]:.2f} mm）の中で回れる角度の計算値。0 は十字が穴より太く、押し込みになる組み合わせ。")
    rep.add()
    closed = bool(mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0)
    rep.expect(closed and len(m.decompose()) == 1, "cap_fit_test.stl が閉じたひとつながりの形でない")
    box = np.concatenate(mesh.bounds)
    rep.expect(np.allclose(box, [0, 0, 0, width, depth, tip], atol=1e-3),
               f"cap_fit_test.stl の外寸が設計値と違う（{np.round(box, 3).tolist()}）")
    floor_full = m.slice(p.cap_roof / 2.0).area()
    rep.expect(abs(floor_full - width * depth) < 0.01, "cap_fit_test.stl の板が欠けている")
    solid = m.slice((p.cap_roof + bottom) / 2.0 + 1.0)
    rows, worst_offset = [], 0.0
    a_design = p.stem_slot[0]
    for j, post in enumerate(parts.CAP_FIT_POSTS):
        for i, slot in enumerate(parts.CAP_FIT_SLOTS):
            cx, cy = parts.cap_fit_centre(i, j)
            body = _cell(solid, cx, cy)
            d_solid = _outer_d(body, cx, cy)
            # 柱の中心は、十字穴のない高さの断面の外形の中ほど
            bb = body.bounds()
            post_c = np.array([(bb[0] + bb[2]) / 2.0, (bb[1] + bb[3]) / 2.0])
            arms, offsets, lengths, d_ring = [], [], [], []
            # 十字穴は、穴の底の少し上と柱の先の少し下の 2 つの高さで、4 本の腕を 1 本ずつ測る
            for z in (bottom + 0.5, tip - 0.5):
                ring = _cell(m.slice(z), cx, cy)
                d_ring.append(_outer_d(ring, cx, cy))
                # 外形の凸包から柱の断面を引いた残りのうち、いちばん大きいかたまりが十字穴（凸包の丸めの細片は除く）
                hole = max((ring.hull() - ring).decompose(), key=lambda q: q.area())
                hb = hole.bounds()
                hole_c = np.array([(hb[0] + hb[2]) / 2.0, (hb[1] + hb[3]) / 2.0])
                offsets.append(float(np.hypot(*(hole_c - post_c))))
                # 腕の長さは、柱の中心から十字穴の 4 つの端まで（+x、-x、+y、-y）
                lengths.append((hb[2] - post_c[0], post_c[0] - hb[0], hb[3] - post_c[1], post_c[1] - hb[1]))
                widths = []
                for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    probe = (geom.rect(post_c[0] + sx * 1.4, post_c[1], 0.3, 4.0) if sx
                             else geom.rect(post_c[0], post_c[1] + sy * 1.4, 4.0, 0.3))
                    ab = (hole ^ probe).bounds()
                    if sx:
                        widths.append(ab[3] - ab[1])
                        offsets.append(abs((ab[1] + ab[3]) / 2.0 - post_c[1]))   # 腕の中心線と柱の中心
                    else:
                        widths.append(ab[2] - ab[0])
                        offsets.append(abs((ab[0] + ab[2]) / 2.0 - post_c[0]))
                arms.append(widths)
            offset = max(offsets + [float(np.hypot(*(post_c - np.array([cx, cy]))))])
            worst_offset = max(worst_offset, offset)
            arm_w = np.array(arms)
            arm_l = np.array(lengths)

            def has_hole(z, cx=cx, cy=cy):
                cell = _cell(m.slice(z), cx, cy)
                return (cell.hull() - cell).area() > 1e-3

            def has_post(z, cx=cx, cy=cy):
                return _cell(m.slice(z), cx, cy).area() < 1e-3

            z_bottom = _bisect(has_hole, p.cap_roof + 1.0, (bottom + tip) / 2.0)
            z_tip = _bisect(has_post, (bottom + tip) / 2.0, tip + 1.0)
            ok = (abs(d_solid - post) < FIT_TOL and all(abs(d - post) < FIT_TOL for d in d_ring)
                  and np.abs(arm_w - slot).max() < FIT_TOL and np.abs(arm_l - a_design / 2.0).max() < FIT_TOL
                  and offset < FIT_TOL
                  and abs(z_tip - tip) < FIT_TOL and abs(z_tip - z_bottom - p.stem_depth) < FIT_TOL)
            rep.expect(ok, f"cap_fit_test.stl の柱（外径 {post:.1f}、十字穴の幅 {slot:.2f}）が設計値と違う"
                           f"（腕の幅 {np.round(arm_w, 3).tolist()}、腕の長さ {np.round(arm_l, 3).tolist()}、"
                           f"中心のずれ {offset:.4f} mm）")
            plays = [stem_play((a_design, slot), cross) for cross in STEM_CROSS.values()]
            rows.append([j + 1, i + 1, f"{post:.2f}", f"{slot:.2f}", f"{d_solid:.3f}",
                         f"{arm_w.min():.3f}〜{arm_w.max():.3f}", f"{2 * arm_l.min():.3f}〜{2 * arm_l.max():.3f}",
                         f"{offset:.4f}", f"{z_tip - z_bottom:.3f}", f"{z_tip:.2f}",
                         f"{(STEM_RING - post) / 2:.3f}", f"{(slot - STEM_CROSS['公称'][1]) / 2:+.3f}",
                         " / ".join(f"±{v:.2f}°" for v in plays)])
    rep.table(["段", "列", "柱の外径（設計、mm）", "十字穴の幅（設計、mm）", "柱の外径（STL、mm）",
               "十字穴の 4 本の腕の幅（STL、2 つの高さ、mm）", "十字穴の長さ（中心から 4 つの端までの 2 倍、mm）",
               "十字穴と柱の中心のずれ（mm）", "十字穴の深さ（STL、mm）", "柱の先の高さ（STL、mm）",
               "軸のリングとのすき間（片側、mm）", "十字の幅とのすき間（片側、公称、mm）", "回れる角度（公称 / 細い側の十字）"],
              rows)
    rep.add(f"十字穴は、穴の底から 0.5 mm 上と柱の先から 0.5 mm 下の 2 つの高さで、+x、-x、+y、-y の 4 本の腕の幅、柱の中心から "
            f"4 つの端までの長さ、腕の中心線と十字穴の外形の中心の、柱の中心からのずれを測った。どれも設計値との差が {FIT_TOL} mm "
            f"以上なら不合格にする（12 本でいちばん大きいずれは {worst_offset:.5f} mm）。")
    rep.add()

    # 数字と目印の線の幅、高さ、スイッチのつばの下に入らないこと
    marks = m.slice(p.cap_roof + parts.CAP_FIT_MARK / 2.0)
    posts = geom.union_all([geom.rect(*parts.cap_fit_centre(i, j), 8.0, 8.0)
                            for j in range(len(parts.CAP_FIT_POSTS)) for i in range(len(parts.CAP_FIT_SLOTS))])
    marks = marks - posts
    lost = (marks - geom.grow(geom.grow(marks, -0.42), 0.42)).area()
    top = _bisect(lambda z: (m.slice(z) - posts).area() < 1e-3, p.cap_roof, p.cap_roof + 2.0)
    flanges = geom.union_all([geom.rect(*parts.cap_fit_centre(i, j), p.sw_flange, p.sw_flange)
                              for j in range(len(parts.CAP_FIT_POSTS)) for i in range(len(parts.CAP_FIT_SLOTS))])
    under = (marks ^ flanges).area()
    # 1 文字（小数点を含む）と 1 つの目印ずつ、浮き彫りの 3 つの高さの断面で設計の形と照らす
    items = parts.cap_fit_mark_items(p)
    designed = geom.union_all(shape for _name, shape in items)
    missing, extra = {}, 0.0
    for z in (p.cap_roof + 0.1, p.cap_roof + parts.CAP_FIT_MARK / 2.0, p.cap_roof + parts.CAP_FIT_MARK - 0.1):
        level = m.slice(z) - posts
        extra = max(extra, (level - designed).area())
        for name, shape in items:
            missing[name] = max(missing.get(name, 0.0), (shape - level).area())
    lacking = [name for name, area in missing.items() if area > MARK_TOL]
    glyphs = sum("目印" not in name for name, _shape in items)
    found_glyphs = sum("目印" not in name and name not in lacking for name, _shape in items)
    found_marks = sum("目印" in name and name not in lacking for name, _shape in items)
    rep.add(f"数字と目印：幅 0.84 mm で開閉した差 {lost:.4f} mm²（0.84 mm より細い線がない）、浮き彫りの上面は板の上面から "
            f"{top - p.cap_roof:.3f} mm、スイッチのつば（{p.sw_flange:.0f} mm 角）の真下に入る面積 {under:.4f} mm²。")
    rep.add(f"浮き彫りを 1 文字（小数点を含む）と 1 つの目印ずつ、板の上面から 0.1 mm、{parts.CAP_FIT_MARK / 2:.1f} mm、"
            f"{parts.CAP_FIT_MARK - 0.1:.1f} mm の 3 つの断面で設計の形と照らした：見出しの数字と小数点 {found_glyphs}/{glyphs} 個、"
            f"角の目印 {found_marks}/{len(items) - glyphs} 個がそろう。欠けの最大 {max(missing.values()):.4f} mm²、"
            f"設計にない浮き彫り {extra:.4f} mm²（どちらも {MARK_TOL} mm² を超えたら不合格）。")
    rep.expect(not lacking, "cap_fit_test.stl の浮き彫りが欠けている：" + "、".join(lacking[:6])
               + (f" ほか {len(lacking) - 6} 個" if len(lacking) > 6 else ""))
    rep.expect(extra <= MARK_TOL, f"cap_fit_test.stl に設計にない浮き彫りが {extra:.4f} mm² ある")
    rep.expect(lost < 0.01, f"cap_fit_test.stl の数字か目印に、幅 0.84 mm 未満の線がある（{lost:.4f} mm²）")
    rep.expect(abs(top - p.cap_roof - parts.CAP_FIT_MARK) < 1e-3, "cap_fit_test.stl の浮き彫りの高さが設計値と違う")
    rep.expect(under < 1e-6, "cap_fit_test.stl の数字か目印が、スイッチのつばの真下に入る")

    # 実物のスイッチを挿したとき
    up, low = parts.switch(p)
    ring = (Manifold.cylinder(p.sw_stem - p.sw_top, 3.25, 3.25, 64)
            - Manifold.cylinder(p.sw_stem - p.sw_top + 2.0, STEM_RING / 2.0, STEM_RING / 2.0, 64).translate((0, 0, -1.0)))
    ring = ring.translate((0.0, 0.0, p.sw_top))
    terminals, leg = parts.legs(p)
    body = up + low - parts.stem(p).translate((0.0, 0.0, -3.0)) + parts.latch(p) + terminals + leg + ring

    def seated(i, j, turn=0.0):
        cx, cy = parts.cap_fit_centre(i, j)
        return geom.move(body.rotate((0.0, 0.0, turn)), geom.rot_x(180.0), np.array([cx, cy, z1]))

    cells = [(i, j) for j in range(len(parts.CAP_FIT_POSTS)) for i in range(len(parts.CAP_FIT_SLOTS))]
    switches = {cell: seated(*cell) for cell in cells}
    over_piece = max((sw ^ m).volume() for sw in switches.values())
    ring_gap = min(sw.min_gap(m, 2.0) for sw in switches.values())
    others = []
    for cell in cells:
        cx, cy = parts.cap_fit_centre(*cell)
        own = Manifold.cylinder(20.0, 3.0, 3.0, 64).translate((cx, cy, p.cap_roof + parts.CAP_FIT_MARK + 0.05))
        others.append(switches[cell].min_gap(m - own, 10.0))
    pair_over = max((switches[x] ^ switches[y]).volume() for x, y in combinations(cells, 2))
    pair_gap = min(switches[x].min_gap(switches[y], 10.0) for x, y in combinations(cells, 2))
    turned = 0.0
    for cell in cells:
        rest = geom.union_all(switches[x] for x in cells if x != cell)
        for turn in (-45.0, -15.0, 15.0, 45.0):
            sw = seated(*cell, turn)
            turned = max(turned, (sw ^ m).volume(), (sw ^ rest).volume())
    rep.add(f"Choc V2（つば {p.sw_flange:.0f} mm 角、上下ハウジング、爪、脚、軸のリング）を 12 本の柱に挿した形で測った："
            f"試し刷りとの重なり {over_piece:.4f} mm³、軸のリングと柱のすき間 {ring_gap:.3f} mm、自分の柱のほか（隣の柱、"
            f"板、数字、目印）までのすき間 {min(others):.3f} mm、隣のスイッチどうしの重なり {pair_over:.4f} mm³・すき間 "
            f"{pair_gap:.3f} mm。1 本を ±15°、±45° 回しても、試し刷りやほかの 11 本のスイッチとの重なり {turned:.4f} mm³。")
    rep.add()
    rep.expect(over_piece < 1e-4 and pair_over < 1e-4 and turned < 1e-4,
               "cap_fit_test.stl にスイッチを挿すと、隣の柱かスイッチに当たる")
