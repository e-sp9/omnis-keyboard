"""黒ベースのゴム足をSTLと造形線で検査する。右手のSTLだけXが反転している。"""

import numpy as np
from manifold3d import CrossSection

from . import assembly, fasteners, geom, shell


class PadGCodeError(ValueError):
    """ゴム足の天井または自動サポートの造形線が検査条件を満たさない。"""


def bridge_ends(layers, name, p):
    """天井を渡る直線の両端が、それぞれ直下の造形線に接することを確かめる。"""
    from .rear_roads import ink

    side = name.removesuffix("_foot")
    sign = -1 if side == "right" else 1
    floor = round(p.pad_pocket_depth, 3)
    roof = round(floor + p.layer, 3)
    radius = p.pad_pocket_d / 2
    counts = []
    for xy in shell.pad_centres(p, assembly.layout(p, side)):
        c = xy * [sign, 1]
        window = (*c - 2 * radius, *c + 2 * radius)
        previous = ink(layers[floor], c, window)
        pocket = CrossSection.circle(radius, 96)
        if (pocket - ink(layers[roof], c, window)).area() > 1e-5:
            raise PadGCodeError(f"{name} ゴム足 {c} の天井に欠損")
        count = 0
        for a, b, width, kind in layers[roof]:
            if kind != "Bridge":
                continue
            # 折り返しを除き、穴の内側まで届く線を拾う。端の丸みも線幅に含める。
            v = b - a
            if v @ v <= 1:
                continue
            nearest = a - c + v * np.clip((c - a) @ v / (v @ v), 0, 1)
            if np.linalg.norm(nearest) - width / 2 >= radius - 0.25:
                continue
            for point in (a, b):
                end = CrossSection.circle(width / 2, 32).translate(point - c)
                if (end ^ previous).is_empty():
                    raise PadGCodeError(f"{name} ゴム足 {c} の橋の端 {point} が浮いている")
                count += 1
        if not count:
            raise PadGCodeError(f"{name} ゴム足 {c} の橋がない")
        counts.append(count)
    if len(counts) != 6:
        raise PadGCodeError(f"{name} ゴム足の天井が6か所ない")
    return counts


# Issue #38 の座標は小数第2位に丸めた値。生成時は輪郭から求めた中心を丸めない。
CENTRES = ((7.52, -33.14), (72.33, -45.06), (100.49, -4.85),
           (97.50, 36.45), (7.52, 28.88), (41.00, 36.45))
EPS = 1e-4  # STLのfloat32変換と断面計算の丸め（mm）


def battery_floor(p):
    """箱の座面、奥のラグ、手前の負極端子の各直下。"""
    x, y = p.aa_xy
    w, length = p.aa_size
    root = y + length / 2 + p.lug_setback
    end = root + p.aa_lug[1] + p.lug_end_relief
    half = p.aa_lug[0] / 2 + p.aa_play + p.lug_wrap + p.lug_tolerance + .65
    tab_w, reach, _ = p.minus_tab
    front = y - length / 2
    return (
        geom.rect(x, y, w + 2*p.aa_play, length + 2*p.aa_end_play)
        + geom.rect(x, (root - 1.46 + end)/2, 2*half, end - root + 1.46)
        + geom.rect(x, front + (1.43 - reach - 1.365)/2, tab_w + 2.84, reach + 2.795)
    )


def inspect(rep, p, lay, foot):
    """実STLの底から消えた領域を測る。footは鏡映を戻した机座標。"""
    from . import door

    side = lay.side
    # 黒ベースの底は foot_extra だけ下へ足してある。この検査では新しい底面を Z=0 に置く。
    raised = np.array([0, 0, p.foot_extra])
    foot = foot.translate(raised)
    centres = shell.pad_centres(p, lay)
    rep.expect(np.allclose([p.pad_d, p.pad_h, p.pad_pocket_d, p.pad_pocket_depth],
                           [7.9, 2.2, 8.6, .6], atol=EPS, rtol=0), f"{side} ゴム足の仕様")
    rep.expect(len(centres) == 6 and np.allclose(centres, CENTRES, atol=.00501, rtol=0),
               f"{side} ゴム足の配置")
    # くぼみより上、電池室より下の水平断面には底ネジのざぐりだけがある。
    slab = foot.slice(.9)
    # 蓋のくぼみと、その入口の面取り（初層だけ 0.2 mm 広い）は別に検査する。
    lid = geom.grow(door.recess_plan(p), .05) + door.foot_marks(p).project()
    openings = slab - foot.slice(EPS) - lid
    holes = [h for h in openings.decompose() if h.area() > EPS]
    rep.expect(len(holes) == 6, f"{side} ゴム足のくぼみが{len(holes)}か所")
    outline = max(slab.to_polygons(), key=lambda loop: abs(geom.section(loop).area()))
    edge = np.roll(outline, -1, axis=0) - outline
    cells = geom.union_all(geom.rect((a+b)/2, (u+v)/2, b-a, v-u)
                           for a, b, u, v in shell.weight_bays(p, lay))
    rot, origin = fasteners.rear_frame(p, lay)
    pilots = geom.move(fasteners.repeated(fasteners.pilot(p, p.insert_depth), p.rear_screws),
                       rot, origin + raised)
    # 比較するのは下穴の円筒部。入口の面取りは底から7 mm以上離れている。
    overlap = openings ^ pilots.slice(origin[2] + raised[2] - 1)
    # 下穴を広げたときだけ、指定座標から生じる投影の重なりを区別する。
    # 立体の干渉と天井の残肉は下穴径によらず同じ基準で検査する。
    allowed = CrossSection()
    if p.insert_hole_d in (3.1, 3.2):
        rear_pad = CrossSection.circle(4.3, 96).translate(CENTRES[-1])
        # 背面基板の座標を左右共通の机座標へ戻し、外側の下穴だけを対象にする。
        sites = (origin + rot @ [x, y, 0] for x, y in p.rear_screws)
        outer = min(sites, key=lambda site: site[0])
        allowed = rear_pad ^ fasteners.disc(outer[:2], p.insert_hole_d)
    rep.expect((overlap - allowed).area() < EPS, f"{side} ゴム足と背面下穴の平面投影")
    penetration = (geom.prism(openings, 0, p.pad_pocket_depth) ^ pilots).volume()
    rep.expect(penetration < 1e-6, f"{side} ゴム足と背面下穴の干渉")
    battery = battery_floor(p)
    for label, mask in (("電池室", battery), ("ウエイト室", cells), ("電池蓋", lid)):
        rep.expect((openings ^ mask).area() < EPS, f"{side} ゴム足と{label}の重なり")
    # 電池の真下は蓋に置き換えた。両極のラグと端子は蓋の外にあり、その下の床は底面まで詰まっている。
    terminals = battery - geom.rect(p.aa_xy[0], p.aa_xy[1], p.aa_size[0] + 2*(p.aa_play + EPS), p.aa_size[1] + 2*(p.aa_end_play + EPS))
    terminals -= lid
    rep.expect(p.aa_floor + p.foot_extra - p.aa_terminal_well >= 3.4, f"{side} 端子の下の床が3.4 mm未満")
    missing = geom.prism(terminals, EPS, p.aa_floor + p.foot_extra - p.aa_terminal_well - EPS) - foot
    rep.expect(missing.volume() < 1e-6, f"{side} 両極の端子の下の床に欠けがある")
    pads = geom.union_all(fasteners.shaft(p.pad_d, -p.pad_lift - p.foot_extra, p.pad_pocket_depth - p.foot_extra, c)
                          for c in centres)
    drivers = [j.driver() for j in fasteners.joints(p, lay) if j.group == "底面"]
    collision = sum((tool ^ pads).volume() for tool in drivers)
    rep.expect(len(drivers) == 3 and collision < 1e-6, f"{side} ゴム足とドライバーの干渉")
    rep.add(f"## {side} 黒ベースのゴム足")
    rep.add(f"底ネジ用ドライバーとゴム足の干渉は {collision:.3f} mm³。寸法はmm、右手のXはSTLの符号。")
    rep.add(f"背面下穴とくぼみの重なりは立体で {penetration:.5f} mm³、"
            f"円筒部の平面投影で {overlap.area():.5f} mm²。")
    rows = []
    spans = []
    for i, c in enumerate(centres, 1):
        label = f"{side} ゴム足{i}"
        # 中心だけの測定では、輪の溝や一部だけ低い天井を見逃す。
        # 断面差に残る外周の丸め誤差を除き、中心に対応する連結成分の全域を測る。
        candidates = [h for h in holes if not (h ^ geom.rect(*c, 1, 1)).is_empty()]
        if len(candidates) != 1:
            rep.expect(False, f"{label} のくぼみがない")
            continue
        hole, = candidates
        x0, y0, x1, y1 = hole.bounds()
        spans.append(max(x1 - x0, y1 - y0))
        disk = CrossSection.circle(4.3, 96).translate(c)
        error = (hole - disk).area() + (disk - hole).area()
        rep.expect(error < .001, f"{label} の径または円形の輪郭")
        reference = geom.prism(disk, 0, .6)
        # 下穴径3.1、3.2では奥のくぼみの上に下穴の端が掛かる。
        # 下穴の底（Z=3.11）まで、全域に少なくとも2.50 mmの樹脂が残るかを調べる。
        actual = geom.prism(disk, 0, .6 + 2.5) - foot
        rep.expect((reference - actual).volume() + (actual - reference).volume() < .001,
                   f"{label} の深さまたは天井の残肉")
        t = np.clip(np.sum((c-outline)*edge, axis=1) / np.sum(edge*edge, axis=1), 0, 1)
        rim = np.linalg.norm(outline + edge*t[:, None] - c, axis=1).min() - 4.3
        wall = min(np.linalg.norm(c-q) for q in p.base_screws) - 4.3 - p.m2_head_d/2
        rep.expect(rim >= 2.60 - EPS, f"{label} の外周余白 {rim:.4f}")
        # 軸間距離だけではざぐりの局所的な広がりを検出できない。STLでも周囲の肉を調べる。
        ring = CrossSection.circle(4.3 + 2.50, 96).translate(c) - disk
        gap = (geom.prism(ring, 0, .6) - foot).volume()
        rep.expect(wall >= 2.50 - EPS and gap < .001, f"{label} のざぐりとの壁厚 {wall:.4f}")
        hits = foot.ray_cast([*c, -1], [*c, p.foot_h + p.foot_extra])
        depth = hits[0].position[2] if hits else float("inf")
        rows.append([i, f"{c[0] if side == 'left' else -c[0]:.2f}", f"{c[1]:.2f}",
                     f"{max(x1-x0, y1-y0):.3f}", f"{depth:.3f}", f"{rim:.3f}", f"{wall:.3f}"])
    longest = max(spans, default=0)
    rep.expect(longest <= 10.0 + EPS, f"{side} くぼみの橋が10 mmを超える")
    rep.add(f"円形のくぼみを渡る橋の長さは直径で見積もって最大 {longest:.3f} mm。")
    rep.table(["番号", "X", "Y", "直径", "深さ", "外周余白", "ざぐりとの壁厚"], rows)


def support_interfaces(layers, name, p):
    """自動サポート検査だけで生じる界面材。線幅を含む線全体が同じくぼみに収まるか。"""
    side = name.removesuffix("_foot")
    centres = np.array(shell.pad_centres(p, assembly.layout(p, side)))
    if side == "right":
        centres[:, 0] *= -1
    seen = set()
    for z, roads in layers.items():
        for a, b, width, kind in roads:
            if "support" not in kind.lower():
                continue
            if kind != "Support interface" or z not in (.2, .4):
                raise PadGCodeError(f"{name} ゴム足の界面材以外のサポート Z={z} {kind}")
            distances = np.maximum(np.linalg.norm(centres - a, axis=1), np.linalg.norm(centres - b, axis=1))
            if distances.min() + width / 2 > p.pad_pocket_d / 2:
                raise PadGCodeError(f"{name} くぼみの外にサポート Z={z} {a}〜{b}")
            seen.add(z)
    return sorted(seen)
