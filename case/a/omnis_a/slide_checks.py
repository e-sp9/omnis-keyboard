"""Continuous swept gauges in the local, as-printed bottom frame (mm)."""

import numpy as np
from manifold3d import Manifold

from . import geom as g, slide as s


def door_paths(error):
    # Account for bias on BOTH mating profiles. Include the closed tooth
    # and its whole inward stroke, then bound both arms by the pressed width.
    e = 2 * error

    def block(x, a, b, h):
        return g.box(-x - e, x + e, a - e, b + e, 0, h)

    slide = [block(10.4, -26.4, 27.3, 1.4), block(15.4, -25, -21.6, 1.4), block(15.4, 16.4, 19.6, 1.4)]
    # Upper bound on the inward excursion at Y=14.8 is 1.14.
    arm = g.box(12.4 - e, 15.4 + e, -23 - e, 14.8 + e, 0, 2.8)
    slide.extend([arm, arm.mirror((1, 0, 0))])
    for y in s.RAILS:
        ear = s.ramp(
            [(13.6 - e, 0.6), (15.4 + e, 0.6), (16.6 + e, 1.8), (16.6 + e, 2.8), (13.6 - e, 2.8)],
            y - e,
            y + 2.8 + e,
        )
        slide.extend([ear, ear.mirror((1, 0, 0))])
    offset = (0, s.STROKE, 0)
    held = s.pair(g.box(12.4 - e, 16.55 + e, 13.2 - e, 14.8 + e, 0, 2.8)) + g.union_all(slide)
    along = g.union_all(Manifold.batch_hull([m, m.translate(offset)]) for m in slide)
    lift = g.union_all(Manifold.batch_hull([m, m.translate((0, 0, -6))]) for m in slide).translate(offset)
    return held, along, lift


def finger_cell(d, length, error):
    # Cell and holder are bought parts. Bias only the printed opening.
    # Include 0.8 mm of axial spring compression before lifting the positive end.
    r = d / 2 + 0.38 + error
    a = length / 2 + 0.38 + error
    return g.box(-r, r, -a - 0.8, a, -24, s.SEAT + 12.8) + s.pair(
        g.box(7.25 - error, 9.5 + error, -7.5 - error, -1.5 + error, -24, 9.1)
    )


def panel_flex(t, load=1.5):
    """Centre deflection under the thumb, with six one-sided grooves.

    Integrate M*m/(E*I) along a simply supported 20.8 mm wide strip.
    Each interval is prismatic. Use the local neutral axis in a groove.
    """
    a, b = (v + 1.4 for v in s.RAILS)
    mid = (a + b) / 2
    steps = sorted([a, mid, b] + [y + d for y in s.GRIP for d in (-0.55, 0.55)])
    total = 0.0
    for lo, hi in zip(steps, steps[1:]):
        cut = any(abs((lo + hi) / 2 - y) < 0.55 for y in s.GRIP)
        bars = [(9.8, t), (11, t - 0.4)] if cut else [(20.8, t)]
        axis = sum(w * h**2 / 2 for w, h in bars) / sum(w * h for w, h in bars)
        inertia = sum(w * h**3 / 12 + w * h * (axis - h / 2) ** 2 for w, h in bars)
        end = a if hi <= mid else b
        total += ((hi - end) ** 3 - (lo - end) ** 3) / (3 * inertia)
    return load * total / (4 * 2360)


def mechanics(rep):
    # Bambu PLA Basic TDS V3, low tensile strength and high modulus.
    # Inverse-slope S-N scaling: see the prototype report for sources.
    modulus = 2800.0
    allowable = 0.10 * 31 * (2e6 / 600) ** (1 / 5.5) / modulus
    arm, press, thickness = 32.3, 1.0, 2.1
    strain = 1.5 * thickness * press / arm**2
    effort = 2 * modulus * 2.8 * thickness**3 * press / (4 * arm**3)
    total = effort + 5 * 1.3
    deflection = press * (1 + 1.5 * (13.2 - 11.8) / arm)
    retention = (16.55 - 15.8 - 0.30) * (2.8 - 0.3) * 5
    buckling = np.pi**2 * 2360 * 2.5 * 1.5**3 / (12 * (2 * 35.3) ** 2)
    bearing = (0.8 - 0.3) * (2.8 - 0.3) * 5
    rep.expect(
        strain <= 0.7 * allowable
        and total < 15
        and deflection > 1.05
        and min(retention, 2 * buckling, bearing) >= 5,
        "腕のひずみ、退避量、保持力",
    )
    rep.add(
        f"- 許容 {100 * allowable:.3f}%、最大 {100 * strain:.3f}%、余裕 {100 * (1 - strain / allowable):.1f}%。"
        f"つまみ力 {effort:.2f} N、合計 {total:.2f} N、山の退避 {deflection:.3f} mm。"
        f"山 {retention:.2f} N、座屈は両腕で {2 * buckling:.2f} N、レール1個 {bearing:.2f} N。"
    )


def retention(rep, p, foot, lid, coupon, sill):
    wall = []

    def sample(m, a, b):
        hits = m.ray_cast(a, b)
        wall.append(np.linalg.norm(np.subtract(hits[1].position, hits[0].position)) if len(hits) >= 2 else 0.0)

    sample(sill, (7, 0, 4), (7, 2, 4))
    for x, y in ((0, 24.0), (0, -9.0), (10.1, 8.0)):
        sample(lid, (x, y, -1), (x, y, 5))
    for sign in (-1, 1):
        sample(lid, (sign * 12, 6, 1), (sign * 16, 6, 1))
        for part in (foot, coupon):
            for y in (-11, 0, 8):
                sample(part, (sign * 10.5, y, 1), (sign * 13, y, 1))
            for v in s.RAILS:
                levels = []
                for station in (-0.1, 0, 1.4, 2.8, 2.9):
                    hits = part.ray_cast((sign * 16.1, v + station, -1), (sign * 16.1, v + station, 3.9))
                    levels.append(hits[-1].position[2] if hits else 0)
                rep.expect(
                    np.allclose(levels, [1.92, 1.90, 1.62, 1.90, 1.92], atol=0.002), f"レールの傾斜 {levels}"
                )
                sample(lid, (sign * 16.55, v + 1.4, -1), (sign * 16.55, v + 1.4, 4))
        catch = g.box(*sorted([sign * 15.8, sign * 16.6]), 15.2, 16.1, 0.5, 4)
        rep.expect((foot ^ lid.translate((0, 1.2, s.FACE)) ^ catch).volume() > 0.5, "山の掛かり")
    for v in s.PINS:
        z = s.SEAT + p.aa_height
        sample(foot, (9.2, v + 3, z + 3), (9.2, v + 3, z + 7))
        sample(foot, (9.2, v + 3, z + 1), (11.5, v + 3, z + 1))
    rep.expect(min(wall) >= 0.8 - 0.00001, f"レール、腕、蓋、押さえの肉厚 {wall}")
    # Seat depth decreases by twice the XY bias along X and 0.2 times
    # twice the bias along Y. The stops have no preload in this position.
    recess = s.REST - 0.30 * 1.2
    rep.expect(
        recess >= 0.2
        and abs((foot ^ lid.translate((0, 0, s.REST))).volume()) < 0.0005
        and (foot ^ lid.translate((0, 0, s.REST - 0.05))).volume() > 0.001,
        "着座位置と底面からの引っ込み",
    )
    rep.add(
        f"- {len(wall)}断面で最小肉厚 {min(wall):.3f} mm。着座時の引っ込み {s.REST:.2f} mm、"
        f"公差込みの下限 {recess:.2f} mm。前後0.1 mmのずれで0.02 mm上がる。"
    )
    # No preload on printed flexures. Floor vibration is an assumption,
    # as are the installed spring rate, friction and post-forming strength.
    accel = 0.10
    rep.expect(accel / (1 - accel) < 0.2, "自重で着座した蓋の横滑り")
    for length in (49.2, 50.5):
        spring = 1.5 * (length - 48.5)
        hold = 2 * 0.25 * spring
        rep.expect(hold > 0.03 * 9.81 * (1 + accel) and spring <= 5, "仮の接点摩擦と電池の慣性力")
        rep.add(f"- 長さ {length} mm、接点荷重 {spring:.2f} N、仮定した静止摩擦力 {hold:.3f} N。")
    # A 20 N push at mid-cell acts on two retaining bars. Two 4.8 mm
    # tabs per bar. Use 0.4 mm bearing strips with centres 0.4 mm apart.
    load = 20 * max(abs(v) for v in s.PINS) / (s.PINS[1] - s.PINS[0])
    lever = 9.08 - (6.90 + 8.12) / 2
    pressure = (load + load * lever / 0.40) / (2 * 4.8 * 0.40)
    stress = 6 * load * lever / (2 * 4.8 * 3.2**2)
    rep.expect(pressure < 31 / 2, "押さえの支圧")
    rep.expect(stress < 31 and 5 / (2 * 2.7 * 0.8) < 5, "押さえと電池箱の端壁")
    rep.add(f"- 中央に20 N、押さえ1個に最大 {load:.2f} N、曲げ {stress:.2f} MPa、支圧 {pressure:.2f} MPa。")


def shielding(rep, p, side, h):
    """Keep the opening and assumed inner cavity clear of external conductors."""
    from . import assembly, battery

    x, y = p.aa_xy
    lay = assembly.layout(p, side)
    mouth = (s.pocket() + g.box(-7.5, 7.5, -27.2, 27.2, 0, 17.4)).translate((x, y, -s.DROP))
    tabs = h["battery"] - g.box(x - 8.501, x + 8.501, y - 28.501, y + 28.501, -7, 15)
    leads = [battery.lead(p, lay, 0, negative)[0] for negative in (True, False)]
    gaps = [mouth.min_gap(part, 20) for part in (tabs, *leads, h["weights"])]
    rep.expect(min(gaps) >= 0.8, "電池室の開口と導体のすき間")
    rep.add(
        "- 開口と仮の電池箱内面から外付け端子、負極線、正極線、ウエイトまで順に "
        + " / ".join(f"{gap:.3f}" for gap in gaps)
        + " mm。"
    )
    # The exposed terminals lie in the central cavity. All external
    # conductors must be beyond the last flood slab, including the far
    # rim of a flat-ended probe (sqrt(2)*0.5 from its last sphere centre).
    rear = min(obj.bounding_box()[2] + s.DROP for obj in (tabs, *leads))
    rep.expect(rear > 4.25 + 0.71, "外付け導体と金属棒の先端の離隔")
    return leads


def probe(fixed, panel):
    """Conservative free-space connectivity for a 1 mm metal probe.

    Sweep *all* entrances in the hatch at once. A free shank contains
    a radius .5 sphere; allow .49 and use only inscribed disks. Each
    disk must fit for the full 0.10 mm slab, even at its far boundary.
    Adjacent void components connect whenever their projections overlap.
    Flood in both directions to include oblique entries and return paths.
    """
    frame = g.rect(0, 0, 41, 64)
    interior = g.rect(0, 0, 22.4, 53.6)
    # A flat probe can reach at most .7072 mm beyond its last inscribed
    # sphere centre. Bound the contacts by the full inner compartment.
    interior += g.rect(0, 0, 2 * (7.5 + 0.38 + 0.71), 2 * (27.2 + 0.38 + 0.71))
    levels = []
    for i in range(20):
        z = 2.3 + i * 0.1
        void = frame
        for dz in (0.0, -0.31, 0.31, -0.15, 0.15):
            r = (0.49**2 - (abs(dz) + 0.05) ** 2) ** 0.5
            cut = fixed.slice(z + dz) + panel.slice(z + dz)
            void -= g.grow(cut, r, True)
        levels.append(void.decompose())
    reached = set()
    queue = [(0, j) for j in range(len(levels[0]))]
    while queue:
        i, j = queue.pop()
        if (i, j) in reached:
            continue
        reached.add((i, j))
        region = levels[i][j]
        if i == len(levels) - 1 or (region ^ interior).area() > 1e-6:
            return False
        for k in (i - 1, i + 1):
            if 0 <= k < len(levels):
                queue.extend((k, n) for n, other in enumerate(levels[k]) if not (region ^ other).is_empty())
    return True


def inspect(rep, p, side, h, lid, coupon, sill, keeper):
    rep.add(f"## {side} 底面スライド蓋")
    x, y = p.aa_xy
    foot = h["foot"].translate((-x, -y, s.DROP))
    bar = sill.translate((0, 28.15, 2.6))
    fixed = foot + bar
    leads = shielding(rep, p, side, h)

    def local(part):
        return part.translate((-x, -y, s.DROP))

    from . import assembly, pcb

    around = [local(h[k]) for k in ("base", "main_pcb", "sockets", "weights", "switch_pins", "switch_lower")]
    around.append(local(pcb.components(p, assembly.layout(p, side))))
    cables = [local(m) for m in leads]
    z = s.SEAT + p.aa_height
    # The two 0.04 mm side wedges intentionally compress in the socket.
    core = keeper ^ g.box(-1, 16, -6, 6, -1, 6)
    for v in s.PINS:
        pin = keeper.translate((0, v, z))
        swept = core.minkowski_sum(g.box(-1.5, 0, -1e-6, 1e-6, -1e-6, 1e-6)).translate((0, v, z))
        rep.expect(
            abs((swept ^ fixed).volume()) < 0.0005 and abs((pin ^ local(h["battery"])).volume()) < 0.0005,
            f"押さえ {v} の着脱経路",
        )
        gap = min(pin.min_gap(m, 10) for m in [*around, *cables])
        press = (foot ^ pin).volume()
        rep.expect(gap > 0.1 and 0.02 < press < 0.18, f"押さえ {v} の周囲と圧入代")
        rep.add(f"- 押さえ Y{v}、周囲まで {gap:.3f} mm、圧入体積 {press:.3f} mm³。")
    lifted = bar.minkowski_sum(g.box(-1e-6, 1e-6, -1e-6, 1e-6, 0, 30))
    rep.expect(abs((lifted ^ foot).volume()) < 0.0005, "横桟の着脱経路")
    crop = fixed ^ g.box(-22, 22, -33, 33, 0, 5)
    for depth in (s.REST, (s.REST + s.FACE) / 2, s.FACE, 1.2):
        panel = lid.translate((0, 0, depth))
        rep.expect(probe(crop, panel), f"閉じた蓋の金属棒 Ø1 mm、引っ込み {depth}")
    pierced = lid - Manifold.cylinder(4, 0.60, 0.60, 48).translate((0, 20, -0.1))
    rep.expect(not probe(crop, pierced.translate((0, 0, s.REST))), "直径1.2 mmの穴を検出")
    rep.add("- Ø1 mm棒の到達経路なし。着座から押し切りまで4位置で開口とスリットを検査。対照のØ1.2 mm穴を検出。")
    rep.expect(abs(foot.bounding_box()[2]) < 0.001 and s.FACE + lid.bounding_box()[2] >= 0.2, "蓋の出っ張り")
    rep.expect((lid - door_paths(0)[0]).volume() < 0.0005, "蓋が検査包絡の外にある")
    # 4 mm high track limits inward travel of a 2.8 mm ear to 1.2 mm.
    cell = local(s.cell(p, 14.5, 50.5))
    hits = lid.ray_cast((0, 5, -1), (0, 5, 4))
    thick = hits[1].position[2] - hits[0].position[2]
    gap = cell.bounding_box()[2] - (4 - lid.bounding_box()[5]) - thick
    sag = panel_flex(thick)
    rep.expect(gap > sag and abs(thick - 1.4) < 1e-5, "押し切った蓋と最大径の電池")
    rep.add(
        f"- 中央に1.5 Nを加えたときのたわみ {sag:.3f} mm。押し切ったときのすき間 {gap:.3f} mm。"
        f"板厚1.2 mmならたわみ {panel_flex(1.2):.3f} mm。"
    )
    for bias in (-0.15, 0.0, 0.15):
        stages = door_paths(bias)
        tools = [m.translate((0, 0, s.FACE)) for m in stages]
        cells = [(14.5, 50.5), (13.5, 49.2)]
        tools.extend(finger_cell(d, l, bias) for d, l in cells)
        hits = [max(abs((part ^ m).volume()) for part in (fixed, coupon + bar)) for m in tools]
        rep.expect(max(hits) < 0.0005, f"{side} XY {bias:+.2f} mm 経路 {hits}")
        rep.add(
            f"- XY {bias:+.2f} mm。押し込み、スライド、取り外し、最大電池、最小電池の順に "
            + " / ".join(f"{v:.3f}" for v in hits)
            + " mm³。"
        )
        for d, length in cells:
            cell = s.cell(p, d, length).translate((-x, -y, s.DROP))
            gap = cell.min_gap(lid.translate((0, 0, s.FACE)), 5)
            rep.expect(
                gap > 0.2 and length > 48.5 and 2 * (8.5 - 1.0) >= d, "電池と蓋のすき間と仮定したばねの圧縮量"
            )
            if not bias:
                rep.add(
                    f"- Ø{d}×{length} mm、蓋まで {gap:.3f} mm、仮の自由接点間隔48.5 mmで圧縮 {length - 48.5:.2f} mm。"
                )
    for a, b in p.base_screws:
        from . import fasteners

        ring = fasteners.shaft(p.m2_head_d + 2 * 1.5, 0.001, s.DROP + 2.599)
        ring -= fasteners.shaft(p.m2_head_d + 0.002, 0, 20)
        rep.expect((ring.translate((a - x, b - y, 0)) - foot).volume() < 0.001, "ざぐり周囲1.50 mm")
    retention(rep, p, foot, lid, coupon, sill)
    mechanics(rep)


def roads(layers, name, p):
    from .toolpaths import _walls
    from .rear_roads import ink

    # The sill uprights are 0.80 mm thick. Count actual wall centres
    # on both, and across both keeper fingers and the connecting web.
    if name in ("slide_sill", "slide_keeper"):
        counts = []
        for z, lines in layers.items():
            if name == "slide_sill" and z > 2:
                counts.extend(_walls(lines, (x, -0.1), (x, 1.95), 0.06) for x in (-7, 7))
            if name == "slide_keeper":
                counts.extend(_walls(lines, (6, y), (10.5, y), 0.06) for y in (-3.5, 0, 3.5))
        if len(counts) != (64 if name == "slide_sill" else 54) or min(counts) < 2:
            raise ValueError(f"{name} 外周の不足 {counts}")
        return {"slide_min_walls": min(counts), "slide_wall_samples": len(counts)}
    door = name == "slide_door"
    foot = name.endswith("_foot")
    origin = np.array(p.aa_xy) if foot else np.zeros(2)
    mirror = np.array([-1, 1]) if name == "right_foot" else np.ones(2)
    counts, steps = [], []
    if foot:
        for i in range(1, 19):
            z = round(s.SEAT + p.aa_height + i * p.layer, 3)
            if z not in layers:
                raise ValueError(f"{name} 押さえ受けの欠損 Z{z}")
            for v in s.PINS:
                a, b = [(origin + [x, v + 2.5]) * mirror for x in (9, 11.1)]
                counts.append(_walls(layers[z], a, b, 0.06))
    for i in range(1, 15 if door else 21):
        z = round(i * p.layer, 3)
        lines = [(a * mirror - origin, b * mirror - origin, w, k) for a, b, w, k in layers[z]]
        drawing = ink(lines, np.zeros(2), (-21, -30, 21, 32))
        if not door and z <= 2.6:
            for side in (-1, 1):
                for y in (-12, 0, 8):
                    counts.append(_walls(lines, (10.6 * side, y), (12.6 * side, y), 0.06))
        edge = []
        for v in (-23.2, 18.0, 14.0, 10.0) if door else (-23.2, 18.0, 14.0):
            for side in (-1, 1):
                a, b = (12.9, 17.3) if door else (15.1, 19.4)
                n = _walls(lines, (a * side, v), (b * side, v), 0.06)
                if n < 2:
                    raise ValueError(f"{name} レールと山 Z{z} Y{v} 外周 {n} 本")
                counts.append(n)
                if v != 14.0 and v != 10.0:
                    region = drawing ^ g.rect(side * 16, v, 5.2, 0.04)
                    if region.is_empty():
                        raise ValueError(f"{name} レール欠損 Z{z}")
                    lo, _, hi, _ = region.bounds()
                    edge.append((hi if side > 0 else -lo) if door else (lo if side > 0 else -hi))
        steps.append(round(max(edge) if door else min(edge), 3))
    if min(counts) < 2:
        raise ValueError(f"{name} 仕切りか押さえ受けの外周不足 {min(counts)} 本")
    if not (steps[0] <= 15.36 if door else steps[0] >= 15.9):
        raise ValueError(f"{name} 初層の面取り不足 {steps}")
    return {"slide_min_walls": min(counts), "slide_wall_samples": len(counts), "slide_rail_mm": steps}
