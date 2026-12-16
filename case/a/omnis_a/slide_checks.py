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

    slide = [block(11.6, -26.4, 22.0, 2.4), block(10.0, 21.0, 26.4, 1.2), block(11.6, -18.5, 16.7, 3.4)]
    for y in s.RAILS:
        ear = s.ramp(
            [(9.0, 0.8), (11.6 + e, 0.8), (13.2 + e, 2.4), (13.2 + e, 3.6), (9.0, 3.6)], y - e, y + 2.8 + e
        )
        slide.extend([ear, ear.mirror((1, 0, 0))])
    offset = (0, s.STROKE, 0)
    held = block(12.8, 14.0, 16.7, 3.4) + g.union_all(slide)
    along = g.union_all(Manifold.batch_hull([m, m.translate(offset)]) for m in slide)
    lift = g.union_all(Manifold.batch_hull([m, m.translate((0, 0, -6))]) for m in slide).translate(offset)
    return held, along, lift


def finger_cell(d, length, error):
    # Cell and holder are bought parts. Bias only the printed opening.
    # Include 0.8 mm of axial spring compression before lifting the positive end.
    r = d / 2 + 0.38 + error
    a = length / 2 + 0.38 + error
    return g.box(-r, r, -a - 0.8, a, -24, s.SEAT + 12.8) + s.pair(
        g.box(7.25 - error, 15 + error, -12.5 - error, -1.5 + error, -24, 9.5)
    )


def mechanics(rep):
    # Bambu PLA Basic TDS V3, low tensile strength and high modulus.
    # Inverse-slope S-N scaling: see the prototype report for sources.
    modulus = 2800.0
    allowable = 0.10 * 31 * (2e6 / 600) ** (1 / 5.5) / modulus
    arm, press, thickness = 26.5, 1.01, 2.2
    strain = 1.5 * thickness * press / arm**2
    effort = 2 * modulus * 3.4 * thickness**3 * press / (4 * arm**3)
    total = effort + 5.0 * (1 + 0.3)  # thumb pressure and sliding friction, upper sum
    deflection = press * (1 + 1.5 * (30 - arm) / arm)
    # One tooth alone takes the load, even if the other is unloaded.
    # Limit nominal bearing stress to 5 MPa on the reduced flank.
    retention = (12.8 - 12.0 - 0.30) * (3.4 - 0.3) * 5
    buckling = np.pi**2 * 2360 * 3.1 * 1.6**3 / (12 * (2 * 32.7) ** 2)
    rep.expect(
        strain < allowable and total < 15 and deflection > 1.2 and retention >= 5 and 2 * buckling >= 5,
        "蓋のひずみ・押し込み・保持力",
    )
    rep.add(
        f"- 600回の片振りで許容 {100 * allowable:.3f}%、最大 {100 * strain:.3f}%。"
        f"両側のつまみ力合計 {effort:.2f} N、押す力と摩擦込み {total:.2f} N、山の退避 {deflection:.3f} mm。"
        f"片側の面圧から {retention:.2f} N、両腕の座屈から {2 * buckling:.2f} N。"
    )


def retention(rep, p, foot, lid, coupon):
    """Physical gauges plus conditional load limits for an unmeasured holder."""
    # Keep away from beginnings of radii, bevels and intentional run-outs.
    wall = []
    for v in s.RAILS:
        for sign in (-1, 1):
            for part in (foot, coupon):
                line = part.ray_cast([sign * 13.55, v + 1.4, 3.8], [sign * 23, v + 1.4, 3.8])
                # Measure the two shoulders and the trough. A 0.1 mm shift
                # along Y must lift the flat ear against gravity at either end.
                levels = []
                for station in (-0.1, 0, 1.4, 2.8, 2.9):
                    hits = part.ray_cast((sign * 12.5, v + station, -1), (sign * 12.5, v + station, 5))
                    levels.append(hits[-1].position[2] if hits else 0)
                rep.expect(
                    np.allclose(levels, [2.32, 2.3, 2.02, 2.3, 2.32], atol=0.002),
                    "レールの着座面と前後の傾斜",
                )
                wall.append(
                    abs(line[1].position[0] - line[0].position[0])
                    if len(line) > 1
                    else 23 - abs(line[0].position[0])
                    if line
                    else 0
                )
            z = lid.ray_cast((sign * 13.15, v + 1.4, -1), (sign * 13.15, v + 1.4, 5))
            wall.append(z[1].position[2] - z[0].position[2] if len(z) == 2 else 0)
    for x, y in ((0, 24.0), (0, -9.0), (10.5, 8.0)):
        z = lid.ray_cast((x, y, -1), (x, y, 5))
        wall.append(z[1].position[2] - z[0].position[2] if len(z) == 2 else 0)
    for y in s.STAKE_Y:
        for sign in (-1, 1):
            z = p.aa_floor + p.aa_height + s.DROP + 1
            hits = foot.ray_cast((sign * 8, y, z), (sign * 12, y, z))
            wall.append(abs(hits[1].position[0] - hits[0].position[0]) if len(hits) == 2 else 0)
    rep.expect(min(wall) >= 0.8, "レール、爪、蓋、かしめ部の肉厚")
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
    stress = 6 * 10 * 2.5 / (8 * 1.8**2)
    rep.expect(stress < 8 and (1.37 * 5 >= 1.8 * 3.5), "熱かしめ後の爪の強度と体積")
    rep.add(f"- 熱かしめ後に幅8 mm、厚さ1.8 mmが残れば、2本で20 Nを受けたとき {stress:.2f} MPa。")


def shielding(rep, p, side, h):
    """Keep the opening and assumed inner cavity clear of external conductors."""
    from . import assembly, battery

    x, y = p.aa_xy
    lay = assembly.layout(p, side)
    mouth = (s.pocket() + g.box(-7.5, 7.5, -27.2, 27.2, 0, 18.6)).translate((x, y, -s.DROP))
    tabs = h["battery"] - g.box(x - 8.501, x + 8.501, y - 28.501, y + 28.501, -7, 10)
    leads = [battery.lead(p, lay, 0, negative)[0] for negative in (True, False)]
    gaps = [mouth.min_gap(part, 20) for part in (tabs, *leads, h["weights"])]
    rep.expect(min(gaps) >= 0.8, "電池室の開口と導体のすき間")
    rep.add("- 開口と仮の電池箱内面から外付け端子、負極線、正極線、ウエイトまで順に "
            + " / ".join(f"{gap:.3f}" for gap in gaps) + " mm。")
    # Post-forming envelope of the captive heads. The holder is inserted
    # while the posts are still straight, before locating the silver case.
    top = p.aa_floor + p.aa_height
    heads = g.union_all(
        s.pair(g.box(6.75, 10.25, v - 4, v + 4, top, top + 1.8)) for v in s.STAKE_Y
    ).translate((x, y, 0))
    others = [h[k] for k in ("base", "switch_pins", "sockets", "main_pcb", "weights")]
    gap = min(heads.min_gap(m, 20) for m in others + leads)
    rep.expect(gap >= 0.70 and abs((heads ^ h["battery"]).volume()) < 0.0005, "かしめ後の押さえ")
    rep.add(f"- かしめ後の押さえから周囲の部品まで最小 {gap:.3f} mm。")


def inspect(rep, p, side, h, lid, coupon):
    rep.add(f"## {side} 底面スライド蓋")
    x, y = p.aa_xy
    foot = h["foot"].translate((-x, -y, s.DROP))
    rep.expect(abs(foot.bounding_box()[2]) < 0.001 and s.FACE + lid.bounding_box()[2] >= 0.2, "蓋の出っ張り")
    rep.expect((lid - door_paths(0)[0]).volume() < 0.0005, "蓋が検査包絡の外にある")
    for bias in (-0.15, 0.0, 0.15):
        stages = door_paths(bias)
        tools = [m.translate((0, 0, s.FACE)) for m in stages]
        cells = [(14.5, 50.5), (13.5, 49.2)]
        tools.extend(finger_cell(d, l, bias) for d, l in cells)
        hits = [max(abs((part ^ m).volume()) for part in (foot, coupon)) for m in tools]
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
    # Verify all four rail bearing surfaces and both stop faces on actual STL.
    for sign in (-1, 1):
        for v in s.RAILS:
            hits = foot.ray_cast((sign * 12.5, v + 1.4, -1), (sign * 12.5, v + 1.4, 5))
            rep.expect(len(hits) == 2 and abs(hits[-1].position[2] - 2.02) < 0.002, "レールの段差")
        rep.expect(
            (
                foot
                ^ lid.translate((0, 0.9, s.FACE))
                ^ g.box(*sorted([sign * 12, sign * 13]), 17.0, 18.0, 1.0, 4.0)
            ).volume()
            > 0.5,
            "抜け止めの掛かり",
        )
    for a, b in p.base_screws:
        from . import fasteners

        ring = fasteners.shaft(p.m2_head_d + 2 * 1.5, 0.001, s.DROP + 2.599)
        ring -= fasteners.shaft(p.m2_head_d + 0.002, 0, 20)
        rep.expect((ring.translate((a - x, b - y, 0)) - foot).volume() < 0.001, "ざぐり周囲1.50 mm")
    shielding(rep, p, side, h)
    retention(rep, p, foot, lid, coupon)
    mechanics(rep)


def roads(layers, name, p):
    """Measure both flanks, using bead extents for clearance and centres for counts."""
    from .toolpaths import _walls
    from .rear_roads import ink

    door = name == "slide_door"
    foot = name.endswith("_foot")
    origin = np.array(p.aa_xy) if foot else np.zeros(2)
    mirror = np.array([-1, 1]) if name == "right_foot" else np.ones(2)
    counts, steps = [], []
    for i in range(1, 19 if door else 25):
        z = round(i * p.layer, 3)
        lines = [(a * mirror - origin, b * mirror - origin, w, k) for a, b, w, k in layers[z]]
        drawing = ink(lines, np.zeros(2), (-19, -30, 19, 32))
        edge = []
        for v in (-20.6, 20.0, 15.5, 10.5) if door else (-20.6, 20.0, 15.5):
            if door and z > 3.4 and v in (15.5, 10.5):
                continue
            for side in (-1, 1):
                a, b = (9.5, 13.6) if door else (11.0, 16.0)
                n = _walls(lines, (side * a, v), (side * b, v), 0.06)
                if n < 2:
                    raise ValueError(f"{name} レール・抜け止め Z{z} Y{v} 外周 {n} 本")
                counts.append(n)
                if v in (-20.6, 20.0):
                    region = drawing ^ g.rect(side * 12, v, 7.0, 0.04)
                    if region.is_empty():
                        raise ValueError(f"{name} レール欠損 Z{z}")
                    lo, _, hi, _ = region.bounds()
                    edge.append((hi if side > 0 else -lo) if door else (lo if side > 0 else -hi))
        steps.append(round(max(edge) if door else min(edge), 3))
    if not (steps[0] <= 11.5 if door else steps[0] >= 12.2):
        raise ValueError(f"{name} 初層の面取り不足")
    return {"slide_min_walls": min(counts), "slide_wall_samples": len(counts), "slide_rail_mm": steps}
