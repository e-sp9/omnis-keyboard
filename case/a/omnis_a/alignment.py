"""Measurements on the delivered meshes and main board footprints."""

from itertools import combinations
import math

import numpy as np
from manifold3d import CrossSection
from trimesh.triangles import closest_point

from . import fixtures as f, geom, shell


def signed_area(loop):
    return np.sum(loop[:, 0] * np.roll(loop[:, 1], -1) - loop[:, 1] * np.roll(loop[:, 0], -1)) / 2


def edges(point, loop):
    delta = np.roll(loop, -1, axis=0) - loop
    t = np.clip(np.sum((point - loop) * delta, axis=1) / np.maximum(1e-20, np.sum(delta**2, axis=1)), 0, 1)
    return np.linalg.norm(loop + t[:, None] * delta - point, axis=1)


def rev_c_clearance(rep, p, lay, printed):
    """Both boards in key coordinates, plate-facing surface at z=0, components at +z."""
    left = lay.side == "left"
    side = "左" if left else "右"
    # Only the outside contour matters for overhang. The collars enter drilled holes.
    outline = CrossSection([q for q in printed.slice(p.pcb_t / 2).to_polygons() if signed_area(q) > 0])
    socket, pads = f.rev_c_socket(p, left)
    footprints = {}
    for key in lay.keys:
        body = f.on_board_key(p, key, socket, left)
        lands = f.on_board_key(p, key, pads, left)
        footprints[key.name] = body, lands, body.project() + lands.project()

    max_overlap = 0.0
    body_gap = pad_gap = mixed_gap = 20.0
    for a, b in combinations(footprints, 2):
        body_a, pads_a, area_a = footprints[a]
        body_b, pads_b, area_b = footprints[b]
        overlap = (area_a ^ area_b).area()
        max_overlap = max(max_overlap, overlap)
        rep.expect(overlap < 1e-6, f"{side} Rev C {a}/{b} のソケット・ランドが {overlap:.6f} mm² 重なる")
        body_gap = min(body_gap, body_a.min_gap(body_b, body_gap))
        pad_gap = min(pad_gap, pads_a.min_gap(pads_b, pad_gap))
        mixed_gap = min(mixed_gap, body_a.min_gap(pads_b, mixed_gap), body_b.min_gap(pads_a, mixed_gap))

    outside = (geom.union_all(area for _, _, area in footprints.values()) - outline).area()
    board = printed.mirror((0, 0, 1)).translate((0, 0, f.main_datum(p)))
    occupied = geom.union_all(body + lands for body, lands, _ in footprints.values())
    clash = abs((occupied ^ board).volume())
    count = len(footprints)
    rep.add(f"- {side} Kailh CPG135001S30 Rev C、{count}キー全{math.comb(count, 2)}組。"
            f"最小すき間は本体・端子間 {body_gap:.3f} mm、ランド間 {pad_gap:.3f} mm、"
            f"本体・端子と隣のランドの間 {mixed_gap:.3f} mm。投影の重なりは最大 {max_overlap:.6f} mm²、"
            f"基板外へのはみ出しは合計 {outside:.6f} mm²、仮基板との干渉は {clash:.6f} mm³。")
    rep.expect(min(body_gap, pad_gap, mixed_gap) > 0, f"{side} Rev C 隣接キーのソケット・ランドが接触")
    rep.expect(outside < 1e-6, f"{side} Rev C ソケット・ランドが基板外に {outside:.6f} mm² はみ出す")
    rep.expect(clash < 0.0005, f"{side} Rev C ソケット・ランドと仮基板が {clash:.6f} mm³ 干渉")


def boards(rep, p, lay, h, printed):
    rot, origin = shell.frame(p, lay)
    polys = printed.slice(p.pcb_t / 2).to_polygons()
    outer = [a for a in polys if signed_area(a) > 0]
    holes = [a for a in polys if signed_area(a) < 0]
    count = 4 * len(lay.keys)
    rep.expect(len(outer) == 1 and len(holes) == count, f"基板外形1周と独立した{count}穴")
    outline = CrossSection(outer)
    # KiCad SW_Kailh_Choc_V2_1.00u, key-side physical copper coordinates.
    # The printed mock is viewed from its underside. Undo that reflection once.
    footprint = ((0, 0, p.pcb_post_d), (0, 5.9, p.pcb_pin_d), (5, 3.8, p.pcb_pin_d), (-5, -5.15, p.pcb_leg_d))
    turned = set(p.pcb_flip_keys)
    used = set()
    webs = []
    errors = []
    centres = np.array([(a.min(axis=0) + a.max(axis=0)) / 2 for a in holes])
    for key in lay.keys:
        rot2 = geom.rot_z(key.rot + (180 if key.name in turned else 0))[:2, :2]
        for x, y, diameter in footprint:
            centre = np.array([key.u, key.v]) + rot2 @ [-x, y]
            idx = np.argmin(np.linalg.norm(centres - centre, axis=1))
            used.add(idx)
            loop = holes[idx]
            # STL sectioning subdivides polygon edges. Compare the farthest
            # vertex and nearest edge with the exact inscribed polygon bounds.
            outer_r = max(np.linalg.norm(loop - centre, axis=1))
            inner_r = min(edges(centre, loop))
            n = 40 if diameter == p.pcb_post_d else 24
            errors.append(
                max(abs(outer_r - diameter / 2), abs(inner_r - diameter / 2 * math.cos(math.pi / n)))
            )
            webs.append(min(edges(centre, outer[0])) - diameter / 2)
    rep.expect(len(used) == count and max(errors) < 0.008, f"{len(lay.keys)}キー{count}穴の向き、独立性、直径")
    rep.expect(min(webs) >= 0.85, "脚穴から外形まで0.85 mm以上")
    sockets = geom.move(h["sockets"], rot.T, -rot.T @ origin).project()
    area = (sockets - outline).area()
    lo, hi = 0.0, 2.0
    for _ in range(20):
        mid = (lo + hi) / 2
        if (geom.grow(sockets, mid, True) - outline).area() > 1e-6:
            hi = mid
        else:
            lo = mid
    rep.add(
        f"- KiCad基準で{count}穴を照合。円の半径誤差 {max(errors):.4f} mm、穴から外縁まで最小 {min(webs):.3f} mm。ソケットのはみ出し {area:.5f} mm²、外形全体の最小縁余白 {lo:.3f} mm。"
    )
    rep.expect(area < 0.00001, f"全{len(lay.keys)}ソケットのはんだ耳と筐体が基板内")
    rev_c_clearance(rep, p, lay, printed)
    delta = rot[:, 2] * (-2.2 - f.main_datum(p))
    shifted = {k: h[k].translate(tuple(delta)) for k in ("main_pcb", "sockets")}
    worst = abs((shifted["main_pcb"] ^ shifted["sockets"]).volume())
    for body in shifted.values():
        for name in (
            "base",
            "foot",
            "ball",
            "ball_cup",
            "weights",
            "battery",
            "ball_pcb",
            "sensor_chip",
            "switch_lower",
            "switch_pins",
            "switch_leg",
        ):
            worst = max(worst, abs((body ^ h[name]).volume()))
    rep.add(
        f"- 仮想ざぐり1.15 mm、基板上面 w=−2.20 mm、端子突出1.40 mm。ソケットを含む全相手との最大干渉 {worst:.5f} mm³。"
    )
    rep.expect(worst < 0.0005, f"基板を標準高さに上げたときの干渉 {worst:.4f} mm³")


def sphere_distance(solid, centre, radius):
    raw = solid.to_mesh()
    tri = np.asarray(raw.vert_properties, dtype=float)[np.asarray(raw.tri_verts), :3]
    # Retain every triangle which could be reached within 4 mm of the sphere.
    delta = np.maximum(0, np.maximum(tri.min(axis=1) - centre, centre - tri.max(axis=1)))
    tri = tri[np.linalg.norm(delta, axis=1) < radius + 4]

    def gap(c):
        points = np.broadcast_to(c, (len(tri), 3))
        return np.linalg.norm(closest_point(tri, points) - c, axis=1).min() - radius

    return gap


def seat_offsets(p, h):
    # Each straight hole edge and a nearby foot vertex give a necessary half
    # plane for a collision-free translation. Their bounded intersection
    # encloses every seated offset, even between sampled movement directions.
    from scipy.spatial import HalfspaceIntersection

    planes = []
    for z in p.foot_h + np.r_[0.004, np.arange(0.03, 2.02, 0.06)]:
        fixed = np.concatenate(
            [
                np.concatenate(
                    [
                        np.linspace(a, b, max(2, math.ceil(np.linalg.norm(b - a) / 0.24)))
                        for a, b in zip(poly, np.roll(poly, -1, axis=0))
                    ]
                )
                for poly in h["foot"].slice(z).to_polygons()
            ]
        )
        for contour in h["base"].slice(z).to_polygons():
            for a, b in zip(contour, np.roll(contour, -1, axis=0)):
                length = np.linalg.norm(b - a)
                if length < 2:
                    continue
                t = (b - a) / length
                n = np.array([-t[1], t[0]])  # material lies to the left of every oriented boundary
                pos = (fixed - a) @ t
                free = (fixed - a) @ (-n)
                near = free[(pos > 0.55) & (pos < length - 0.55) & (free > 0) & (free < 0.6)]
                if len(near):
                    planes.append([-n[0], -n[1], -min(near)])
    for n in ([1, 0], [-1, 0], [0, 1], [0, -1]):
        planes.append([*n, -0.48])
    return HalfspaceIntersection(np.array(planes), np.zeros(2)).intersections


def retention(rep, p, lay, h, upper, lower):
    r, o = shell.ball_cup_frame(p, lay)
    centre = shell.ball_centre(p)
    rad = p.ball_d / 2
    gap = sphere_distance(h["foot"], centre, rad)
    nominal = gap(centre)
    offsets = seat_offsets(p, h)
    # Both rib centres lie outside this small convex polygon.
    from scipy.spatial import ConvexHull

    contour = offsets[ConvexHull(offsets).vertices]
    opt, org = f.optical_frame(p)
    rib_centres = np.array([org[:2] + opt[:2, :2] @ q for q in f.stop_centres(p)])
    # Closest point of the *filled* convex translation polygon to either round rib.
    residual = min(edges(q - centre[:2], contour).min() for q in rib_centres) - rad - p.rib_radius
    rep.add(
        f"- 真球とSTL三角形の距離 {nominal:.4f} mm。嵌合面から求めた平面遊びの包絡 {np.linalg.norm(contour, axis=1).max():.3f} mm、丸リブ側の最悪残り {residual:.4f} mm。"
    )
    rep.expect(0.25 <= nominal <= 0.30 and residual >= 0.10, "横ガタ最悪側でも球から丸リブまで0.10 mm以上")
    rows = []
    for angle, azimuths in ((0, [0]), (15, range(0, 360, 30)), (30, range(0, 360, 15)), (32, [90])):
        dist = []
        for az in np.radians(azimuths):
            a = math.radians(angle)
            d = r @ np.array([math.sin(a) * math.cos(az), math.sin(a) * math.sin(az), math.cos(a)])
            lo, hi = 0.0, 1.0
            for _ in range(15):
                mid = (lo + hi) / 2
                if gap(centre + mid * d) < 0:
                    hi = mid
                else:
                    lo = mid
            dist.append(hi)
        rows.append([angle, len(dist), f"{min(dist):.4f}", f"{max(dist):.4f}"])
        rep.expect(max(dist) < 0.45, "背面受けへの初接触 " + str(angle))
    rep.table(["押す角度 °", "方位数", "最小移動 mm", "最大移動 mm"], rows)
    # At 12 mm before seating the user can still square the shell before
    # engaging the guides. Apply both alignment errors to the populated shell.
    pivot = np.array([p.ball_x, p.ball_y, p.foot_h])
    worst = 0
    for a in np.arange(0, 360, 45):
        direction = geom.rot_z(a)[:, 0]
        for sign in (-1, 1):
            rotate = geom.rot_z(a) @ geom.rot_x(sign) @ geom.rot_z(-a)
            moved = geom.move(upper, rotate, pivot - rotate @ pivot + 0.3 * direction)
            for z in (12, 18, 26, 40, 60):
                worst = max(worst, abs((moved.translate((0, 0, z)) ^ lower).volume()))
    rep.add(
        f"- 着座12 mm手前まで、横0.30 mmずれ、傾き±1°、8方位の導入前確認。最大干渉 {worst:.4f} mm³。最終12 mmは水平に戻して縁に合わせる。"
    )
    rep.expect(worst < 0.0005, "導入前の傾き・横ずれ")
    pin_retention(rep, p, lay, h)
    local = geom.move(h["foot"], opt.T, -opt.T @ org)
    widths = []
    for z in np.round(np.arange(p.ball_z - 3, p.ball_z + 3.01, 0.2), 2):
        for cx, cy in f.stop_centres(p):
            n = geom.unit([cx, cy])
            t = np.array([-n[1], n[0]])
            q = np.array([cx, cy]) - (p.rib_radius - 0.5) * n
            start = np.r_[q - 3 * t, z]
            end = np.r_[q + 3 * t, z]
            hits = local.ray_cast(start, end)
            widths.append(
                np.linalg.norm(np.array(hits[-1].position) - hits[0].position) if len(hits) == 2 else 0.0
            )
    rep.add(
        f"- リブ先端から0.50 mm内側の左右の弦幅 {min(widths):.3f}〜{max(widths):.3f} mm（球中心±3 mm、0.20 mm刻み）。"
    )
    rep.expect(min(widths) >= 0.84 and max(widths) - min(widths) < 0.06, "両側に対称な受け幅")


def pin_retention(rep, p, lay, h):
    from .fixture_checks import first_hit

    opt, org = f.optical_frame(p)
    sites = [("光学", opt, org + opt @ f.sensor_pin_origin(p), h["card_pin"], h["foot"] + h["ball_pcb"])]
    for x, y, a in f.pin_sites(p, lay):
        pin = min(h["case_pins"].decompose(), key=lambda m: abs(m.bounding_box()[1] - y))
        sites.append(
            (
                "後" if a == 0 else "前",
                geom.rot_z(a),
                np.array([x, y, p.foot_h + 2]),
                pin,
                h["foot"] + h["base"],
            )
        )
    card_lift = first_hit(h["ball_pcb"], h["card_pin"], lambda m, t: m.translate((0, 0, t)), 2.0)
    rep.add(f"- 基板の上方向の遊び {card_lift:.3f} mmで光学ピンに当たる。")
    rep.expect(card_lift < 0.45, "光学ピンで基板の抜けを止める")
    pin_forces(rep, p, sites)


def pin_forces(rep, p, sites):
    from .fixture_checks import first_hit
    rows = []
    peak_insertion = 0.0
    length = p.pin_bump_station - 0.40
    # Bound spring stiffness from below at the longest possible free length.
    k = p.compression_modulus * p.pin_arm_height * p.pin_flex_t**3 / (4 * p.pin_bump_station**3)
    spring = p.compression_modulus * p.pin_arm_height * p.pin_flex_t**3 / (4 * length**3)
    slope = p.pin_detent / p.pin_exit_run
    mu_limit = 1 / slope
    rep.add(
        f"- 抜く側の斜面は軸から{math.degrees(math.atan(slope)):.2f}°。自己ロックの境界は μ={mu_limit:.3f}。"
    )
    rep.expect(mu_limit >= 0.53 and 0.4 * slope < 1, "μ=0.4で抜く側の斜面が自己ロックしない")
    if mu_limit <= 0.4:
        return  # Beyond the friction limit, axial pulling cannot release the wedge.
    for name, rot, origin, installed, fixed in sites:
        local = lambda m: geom.move(m, rot.T, -rot.T @ origin)
        pin = local(installed)
        block = local(fixed) ^ geom.box(-5, 5, -11, 3, -1, 6)
        # Remove just the two STL teeth for the lateral travel measurement.
        wings = geom.box(2.5, 4, -10, -6, -1, 3)
        released = pin - wings - wings.mirror((1, 0, 0))
        moves = [
            sgn * first_hit(released, block, lambda m, t: m.translate((sgn * t, 0, 0)), 0.55)
            for sgn in (-1, 1)
        ]
        # The tooth plateau has constant width through the middle of both arms.
        # Slice actual meshes; at this height the straight bore gives the least
        # compression, hence a lower bound for the frictionless release force.
        jaws = block.slice(p.pin_arm_height / 2)
        sweep_jaws = (block ^ geom.box(-5, 5, -11, 3, 0.01, p.pin_arm_height - 0.01)).project()
        teeth = [
            pin.slice(p.pin_arm_height / 2) ^ geom.rect(sgn * 2.55, -p.pin_bump_station, 1.4, 2.4)
            for sgn in (-1, 1)
        ]
        # Check that both delivered tooth flanks actually have the modelled angle.
        for sign, tooth in zip((-1, 1), teeth):
            loop = tooth.to_polygons()[0]
            edges = np.roll(loop, -1, axis=0) - loop
            mid = loop + edges / 2
            flank = (sign * mid[:, 0] > 2.50) & (mid[:, 1] > -p.pin_bump_station)
            flank &= (abs(edges[:, 1]) > 0.001) & (sign * edges[:, 0] * edges[:, 1] < 0)
            measured = -sign * edges[flank, 0] / edges[flank, 1]
            rep.expect(
                measured.size > 0 and np.allclose(measured, slope, atol=0.002),
                f"{name}ピンのSTL実断面の抜去斜面（{'右' if sign > 0 else '左'}）",
            )
        travel = np.linspace(0, 3, 3001)
        for bias in np.unique(np.r_[np.linspace(moves[0], 0, 5), np.linspace(0, moves[1], 5)]):
            history = []
            for t in travel:
                bend = []
                for sgn, tooth in zip((-1, 1), teeth):
                    moved = tooth.translate((bias, t))
                    lo, hi = 0.0, 0.60
                    if (moved ^ jaws).area() < 1e-7:
                        hi = 0.0
                    else:
                        for _ in range(17):
                            mid = (lo + hi) / 2
                            if (moved.translate((-sgn * mid, 0)) ^ jaws).area() > 1e-7:
                                lo = mid
                            else:
                                hi = mid
                    bend.append(hi)
                history.append(bend)
            bend = np.array(history)
            # Use simultaneous contact on the two real recesses. A tooth already
            # riding the bore contributes sliding friction, not wedge leverage.
            minimum = np.maximum(bend - 0.15, 0)
            engagement = max(np.sum(minimum, axis=1))
            # Lower-bound rise and spring load on each sampled interval, allowing
            # for the binary-search resolution. Use only intervals on which
            # neither tooth is unloading and helping the pin to withdraw.
            change = np.diff(minimum, axis=0)
            step = np.diff(travel)[:, None]
            m = np.clip((change - 0.60 / 2**17) / step, 0, slope)
            lateral = k * np.maximum(minimum[:-1] - 0.60 / 2**17, 0)
            loading = np.all(change >= -0.60 / 2**17, axis=1)
            dry = np.sum(lateral * m, axis=1)[loading].max()
            pull_low = np.sum(lateral * (m + 0.20) / (1 - 0.20 * m), axis=1)[loading].max()
            # Upper-bound strain over the complete withdrawal, including the
            # lowered gable near the TOP of the case teeth. Project the bore
            # through the arm height and sweep each actual tooth independently.
            peak_bend = sum_bend = 0.0
            for sgn, tooth in zip((-1, 1), teeth):
                sweep = CrossSection.batch_hull([tooth, tooth.translate((0, 11))]).translate((bias, 0))
                lo, hi = 0.0, 0.60
                for _ in range(14):
                    mid = (lo + hi) / 2
                    if (sweep.translate((-sgn * mid, 0)) ^ sweep_jaws).area() > 1e-7:
                        lo = mid
                    else:
                        hi = mid
                peak_bend = max(peak_bend, hi)
                sum_bend += hi
            peak_insertion = max(peak_insertion, spring * sum_bend * (p.pin_detent + 0.10) / 0.95)
            strain = 1.5 * p.pin_flex_t * peak_bend / length**2
            # Full-height mesh sweep and the shorter arm bound each nominal peak.
            pull_high = spring * sum_bend * (slope + 0.40) / (1 - 0.40 * slope)
            rows.append(
                [
                    name,
                    f"{bias:+.3f}",
                    f"{engagement:.3f}",
                    f"{dry:.2f}",
                    f"{pull_low:.2f}",
                    f"{pull_high:.2f}",
                    f"{strain * 100:.3f}",
                ]
            )
            rep.expect(
                engagement > 0 and pull_low >= 1 and pull_high <= 10 and strain <= 0.0100,
                f"{name}ピン 横寄せ{bias:+.3f} mm、抜去{pull_low:.3f}〜{pull_high:.3f} N、ひずみ{100 * strain:.3f}%",
            )
    rep.add(f"- 挿入側斜面の公称勾配から求めた押し込み力は、摩擦を除いて {peak_insertion:.2f} N以下。")
    rep.add("摩擦なしとμ=0.2は両突起が各0.15 mm低いときの抜去力の下限。μ=0.4とひずみは公称突起での上限。")
    rep.table(
        [
            "ピン",
            "横寄せ mm",
            "合計掛かり mm",
            "抜去力 N（μ=0）",
            "抜去力 N（μ=0.2）",
            "抜去力 N（μ=0.4）",
            "最大ひずみ %",
        ],
        rows,
    )


def guide_strength(rep, p, lay, h):
    # Inspect the actual post on the underside of the board in print coordinates.
    rot, org = shell.frame(p, lay)
    board = geom.move(h["main_pcb"], rot.T, -rot.T @ org)
    z0, z1 = p.wire_fold_w - 1, f.main_datum(p) - p.pcb_t
    x, y = p.left_wire_guide_xy if lay.side == "left" else p.wire_guide_xy
    window = geom.rect(x, y, 2 * p.wire_guide_root + 0.2, 2 * p.wire_guide_root + 0.2)
    stress = 0.0
    for z in np.linspace(z0 + 0.01, z1 - 0.01, 100):
        section = (board.slice(z) ^ window).to_polygons()
        radius = min(edges(np.array([x, y]), section[0]))
        # Conservative inscribed circular shell, two outer perimeters only.
        section_modulus = np.pi * (radius**4 - max(radius - 0.80, 0) ** 4) / (4 * radius)
        stress = max(stress, 4 * (z - z0) / section_modulus)
    rep.add(
        f"- 配線ガイド 根元Ø{2 * p.wire_guide_root:.2f} mm、先端Ø{2 * p.wire_guide_tip:.2f} mm、"
        f"長さ{z1 - z0:.2f} mm。先端横荷重4 Nで最大曲げ応力 {stress:.2f} MPa。"
    )
    rep.expect(stress <= 10, "配線ガイドは先端4 Nで10 MPa以内")


def accessories(rep, p, lay, h):
    deck, origin = shell.frame(p, lay)
    opt, _ = f.optical_frame(p)
    pin_gap = h["card_pin"].min_gap(h["ball"], 20)
    rep.expect(pin_gap >= 1.5, "組んだ光学ピンと球の距離")
    rep.add(f"- 光学ピンと球の最短距離 {pin_gap:.3f} mm。基板の背面から抜く。")
    bbox = h["base"].bounding_box()
    pb = h["case_pins"].bounding_box()
    for site in f.pin_sites(p, lay):
        low, high = f.pin_projection(p, site, h["base"])
        rep.add(
            f"- {'後ろ' if site[2] == 0 else '前'}ピンの頭は左右の局所壁面から {low:.2f}〜{high:.2f} mm。"
        )

    rep.add(
        f"- 本体奥行き {bbox[4] - bbox[1]:.2f} mm、前ピン突出 {max(0, bbox[1] - pb[1]):.2f} mm、後ろピン突出 {max(0, pb[4] - bbox[4]):.2f} mm、ピン込み {max(bbox[4], pb[4]) - min(bbox[1], pb[1]):.2f} mm。"
    )
    path = f.wire_path(p, lay)
    ds = np.diff(path, axis=0)
    lengths = np.linalg.norm(ds, axis=1)
    radius = (
        lengths[1:]
        * lengths[:-1]
        * np.linalg.norm(ds[1:] + ds[:-1], axis=1)
        / (2 * np.maximum(1e-14, np.linalg.norm(np.cross(ds[1:], ds[:-1]), axis=1)))
    )
    service = np.linalg.norm(path[-1] + deck[:, 2] * 25 - path[0])
    rep.add(
        f"- 線束Ø{p.wire_d:g} mm、収納長 {sum(lengths):.2f} mm、最小曲げ半径 {min(radius):.2f} mm。基板を25 mm持ち上げたときの端点間 {service:.2f} mm。"
    )
    rep.expect(
        sum(lengths) >= 60 and min(radius) >= 5 and sum(lengths) > service + 15,
        "配線長、曲げ半径、手で外すための余長",
    )
    fixed = geom.union_all(
        [h[k] for k in ("base", "foot", "weights", "ball", "ball_cup", "battery", "sensor_chip", "ball_pcb")]
    )
    for lift, *_ in p.wire_service:
        service_path = f.wire_path(p, lay, lift)
        tube = f.wire_envelope(p, lay, service_path)
        dd = np.diff(service_path, axis=0)
        length = np.linalg.norm(dd, axis=1)
        radii = (
            length[1:]
            * length[:-1]
            * np.linalg.norm(dd[1:] + dd[:-1], axis=1)
            / (2 * np.maximum(1e-14, np.linalg.norm(np.cross(dd[1:], dd[:-1]), axis=1)))
        )
        raised = (h["main_pcb"] + h["sockets"]).translate(tuple(lift * deck[:, 2]))
        overlap = abs((tube ^ (fixed + raised)).volume())
        rep.add(
            f"- 基板持ち上げ {lift} mm、線束 {sum(length):.2f} mm、最小曲げ半径 {min(radii):.2f} mm、干渉 {overlap:.5f} mm³。"
        )
        rep.expect(
            abs(sum(length) - sum(lengths)) < 0.04 and min(radii) >= 5 and overlap < 0.0005,
            "配線を手で支えた姿勢 " + str(lift),
        )
    guide_strength(rep, p, lay, h)
    z = p.foot_h - p.weight_bay_d
    released = h["card_pin"].translate(tuple(opt[:, 1] * p.card_withdraw))
    pin_sweep = geom.Manifold.batch_hull([h["card_pin"], released])
    pin_sweep += geom.Manifold.batch_hull([released, released.translate(tuple(opt[:, 0] * p.card_side_step))])
    obstacles = {
        k: h[k]
        for k in (
            "base",
            "ball",
            "main_pcb",
            "ball_pcb",
            "sockets",
            "ball_cup",
            "battery",
            "wire",
            "switch_lower",
            "switch_pins",
            "switch_leg",
        )
    }
    obstacles["optical_pin_path"] = pin_sweep
    for cell, bay in zip(p.weight_cells, shell.weight_bays(p, lay)):
        x, y, turn, n = cell
        w, d = (p.weight_pitch, p.weight_w) if turn else (p.weight_w, p.weight_pitch)
        weight = f.patch(x, y, w, d, z, z + n * p.weight_t)
        ball = weight.min_gap(h["ball"], 80)
        board = weight.min_gap(h["main_pcb"] + h["sockets"], 80)
        high = weight.translate((0, 0, max(2, n * 0.25)))
        extra = max(
            abs((high ^ h[k]).volume())
            for k in ("main_pcb", "sockets", "ball", "base", "ball_cup", "ball_pcb")
        )
        inner = geom.rect(x, y, bay[1] - bay[0], bay[3] - bay[2])
        ring = geom.grow(inner, 0.85) - geom.grow(inner, 0.04)
        missing = max(
            (ring - h["foot"].slice(z + n * p.weight_t * frac)).area() for frac in (0.1, 0.3, 0.5, 0.605)
        )
        rep.add(
            f"- ウエイト({x},{y}) {n}段、壁高 {n * p.weight_t * p.weight_wall_fraction:.2f} mm。球まで {ball:.2f} mm、基板／ソケットまで {board:.2f} mm、厚さ公差積み上げ {max(2, n * 0.25):.2f} mmで干渉 {extra:.3f} mm³、囲いの欠損面積 {missing:.3f} mm²。"
        )
        rep.expect(
            ball >= 1.5 and board >= 2 and extra < 0.0005 and missing < 0.02,
            "ウエイトの囲いと余裕 " + str(cell),
        )
        # Try adding a whole piece, including lateral play and the accumulated thickness tolerance.
        count = n + 1
        column = geom.prism(inner, z + 0.002, z + count * p.weight_t + max(2, count * 0.25))
        taller = geom.prism(
            geom.grow(inner, p.weight_wall) - inner, z + 0.02, z + count * p.weight_t * p.weight_wall_fraction
        )
        reasons = [k for k, part in obstacles.items() if abs(((column + taller) ^ part).volume()) > 0.0005]
        extra_piece = f.patch(x, y, w, d, z, z + count * p.weight_t)
        if extra_piece.min_gap(h["sockets"], 5) < 2:
            reasons.append("socket clearance")
        if extra_piece.min_gap(h["ball"], 5) < 1.5:
            reasons.append("ball clearance")
        rep.add(f"  さらに1枚積むと上限に達する相手　{', '.join(reasons)}")
        rep.expect(bool(reasons), "採用セルの上限実測 " + str(cell))
    x, y = p.aa_xy
    diameter, length = p.aa_size
    for sign, free in zip((-1, 1), p.aa_contacts):
        metal = (
            geom.Manifold.cylinder(free, 3.0, 3.0, 48)
            .rotate((-90 * sign, 0, 0))
            .translate((x, y + sign * length / 2, p.aa_floor + diameter / 2))
        )
        worst = max(
            abs((metal ^ h[k]).volume())
            for k in ("foot", "base", "sockets", "weights", "ball_pcb", "main_pcb")
        )
        rep.expect(worst < 0.0005, f"単三の電極用空間 {sign} {worst:.3f} mm³")
    rep.add(
        f"- 単三両端のØ6 mm接点域 {p.aa_contacts[0]:g} + {p.aa_contacts[1]:g} = {sum(p.aa_contacts):g} mm。"
    )
