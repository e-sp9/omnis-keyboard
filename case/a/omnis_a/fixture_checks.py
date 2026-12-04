"""Measured fit, installation and rearward stops for the right-hand mock assembly."""

from itertools import combinations
import math

import numpy as np
from manifold3d import Manifold

from . import analysis, assembly, fixtures as f, geom, parts, shell


def stack_solid(p):
    pieces = []
    for col in analysis.weight_stack(p, "right"):
        for i, n in enumerate(col.layers):
            z = p.foot_h - p.weight_bay_d + i * p.weight_t
            pieces.append(analysis.weight_box(p, col.bay, n, z, z + p.weight_t))
    return geom.union_all(pieces)


def pose_parts(p, stl, files, read):
    lay = assembly.layout(p, "right")
    h = assembly.half(p, "right", knurl=False)
    solid = lambda name: read(stl / files[name])[1]
    r, o = shell.ball_cup_frame(p, lay)
    h.update(
        plate=shell.to_world(p, lay, solid("right_plate").mirror((1, 0, 0)).translate((0, 0, -p.plate_t))),
        base=solid("right_base").mirror((1, 0, 0)).translate((0, 0, p.foot_h)),
        foot=solid("right_foot").mirror((1, 0, 0)),
        ball_cup=geom.move(solid("right_ball_cup"), r, o),
        main_pcb=f.main_world(p, lay, solid("right_main_pcb_mock")),
        ball_pcb=f.sensor_world(p, solid("right_ball_pcb_mock")),
        sensor_chip=f.package_world(p, solid("right_sensor_mock")),
    )
    x, y = p.aa_xy
    d, length = p.aa_size
    h["battery"] = (
        solid("right_aa_mock").rotate((90, 0, 0)).translate((x, y + length / 2, p.aa_floor + d / 2))
    )
    pin = solid("right_lock_pin")
    pins = [pin.rotate((0, 0, a)).translate((x, y, p.foot_h + 2)) for x, y, a in f.pin_sites(p, lay)]
    # Same printed pin also traps the sensor board in its guide.
    h["card_pin"] = f.optical_world(p, f.sensor_pin_pose(p, pin))
    h["case_pins"] = geom.union_all(pins)
    del h["lock_pins"]
    # A real switch has one orientation. The legacy shell test separately checks
    # the union of all four possible pin orientations against the bare shell.
    legs = parts.legs(p, 0, True)
    for i, name in enumerate(("switch_pins", "switch_leg")):
        h[name] = shell.to_world(
            p, lay, geom.union_all([parts.place_on_key(p, k, legs[i]) for k in lay.keys])
        )
    h["weights"] = stack_solid(p)
    h["wire"] = f.wire_envelope(p, lay)
    return h


def first_hit(moving, obstacle, motion, limit=2):
    if (motion(moving, limit) ^ obstacle).volume() < 1e-7:
        return limit
    lo, hi = 0.0, limit
    for _ in range(24):
        mid = (lo + hi) / 2
        if (motion(moving, mid) ^ obstacle).volume() > 1e-7:
            hi = mid
        else:
            lo = mid
    return hi


def section_stiffness(post, height, direction, force, modulus, root):
    """Unit-load integral for a vertical cantilever, retaining only the two outer roads.

    Compute both bending axes (including product of inertia) from the polygons at
    each height. Compression/tension is linear elastic; foundation is held fixed.
    """
    direction = geom.unit(np.array(direction[:2]))
    delta = peak = 0.0
    levels = np.linspace(root, height, 85)
    for za, zb in zip(levels, levels[1:]):
        z = (za + zb) / 2
        cs = post.slice(z)
        wall = cs - geom.grow(cs, -0.8)
        area = 0.0
        moment = np.zeros(2)
        second = np.zeros((2, 2))
        pts = []
        for poly in wall.to_polygons():
            a = np.asarray(poly)
            b = np.roll(a, -1, axis=0)
            cross = a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]
            area += sum(cross) / 2
            moment += np.sum((a + b) * cross[:, None], axis=0) / 6
            second += (
                np.einsum("i,ij,ik->jk", cross, a, a) / 12 + np.einsum("i,ij,ik->jk", cross, b, b) / 12
            )
            mixed = np.einsum("i,ij,ik->jk", cross, a, b) / 24
            second += mixed + mixed.T
            pts.extend(a)
        centroid = moment / area
        tensor = second - area * np.outer(centroid, centroid)
        curvature = np.linalg.solve(tensor, direction) * (height - z) * force / modulus
        delta += float(curvature @ direction) * (height - z) * (zb - za)
        peak = max(peak, float(np.abs((np.array(pts) - centroid) @ curvature).max()))
    return delta, peak


def inspect(rep, p, stl, files, read, alternate=None):
    h = pose_parts(p, stl, files, read)
    lay = assembly.layout(p, "right")
    r, o = shell.ball_cup_frame(p, lay)
    normal = r[:, 2]
    new = (
        "main_pcb",
        "ball_pcb",
        "sensor_chip",
        "battery",
        "case_pins",
        "card_pin",
        "weights",
        "wire",
        "sockets",
    )
    fixed = ("base", "foot", "plate", "switch_lower", "switch_pins", "switch_leg", "ball_cup", "ball")
    rows = []
    for a, b in combinations((*new, *fixed), 2):
        if a not in new and (a, b) not in (("base", "foot"), ("ball_cup", "ball")):
            continue
        v = abs((h[a] ^ h[b]).volume())
        rep.expect(v < 0.0005, f"{a} × {b} = {v:.5f} mm³")
        if a in ("main_pcb", "ball_pcb", "wire") and b in fixed + ("sockets", "weights"):
            rows.append([a, b, f"{v:.3f}", f"{h[a].min_gap(h[b], 150):.3f}"])
    for a, b in (("wire", "weights"), ("wire", "battery"), ("wire", "sensor_chip")):
        rows.append([a, b, "0.000", f"{h[a].min_gap(h[b], 150):.3f}"])
    # Check every real, rotated pin position in the delivered mesh.
    deck, deck_origin = shell.frame(p, lay)
    for key in lay.keys:
        for x, y in [(0, 0), *parts.TERMINALS, parts.LEG]:
            uv = geom.rot_z(key.rot) @ np.array([-x, y, 0.0])
            q = deck_origin + deck @ np.array([key.u + uv[0], key.v + uv[1], f.main_datum(p) + 0.1])
            hits = h["main_pcb"].ray_cast(tuple(q), tuple(q - deck[:, 2] * (p.pcb_t + 0.2)))
            rep.expect(not hits, f"{key.name} の脚穴 {x}, {y} が基板を貫通")
    rep.add("## 仮基板と背面受け")
    rep.table(["部品", "相手", "重なり mm³", "最短距離 mm"], rows)
    # Check assembly order: lower case onto populated foot, pin, then insert
    # board and switch plate normal to the deck. Disconnect wiring before removal.
    upper = h["base"] + h["ball_cup"] + h["ball"]
    lower = geom.union_all(
        [h[k] for k in ("foot", "card_pin", "ball_pcb", "sensor_chip", "weights", "battery")]
    )
    plate_set = geom.union_all([h[k] for k in ("plate", "switch_lower", "switch_pins", "switch_leg")])
    pcb_set = h["main_pcb"] + h["sockets"]
    deck = shell.frame(p, lay)[0][:, 2]
    moves = [
        ("ケースを持ち上げる", upper, lower, [0, 0, 1], 75),
        ("プレートを外す", plate_set, upper + lower + pcb_set, deck, 30),
        ("メイン基板を外す", pcb_set, upper + lower, deck, 35),
        (
            "カードを上へ抜く",
            h["ball_pcb"] + h["sensor_chip"],
            h["foot"] + h["weights"] + h["battery"],
            [0, 0, 1],
            50,
        ),
        ("球をカップから出す", h["ball"], h["ball_cup"], r @ geom.rot_x(-parts.ENTRY_DEG)[:, 2], 63),
    ]
    pin_block = upper + lower + pcb_set + plate_set
    for i, (x, y, a) in enumerate(f.pin_sites(p, lay)):
        pin = f.pin_print(p).rotate((0, 0, a)).translate((x, y, p.foot_h + 2))
        moves.append((f"ケース固定ピン{i + 1}を抜く", pin, pin_block, geom.rot_z(a)[:, 1], 12))
    opt, _ = f.optical_frame(p)
    moves.append(
        (
            "光学基板のピンを抜く",
            h["card_pin"],
            h["foot"] + h["ball_pcb"] + h["sensor_chip"] + h["battery"] + h["weights"],
            -opt[:, 1],
            13,
        )
    )
    for name, m, block, distance, travel in moves:
        steps = np.arange(0, travel + 0.01, 0.5)
        worst = max(abs((m.translate(tuple(np.asarray(distance) * t)) ^ block).volume()) for t in steps)
        rep.add(f"- {name}（0〜{travel} mm、0.5 mm刻み） {worst:.3f} mm³")
        rep.expect(worst < 0.0005, f"{name}の経路 {worst:.4f} mm³")
    rise = lambda m, t: m.translate((0, 0, t))
    shell_lift = first_hit(h["base"], h["case_pins"], rise, 1)
    pin_lift = first_hit(h["case_pins"], h["foot"], rise, 1)
    rep.add(
        f"- 銀ケースの浮きはピン下面まで {shell_lift:.3f} mm、ピン上面から黒ベースまで {pin_lift:.3f} mm。"
    )
    rep.expect(shell_lift + pin_lift < 0.15, "前後のピンを通した後の浮き")
    rows = []
    # Entire circumference of a 30° cone, plus straight and the old loading port.
    for angle, azimuths in ((0, [0]), (15, range(0, 360, 30)), (30, range(0, 360, 15)), (32, [90])):
        bounds = []
        for az in np.radians(azimuths):
            a = math.radians(angle)
            d = r @ np.array([math.sin(a) * math.cos(az), math.sin(a) * math.sin(az), math.cos(a)])
            # Isolate the holding capacity of the rear stop, even if another contact acts first.
            bounds.append(first_hit(h["ball"], h["foot"], lambda m, t: m.translate(tuple(d * t))))
        rows.append([angle, len(bounds), f"{min(bounds):.3f}", f"{max(bounds):.3f}"])
        rep.expect(max(bounds) < 0.28, f"球の奥方向 {angle}° で {max(bounds):.3f} mm")
    rep.table(["押す角度 °", "方位数", "最小の移動 mm", "最大の移動 mm"], rows)
    local = lambda body: geom.move(body, r.T, -r.T @ o)
    pivot = np.array([0.0, -p.ball_win_hw, p.wall])

    def tilt(m, a):
        rot = geom.rot_x(a)
        return geom.move(m, rot, pivot - rot @ pivot)

    lean = first_hit(local(h["ball_cup"]), local(h["foot"]), tilt, 4)
    push = first_hit(h["ball_cup"], h["foot"], lambda m, t: m.translate(tuple(normal * t)))
    rep.add(f"- カップが上下の支柱に当たるまで {push:.3f} mm、窓の下端まわり {lean:.3f}°。")
    rep.expect(push < 0.17 and lean < 0.25, "カップの法線・傾きの保持限界")
    # Measure aperture and board datum on the delivered card via axial rays.
    opt, origin = f.optical_frame(p)
    for name, x, want in (
        ("レンズ", p.sensor_window[0] / 2 + 0.6, p.working_distance),
        ("基板", p.lens_wh[0] / 2 + 1, p.working_distance + p.lens_height),
    ):
        q = origin + opt @ np.array([x, 0, p.ball_z])
        hits = h["ball_pcb"].ray_cast(tuple(q), tuple(q + opt[:, 1] * 60))
        got = float(np.dot(np.array(hits[0].position) - q, opt[:, 1])) - p.ball_d / 2
        rep.add(f"- 球の背面接平面から{name}の面まで {got:.3f} mm。")
        rep.expect(abs(got - want) < 0.005, f"{name}の基準面 {got:.3f} mm")
    c = shell.ball_centre(p)
    card = h["ball_pcb"]
    # Four radial rays in the machined window recover its actual centre.
    q = c + opt[:, 1] * (p.ball_d / 2 + p.working_distance + 0.5)
    gates = []
    for axis in (opt[:, 0], opt[:, 2]):
        points = [
            np.array(card.ray_cast(tuple(q), tuple(q + sign * 10 * axis))[0].position) for sign in (-1, 1)
        ]
        gates.append(float(((points[0] + points[1]) / 2 - q) @ axis))
    axis_error = np.linalg.norm(gates)
    rep.add(f"- 開口の両側から求めた光軸と球中心のずれ {axis_error:.3f} mm。")
    rep.expect(axis_error < 0.01, "光学窓の偏心")
    # 15 N on a single cheek (load shared in most directions). Ignore infill.
    cheeks = f.optical_stand(p).decompose()
    for label, posts, z in (
        ("光学受け", cheeks, p.ball_z),
        ("カップ上側", f.cup_towers(p, lay).decompose(), 45.0),
    ):
        for angle in (0, 31.3):
            # The horizontal projections of a 30° cone about the 15° facet
            # normal fall within ±31.3°. Apply the entire load horizontally.
            axes = [geom.rot_z(a) @ normal for a in np.linspace(-angle, angle, 9)] if angle else [normal]
            estimates = [
                section_stiffness(post, z, d, 15, p.compression_modulus, p.foot_h)
                for post in posts
                for d in axes
            ]
            deflect = max(v[0] for v in estimates)
            strain = max(v[1] for v in estimates)
            rep.add(
                f"- {label}。水平偏角±{angle:g}°、片側15 N、外周0.8 mm、E={p.compression_modulus:g} MPa。変位 {deflect:.3f} mm、最大曲げひずみ {100 * strain:.3f}%。"
            )
            rep.expect(
                deflect < 0.65 and strain < 0.015,
                f"{label}の15 N曲げ {deflect:.3f} mm / {100 * strain:.3f}%",
            )
    if alternate:
        alt = read(alternate)[1].mirror((1, 0, 0)).translate((0, 0, -p.plate_t))
        alt = shell.to_world(p, lay, alt)
        for k in (*new, "base", "foot", "ball_cup", "ball", "switch_lower", "switch_pins", "switch_leg"):
            v = abs((alt ^ h[k]).volume())
            rep.add(f"- 14.0 mmプレート × {k} {v:.3f} mm³")
            rep.expect(v < 0.0005, f"14.0 mmプレート × {k} {v:.3f} mm³")
