"""Independent measurements of the delivered right-hand meshes at both board datums."""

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


def boards(rep, p, lay, h, printed):
    rot, origin = shell.frame(p, lay)
    polys = printed.slice(p.pcb_t / 2).to_polygons()
    outer = [a for a in polys if signed_area(a) > 0]
    holes = [a for a in polys if signed_area(a) < 0]
    rep.expect(len(outer) == 1 and len(holes) == 68, "基板外形1周と独立した68穴")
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
    rep.expect(len(used) == 68 and max(errors) < 0.008, "17キー68穴の向き、独立性、直径")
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
        f"- KiCad基準で68穴を照合。円の半径誤差 {max(errors):.4f} mm、穴から外縁まで最小 {min(webs):.3f} mm。ソケットのはみ出し {area:.5f} mm²、外形全体の最小縁余白 {lo:.3f} mm。"
    )
    rep.expect(area < 0.00001, "全17ソケットのはんだ耳と筐体が基板内")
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


def accessories(rep, p, lay, h):
    deck, origin = shell.frame(p, lay)
    opt, _ = f.optical_frame(p)
    pin_gap = h["card_pin"].min_gap(h["ball"], 20)
    rep.expect(pin_gap >= 1.5, "組んだ光学ピンと球の距離")
    pins = [(f.optical_world(p, f.sensor_pin_local(p)), opt[:, 0])]
    pins.extend((pin, geom.rot_z(a)[:, 1]) for pin, (_, _, a) in zip(f.pins(p, lay), f.pin_sites(p, lay)))
    for i, (pin, d) in enumerate(pins):
        vols = [abs((pin.translate(tuple(t * d)) ^ h["foot"]).volume()) for t in np.arange(0, 3, 0.25)]
        rep.expect(vols[0] < 0.0005 and max(vols) > 0.05, f"固定ピン{i + 1}の掛かり")
    travel = p.pin_detent - 0.18
    length = 6.6
    flank = p.pin_detent + 0.10
    thickness = p.pin_flex_t
    strain = 1.5 * thickness * travel / length**2
    force = 3 * p.compression_modulus * (2 * thickness**3 / 12) * travel / length**3
    rep.expect(
        0.15 <= travel <= 0.25 and strain < 0.01 and force * flank / 0.55 > 0.03, "割りピンの弾性と抜け止め"
    )
    rep.add(
        f"- ピンと球 {pin_gap:.3f} mm。3本とも自由状態の引き抜きで受けに接触。掛かり {travel:.2f} mm、梁たわみ力 {force:.3f} N、摩擦を除く押し込み {force * flank / 0.80:.3f} N・抜去 {force * flank / 0.55:.3f} N、ひずみ {strain * 100:.3f}%。"
    )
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
    z = p.foot_h - p.weight_bay_d
    pin_sweep = geom.Manifold.batch_hull([h["card_pin"], h["card_pin"].translate(tuple(opt[:, 0] * 14))])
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
