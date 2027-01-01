"""Mechanical acceptance gauges for 04L and 05L in the public module frame."""

from itertools import product

import numpy as np
import shapely as sh

from omnis_case import fasteners, geom, keycaps, left_corner as corner, satellite_checks
from omnis_case.interfaces import EPS, local
from omnis_case.params import HEIGHT
from omnis_case.roof_audit import require

EDGE = .20
THICKNESS = (1.44, 1.76)
# The public pocket is only 0.12 beyond the layout. Reserve 0.08 for
# locating play at maximum material: 0.20 + 0.08 - 0.12 = 0.16 setback.
# This is a case gauge, not a claim that the layout itself fits at +0.20.
SETBACK = .16
SLIDE = .18  # permitted motion towards the drum, case/README.md


def outline(p, delta, setback=SETBACK):
    """Normal offset of the gauge, including R1 stock and the independent tongue."""
    nominal = sh.Polygon(p.corner_board).buffer(1, 32).buffer(-1 - setback, 32)
    if setback:
        # The tongue references the journal notch, not the pocket wall.
        # Keep its tip on the design datum while setting back the shoulders.
        tip = min(x for x, y in p.corner_board if x > 0 and -14 <= y <= -8)
        nominal |= sh.box(tip, -14 + setback, 8.5, -8 - setback)
    return nominal.buffer(delta, 32)


def board(p, profile, thickness):
    section = geom.section(np.array(sh.orient_polygons(profile).exterior.coords)[:-1])
    return geom.prism(section - corner.board_holes(p), p.corner_datum, p.corner_datum + thickness)


def clear(label, gauge, target):
    hit = abs((gauge ^ target).volume())
    require(hit < EPS, f"{label} の干渉 {hit:.5f} mm³")
    return hit


def capture(card, journal, datum):
    """Require a continuous 4 mm wide strip on *each* side of the notch."""
    band = sh.box(5, -13, 7, -9)
    tongue = geom.planar_slice(card, datum + .1) & band
    require(not tongue.is_empty, "04L の突起がない")
    x = tongue.bounds[0]
    strip = sh.box(x, -13, x + .25, -9)
    for z in (datum - .5, datum + 2.2):
        common = tongue & geom.planar_slice(journal, z)
        require((strip - common).area < 1e-5, "04L の抜け止めの掛かりが 0.25 mm 未満")


def locating_pin(module, q, datum):
    """Check the complete locating land and three-layer lead, including their junction."""
    from manifold3d import Manifold

    from omnis_case.params import DEFAULT
    a, b = DEFAULT.corner_locators
    angle = np.degrees(np.arctan2(b[1] - a[1], b[0] - a[0]))
    land = fasteners.shaft(1.32, 0, .80)
    lead = Manifold.cylinder(.60, .66, .46, 64).translate((0, 0, .80))
    expected = (land + lead).scale((1.28 / 1.32, 1, 1)).rotate((0, 0, angle)).translate((*q, datum))
    actual = module ^ fasteners.shaft(1.90, datum, datum + 1.5, q)
    require(max(abs((expected - actual).volume()), abs((actual - expected).volume())) < EPS,
            f"04L 位置決めピンの円筒部と導入面 {q}")


def board_play(p, small, large):
    """Free motion about the midpoint of the pins, before seating switches.

    The two equal radial limits bound the midpoint and the change in the
    chord. Both extrema are attainable if the bosses permit them separately.
    """
    a, b = np.asarray(p.corner_locators)
    span = np.linalg.norm(a - b)
    gap = (small - p.corner_pin_d) / 2
    boss = (large - p.insert_boss_d) / 2
    reach = max(np.linalg.norm(q - (a + b) / 2) for q in p.corner_screws)
    require(gap > 0 and boss >= .20 - 1e-6, "04L のボスとピンの遊び")
    # The bosses limit translation first. Yaw moves the two pins perpendicular to their chord.
    return min(gap, boss), 2 * np.arcsin(min(gap / span, boss / (2 * reach)))


def seated_clearance(cap, target, pivot, seat, body, yaw):
    """Bound all XY shifts and yaw of one square switch inside its seat.

    For yaw a the housing projects to body*(cos a + sin |a|) on each
    axis. Bound each interval by the gap at its centre minus the largest
    translation and the maximum chord swept by any vertex. Bisect only
    when that lower bound is inconclusive.
    """
    require(body <= seat < body * np.sqrt(2), "スイッチ座の幅")
    limit = min(yaw, np.pi / 4 - np.arccos(seat / (body * np.sqrt(2))))
    centred = cap.translate(-pivot)
    radius = np.linalg.norm(centred.to_mesh64().vert_properties[:, :2], axis=1).max()
    intervals = [(-limit, limit)]
    minimum = np.inf
    while intervals:
        lo, hi = intervals.pop()
        mid = (lo + hi) / 2
        closest = max(0., lo, -hi)
        shift = (seat - body * (np.cos(closest) + np.sin(closest))) / 2
        sweep = 2 * radius * np.sin((hi - lo) / 4)
        pose = centred.rotate((0, 0, np.degrees(mid))).translate(pivot)
        gap = pose.min_gap(target, 1.) - np.sqrt(2) * shift - sweep
        if gap > 0:
            minimum = min(minimum, gap)
        else:
            require(hi - lo > 1e-6, "04L キーと周囲のすき間を確保できない")
            intervals.extend(((lo, mid), (mid, hi)))
    return minimum


def corner_stroke(p, target):
    """Sweep backwards along the switch axis, including both ends of travel."""
    from omnis_case import rear_checks

    return rear_checks.travel(target, 2, -(p.travel_max + p.sw_stem_tol), 0.)


def edge_clearance(p, key, cap, frame, well):
    """Lower bounds in mm against swept obstacles, including process allowances.

    A square switch can translate OR rotate up to its limit. The sum of the
    translation bound and the chord is convex over this small yaw interval,
    so its maximum is attained at one of the two endpoints.
    """
    from omnis_case import cap_fit, cap_stand

    pivot = np.array([key.u, key.v, cap.bounding_box()[5]])
    centred = cap.translate(-pivot)
    long = max(np.subtract(cap.bounding_box()[3:5], cap.bounding_box()[:2])) > 1.5 * p.hole
    yaw = np.pi / 4 - np.arccos(p.hole / (p.sw_body * np.sqrt(2)))
    poses = cap_fit.press_angles(keycaps.kind(key))
    # Half the coarsest cap layer, independent of the layer phase. The well
    # can also start half a module layer early. The straight bezel throat
    # is already included over its full depth by the axial sweep.
    phase = max(cap_stand.FIRST, cap_stand.LAYER) / 2
    # Acceptance limits at the window, including any bezel rotation. The
    # two short keys require centred seating. Allow extra play at the bars.
    registration = .18 if long else .09
    joint = .06 if long else .012
    least = np.full(2, np.inf)
    for angle in poses:
        tilted = centred.rotate(angle)
        radius = np.linalg.norm(tilted.to_mesh64().vert_properties[:, :2], axis=1).max()
        play = max((p.hole - p.sw_body) / np.sqrt(2), 2 * radius * np.sin(yaw / 2))
        pose = tilted.translate(pivot)
        # The cap prints on its side. Bound the Z component of a
        # half-layer after applying both bed lean and the edge press.
        lean = cap_stand.lean(keycaps.kind(key)) + max(map(abs, angle))
        lateral = play + phase + joint
        axial = p.layer / 2 + phase * np.sin(np.radians(lean))
        for i, (part, target, budget) in enumerate((("04b", frame, lateral + registration),
                                                    ("04a", well, np.hypot(lateral, axial)))):
            gap = pose.min_gap(target, 2.)
            residual = gap - budget
            require(residual > 0, f"{key.name} {part} {angle} すき間 {gap:.4f} mm、残り {residual:.4f} mm")
            least[i] = min(least[i], residual)
    return least


EDGE_ROCK = keycaps.EDGE_ROCK


def printed_hull(raw, name):
    """Enclose the full thickness of every mid-plane slice in the 06 bed pose."""
    from manifold3d import Manifold
    from omnis_case import cap_plates, cap_stand

    bed = cap_stand.to_print(raw, name)
    bands = cap_plates.coarse_bands(name)
    points = []
    z = 0.
    while z < bed.bounding_box()[5]:
        coarse = z == 0 or any(lo <= z < hi for lo, hi in bands)
        end = round(z + (cap_stand.FIRST if coarse else cap_stand.LAYER), 6)
        for polygon in bed.slice((z + end) / 2).to_polygons():
            for level in (z, end):
                points.append(np.column_stack((polygon, np.full(len(polygon), level))))
        z = end
    return cap_stand.to_cap(Manifold.hull_points(np.vstack(points)), name)


def layer_clearance(p, key, raw, frame, well):
    """Check ±5° against the whole stroke of the layer-expanded obstacles.

    At the click windows the 0.09 mm registration gauge is relative to the
    centred switch. The independent switch-seat extrema are still tested
    at ±3° in edge_clearance. A hull fills the pockets over the bar bosses,
    so keep the true shell and the phase bound there (edge_clearance).
    """
    name = keycaps.kind(key)
    short = name == "c1"
    cap = printed_hull(raw, name).rotate((0, 180, key.rot))
    pivot = np.array([key.u, key.v, p.corner_sink - raw.bounding_box()[2]])
    body = cap.translate((key.u, key.v, p.corner_sink)).translate(-pivot)
    least = np.inf
    for angle in EDGE_ROCK:
        pose = body.rotate(angle).translate(pivot)
        gap = pose.min_gap(frame, 2.) - (.09 + .012 if short else .18 + .06)
        require(gap > 0, f"{key.name} 04b 積層 {angle} 残り {gap:.4f} mm")
        least = min(least, gap)
        if short:
            inside = pose.min_gap(well, 2.) - .012
            require(inside > 0, f"{key.name} 04a 積層 {angle} 残り {inside:.4f} mm")
            least = min(least, inside)
    return least


# Regression ceilings in mm² of switch housing projected through the installed
# 04b aperture, with the keyboard on its feet. Allow for raster quantisation.
EXPOSURE = {"voice": {"top": 10., "seat": 19., "front": .20},
            "macro": {"top": 15., "seat": 20., "front": 8.}}


def sightlines(p):
    """Desk vertical and the same perspective camera as the seated preview."""
    import render
    from omnis_case import assembly, shell

    lay = assembly.layout(p, "left")
    rotation, offset = shell.ball_cup_frame(p, lay)
    foot = geom.polygons(shell.foot_outline(p, lay))[0]
    pivot = foot[foot[:, 0].argmax()]
    yaw = geom.rot_z(-render.SEAT["yaw"])
    origin = yaw @ (offset - np.r_[pivot, 0]) + [-render.SEAT["gap"] / 2, pivot[1], 0]
    axes = yaw @ rotation
    return {"top": axes.T[:, 2], "seat": axes.T @ (render._orbit(render.SEAT) - origin),
            "front": np.array([0., 0., -1.])}


def window_depth(solid, centre, view, direction, grid, pitch):
    """Front depth on the 04b plane, by triangle rasterisation in bounded batches."""
    mesh = solid.to_mesh64()
    v = mesh.vert_properties[:, :3].copy()
    if view == "seat":
        # Reciprocal eye distance is affine in the perspective projection.
        eye = direction
        v[:, 2] = -1 / (v[:, 2] - eye[2])
        v[:, :2] = eye[:2] + (v[:, :2] - eye[:2]) * (HEIGHT + eye[2]) * v[:, 2:3]
    else:
        v[:, :2] -= (v[:, 2:3] + HEIGHT) * (direction[:2] / direction[2])
    v[:, :2] = (v[:, :2] - centre) / pitch + (grid - 1) / 2
    a, b, c = v[mesh.tri_verts].transpose(1, 0, 2)
    lo = np.maximum(0, np.ceil(np.minimum(np.minimum(a, b), c)[:, :2])).astype(int)
    hi = np.minimum(grid - 1, np.floor(np.maximum(np.maximum(a, b), c)[:, :2])).astype(int)
    width, height = np.maximum(hi - lo + 1, 0).T
    u, w = b - a, c - a
    det = u[:, 0] * w[:, 1] - u[:, 1] * w[:, 0]
    counts = width * height * (abs(det) > 1e-10)
    ends = np.cumsum(counts)
    depth = np.full(tuple(grid[::-1]), np.inf)
    for start in range(0, ends[-1], 250000):
        pixel = np.arange(start, min(start + 250000, ends[-1]))
        i = np.searchsorted(ends, pixel, side="right")
        dy, dx = np.divmod(pixel - ends[i] + counts[i], width[i])
        x, y = lo[i, 0] + dx, lo[i, 1] + dy
        dx, dy = x - a[i, 0], y - a[i, 1]
        r = (dx * w[i, 1] - dy * w[i, 0]) / det[i]
        t = (dy * u[i, 0] - dx * u[i, 1]) / det[i]
        hit = (r >= -1e-9) & (t >= -1e-9) & (r + t <= 1 + 1e-9)
        z = a[i, 2] + u[i, 2] * r + w[i, 2] * t
        np.minimum.at(depth, (y[hit], x[hit]), z[hit])
    return depth


def exposure(p, key, view, direction, obstacles, pitch=.02):
    """Project only unobstructed switch faces inside the installed opening."""
    from omnis_case import control_frame, parts

    top, bottom = parts.switch(p)
    switch = (top + bottom - parts.stem(p, 3)).rotate((0, 180, key.rot))
    switch = switch.translate((key.u, key.v, p.corner_sink))
    window = sh.Polygon(geom.polygons(corner.cap_window(p, key, control_frame.LIP_BEVEL))[0])
    centre = np.array([key.u, key.v])
    half = abs(np.reshape(window.bounds, (2, 2)) - centre).max(axis=0)
    grid = 2 * np.ceil(half / pitch).astype(int)
    x, y = [c + pitch * (np.arange(n) - (n - 1) / 2) for c, n in zip(centre, grid, strict=True)]
    visible = sh.intersects_xy(window, x, y[:, None])
    target = window_depth(switch, centre, view, direction, grid, pitch)
    for solid in obstacles:
        visible &= target < window_depth(solid, centre, view, direction, grid, pitch)
    normal = geom.unit(direction - [*centre, -HEIGHT]) if view == "seat" else direction
    area = visible.sum() * pitch**2 * abs(normal[2])
    require(area <= EXPOSURE[key.name][view], f"{key.name} {view} switch exposure {area:.3f} mm²")
    return area


def bar_dimensions(name, raw):
    vertices = raw.to_mesh64().vert_properties
    skirt = vertices[np.hypot(*vertices[:, :2].T) > 4]
    centre = raw.ray_cast((0, 0, 14), (0, 0, 0))[0].position[2]
    if name == "macro":
        require(centre <= 9.70 and raw.bounding_box()[5] <= 10.40, "high macro dish")
        for sign in (-1, 1):
            tip = skirt[sign * skirt[:, 0] > 15]
            require(len(tip) and tip[:, 2].min() <= 6.05, "short macro skirt")
    else:
        require(skirt[:, 2].min() <= 5.63, "short voice shield")
        for sign in (-1, 1):
            # Horizontal normal to the clipped shoulder at the old breakthrough.
            hits = raw.ray_cast((sign * 12, 4.59, 7.85), (sign * 8, .59, 7.85))
            require(len(hits) >= 2 and np.linalg.norm(np.subtract(hits[0].position, hits[1].position)) >= 1.30,
                    f"thin voice shoulder {sign}")
    return centre, skirt[:, 2].min()


def installed_bars(rep, p, solid):
    keys = corner.keys(p)
    raw = {k.name: solid(keycaps.FILES[keycaps.kind(k)]) for k in keys}
    obstacles = [solid("left_control_frame").translate((0, 0, -HEIGHT)), solid("left_corner_module"),
                 geom.move(corner.dial_print(p, solid("left_wheel")), *corner.dial_frame(p))]
    obstacles.extend(raw[k.name].rotate((0, 180, k.rot)).translate((k.u, k.v, p.corner_sink)) for k in keys)
    views = sightlines(p)
    from omnis_case import cap_fit
    for key in keys:
        if key.name in EXPOSURE:
            cap_fit.edge_switch(key.name, raw[key.name])
            centre, hem = bar_dimensions(key.name, raw[key.name])
            areas = [exposure(p, key, view, direction, obstacles) for view, direction in views.items()]
            rep.add(f"- {key.name} 皿中央 {centre:.3f} mm、裾 {hem:.2f} mm。スイッチ露出は"
                    f"真上 {areas[0]:.3f}、着座 {areas[1]:.3f}、正面 {areas[2]:.3f} mm²。")


def corner_clearances(rep, p, solid, module, frame):
    from omnis_case import rear_checks

    keys = list(corner.keys(p))
    require(len(keys) == 4 and {k.name for k in keys} == {"click1", "click2", "voice", "macro"},
            "コーナーキー4個の構成")
    stroke = p.travel_max + p.sw_stem_tol
    require(stroke >= 3.60 - EPS, "コーナーキーのストローク不足")
    # Every point of a slab is within half a layer in Z of its mid-plane.
    # Extend both ends of the continuous reverse sweep by that distance.
    thick = [rear_checks.travel(m, 2, -stroke - p.layer / 2, p.layer / 2) for m in (frame, module)]
    frame, well = corner_stroke(p, frame), corner_stroke(p, module)
    for key in keys:
        raw = solid(keycaps.FILES[keycaps.kind(key)])
        cap = raw.rotate((0, 180, key.rot)).translate((key.u, key.v, p.corner_sink))
        face, inside = edge_clearance(p, key, cap, frame, well)
        layered = layer_clearance(p, key, raw, *thick)
        rep.add(f"- {key.name} の全ストロークで、遊びと積層誤差を引いたすき間は"
                f"04b で {face:.4f} mm、04a で {inside:.4f} mm 以上。"
                f"±5°の積層断面では {layered:.4f} mm 以上（クリックはスイッチを中央に着座）。")


def key_play(p, solid, module, frame, wheel, journal, yaw):
    """The plate, not the drill, registers the four installed switch bodies."""
    from omnis_case import cap_fit, rear_checks

    # Include the hooks, the entire seat and the drum's swept teeth. Allow
    # the front journal to move along its guide, independently of the card.
    obstacles = (module + frame + wheel + satellite_checks.tilted_rim(front=.36 + .12 + .276)
                 + rear_checks.travel(journal, 0, -SLIDE, 0.))
    stroke = p.travel_max + p.sw_stem_tol
    caps = []
    for key in corner.keys(p):
        # Check a continuous perimeter around the actual 14 mm square,
        # projecting the straight portion of the socket through its depth.
        seat = key.square(p.hole)
        rim = key.square(p.hole + .1) - seat
        for z in np.linspace(p.corner_sink + .7, p.corner_sink + p.clip_t - .01, 5):
            section = module.slice(z)
            require((seat ^ section).area() < 1e-4, f"{key.name} のスイッチ座")
            rim -= section
        require(rim.area() < 1e-4, f"{key.name} のスイッチ座の欠損")
        cap = solid(keycaps.FILES[keycaps.kind(key)]).rotate((0, 180, key.rot))
        cap = cap.translate((key.u, key.v, p.corner_sink))
        pivot = np.array([key.u, key.v, cap.bounding_box()[5]])
        for angle in cap_fit.press_angles(keycaps.kind(key)):
            caps.append((cap.translate(-pivot).rotate(angle).translate(pivot), pivot))
    # Sweep the obstacles backwards over the entire stroke. Rotation
    # about the board normal and XY play leave this height bound unchanged.
    depth = max(cap.bounding_box()[5] for cap, _ in caps) + stroke + .01
    swept = rear_checks.travel(obstacles.trim_by_plane((0, 0, -1), -depth), 2, -stroke, 0.)
    return min(seated_clearance(cap, swept, pivot, p.hole, p.sw_body, yaw) for cap, pivot in caps)


def seats(p, module, card, profile, bridge):
    z = p.corner_datum
    supported = module.slice(z - .001) ^ card.slice(z + .001)
    for k in corner.keys(p):
        # Check each seat independently: a missing corner is easy to
        # overlook in the total area of the four switch surrounds.
        area = (supported ^ geom.rect(k.u, k.v, 17, 17)).area()
        require(area >= 40, f"04L {k.name} の座面 {area:.2f} mm²")
    for q in p.corner_locators:
        hole = p.dowel_d / 2 + p.dowel_gap
        wall = profile.boundary.distance(sh.Point(q)) - hole
        locating_pin(module, q, z)
        require(profile.covers(sh.Point(q)) and wall >= .5,
                f"04L 位置決めボスと穴壁 {q} {wall:.3f} mm")
    from omnis_case import upper_lock
    for q in p.corner_screws:
        land = bridge.slice(bridge.bounding_box()[5] - .01).mirror((1, 0)).translate((0, 20)) ^ fasteners.disc(q, 10.41)
        seat = module.slice(upper_lock.BOSS_TOP - .01) ^ fasteners.disc(q, p.insert_boss_d)
        pilot = seat ^ fasteners.disc(q, p.insert_hole_d)
        require((land ^ supported).area() >= 25 and seat.area() >= 20 and pilot.area() < .001,
                f"04L M2 ネジ座 {q}")


def controls(p, solid):
    for k in corner.keys(p):
        cap = solid(keycaps.FILES[keycaps.kind(k)]).rotate((0, 180, k.rot))
        for press in (0., p.travel_max + p.sw_stem_tol):
            yield cap.translate((k.u, k.v, p.corner_sink + press))


def motion(p, wheel, obstacles):
    """Check the actual teeth against both circumscribed envelopes."""
    require(satellite_checks.rim_contains(wheel), "ドラムの歯先が回転包絡を超えた")
    running = satellite_checks.tilted_rim(0, 0)
    # Full thrust travel and float plus tooth tilt, as in satellite_checks.
    tilted = satellite_checks.tilted_rim(front=.36 + .12 + .276)
    gap = min(running.min_gap(q, 3) for q in obstacles)
    tilt = min(tilted.min_gap(q, 3) for q in obstacles)
    require(gap >= .50 and tilt > 1e-5, f"ドラム回転 {gap:.3f} mm、傾き {tilt:.3f} mm")
    return gap, tilt


def guides(p, module, frame, saddle, radial):
    """05L seats against the retainer, with two lateral stops on 04a.

    Thickness grows along the shaft. Measure the accessible slot on the
    actual card face, both screw lands and the leading-edge stop.
    """
    transform = corner.encoder_transform(p)
    host = local(saddle, transform)
    for site in corner.ear_sites(p):
        seat = host.slice(-.01) ^ fasteners.disc(site, 6)
        require(seat.area() >= 16 and (seat ^ fasteners.disc(site, p.insert_hole_d)).area() < .001,
                f"05L M2 ネジ座 {site}")
    w, depth, _ = p.encoder_board
    carrier = local(module, transform)
    front = p.encoder_front
    require(corner.card_outline(p).area() >= w * depth - .001, "05L 外形")
    gaps = []
    for t in (1.44, 1.54, 1.60, 1.62, 1.76):
        card = geom.move(geom.prism(corner.card_outline(p), 0, t), *transform)
        for name, target in (("04a", module), ("04b", frame), ("押さえ", saddle)):
            clear(f"05L {t:.2f} mm と {name}", card, target)
        gap = min(card.min_gap(target, 1) for target in (module, frame))
        require(gap > 1e-5, f"05L {t:.2f} mm のクランプ溝")
        for edge in (-EDGE, EDGE):
            routed = geom.move(geom.prism(geom.grow(corner.card_outline(p), edge), 0, t), *transform)
            for name, target in (("04a", module), ("04b", frame), ("押さえ", saddle)):
                clear(f"05L {edge:+.2f}/{t:.2f} mm と {name}", routed, target)
        if t in (1.54, 1.62):
            # The guide walls engage both the back and front of the card.
            for z in (.15, t - .10):
                stops = []
                for sign in (-1, 1):
                    y = front - .8
                    hit = carrier.ray_cast((0, y, z), (sign * (w / 2 + 1), y, z))
                    require(bool(hit), "05L の側面ガイドがない")
                    stops.append(abs(hit[0].position[0]) - w / 2)
                # The leading ledge ends 1.45 mm from the saddle face.
                lead_z = min(z, 1.4)
                lead = carrier.ray_cast((0, front, lead_z), (0, front + 1, lead_z))
                require(bool(lead), "05L の前縁ガイドがない")
                stops.append(lead[0].position[1] - front)
                # Compare each guide excursion with the measured running
                # clearance. This is a one-axis-at-a-time alignment test.
                # At maximum material the stops register the board. On smaller
                # boards centre the drum on its journal before tightening the bar.
                margin = radial - (max(stops) - EDGE)
                require(min(stops) > EDGE and margin > 0, f"05L 軸心の余裕 {margin:.4f} mm")
                gaps.append((gap, margin))
    return np.min(gaps, axis=0)


def inspect(rep, p, solid, radial):
    module = solid("left_corner_module")
    frame = solid("left_control_frame").translate((0, 0, -HEIGHT))
    saddle = corner.saddle_seat(p, solid("left_encoder_retainer"))
    bridge = solid("left_corner_bridge")
    journal = solid("left_wheel_journal").translate((0, 0, -corner.JOURNAL_BED)).rotate((0, -90, 0))
    wheel = geom.move(corner.dial_print(p, solid("left_wheel")), *corner.dial_frame(p))
    caps = list(controls(p, solid))
    for cap in caps:
        require(min(cap.min_gap(q, 1) for q in (module, frame)) > 1e-5, "コーナーキーの接触")
    rep.add("## 公開ケースの取付公差")
    for small, large in ((1.68, 6.80), (1.76, 6.80), (1.84, 7.00)):
        shift, yaw = board_play(p, small, large)
        rep.add(f"- 04L の穴径 {small:.2f}／{large:.2f} mm、穴だけで許す並進 {shift:.3f} mm、"
                f"ピン間の中点まわりの回転 ±{np.degrees(yaw):.4f}°。")
    from omnis_case import upper_lock
    lock = upper_lock.in_place(bridge, solid("left_corner_latch"))
    upper_lock.inspect(rep, p, module, frame, **lock)
    corner_clearances(rep, p, solid, module, frame)
    margin = key_play(p, solid, module, frame + geom.union_all(lock.values()), wheel, journal, yaw)
    rep.add(f"- 04a の座に収まる4キーのずれを含め、前後左右 ±3°（大型キーは±5°も）、0〜{p.travel_max + p.sw_stem_tol:.2f} mm で"
            f"04a・04b・ドラム・軸受との干渉 0.000 mm³（すき間の下限 {margin:.5f} mm）。")
    reference = board(p, outline(p, EDGE, setback=0), max(THICKNESS))
    rep.add(f"- 公開輪郭をそのまま {EDGE:.2f} mm 広げると、板厚 1.76 mm で "
            f"04a と {abs((reference ^ module).volume()):.3f} mm³ 干渉する。"
            f"以下は受け壁側を {SETBACK:.2f} mm 内側に寄せた試験用輪郭での結果。")
    cards = []
    hits = []
    for delta, t in product((-EDGE, EDGE), THICKNESS):
        profile = outline(p, delta)
        card = board(p, profile, t)
        pin = journal.translate((-SLIDE if delta > 0 else 0., 0, 0))
        for name, fixed in (("04a", module), ("04b", frame), ("軸受", pin), ("押さえ", saddle)):
            hits.append(clear(f"04L {delta:+.2f}/{t:.2f} と {name}", card, fixed))
        seats(p, module, card, profile, bridge)
        capture(card, pin, p.corner_datum)
        require(min(cap.min_gap(card, 2) for cap in caps) > 1e-5, "04L とキーキャップの接触")
        cards.append(card)
    gap, tilt = motion(p, wheel, [module, frame, saddle, journal, *caps, *cards])
    clamp, margin = guides(p, module, frame, saddle, radial)
    rep.add(f"- 04L の外形 ±0.20 mm と板厚 1.44／1.76 mm の全組合せで最大干渉 {max(hits):.3f} mm³。"
            f"抜け止めの両側で 0.25 mm 以上掛かり、回転時 {gap:.3f} mm、傾き時 {tilt:.3f} mm。")
    rep.add(f"- 05L の板厚 1.44〜1.76 mm で構造干渉なし。1.54／1.62 mm で溝まで {clamp:.3f} mm、"
            f"外形＋0.20 mmで各方向に片寄ったときの軸心の余裕 {margin:.3f} mm。")


def keyboard_stroke(rep, p, stl, files):
    """Require positive distance as well as zero volume, including grazing contact."""
    from omnis_case import assembly, cap_fit, shell

    require(cap_fit.DOWN >= 3.60 - EPS and len(cap_fit.ROCK) == 5, "押下範囲")
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        plate = keycaps.load_stl(stl / files[side + "_plate"])[1]
        if side == "right":
            plate = plate.mirror((1, 0, 0))
        targets = {"plate": shell.to_world(p, lay, plate.translate((0, 0, -p.seat_t)))}
        if side == "left":
            for name, label, z in (("left_control_frame", "control_frame", -HEIGHT),
                                   ("left_corner_module", "corner_module", 0.)):
                target = keycaps.load_stl(stl / files[name])[1].translate((0, 0, z))
                targets[label] = geom.move(target, *shell.ball_cup_frame(p, lay))
        gaps = []

        def compare(label, a, b, *where):
            hit, gap = cap_fit.spacing(a, b)
            require(hit < 1e-7 and gap > 0, f"{side} {label} {where} {hit:.6f} mm³ / {gap:.6f} mm")
            gaps.append(gap)

        cap_fit.edge_fit(side, p, stl, targets, {}, compare)
        rep.add(f"- {side} 直押し・±3°（大型キーは±5°も）でプレート、開口部、隣接キーとの全行程の干渉 0.000 mm³、"
                f"最小すき間 {min(gaps):.4f} mm。")
