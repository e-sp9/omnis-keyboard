"""Inspect deposited lines in BambuStudio's exported 3MF, in STL coordinates."""

from collections import defaultdict
import math
import re
from xml.etree import ElementTree as ET

import numpy as np

from . import assembly, fixtures, parts, shell


def _segments(archive, wanted):
    root = ET.fromstring(archive.read("3D/3dmodel.model"))
    item = root.find(".//{*}build/{*}item")
    transform = np.fromstring(item.attrib["transform"], sep=" ")
    rotation = transform[:9].reshape(3, 3).T
    if not np.allclose(rotation[2], [0, 0, 1]):
        raise ValueError("Slicer changed the build face")
    offset = transform[9:11]
    layers = defaultdict(list)
    supported = 0
    feature = ""
    z = None
    pos = np.zeros(2)
    width = 0.42
    relative = True
    epos = 0.0
    for line in archive.read("Metadata/plate_1.gcode").decode().splitlines():
        if line.startswith("; Z_HEIGHT:"):
            z = round(float(line.split(":")[1]), 3)
        elif line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
        elif line.startswith("; LINE_WIDTH:"):
            width = float(line.split(":")[1])
        elif line.startswith("M83"):
            relative = True
        elif line.startswith("M82"):
            relative = False
        elif line.startswith("G92 E"):
            epos = float(line[5:].split()[0])
        elif line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
            args = {
                s[0]: float(s[1:])
                for s in line.split(";")[0].split()[1:]
                if re.fullmatch(r"[XYEIJ][-+.\d]+", s)
            }
            end = np.array([args.get("X", pos[0]), args.get("Y", pos[1])])
            delta = args.get("E", 0.0) if relative else args.get("E", epos) - epos
            if "E" in args:
                epos = epos + delta
            arc = line.startswith(("G2 ", "G3 ")) and ("I" in args or "J" in args)
            if z is not None and delta > 0 and (np.any(pos != end) or arc):
                if "support" in feature.lower():
                    supported += 1
                if z in wanted and feature not in ("Custom", "Skirt", "Brim"):
                    points = [pos, end]
                    if arc:
                        centre = pos + np.array([args.get("I", 0), args.get("J", 0)])
                        a, b = (
                            np.arctan2(*(pos - centre)[::-1]),
                            np.arctan2(*(end - centre)[::-1]),
                        )
                        sweep = (
                            (b - a) % (2 * math.pi)
                            if line.startswith("G3 ")
                            else -((a - b) % (2 * math.pi))
                        )
                        if np.array_equal(pos, end):
                            sweep = (
                                2 * math.pi if line.startswith("G3 ") else -2 * math.pi
                            )
                        n = max(1, math.ceil(abs(sweep) / 0.075))
                        theta = a + np.linspace(0, sweep, n + 1)
                        points = centre + np.linalg.norm(
                            pos - centre
                        ) * np.column_stack((np.cos(theta), np.sin(theta)))
                        points[-1] = end
                    for a, b in zip(points, points[1:]):
                        layers[z].append(
                            (
                                (a - offset) @ rotation[:2, :2],
                                (b - offset) @ rotation[:2, :2],
                                width,
                                feature,
                            )
                        )
            pos = end
    return layers, supported


def _clear(lines, probes):
    a, b, w = [np.array([line[i] for line in lines]) for i in range(3)]
    ab = b - a
    norm = np.maximum(np.sum(ab * ab, axis=1), 1e-12)
    free = []
    for q in probes:
        t = np.clip(np.sum((q - a) * ab, axis=1) / norm, 0, 1)
        free.append(
            float(np.min(np.linalg.norm(a + t[:, None] * ab - q, axis=1) - w / 2))
        )
    return round(min(free), 3)


def _walls(lines, a, b, end_radius=0.0):
    """Count distinct perimeter centres crossing the specified finite section."""
    a, b = np.array(a), np.array(b)
    ray = b - a
    hits = []
    cross = lambda u, v: u[0] * v[1] - u[1] * v[0]
    for start, end, _, kind in lines:
        if "wall" not in kind.lower():
            continue
        seg = end - start
        den = cross(ray, seg)
        if abs(den) < 1e-10:
            continue
        t, u = cross(start - a, seg) / den, cross(start - a, ray) / den
        if 0 <= t <= 1 and 0 <= u <= 1:
            hits.append(round(t, 4))
        elif end_radius:
            # A seam can leave a narrow break in the *centreline*. Count a
            # real deposited road end only when its rounded cap covers the ray.
            length = np.linalg.norm(ray)
            for pt in (start, end):
                t = float((pt - a) @ ray) / length**2
                if 0 <= t <= 1 and np.linalg.norm(pt - a - t * ray) < end_radius:
                    hits.append(t)
    if not end_radius:
        return len(set(hits))
    # Joining segments of the same road must count once.
    distinct = []
    for distance in sorted(t * np.linalg.norm(ray) for t in hits):
        if not distinct or distance - distinct[-1] >= 0.30:
            distinct.append(distance)
    return len(distinct)


def wall_foundations(layers, levels, rot, orig, p):
    """All perimeter beads on both cheeks, across the front, web and rear rail.

    Compare actual bead widths. Dense centreline samples bound the distance to
    the preceding layer from above. Internal infill spans are not perimeters.
    """
    from scipy.spatial import cKDTree

    previous = None
    missing = tested = starts_tested = floating = 0
    worst = -np.inf
    for z in levels:
        coords, widths, walls, starts = [], [], [], []
        last = None
        for a, b, width, kind in layers[z]:
            a = (a * [-1, 1] - orig[:2]) @ rot[:2, :2]
            b = (b * [-1, 1] - orig[:2]) @ rot[:2, :2]
            start = last is None or np.linalg.norm(a - last) > 0.005
            last = b
            if (
                min(a[1], b[1]) > 46
                or max(a[1], b[1]) < 22
                or min(a[0], b[0]) > 16
                or max(a[0], b[0]) < -18
            ):
                continue
            samples = np.linspace(
                a, b, 1 + max(1, math.ceil(np.linalg.norm(b - a) / 0.06))
            )
            if start:
                starts.append(len(coords))
            coords.extend(samples)
            widths.extend([width] * len(samples))
            walls.extend(["wall" in kind.lower()] * len(samples))
        xy, width = np.array(coords), np.array(widths)
        if not len(xy):
            previous = None
            continue
        if previous is not None:
            mask = (np.abs(xy[:, 0]) >= 4.3) & (xy[:, 0] >= -15.5) & (xy[:, 0] <= 13.8)
            mask &= (xy[:, 1] >= 24) & (
                xy[:, 1] <= fixtures.sensor_pin_origin(p)[1] + 0.25
            )
            for i in starts:
                if not mask[i]:
                    continue
                starts_tested += 1
                dist, idx = previous[0].query(xy[i], k=8)
                if np.min(dist - previous[1][idx] / 2) >= width[i] / 2:
                    # An internal bridge can start on a perimeter already laid on this layer.
                    anchored = (
                        i
                        and np.min(
                            np.linalg.norm(xy[:i] - xy[i], axis=1) - width[:i] / 2
                        )
                        < width[i] / 2
                    )
                    floating += int(not anchored)
            mask &= np.array(walls)
            if mask.any():
                dist, idx = previous[0].query(xy[mask], k=8)
                air = np.min(dist - previous[1][idx] / 2, axis=1) - width[mask] / 2
                missing += int(np.count_nonzero(air >= 0))
                worst = max(worst, air.max())
                tested += len(air)
        previous = (cKDTree(xy), width)
    return missing, tested, round(float(-worst), 3), starts_tested, floating


def pin_toolpaths(layers, levels, p):
    split = 2.5 - p.pin_flex_t - p.pin_split_width / 2
    counts, gaps, teeth = [], [], []
    for z in levels:
        lines = layers[z]
        for sign in (-1, 1):
            gaps.append(
                2
                * _clear(
                    lines,
                    [np.array([sign * split, y]) for y in np.arange(-9, -0.48, 0.1)],
                )
            )
            if z > p.pin_arm_height + 1e-6:
                continue  # Only the rigid central gable continues above the arms.
            for y in (-4, -6):
                counts.append(
                    _walls(
                        lines,
                        (sign * 2.58, y),
                        (sign * (2.5 - p.pin_flex_t - 0.04), y),
                        end_radius=0.10,
                    )
                )
            edges = []
            for low, high in (
                (-p.pin_bump_station - 0.65, -p.pin_bump_station + 0.50),
                (-6, -4),
            ):
                side = []
                for a, b, w, kind in lines:
                    if "wall" not in kind.lower():
                        continue
                    for t in (0, 0.5, 1):
                        pt = a + t * (b - a)
                        if low <= pt[1] <= high:
                            side.append(sign * pt[0] + w / 2)
                edges.append(max(side))
            teeth.append(edges[0] - edges[1])
    return {
        "pin_perimeters": min(counts),
        "pin_split_clear_mm": round(min(gaps), 3),
        "pin_bump_min_mm": round(min(teeth), 3),
    }


def inside_section(points, section):
    """Even-odd point containment, including disconnected islands and holes."""
    inside = np.zeros(len(points), dtype=bool)
    x, y = points.T
    for polygon in section.to_polygons():
        for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
            if a[1] == b[1]:
                continue
            crosses = (a[1] > y) != (b[1] > y)
            inside ^= crosses & (x < a[0] + (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]))
    return inside


def unsupported_walls(layers, plate_seats=(), shape=None, layer=0.2):
    """Track contiguous wall lengths without a bead directly below, along tessellated arcs and lines."""
    from scipy.spatial import cKDTree

    step = 0.08
    previous = []
    worst = (0.0, 0.0, "", ())
    floating_void = 0.0
    unsupported = 0.0
    cantilever = 0.0
    for z, lines in sorted(layers.items()):
        if not lines:
            continue
        a = np.array([line[0] for line in lines])
        b = np.array([line[1] for line in lines])
        widths = np.array([line[2] for line in lines])
        kinds = np.array([line[3] for line in lines])
        delta = b - a
        lengths = np.linalg.norm(delta, axis=1)
        steps = np.maximum(1, np.ceil(lengths / step).astype(int))
        owner = np.repeat(np.arange(len(a)), steps)
        starts = np.cumsum(steps) - steps
        t = (np.arange(len(owner)) - starts[owner] + 0.5) / steps[owner]
        samples = a[owner] + delta[owner] * t[:, None]
        if previous:
            wall = np.isin(
                kinds,
                (
                    "Outer wall",
                    "Inner wall",
                    "Overhang wall",
                    "Floating vertical shell",
                ),
            )
            chosen = np.flatnonzero(wall[owner])
            if len(chosen):
                ids = owner[chosen]
                pts = samples[chosen]
                free = np.ones(len(pts), dtype=bool)
                for width, tree in previous:
                    idx = np.flatnonzero(free)
                    if not len(idx):
                        break
                    radius = (width + widths[ids[idx]]) / 2
                    distance = tree.query(
                        pts[idx], distance_upper_bound=float(radius.max() + step)
                    )[0]
                    free[idx] = distance > radius
                floating = kinds[ids] == "Floating vertical shell"
                if shape is not None and np.any(floating & free):
                    from . import geom

                    # Internal shell above sparse infill is bounded by the part on the
                    # previous layer. A hole and an exterior overhang remain outside.
                    indices = np.flatnonzero(floating & free)
                    core = geom.grow(shape.slice(z - 1.5 * layer), -0.80)
                    free[indices] &= ~inside_section(pts[indices], core)
                # Break at a travel move, a supported point, or a change of feature.
                boundary = np.ones(len(pts), dtype=bool)
                nxt = ids[1:] != ids[:-1]
                boundary[1:] = (
                    (free[1:] != free[:-1])
                    | (kinds[ids[1:]] != kinds[ids[:-1]])
                    | (
                        nxt
                        & (
                            (ids[1:] != ids[:-1] + 1)
                            | (np.linalg.norm(a[ids[1:]] - b[ids[:-1]], axis=1) > 0.01)
                        )
                    )
                )
                groups = np.flatnonzero(boundary)
                distances = np.add.reduceat((lengths / steps)[ids], groups)
                distances[~free[groups]] = 0
                floating_void = max(
                    floating_void, max(distances[floating[groups]], default=0.0)
                )
                i = int(np.argmax(distances))
                if distances[i] > worst[0]:
                    j = groups[i]
                    worst = (
                        float(distances[i]),
                        z,
                        str(kinds[ids[j]]),
                        pts[j].round(2).tolist(),
                    )
                if z in plate_seats and np.any(free):
                    # The preserved plate has two narrow seating lips. A free bead is supported
                    # laterally only if a previously deposited, vertically backed bead overlaps it.
                    runs = np.r_[
                        0,
                        np.cumsum(
                            (np.linalg.norm(a[1:] - b[:-1], axis=1) > 0.01)
                            | (kinds[1:] != kinds[:-1])
                        ),
                    ]
                    sample_run = runs[owner]
                    gap = np.full(len(samples), np.inf)
                    for width, tree in previous:
                        gap = np.minimum(
                            gap, tree.query(samples)[0] - (width + widths[owner]) / 2
                        )
                    loose = free.copy()
                    for run in np.unique(runs[ids[free]]):
                        trial = np.flatnonzero(
                            (runs[ids] == run) & free & (gap[chosen] <= 0.20)
                        )
                        earlier = (sample_run < run) & (gap <= 0)
                        if not len(trial) or not earlier.any():
                            continue
                        for width in np.unique(widths[owner[earlier]]):
                            cloud = samples[earlier & (widths[owner] == width)]
                            dist = cKDTree(cloud).query(pts[trial])[0]
                            loose[trial[dist <= (width + widths[ids[trial]]) / 2]] = (
                                False
                            )
                    cantilever = max(
                        cantilever, float(max(gap[chosen[free & ~loose]], default=0))
                    )
                    boundary[1:] |= loose[1:] != loose[:-1]
                    groups = np.flatnonzero(boundary)
                    distances = np.add.reduceat((lengths / steps)[ids], groups)
                    distances[~loose[groups]] = 0
                unsupported = max(unsupported, float(max(distances)))
        bands = np.round(widths[owner] / 0.04)
        previous = [
            (np.min(widths[owner[bands == band]]), cKDTree(samples[bands == band]))
            for band in np.unique(bands)
        ]
    return {
        "unsupported_wall_mm": round(worst[0], 3),
        "unsupported_wall_z": worst[1],
        "unsupported_wall_feature": worst[2],
        "unsupported_wall_xy": worst[3],
        "wall_sampling_mm": step,
        "floating_vertical_void_mm": round(float(floating_void), 3),
        "unbraced_wall_mm": round(unsupported, 3),
        "plate_seat_bead_gap_mm": round(cantilever, 3),
    }


def _bead(a, b, width, sides=12):
    """幅 width の線 1 本の通り道（両端を丸めた長方形）。反時計回りの多角形の並び。"""
    out = []
    d = b - a
    length = float(np.hypot(*d))
    if length > 1e-9:
        n = np.array([-d[1], d[0]]) / length * width / 2.0
        out.append(np.array([a - n, b - n, b + n, a + n]))
    t = np.linspace(0.0, 2.0 * math.pi, sides, endpoint=False)
    ring = np.column_stack((np.cos(t), np.sin(t))) * width / 2.0
    out += [a + ring, b + ring]
    return out


def _layer_heights(archive):
    """G-code の各層の上端の高さ（Z_HEIGHT）と層の厚み（LAYER_HEIGHT）。"""
    out, z = [], None
    for line in archive.read("Metadata/plate_1.gcode").decode().splitlines():
        if line.startswith("; Z_HEIGHT:"):
            z = round(float(line.split(":")[1]), 3)
        elif line.startswith("; LAYER_HEIGHT:") and z is not None:
            out.append((z, float(line.split(":")[1])))
            z = None
    return out


def cap_fit_layers(archive, p):
    """cap_fit_test.stl の十字穴の断面を切った、G-code に実際にある層（上端の高さ）。

    スライサーは層のまん中の高さのすぐ下で形を切るので、その高さが十字穴の底と柱の先の間にある層を選ぶ。
    寸法を 0.2 mm の倍数でない値に変えた一式でも、G-code の層の高さから選ぶ。
    """
    z1 = p.cap_top
    bottom, tip = z1 - p.sw_stem, z1 - (p.sw_stem - p.stem_depth)
    return sorted({z for z, h in _layer_heights(archive) if bottom < z - h / 2.0 - 1e-4 < tip})


def cap_fit_posts(layers, p, zs):
    """cap_fit_test.stl の 12 本の柱の、十字穴のある層（zs）の線の入り方。

    層ごとに、柱のまわりの線を幅つきの通り道にして重ね、次を数える。
      cover  腕先の壁（十字穴の端より外の、腕の幅の帯。柱の 48 角形の内側）を線が覆う割合（%）
      pieces 柱の線が、層の中でいくつのかたまりに分かれるか（1 ならひとつながり）
      outer  線の外側で測った柱の外径（x と y の向きの幅の平均、mm）
      reach  柱の中心からいちばん遠い線の縁までの 2 倍（mm）。継ぎ目や線の端が外へ出ると大きくなる
      empty  その柱のまわりに線が 1 本もなかった層の数
    """
    from manifold3d import CrossSection, FillRule

    if not zs:
        return []
    a = p.stem_slot[0]
    out = []
    for j, post in enumerate(parts.CAP_FIT_POSTS):
        for i, slot in enumerate(parts.CAP_FIT_SLOTS):
            c = np.array(parts.cap_fit_centre(i, j))
            body = CrossSection.circle(post / 2.0, 48)
            length = post / 2.0 - a / 2.0 + 1.0
            strips = None
            for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                mid = (a / 2.0 + length / 2.0)
                strip = (CrossSection.square((length, slot), True).translate((sx * mid, 0.0)) if sx
                         else CrossSection.square((slot, length), True).translate((0.0, sy * mid)))
                strips = strip if strips is None else strips + strip
            tips = body ^ strips
            cover, pieces, outer, reach, empty = [], [], [], [], 0
            for z in zs:
                polys = []
                for s0, s1, width, _feature in layers.get(z, ()):
                    q0, q1 = s0 - c, s1 - c
                    if min(np.hypot(*q0), np.hypot(*q1)) < post / 2.0 + 1.0:
                        polys += _bead(q0, q1, width)
                if not polys:
                    empty += 1
                    cover.append(0.0)
                    pieces.append(0)
                    outer.append(0.0)
                    reach.append(0.0)
                    continue
                lines = CrossSection(polys, FillRule.NonZero)
                cover.append(100.0 * (lines ^ tips).area() / tips.area())
                pieces.append(len(lines.decompose()))
                b = lines.bounds()
                outer.append(((b[2] - b[0]) + (b[3] - b[1])) / 2.0)
                reach.append(2.0 * max(float(np.hypot(*q.T).max()) for q in lines.to_polygons()))
            out.append({"post_d": post, "slot_w": slot, "layers": len(zs), "empty_layers": empty,
                        "tip_cover_pct": [round(min(cover), 1), round(max(cover), 1)],
                        "pieces_per_layer": [min(pieces), max(pieces)],
                        "outer_d_mm": [round(min(outer), 3), round(max(outer), 3)],
                        "reach_d_mm": [round(min(reach), 3), round(max(reach), 3)]})
    return out


def archive_shape(archive):
    """Read the single sliced mesh and restore its component placement in STL space."""
    from manifold3d import Manifold, Mesh

    model = ET.fromstring(archive.read("3D/3dmodel.model"))
    components = model.findall(".//{*}component")
    if len(components) != 1:
        raise ValueError("Expected a single component in the sliced part")
    component = components[0]
    path = next(
        value for name, value in component.attrib.items() if name.endswith("}path")
    )
    tree = ET.fromstring(archive.read(path.lstrip("/")))
    vertices = np.array(
        [
            [float(v.get(k)) for k in ("x", "y", "z")]
            for v in tree.findall(".//{*}vertex")
        ]
    )
    triangles = np.array(
        [
            [int(t.get(k)) for k in ("v1", "v2", "v3")]
            for t in tree.findall(".//{*}triangle")
        ],
        dtype=np.uint32,
    )
    transform = np.fromstring(component.attrib["transform"], sep=" ")
    vertices = vertices @ transform[:9].reshape(3, 3) + transform[9:]
    return Manifold(Mesh(vertices.astype(np.float32), triangles))


def inspect(archive, name, p, stl=None):
    left = name.startswith("left_")
    lay = assembly.layout(p, "left" if left else "right")
    r, o = shell.ball_cup_frame(p, lay)
    where = o + r @ np.array([p.ball_win_hw + 0.22, -7.4, 1.4])
    base_z = round(round((where[2] - p.foot_h) / p.layer) * p.layer, 3)
    pin_z = round(p.foot_h + 3.0, 1)
    card_z = round(round((p.ball_z + p.card_pin_z + 1) / p.layer) * p.layer, 2)
    band = (
        np.round(
            np.arange(p.ball_z - 3 - p.layer / 2, p.ball_z + 3 + p.layer, p.layer), 2
        )
        if name == "right_foot"
        else ()
    )
    height = (
        np.round(np.arange(29.8, p.ball_z + p.rail_top + p.layer, p.layer), 2)
        if name == "right_foot"
        else ()
    )
    pin_layers = (
        np.round(np.arange(p.layer, 4.5, p.layer), 2)
        if name == "right_lock_pin"
        else ()
    )
    wanted = {
        0.2,
        0.6,
        1.0,
        2.0,
        3.0,
        20.0,
        base_z,
        pin_z,
        card_z,
        *band,
        *height,
        *pin_layers,
    }
    if left:
        wanted.update(np.round(np.arange(p.layer, 90, p.layer), 3))
    slot_layers = cap_fit_layers(archive, p) if name == "cap_fit_test" else []
    wanted.update(slot_layers)
    layers, support = _segments(archive, wanted)
    out = {"support_lines": support}
    if left:
        from check import load_manifold

        shape = load_manifold(stl)[1] if stl is not None else archive_shape(archive)
        seats = ()
        if name == "left_plate":
            seam, low = shell.seat_levels(p)
            seats = [
                round((np.floor((w + p.plate_t) / p.layer + 1e-6) + 1) * p.layer, 3)
                for w in (seam, low - shell.SEAT_OVER)
            ]
        out.update(unsupported_walls(layers, seats, shape, p.layer))
    first = layers[0.2]
    if name in ("right_main_pcb_mock", "left_main_pcb_mock", "left_corner_pcb_mock"):
        from . import left_corner

        corner = name == "left_corner_pcb_mock"
        probes = []
        for k in left_corner.keys(p) if corner else lay.keys:
            angle = k.rot + (left_corner.switch_turn(k) if corner else fixtures.key_turn(p, k, left))
            ca, sa = (
                math.cos(math.radians(angle)),
                math.sin(math.radians(angle)),
            )
            for x, y in [(0, 0), *parts.TERMINALS, parts.LEG]:
                if left and not corner:
                    probes.append(
                        np.array([-k.u - x * ca + y * sa, k.v + x * sa + y * ca])
                    )
                else:
                    probes.append(
                        np.array([k.u - x * ca - y * sa, k.v - x * sa + y * ca])
                    )
        out["first_layer_free_radius_mm"] = _clear(first, probes)
        from .alignment import signed_area

        board = left_corner.board_print(p) if corner else fixtures.main_print(p, lay)
        perimeter = max(board.slice(0.1).to_polygons(), key=signed_area)
        seg = np.roll(perimeter, -1, axis=0) - perimeter
        denom = np.maximum(1e-12, np.sum(seg * seg, axis=1))
        counts = []
        for q in probes:
            t = np.clip(np.sum((q - perimeter) * seg, axis=1) / denom, 0, 1)
            points = perimeter + t[:, None] * seg
            edge = points[np.argmin(np.linalg.norm(points - q, axis=1))]
            counts.append(
                _walls(
                    first,
                    q,
                    edge + 0.15 * (edge - q) / np.linalg.norm(edge - q),
                    end_radius=0.09,
                )
            )
        out["hole_edge_perimeters"] = min(counts)
    if name in ("right_ball_pcb_mock", "right_sensor_mock"):
        out["first_layer_free_radius_mm"] = _clear(first, [np.zeros(2)])
    if name in ("left_corner_module", "right_ball_cup"):
        w = p.ball_win_hw - p.ball_cup_gap
        probes = [
            np.array([s * (w - parts.FLEX_BEAM - parts.FLEX_SLOT / 2), -11])
            for s in (-1, 1)
        ]
        out["slot_first_layer_free_radius_mm"] = _clear(first, probes)
        out["beam_perimeters"] = min(
            _walls(layers[1.0], (s * (w - 0.94), -12.1), (s * (w + 0.05), -12.1))
            for s in (-1, 1)
        )
    if name == "left_corner_module":
        # Gauge both faces below the transverse bores, and the roof above each bore.
        from .left_corner import rig

        from .left_corner import mounts

        out["encoder_cheek_perimeters"] = min(
            _walls(layers[z], (x, y), (x, y + d), end_radius=0.08)
            for z in (12.0, 14.0, 16.0, 18.0, 25.6)
            for _, x, yp in mounts(p)
            for y, d in (
                (yp - 5.81, -1.22),
                (yp - 1.98, 1.22),
            )
        )
        out["encoder_detent_perimeters"] = min(
            _walls(
                layers[z],
                (x - s * 4.05, yp - p.pin_bump_station - 0.10),
                (x - s * 2.96, yp - p.pin_bump_station - 0.10),
                end_radius=0.09,
            )
            for s, x, yp in mounts(p)
            for z in (20.8, 21.0, 21.2)
        )
        if shape is not None:
            from .left_sections import brow_neck

            roads = []
            for z in np.arange(p.layer, p.brow_depth + p.layer / 2, p.layer):
                for sign in (-1, 1):
                    neck = brow_neck(shape.slice(z - p.layer / 2), sign, p)
                    count = 0
                    if neck is not None:
                        _, a, b = neck
                        count = _walls(layers[round(z, 3)], a, b, end_radius=0.08)
                    roads.append(count)
            out["brow_joint_perimeters"] = min(roads)
            out["brow_joint_layers"] = len(roads) // 2
            out["brow_joint_missing"] = sum(
                min(roads[i : i + 2]) == 0 for i in range(0, len(roads), 2)
            )
    if name == "left_encoder_retainer":
        from .left_corner import rig

        x0, y0 = rig(p)
        top = y0 + p.encoder_bridge_top
        # Printed upside down: model y is the negative of the facet y.
        out["encoder_crossbar_perimeters"] = min(
            _walls(layers[z], (x0 + x, -(top + 0.08)), (x0 + x, -(top - 1.20)), end_radius=0.08)
            for z in (0.4, 1.0, 2.0, 3.0)
            for x in (p.encoder_lead_x, 0.0, -p.encoder_lead_x)
        )
    if name == "right_foot":
        rot, orig = fixtures.optical_frame(p)
        world = lambda x, y: ((orig + rot @ np.array([x, y, 20])) * [-1, 1, 1])[:2]
        y = fixtures.board_plane(p) + p.pcb_t + p.card_gap + p.stand_back_wall
        w = p.sensor_wh[0] / 2 - 2.0
        out["stand_perimeters"] = min(
            _walls(layers[20.0], world(s * w, y + 0.1), world(s * w, y - 1.2))
            for s in (-1, 1)
        )
        probes = [
            np.array([-x, y - 7 * math.cos(math.radians(a))])
            for x, y, a in fixtures.pin_sites(p, lay)
        ]
        out["case_pin_free_radius_mm"] = _clear(layers[pin_z], probes)
        counts = []
        for cx, cy in fixtures.stop_centres(p):
            n = np.array([cx, cy]) / math.hypot(cx, cy)
            front = np.array([cx, cy]) - p.rib_radius * n
            q = world(*front)
            inward = world(*(front + n)) - q
            for z in band[1:]:
                counts.append(_walls(layers[z], q - 0.1 * inward, q + 1.15 * inward))
        out["rib_band_perimeters"] = min(counts)
        air, sampled, overlap, starts, floating = wall_foundations(
            layers, height, rot, orig, p
        )
        out.update(
            unsupported_rib_roads=air,
            sampled_wall_points=sampled,
            minimum_bead_overlap_mm=overlap,
            extrusion_starts_checked=starts,
            floating_starts=floating,
        )
        counts = []
        # For each upper cup support, cross its longest outer edge at midspan,
        # from outside the contour to the inside of the second perimeter.
        towers = fixtures.cup_towers(p, lay).mirror((1, 0, 0))
        for poly in towers.slice(20.0 - p.layer / 2).to_polygons():
            edges = np.roll(poly, -1, axis=0) - poly
            i = np.argmax(np.linalg.norm(edges, axis=1))
            dx, dy = edges[i]
            inward = np.array([-dy, dx]) / np.linalg.norm(edges[i])
            mid = poly[i] + edges[i] / 2
            counts.append(_walls(layers[20.0], mid - 0.1 * inward, mid + 1.05 * inward))
        out["cup_tower_perimeters"] = min(counts)
        probes = [
            world(p.card_pin_x, fixtures.sensor_pin_origin(p)[1] - dy)
            for dy in (1.5, 2.4)
        ]
        out["card_pin_free_radius_mm"] = _clear(layers[card_z], probes)
    if name == "left_corner_module":
        from . import left_corner

        out["switch_first_layer_free_radius_mm"] = _clear(
            first, [np.array([k.u, k.v]) for k in left_corner.keys(p)]
        )
        x, y = p.corner_pin_xy
        z = round(p.corner_datum + p.pcb_t + p.card_gap + 1, 1)
        level = min(layers, key=lambda v: abs(v - z))
        # Across the bore wall on each side, 6 mm down the shaft (pin coordinates).
        turn = np.radians(p.corner_pin_turn)
        rot = np.array([[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]])
        at = lambda a, b: tuple(np.array([x, y]) + rot @ [a, b])
        out["card_keeper_perimeters"] = min(
            _walls(layers[level], at(s * 2.5, -6.0), at(s * 4.2, -6.0))
            for s in (-1, 1)
        )
    if name == "left_foot":
        counts = []
        for poly in fixtures.cup_towers(p, lay).slice(20.0 - p.layer / 2).to_polygons():
            edges = np.roll(poly, -1, axis=0) - poly
            idx = np.argmax(np.linalg.norm(edges, axis=1))
            dx, dy = edges[idx]
            normal = np.array([-dy, dx]) / np.linalg.norm(edges[idx])
            mid = poly[idx] + edges[idx] / 2
            counts.append(_walls(layers[20.0], mid - 0.1 * normal, mid + 1.05 * normal))
        out["cup_tower_perimeters"] = min(counts)
        counts = []
        for poly in (
            shell._ball_lock_pillars(p, lay).slice(14 - p.layer / 2).to_polygons()
        ):
            edges = np.roll(poly, -1, axis=0) - poly
            i = np.argmax(np.linalg.norm(edges, axis=1))
            mid = poly[i] + edges[i] / 2
            normal = np.array([-edges[i, 1], edges[i, 0]]) / np.linalg.norm(edges[i])
            counts.append(
                _walls(layers[14.0], mid - 0.12 * normal, mid + 1.15 * normal)
            )
        out["lower_tower_perimeters"] = min(counts)
        probes = [
            np.array([x, y - 7 * np.cos(np.radians(a))])
            for x, y, a in fixtures.pin_sites(p, lay)
        ]
        out["case_pin_free_radius_mm"] = _clear(layers[pin_z], probes)
    if name == "cap_fit_test":
        out["cap_fit_layers"] = {"count": len(slot_layers),
                                 "z_mm": [slot_layers[0], slot_layers[-1]] if slot_layers else []}
        out["cap_fit_posts"] = cap_fit_posts(layers, p, slot_layers)
    if name == "left_wheel":
        out["axle_free_radius_mm"] = _clear(first, [np.zeros(2)])
    if name == "right_lock_pin":
        out.update(pin_toolpaths(layers, pin_layers, p))
    if name in ("right_base", "left_base"):
        # Horizontal traverse at fixed G-code layer, through the material behind the groove.
        tests = []
        for s in (-1, 1):
            x = s * (p.ball_win_hw + 0.22)
            q = []
            for depth in (1.01, 1.82):
                y = (
                    base_z + p.foot_h - 0.1 - o[2] - r[2, 0] * x - r[2, 2] * depth
                ) / r[2, 1]
                pos = o + r @ np.array([x, y, depth])
                q.append(pos[:2] * ([1, 1] if left else [-1, 1]))
            tests.append(_walls(layers[base_z], *q))
        out["groove_perimeters"] = min(tests)
    return out
