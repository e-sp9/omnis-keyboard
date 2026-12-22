"""Inspect deposited lines in BambuStudio's exported 3MF, in STL coordinates."""

from collections import defaultdict
import math
import re
from xml.etree import ElementTree as ET

import numpy as np

from . import assembly, fixtures, geom as g, parts, shell


def _segments(archive, wanted, *, feeds=None, collect=None, travel=None):
    """With collect, stream all object roads in bed coordinates, preserving modal state."""
    label = None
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
    feed = 0.0
    width = 0.42
    relative = True
    nozzle_z = 0.
    minutes = None
    wipe = skipping = False
    epos = 0.0
    for line in archive.read("Metadata/plate_1.gcode").decode().splitlines():
        if travel is not None:
            if line.startswith("; SKIPPABLE_"):
                skipping = line.startswith("; SKIPPABLE_START")
            if skipping:
                continue
            if line.startswith("; WIPE_"):
                wipe = line.startswith("; WIPE_START")
            if line.startswith("M73 P") and " R" in line:
                minutes = int(line.split(" R")[1].split()[0])
        if line.startswith("; OBJECT_ID:"):
            label = int(line.split(":")[1])
        elif line.startswith("; Z_HEIGHT:"):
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
                if re.fullmatch(r"[XYZEIJF][-+.\d]+", s)
            }
            if "F" in args:
                feed = args["F"] / 60  # modal mm/min, including travel and feed-only moves
            end = np.array([args.get("X", pos[0]), args.get("Y", pos[1])])
            delta = args.get("E", 0.0) if relative else args.get("E", epos) - epos
            if "E" in args:
                epos = epos + delta
            arc = line.startswith(("G2 ", "G3 ")) and ("I" in args or "J" in args)
            start_z, nozzle_z = nozzle_z, args.get("Z", nozzle_z)
            flat = (travel is not None and z is not None and 60 <= z <= 75.6 and
                    delta == 0 and not wipe and feature != "Custom" and max(start_z, nozzle_z) <= z + .001)
            if z is not None and (delta > 0 or flat) and (np.any(pos != end) or arc):
                if not flat and "support" in feature.lower():
                    supported += 1
                if flat or (collect is not None and feature != "Custom") or (
                    (wanted is None or z in wanted) and feature not in ("Custom", "Skirt", "Brim")
                ):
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
                    if flat:
                        if minutes is None:
                            raise ValueError("Missing M73 remaining time")
                        travel(z, minutes, points)
                        pos = end
                        continue
                    for a, b in zip(points, points[1:]):
                        if collect is not None:
                            collect(label, z, a, b, width, feature, feed)
                            continue
                        if feeds is not None:
                            feeds.setdefault(z, []).append(feed)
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


def _free_radius(lines, probes):
    a, b, w = [np.array([line[i] for line in lines]) for i in range(3)]
    ab = b - a
    norm = np.maximum(np.sum(ab * ab, axis=1), 1e-12)
    free = []
    for q in probes:
        t = np.clip(np.sum((q - a) * ab, axis=1) / norm, 0, 1)
        free.append(
            float(np.min(np.linalg.norm(a + t[:, None] * ab - q, axis=1) - w / 2))
        )
    return min(free)


def _clear(lines, probes):
    return round(_free_radius(lines, probes), 3)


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
                xy[:, 1] <= fixtures.board_plane(p) + 5.25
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


def unsupported_walls(layers, plate_seats=(), shape=None, layer=0.2, *, bezel=False):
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
                if bezel and z == 10.4:
                    # Keep the raw span for STL estimates. The printable 3MF also
                    # requires a measured interface under this specific bridge.
                    local = (pts[:, 0] > 41) & (pts[:, 0] < 71) & (pts[:, 1] > 43) & (pts[:, 1] < 45)
                    local &= kinds[ids] == "Overhang wall"
                    distances[np.logical_and.reduceat(local, groups) & (distances <= 29.66)] = 0.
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


def shelf_roads(shape,layers,p,lay):
    """Inspect the printed shelf at every layer up to its PCB contact.

    The wall is measured on either side of the web. A connected region of
    deposited beads must reach from the emerging shelf to this wall.
    """
    from manifold3d import CrossSection, FillRule
    from . import geom
    r,o=shell.frame(p,lay)
    u,v=p.supports(lay.side)[2]
    x,_,top=o+r@[u,v,-p.seat_t-p.pcb_t]
    sign=1 if lay.side=="left" else -1
    count=0
    missed=[]
    previous = 0
    for level,lines in sorted(layers.items()):
        h = (previous + level) / 2
        previous = level
        if not top-34 < h+p.foot_h < top+1.0:
            continue
        def inner(y):
            hits=shape.ray_cast((sign*(x-4),y,h),(sign*112,y,h))
            return sign*hits[0].position[0] if hits else np.inf
        tip=inner(v)
        wall=min(inner(v-1.16),inner(v+1.16))
        if not np.isfinite(wall) or wall-tip<.65:
            continue
        count+=1
        beads=[]
        for a,b,width,kind in lines:
            if min(a[1],b[1])>v+1.8 or max(a[1],b[1])<v-1.8 or 'support' in kind.lower():
                continue
            if max(sign*a[0],sign*b[0])<tip-1 or min(sign*a[0],sign*b[0])>wall+3:
                continue
            beads.extend(_bead(a,b,width))
        roads=CrossSection(beads,FillRule.Positive)
        roi=geom.rect(sign*(tip+wall)/2,v,wall-tip+4,3.0)
        # Allow 0.04 mm per flank for polygonisation and road overlap.
        runs=geom.grow(roads^roi,.04,True).decompose()
        if not any(q.bounds()[0]<=min(sign*tip,sign*wall)+.36 and
                   q.bounds()[2]>=max(sign*tip,sign*wall)-.36 for q in runs):
            missed.append((round(h,2),round(tip,2),round(wall,2)))
    return count,missed


def inspect(archive, name, p, stl=None, *, roads=None, variable=False):
    left = name.startswith("left_")
    lay = assembly.layout(p, "left" if left else "right")
    r, o = shell.ball_cup_frame(p, lay)
    where = o + r @ np.array([p.ball_win_hw + 0.22, -7.4, 1.4])
    base_z = round(round((where[2] - p.foot_h) / p.layer) * p.layer, 3)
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
    from . import insert_audit
    zones = list(insert_audit.bands(p, lay, name))
    slot_layers = cap_fit_layers(archive, p) if name == "cap_fit_test" else []
    feeds = {} if name.endswith("_base") else None
    if roads is None:
        layers, support = _segments(archive, None, feeds=feeds)
    else:
        layers, feeds = roads
        support = 0  # counted once across the whole plate by _segments
    out = {"support_lines": support}
    if (name.endswith("_foot") or name == "seam_foot_fit_test") and roads is None:
        from . import pad_checks
        out["pad_bridge_ends"] = pad_checks.bridge_ends(layers, name, p)
        out["pad_interface_z"] = pad_checks.support_interfaces(layers, name, p)
    from . import rear_roads, satellite_roads
    out.update(rear_roads.adhesion(layers, None if variable else p.layer))
    out.update(rear_roads.inspect(layers, name, p, feeds=feeds))
    out.update(satellite_roads.inspect(layers, name, p))
    if name == "plate_key" or name.endswith(("_base", "_plate")):
        from . import plate_audit
        out.update(plate_audit.profile(layers, name, p, lay))
    if zones:
        out.update(insert_audit.inspect(zones,layers,p.layer))
    if name.endswith("_base"):
        from check import load_manifold
        shape = load_manifold(stl)[1] if stl is not None else archive_shape(archive)
        count, broken=shelf_roads(shape,layers,p,lay)
        if not count or broken:
            raise ValueError(f"高い側の受けが内壁に続いていない層 {broken[:6]}、調べた層 {count}")
        out["shelf_layers"]=count
    if left or name.endswith("_battery_roof"):
        from check import load_manifold

        shape = load_manifold(stl)[1] if stl is not None else archive_shape(archive)
        seats = ()
        if name == "left_plate":
            seam, low = shell.seat_levels(p)
            seats = [
                round((np.floor((w + p.seat_t) / p.layer + 1e-6) + 1) * p.layer, 3)
                for w in (seam, low - shell.SEAT_OVER)
            ]
        out.update(unsupported_walls(layers, seats, shape, p.layer, bezel=name == "left_base"))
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
    if name in ("left_control_frame", "latch_fit_test"):
        from .params import HEIGHT

        # The coupon keeps the negative-X hook at the first Y station.
        sites = [(sign, y) for y in p.latch_y for sign in (-1, 1)]
        if name == "latch_fit_test":
            sites = [(-1, p.latch_y[0])]
        # Include both the tapered root and the return up to the top layer.
        counts = [_walls(roads, (0, y), (sign * p.ball_win_hw, y))
                  for z, roads in layers.items() if z > HEIGHT for sign, y in sites]
        if not counts or min(counts) < 3:
            raise ValueError(f"{name} の留め爪の壁が3本未満です")
        out["latch_perimeters"] = min(counts)
    if name == "left_corner_module":
        from .fasteners import saddle_sites
        out["encoder_boss_perimeters"] = min(
            _walls(layers[8.0], (x + .1, y), (x + 3.6, y)) for x, y in saddle_sites(p)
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
        # Audit the rear beam through to its top skin. Its front ends at module z=19.5
        # where the encoder-board insertion path now opens to the dial side.
        counts = []
        end = p.encoder_back_z - 19.5
        for z in np.arange(p.layer, end + .01, p.layer):
            h = z - p.layer/2
            for x in (x0+p.encoder_lead_x, x0, x0-p.encoder_lead_x):
                face = shape.ray_cast((x, -top-.1, h), (x, -top+2., h))
                if not face:
                    raise ValueError("左押さえの横梁が2 mm以上欠けている")
                y = face[0].position[1]
                roads = layers[round(z, 3)]
                count = _walls(roads, (x, y-.08), (x, y+1.20), end_radius=.08)
                if z < end - .01:
                    counts.append(count)
                else:
                    # Bambu prints the exposed top as one perimeter and solid surface roads.
                    patch = rear_roads.ink(roads, np.array([x, y]), (x-1, y-1, x+1, y+2))
                    if not count or (g.rect(0., .60, .15, 1.0) - patch).area() > .005:
                        raise ValueError("押さえの横梁の上面が欠けている")
        out["encoder_crossbar_perimeters"] = min(counts)
    if name == "right_foot":
        rot, orig = fixtures.optical_frame(p)
        world = lambda x, y: ((orig + rot @ np.array([x, y, 20])) * [-1, 1, 1])[:2]
        y = fixtures.board_plane(p) + 4.4
        w = p.sensor_wh[0] / 2 - 2.0
        out["stand_perimeters"] = min(
            _walls(layers[20.0], world(s * w, y + 0.1), world(s * w, y - 1.2))
            for s in (-1, 1)
        )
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
    if name == "left_corner_module":
        from . import left_corner

        out["switch_first_layer_free_radius_mm"] = _clear(
            first, [np.array([k.u, k.v]) for k in left_corner.keys(p)]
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
    if name == "cap_fit_test":
        out["cap_fit_layers"] = {"count": len(slot_layers),
                                 "z_mm": [slot_layers[0], slot_layers[-1]] if slot_layers else []}
        out["cap_fit_posts"] = cap_fit_posts(layers, p, slot_layers)
    if name == "left_wheel":
        # The wheel is printed face down. Probe the annulus between
        # the D key and the sleeve halfway along the engagement.
        z = round(round((p.dial_t + p.dial_engagement / 2) / p.layer) * p.layer, 3)
        out["axle_free_radius_mm"] = _clear(layers[z], [np.array([2.25, 0.0])])
    if name in ("left_base", "right_base"):
        # Probe the full uninterrupted left window wall. The right
        # flange bears on a 45° chamfer, leaving material in front.
        from .params import WINDOW_HW, BEVEL_Z

        inset = 0.22
        half = p.ball_win_hw if left else WINDOW_HW
        depths = (.01, p.wall - .01) if left else (0.01, BEVEL_Z + inset - 0.01)
        tests = []
        for s in (-1, 1):
            x = s * (half + inset)
            q = []
            for depth in depths:
                y = (
                    base_z + p.foot_h - 0.1 - o[2] - r[2, 0] * x - r[2, 2] * depth
                ) / r[2, 1]
                pos = o + r @ np.array([x, y, depth])
                q.append(pos[:2] * ([1, 1] if left else [-1, 1]))
            tests.append(_walls(layers[base_z], *q))
        out["window_perimeters" if left else "flange_perimeters"] = min(tests)
    return out
