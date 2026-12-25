"""Measure the actual slicer paths at the dial, lens seats and strain relief."""

import zipfile

import numpy as np

from . import fixtures, geom as g
from .rear_roads import ink
from .toolpaths import _segments, _walls


def require(test, label):
    if not test:
        raise ValueError("造形線の不足または食い込み " + label)


def wall_loops(roads, centre, seam):
    """Find contiguous, closed extrusion paths enclosing one feature."""
    from shapely import Point, Polygon

    paths = []
    for a, b, width, kind in roads:
        if "wall" not in kind.lower():
            continue
        if not paths or np.linalg.norm(paths[-1][-1][1] - a) > 1e-5:
            paths.append([])
        paths[-1].append((a, b, width, kind))

    for path in paths:
        points = np.array([path[0][0], *(seg[1] for seg in path)])
        if len(points) < 4 or np.linalg.norm(points[0] - points[-1]) > seam:
            continue
        poly = Polygon(points)
        if poly.is_valid and poly.contains(Point(centre)):
            yield poly, min(seg[2] for seg in path), {seg[3] for seg in path}


def voice_webs(layers, p, bezel):
    """Probe both diagonals across the narrow part of the voice/click dividers."""
    from .params import HEIGHT

    # The webs widen below the click moat's gable. Sample to the start
    # of the tapered seat at 2 mm on the module, or the full bezel depth.
    depth = HEIGHT if bezel else 2.
    levels = [z for z in layers if z <= depth]
    require(levels and max(levels) == depth, "音声キーの仕切りの層")
    counts = []
    for z in levels:
        for sign in (-1, 1):
            for offset in (-.5, -.25, 0, .25, .5):
                a = (sign * (7.1 + offset), 10.2 + offset)
                b = (sign * (9.1 + offset), 8.2 + offset)
                n = _walls(layers[z], a, b, end_radius=.08)
                require(n >= 2, f"音声キーの仕切り z={z:g} mm、造形線 {n} 本")
                counts.append(n)
    return min(counts)


def window_walls(layers, p):
    """Verify every lip layer, including the transition back to 0.20 mm."""
    from . import left_corner
    from .params import HEIGHT

    levels = sorted(z for z in layers if z <= HEIGHT)
    expected = [.2 + .08 * i for i in range(11)] + [1.2, 1.4, 1.6]
    require(len(levels) == len(expected) and np.allclose(levels, expected), "八角枠の可変積層")
    previous = None
    counts = []
    for z in levels:
        paths = wall_loops(layers[z], (p.dial_x, p.dial_y), 1e-5)
        loops = sorted(paths, key=lambda q: q[0].area)
        label = f"ドラムの窓 z={z:g} mm"
        require(loops and "Outer wall" in loops[0][2], label)
        # Check the two ribs between the drum slot and the clicks.
        edge = p.dial_w / 2 + p.dial_slot_gap
        k = left_corner.clicks(p)[0]
        far = abs(k.u) - k.cap_d / 2 - p.control_clearance
        for sign in (-1, 1):
            for y in (-18., k.v, 0.):
                n = _walls(layers[z], (sign * (edge - .1), y), (sign * (far + .1), y), end_radius=.08)
                require(n >= 2, label + f" クリックとの間の造形線 {n} 本")
                counts.append(n)
        poly, width, _ = loops[0]
        if previous is not None:
            # New material may overhang the last layer by less than one mean bead.
            require(poly.contains(previous.buffer(-(width + last_width) / 2)), label + " 前層との重なり")
        previous, last_width = poly, width
    return min(counts)


def tooth_walls(layers, feeds, p):
    """The slicer's 0.06 mm seam is smaller than the width of one bead."""
    pitch = 2 * np.pi / p.dial_teeth
    count = round(p.dial_w / p.layer)
    for i in range(1, count + 1):
        z = round(i * p.layer, 3)
        middle = z - p.layer / 2
        inset = max(0., p.dial_edge - middle, p.dial_edge - (p.dial_w - middle))
        loops = wall_loops(layers[z], (0., 0.), .065)
        outer = [poly for poly, width, kinds in loops if "Outer wall" in kinds and width > .065]
        # Above the web the bore, the hub and the inside of the rim are outer walls too.
        require(outer, f"ドラム外周 z={z:g} mm")
        xy = np.asarray(max(outer, key=lambda q: q.area).exterior.coords)
        indices = np.rint(np.arctan2(xy[:, 1], xy[:, 0]) / pitch).astype(int) % p.dial_teeth
        peaks = np.zeros(p.dial_teeth)
        np.maximum.at(peaks, indices, np.linalg.norm(xy, axis=1))
        require(peaks.min() > p.dial_d / 2 - inset - .30, f"ドラムの山先 z={z:g} mm")
    for feature, upper in (("Outer wall", 25.), ("Inner wall", 30.)):
        speeds = [v for z, roads in layers.items() for road, v in zip(roads, feeds[z], strict=True)
                  if road[3] == feature]
        require(speeds and min(speeds) >= 24.99 and max(speeds) <= upper + .01, "ドラムの壁速度")
    return count


def hub(lines, p, ceiling):
    roads = ink(lines, np.zeros(2), (-4,-5,4,5))
    slit = g.rect(0, 0, .04, 9)
    if ceiling:
        require((slit - roads).area() < .002, "ドラム穴の天井")
        return
    cuts = sorted(q.bounds()[1::2] for q in (roads ^ slit).decompose() if q.area() > .005)
    require(len(cuts) == 3, "ドラムのハブと中央突起")
    flats = cuts[1][1], cuts[2][0]
    require(abs(flats[0] - (p.dial_flat_y-p.dial_inner_flat_gap)) < .02
            and abs(flats[1] - (p.dial_outer_flat_y+p.dial_flat_gap)) < .02, "ドラム内外のD面")
    return flats


def press_fit(layers, name, p, rep):
    """Measure both contact layers, all three pads and the intervening circular wall."""
    from . import dial_fit as fit, left_corner as c

    x, y, base = 0., 0., p.dial_t
    target = p.dial_rib_tip_d
    wall = p.dial_axle_d + 2 * p.dial_radial_gap
    pad_layers, values, diameters = [], [], []
    for index in range(1, round(p.dial_engagement / p.layer) + 1):
        z = round(base + index * p.layer, 3)
        lines = layers[z]
        material = ink(lines, np.array([x, y]), (x-5, y-5, x+5, y+5))
        tips, walls = fit.diameters(material)
        diameters.extend(walls)
        label = f"{name} 軸穴 z={z:g} mm"
        require(np.max(abs(walls - wall)) < .020, label + " 丸面")
        if not c.PAD_START < z - base - p.layer/2 < c.PAD_START + c.PAD_LENGTH:
            require(np.max(abs(tips - wall)) < .025, label + " 接触帯の外")
            continue
        require(np.max(abs(tips - target)) < .015 and walls.min() - tips.max() > .07,
                f"{label} 圧入パッド Ø{target:.2f} {tips}")
        for a in np.radians(c.RIB_ANGLES):
            u = np.array([np.cos(a), np.sin(a)])
            centre = np.array([x, y])
            require(_walls(lines, centre+2.65*u, centre+4.7*u) >= 2, label + " 外周2本")
        pad_layers.append(material)
        values.extend(tips)
    require(len(pad_layers) == 2, f"{name} 圧入帯の層数")
    low, high = min(values), max(values)
    forces = [fit.insertion_force(pad_layers, d, p.layer) for d in fit.shaft_sizes(p)]
    require(high < min(fit.shaft_sizes(p)) and 0 < min(forces) and max(forces) < 40.,
            f"{name} 締め代または推定圧入力 {forces}")
    result = dict(bore_mm=np.round([min(diameters), max(diameters)], 5).tolist(),
                  target=target, min_mm=round(float(low), 4), max_mm=round(float(high), 4),
                  force_N=[round(float(load), 2) for load in forces])
    if rep is not None:
        rep.add(f"- {name} 圧入パッド3か所×2層。設計 Ø{target:.2f}、造形線 Ø{low:.4f}〜{high:.4f} mm。"
                f"推定圧入力 {result['force_N']} N。")
    return [result]


def lens(lines, p):
    # Invert the print reflection and project onto the optical section.
    rot, org = fixtures.optical_frame(p)
    mirror = np.diag([-1, 1])
    origin = mirror @ (org[:2] + rot[:2,1]*fixtures.board_plane(p))
    axes = mirror @ rot[:2,:2] @ np.diag([1, -1])
    roads = ink(lines, origin, (*origin-15, *origin+15))
    paths = roads.transform(np.column_stack([axes.T, [0., 0.]]))
    for x in (-4.66, 6.55):
        require((g.rect(x, 3.65, 1., .2) - paths).area() < .01, "レンズの受け段")
    gate = g.rect(1.15, 1.7, 13.60, 3.2)
    require((paths ^ gate).area() < .0001, "レンズのゲート逃げ")


def inspect(layers, name, p, rep=None):
    """The optional replay corrupts individual layers in memory, never the archive."""
    def boundary(label, probe, lines):
        if rep is None:
            return
        try:
            probe(lines)
        except ValueError:
            rep.add(f"- 造形線の境界試験　{name} {label}　検出")
        else:
            rep.expect(False, "造形線の改変を見逃し " + label)

    if rep is not None and name == "left_wheel":
        from . import left_corner as c
        base = p.dial_t
        first = round(base + c.PAD_START + p.layer, 3)
        erased = layers | {first: layers[round(first - p.layer, 3)]}
        boundary("圧入パッドの1層を丸面に置換", lambda q: press_fit(q, name, p, None), erased)

    if name == "left_wheel":
        last = round(p.dial_t + p.dial_engagement, 3)
        hub(layers[p.dial_t], p, True)
        flats = [hub(layers[round(z, 3)], p, False)
                 for z in np.arange(p.dial_t+p.layer, last+p.layer/2, p.layer)]
        require(max(layers) == round(p.dial_w, 3), "ドラムの幅")
        boundary("先端の空洞を天井層で埋める", lambda q: hub(q, p, False), layers[p.dial_t])
        boundary("天井を開口する", lambda q: hub(q, p, True), layers[last])
        return {"dial_flats_mm": np.round(flats[-1], 3).tolist(), "hub_layers": len(flats),
                "pads": press_fit(layers, name, p, rep)}
    if name not in ("left_foot", "right_foot"):
        return {}
    left = name.startswith("left")
    sign = 1 if left else -1
    out = {}
    # Through-wall road counts at the solder relief, the board pocket and the negative lead.
    for key, a, b, top in (("BAT+", (23.6,35), (25.2,35), 10.2),
                           ("BAT-", (18,-33.8), (18,-32.3), 10.6),
                           ("lug", (13.9,35), (15.5,35), 7.2)):
        def count(lines):
            n = _walls(lines, (sign*a[0],a[1]), (sign*b[0],b[1]), end_radius=.08)
            require(n >= 2, f"{key} のガイド壁")
            return n
        samples = [count(layers[round(z,3)]) for z in np.arange(5.8,top+.01,p.layer)]
        boundary(f"{key} の壁を除去", count, [])
        out[key] = dict(walls=min(samples), layers=len(samples))
    if not left:
        for dz in (-3., 0., 3.):
            level = round(np.ceil((p.ball_z+dz)/p.layer)*p.layer, 3)
            lens(layers[level], p)
        boundary("レンズ受け段の欠落", lambda q: lens(q, p), [])
        out["lens_sections"] = 3
    return out


def replay(rep, folder, p):
    for name in ("left_wheel", "left_foot", "right_foot"):
        with zipfile.ZipFile(folder / (name+".3mf")) as archive:
            layers, _ = _segments(archive, {round(i*p.layer,3) for i in range(1, 300)})
        values = inspect(layers, name, p, rep)
        if name == "left_wheel":
            inner, outer = values["dial_flats_mm"]
            rep.add(f"- ドラムのハブは{values['hub_layers']}層。内外のD面は y={inner:.3f}／{outer:.3f} mm。")
        else:
            for key in ("BAT+", "BAT-", "lug"):
                q = values[key]
                rep.add(f"- {name} {key} の壁は{q['layers']}層で最小{q['walls']}本。")
