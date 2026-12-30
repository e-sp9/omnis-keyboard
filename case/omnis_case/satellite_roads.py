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


def corner_pins(layers, p):
    """Compare both complete bead envelopes to the seven-layer fit coupon."""
    from shapely import Point
    target = [1.309] * 4 + [1.242, 1.106, .972]
    profiles = []
    for centre in p.corner_locators:
        profile = []
        for i, expected in enumerate(target, 1):
            z = round(p.corner_datum + p.layer * i, 3)
            roads = [(a, b, w, kind) for a, b, w, kind in layers.get(z, ())
                     if min(np.linalg.norm(a - centre), np.linalg.norm(b - centre)) < 1]
            require(roads, f"04L 位置決めピン {centre} Z={z}")
            diameter = max(2 * np.linalg.norm(pt - centre) + w for a, b, w, _ in roads for pt in (a, b))
            require(abs(diameter - expected) < .005 and
                    any(wall_loops(roads, centre, .15)), f"04L 位置決めピン {centre} Z={z} 外径 {diameter:.4f}")
            from .roof_audit import ink
            section = ink(roads)
            require(section.geom_type == "Polygon" and not section.interiors and section.contains(Point(centre)),
                    f"04L 位置決めピン {centre} Z={z} 中空または孤立")
            profile.append(float(diameter))
        profiles.append(profile)
    return profiles


def voice_webs(layers, p, bezel):
    """Probe both diagonals across the narrow part of the voice/click dividers."""
    from .params import HEIGHT

    # The webs widen below the click moat's gable. Sample to the start
    # of the tapered seat at 2 mm on the module, or the full bezel depth.
    depth = HEIGHT if bezel else 2.
    levels = [z for z in layers if z <= depth]
    require(levels and max(levels) == depth, "音声キーの仕切りの層")
    from . import left_corner
    keys = {k.name:k for k in left_corner.keys(p)}
    counts = []
    for z in levels:
        for name in ("click1",):
            k = keys[name]
            for x, y in ((k.u, (k.v+keys[name[:-1]+"2"].v)/2),
                         (np.sign(k.u)*9., (k.v+keys["voice"].v)/2)):
                for offset in (-.5, -.25, 0, .25, .5):
                    a, b = (x+offset, y-1.6), (x+offset, y+1.6)
                    n = _walls(layers[z], a, b, end_radius=.08)
                    require(n >= 2, f"キー間の仕切り x={x} y={y} z={z:g} mm、造形線 {n} 本")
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
            for y in (-18., 2., 0.):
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
        inset = max(0., p.dial_edge - middle, 1.60 - (p.dial_w - middle))
        loops = wall_loops(layers[z], (0., 0.), .065)
        outer = [poly for poly, width, kinds in loops if "Outer wall" in kinds and width > .065]
        # Above the web the bore, the hub and the inside of the rim are outer walls too.
        require(outer, f"ドラム外周 z={z:g} mm")
        xy = np.asarray(max(outer, key=lambda q: q.area).exterior.coords)
        indices = np.rint(np.arctan2(xy[:, 1], xy[:, 0]) / pitch).astype(int) % p.dial_teeth
        peaks = np.zeros(p.dial_teeth)
        np.maximum.at(peaks, indices, np.linalg.norm(xy, axis=1))
        require((peaks.min() if inset < p.dial_knurl else np.linalg.norm(xy,axis=1).min()) > p.dial_d / 2 - inset - .30, f"ドラムの山先 z={z:g} mm")
    for feature, upper in (("Outer wall", 25.), ("Inner wall", 30.)):
        speeds = [v for z, roads in layers.items() for road, v in zip(roads, feeds[z], strict=True)
                  if road[3] == feature]
        require(speeds and min(speeds) >= 24.99 and max(speeds) <= upper + .01, "ドラムの壁速度")
    return count


def hub(lines, p, ceiling):
    roads = ink(lines, np.zeros(2), (-4,-5,4,5))
    # Stay inside the annular thrust face (7.50 mm ID). Its infill can have
    # a separate fourth trace beyond the D socket. Gauge the full ceiling.
    slit = g.rect(0, 0, .04, 9 if ceiling else 7.30)
    if ceiling:
        require((slit - roads).area() < .002, "ドラム穴の天井")
        return
    cuts = sorted(q.bounds()[1::2] for q in (roads ^ slit).decompose() if q.area() > .005)
    require(len(cuts) == 3, "ドラムのハブと中央突起")
    flats = cuts[1][1], cuts[2][0]
    require(abs(flats[0] - (p.dial_flat_y-p.dial_inner_flat_gap)) < .02
            and abs(flats[1] - (p.dial_outer_flat_y+p.dial_flat_gap)) < .02, "ドラム内外のD面")
    return flats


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

    if name in ("left_corner_bridge", "left_corner_latch"):
        return {"m2_clearance_mm": lock_clearance(layers, p, name)}
    if name == "left_corner_module":
        return {"corner_pin_diameters_mm": corner_pins(layers, p)}
    if name == "left_wheel":
        last = round(p.dial_t + round(p.dial_engagement/p.layer)*p.layer, 3)
        hub(layers[p.dial_t], p, True)
        flats = [hub(layers[round(z, 3)], p, False)
                 for z in np.arange(p.dial_t+p.layer, last+p.layer/2, p.layer)]
        require(max(layers) == round(p.dial_w, 3), "ドラムの幅")
        boundary("先端の空洞を天井層で埋める", lambda q: hub(q, p, False), layers[p.dial_t])
        boundary("天井を開口する", lambda q: hub(q, p, True), layers[last])
        return {"dial_flats_mm": np.round(flats[-1], 3).tolist(), "hub_layers": len(flats)}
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


def bezel_webs(layers, p):
    """Use actual extrusion widths at every height, including each rear tongue."""
    from . import left_sections, roof_audit
    from .params import HEIGHT

    levels = [.2 + .08*i for i in range(11)] + list(np.arange(1.2, 21.41, .2))
    require(np.array_equal(sorted(layers), np.round(levels, 3)), "八角枠の欠層")
    widths = [left_sections.bezel_width(roof_audit.ink(roads), p, z)
              for z, roads in layers.items()]
    return dict(layers=len(widths), minimum_mm=round(min(widths), 4))


def lock_clearance(layers, p, name):
    """Distance to the deposited envelope over the full swept M2 axis, including slot ends."""
    import shapely as sh
    from . import upper_lock as lock
    from .roof_audit import ink

    if name == "left_corner_bridge":
        seats = [sh.Point(-x, y - 20) for x, y in p.corner_screws]
        neck = lock.REAR - lock.BOSS_TOP - .48
        group = [ink(roads) for z, roads in layers.items() if z < neck + p.layer / 2]
        widths = [2 * min(section.distance(pt) for section in group) for pt in seats]
        for section in group:
            for pt in seats:
                require(section.distance(pt) < 1.3, "M2通し穴の周壁")
    else:
        # The bolt is horizontal in print space. Intersect its grip with every
        # printed slab, then combine the lateral gap with the slab's vertical offset.
        grip = sh.LineString([(0, 2.8 - lock.KEY_GRIP), (0, 2.8)])
        low, high = [lock.KEY_BOLT[1] - lock.tail_y() - y for y in reversed(lock.TRAVEL)]
        radii = []
        bottom = 0.
        for z, lines in sorted(layers.items()):
            dz = max(low - z, bottom - high, 0.)
            bottom = z
            section = ink(lines)
            if not dz:
                require(section.distance(grip) < 1.4, "M2長穴の周壁")
            radii.append(np.hypot(section.distance(grip), dz))
        widths = [float(2 * min(radii))]
    require(min(widths) >= 2.20, f"M2の有効幅 {widths}")
    return widths
