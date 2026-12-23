"""Measure printed bayonet profiles and wall support on the distributed projects."""

from collections import Counter, defaultdict
import numpy as np
import shapely as sh
from . import bezel_support as ceiling, roof_audit, ceramic_roads
from .ceramic_checks import RIM_MIN
from .bezel import (
    START, TURN, BEAM_R, BEAM_H, PRELOAD, LEDGE, ROOT, FOLLOWER, SHOULDER,
    STOP, SHOE, REVEAL, LIP_Y, aperture, g, DEPTH, FLANGE_FACES, BACK, GAUGE_Z, HEIGHT,
)

CUPS = {"ball_bezel_fit_cup": GAUGE_Z, "right_ball_cup": BACK}
FACE = "right_ball_bezel"
LATCH_PARTS = {*CUPS, FACE}


def face_beads(layers, part):
    if part != FACE:
        return {}
    height = HEIGHT
    edge = g.grow(aperture(), 0.4).to_polygons()[0]
    points = sh.points((edge + np.roll(edge, 1, axis=0)) * [-0.5, 0.5])
    step = sorted(layers)[sorted(layers).index(height) - 1]
    assert np.isclose(height - step, REVEAL)
    for z in (step, height):
        ink = roof_audit.ink(layers[z])
        assert np.all(sh.covers(ink, points) == (z == step))
    lines, widths = roof_audit.geometry(layers[height])
    return dict(
        reveal_mm=round(height - step, 3),
        inscribed_lip_r_mm=float(
            (sh.distance(sh.Point(0, LIP_Y), lines) - widths).min()
        ),
    )


def air_runs(roads, below, interface=()):
    """Sample each G-code road, including the chords of G2/G3 arcs.
    A run can continue around bends and across successive extrusion commands.
    """
    from PIL import Image, ImageDraw

    pitch = 0.025
    ends = np.array([r[:2] for r in roads + below], dtype=float)
    origin = ends.min(axis=(0, 1)) - 1
    size = tuple(np.ceil((ends.max(axis=(0, 1)) - origin + 1) / pitch).astype(int))
    img = Image.new("L", size)
    draw = ImageDraw.Draw(img)
    for a, b, w, _ in below + list(interface):
        x, y = (a - origin) / pitch
        u, v = (b - origin) / pitch
        r = w / (2 * pitch)
        draw.line((x, y, u, v), fill=1, width=round(2 * r))
        for i, j in ((x, y), (u, v)):
            draw.ellipse((i - r, j - r, i + r, j + r), fill=1)
    raster = np.asarray(img)
    points, idx, step = roof_audit.samples(roads, 0.05)
    a, b = ends[: len(roads)].transpose(1, 0, 2)
    normal = (b - a)[:, ::-1] * [1, -1]
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    half = normal * np.array([r[2] for r in roads])[:, None] / 2
    external = np.array([r[3] in ("Outer wall", "Overhang wall") for r in roads])[idx]
    eligible = np.array([r[3] != "Bridge" for r in roads])[idx]
    count = np.zeros(len(points), dtype=np.uint8)
    required = np.where(external, 3, 1)
    offsets = np.linspace(-0.95, 0.95, 9)
    for f in offsets:
        # Once supported, fill needs no further probes. Perimeters
        # require at least three of nine samples across the bead.
        where = np.flatnonzero(eligible & (count < required))
        if not len(where):
            break
        x, y = ((points[where] + f * half[idx[where]] - origin) / pitch).astype(int).T
        count[where] += raster[y, x]
    # A raster edge can move by a pixel. Before flagging an air run
    # intersect the same nine points with the original round-ended beads.
    dry = np.flatnonzero(eligible & (count == 0))
    if len(dry):
        probes = points[dry, None] + half[idx[dry], None] * offsets[None, :, None]
        q = probes.reshape(-1, 2)
        supported = ~roof_audit.unsupported(
            q, np.zeros(len(q)), below + list(interface)
        )
        count[dry] = supported.reshape(-1, 9).sum(axis=1)
    for low, mask in (
        (False, eligible & (count == 0)),
        (True, external & (count <= 2)),
    ):
        for run in runs(mask, idx, a, b):
            kinds = [roads[j][3] for j in idx[run]]
            gap = sum(d for kind, d in zip(kinds, step[run]) if kind == "Gap infill")
            yield (
                low,
                " + ".join(dict.fromkeys(kinds)),
                float(step[run].sum()),
                points[run[0]].round(3).tolist(),
                float(gap),
            )


def runs(air, idx, a, b):
    ids = np.flatnonzero(air)
    if not len(ids):
        return
    cut = np.diff(ids) != 1
    i, j = idx[ids[:-1]], idx[ids[1:]]
    cut |= (i != j) & (np.linalg.norm(b[i] - a[j], axis=1) > 0.001)
    yield from np.split(ids, np.flatnonzero(cut) + 1)


def air_check(layers, supports):
    """Audit every non-bridge extrusion, including fill, in deposition order."""
    totals = Counter()
    longest = {}
    by_z = Counter()
    failures = []
    weak = {"mm": 0.0}
    last = 0
    for z, roads in sorted(layers.items()):
        if last:
            # Manual supports use asynchronous Zs and a breakaway top gap.
            # Credit only actual interface roads, never the enforcer box.
            land = [
                r
                for h, lines in supports.items()
                if 0.199 <= last - h <= 0.321
                for r in lines
                if r[3] == "Support interface"
            ]
            for low, feature, length, xy, gap in air_runs(roads, layers[last], land):
                if low:
                    if length > weak["mm"]:
                        weak = {"mm": length, "z": z, "xy": xy, "feature": feature}
                    if length > 2.0 + 1e-8:
                        failures.append(
                            {"low_support": feature, "z": z, "xy": xy, "mm": length}
                        )
                    continue
                totals[feature] += length
                by_z[z] += length
                if feature not in longest or length > longest[feature]["mm"]:
                    longest[feature] = {"mm": length, "z": z, "xy": xy}
                if length > 1.0 + 1e-8 or gap > 0.3 + 1e-8:
                    failures.append(
                        {
                            "z": z,
                            "feature": feature,
                            "xy": xy,
                            "mm": length,
                            "gap_mm": gap,
                        }
                    )
        last = z
    return {
        "total_mm": round(sum(totals.values()), 4),
        "by_feature_mm": {k: round(v, 4) for k, v in totals.items()},
        "longest": longest,
        "by_z_mm": {z: round(v, 4) for z, v in by_z.items()},
        "longest_under_25pct": weak,
        "passed": not failures,
        "failures": failures[:10],
    }


def ceiling_check(part, layers, supports, feeds, gcode, brim):
    """Check sustained weak wall runs independently of the nine-point air test."""
    rows = []
    failures = []
    levels = sorted(layers)
    travel = defaultdict(list)
    if part == "ball_bezel_fit_cup":
        for z, distance in ceiling.flat_travel(gcode):
            travel[z].append(distance)
        if travel.keys() - layers.keys():
            failures.append("travel outside model layers")
    for index, z in enumerate(levels):
        roads = layers[z]
        threshold = 0.60 if part in CUPS and z > 8 else 0.50
        row = dict(layer=index + 1, z=z, threshold=threshold)
        if index:
            prev = levels[index - 1]
            land = [
                r
                for h, lines in supports.items()
                if 0.199 <= prev - h <= 0.321
                for r in lines
                if r[3] == "Support interface"
            ]
            length, low = ceiling.layer(roads, layers[prev] + land, threshold, runs)
            row.update(weak_mm=round(length, 4), min_fraction=low)
            # The trial must pass at every sample, even a single short chord.
            if part == "ball_bezel_fit_cup":
                weak = low is None or low < threshold - 1e-8
            else:
                weak = length > (1 if part in CUPS else 2) + 1e-8
            if weak:
                failures.append(
                    f"wall contact below {threshold:.0%} at Z={z} for {length:.3f} mm"
                )
            if part in CUPS and 12.5 <= z <= BACK + 0.1:
                row.update(ceiling.section(roads, layers[prev], z - prev))
            if part == "ball_bezel_fit_cup" and z >= 27:
                row.update(ceiling.section(roads, layers[prev], z - prev, 10))
                # Both ribs must leave the central strip open, including the
                # bead ends. A chord crossing X=0 fails even with both ends clear.
                if any(
                    min(a[0], b[0]) < 10 + w / 2 and max(a[0], b[0]) > -10 - w / 2
                    for a, b, w, _ in roads
                ):
                    failures.append(f"closed gauge at Z={z}")
                if any(kind == "Bridge" for *_, kind in roads):
                    failures.append(f"bridge above bowl at Z={z}")
        if part in LATCH_PARTS:
            row.update(ceiling.bridges(index, levels, layers, feeds))
            if row.get("bridge_count") and (
                part in CUPS
                or row["bridge_mm"] >= 6
                or row["bridge_speed"] > 25.01
                or row["over_bridge_speed"] > 80.01
                or row["over_bridge_fill_speed"] > 75.01
            ):
                failures.append(f"unsafe bridge at Z={z}")
        if travel[z]:
            row["flat_mm"] = max(travel[z])
            row["flat_1mm"] = sum(v >= 1 for v in travel[z])
            if row["flat_1mm"]:
                failures.append(f"flat travel at Z={z}")
        rows.append(row)
    stats = {
        "checked_layers": len(rows),
        "longest_weak": max(rows, key=lambda row: row.get("weak_mm", -1)),
        "flat_1mm": sum(r.get("flat_1mm", 0) for r in rows),
        "max_flat_mm": max(r.get("flat_mm", 0) for r in rows),
        "bridges": [r for r in rows if r.get("bridge_count")],
    }
    if part != "ball_bezel_fit_cup":
        del stats["flat_1mm"], stats["max_flat_mm"]
    if part in CUPS:
        stats["bowl_back"] = [r for r in rows if "radius_mm" in r][-1]
        stats["first_layer_mm2"] = roof_audit.ink(layers[0.2]).area
        if brim:
            edge = roof_audit.ink(brim)
            stats["brim_mm2"] = edge.area
            stats["brim_gap_mm"] = edge.distance(roof_audit.ink(layers[0.2]))
            if edge.distance(sh.Point(0, 0)) < 28 or stats["brim_gap_mm"] < 0.09:
                failures.append("brim touches the part or enters the bore")
        else:
            failures.append("no outer brim")
        z = np.array(levels[1:])
        height = np.where((z > 19.6) & (z <= 20.8), 0.08, 0.20)
        if abs(max(levels) - CUPS[part]) > 0.06 or not np.allclose(
            np.diff(levels), height
        ):
            failures.append("wrong cup layer heights")
    if part == "ball_bezel_fit_cup":
        stats["gauge_tip"] = rows[-1]
        for name, band in (
            ("lower", [r for r in rows[1:] if r["z"] <= 8]),
            ("upper", [r for r in rows if r["z"] > 8]),
            ("gauge", [r for r in rows if r["z"] > 27]),
        ):
            stats[f"weakest_{name}"] = min(band, key=lambda r: r["min_fraction"] or 0)
        z = min(levels, key=lambda h: abs(h - 20))
        stats["root_components"] = ceramic_roads.gauge_backbone(roof_audit.ink(layers[z]), z)
    stats.update(passed=not failures, failures=failures)
    return stats, rows


def profile_paths(gcode, labels):
    """Refine only the mating layers. Keep production toolpath checks unchanged."""
    paths = defaultdict(lambda: defaultdict(list))
    for _, z, label, kind, width, _, start, end, args, command in ceiling.moves(gcode):
        if z > HEIGHT + DEPTH:
            break
        if args.get("E", 0) <= 0 or kind in ("Brim", "Skirt"):
            continue
        part, offset = labels[label]
        height = HEIGHT if part == FACE else 0
        if not height < z <= height + DEPTH:
            continue
        xy = np.array([start[:2], end[:2]]) - offset
        if command in ("G2", "G3"):
            ij = np.array([args.get("I", 0), args.get("J", 0)])
            sweep = ceiling.arc_sweep(start, end, args, command)
            radius = np.linalg.norm(ij)
            n = max(1, int(np.ceil(abs(sweep) * radius / 0.05)))
            a = np.arctan2(*(-ij[::-1])) + np.linspace(0, sweep, n + 1)
            xy = xy[0] + ij + radius * np.column_stack((np.cos(a), np.sin(a)))
        elif np.array_equal(*xy):
            continue
        paths[part][round(z, 3)].append((sh.LineString(xy), width / 2))
    return paths


def profiles(layers, part):
    """Read both partners from the print plane, including rounded corners.

    Sample the bearing every 0.05 degree and the cam every 0.01 degree.
    In the cup the lug travels clockwise. In the bezel frame the stationary
    spring tip travels in the opposite direction.
    """
    if part not in CUPS and part != FACE:
        return {}
    face = part == FACE
    height = HEIGHT if face else 0

    def edge(z, angles, lo=27.1, hi=31.0, outer=face, starts=START):
        lines, width = zip(*layers[round(height + z, 3)])
        beads = sh.buffer(lines, width, quad_segs=64)
        a = np.radians(np.add.outer(starts, angles).ravel())
        u = np.stack((-np.cos(a), np.sin(a)), axis=1)
        rays = sh.linestrings(np.stack([u * lo, u * hi], axis=1))
        i, j = sh.STRtree(beads).query(rays, predicate="intersects")
        xy, q = sh.get_coordinates(
            sh.intersection(rays[i], beads[j]), return_index=True
        )
        e = np.full(len(u), lo if outer else hi, dtype=float)
        (np.maximum if outer else np.minimum).at(e, i[q], np.linalg.norm(xy, axis=1))
        return e.reshape(len(starts), -1)

    def scan(first, last, angles):
        return (
            np.array([edge(i / 5, angles) for i in range(first, last + 1)])
            .round(6)
            .tolist()
        )

    def grid(lo, hi):
        return np.arange(round(lo * 20), round(hi * 20) + 1) / 20

    # The same physical height has the same layer number in both parts.
    tooth = grid(SHOULDER[0] + (TURN if face else 0), SHOULDER[1] + TURN)
    shoe = np.arange(1200, 1901 + (TURN * 100 if face else 0)) / 100
    # Resolve the nearly radial end wall separately from the conical seat.
    stop = STOP + np.arange(-250, 251) / 1000
    report = dict(
        bearing=scan(8, 18, tooth),
        stop=scan(8, 18, stop),
        tip=scan(1, 6 if face else 5, shoe),
    )
    if face:
        assert np.isclose(max(layers) - height, DEPTH)
        # Require the whole load surface and its transition to the cam.
        a = grid(SHOE[0] + TURN + 0.65, SHOE[1] + TURN - 0.65)
        assert edge(PRELOAD, a).min() > LEDGE - 0.08
        assert edge(PRELOAD + 0.2, a).max() < LEDGE - 0.1
        # Also bound cam preload at the far edge of the stop tolerance.
        report["past_stop"] = scan(2, 6, shoe[:701] - 0.005)
        report["shoe_z"] = PRELOAD
        return report
    # Keep first-layer taper in both section moments. Verify that the
    # clearance slot between the leaf and housing actually prints open.
    stations = grid(ROOT + 1.7, FOLLOWER[0] - 1.2)
    widths = []
    gaps = []
    for i in range(1, round(BEAM_H * 5) + 1):
        inner = edge(i / 5, stations)
        outer = edge(i / 5, stations, BEAM_R - 0.1, 30.25, True)
        gap = edge(i / 5, stations, 30.25, 31.0) - outer
        assert gap.min() > 0.45 and np.min(outer - inner) > 1.1
        gaps.append(float(gap.min()))
        widths.append((outer - inner).mean(axis=1).round(5).tolist())
    assert edge(BEAM_H + 0.2, stations).min() > 30.5
    report.update(widths=widths, slots_mm=gaps)
    if part == "right_ball_cup":
        faces, _, radii = zip(*FLANGE_FACES)
        land = {
            z: (edge(z, [0], 28, 31, True, faces).ravel() - radii).round(4).tolist()
            for z in (0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2)
        }
        assert np.max(np.diff(list(land.values()), axis=0)) <= 0.205
        assert min(land[1.8]) > 0.78 and min(land[2.2]) > 1.06
        report["flange_edges_mm"] = land
    else:
        edge_xy = g.grow(aperture(), 0.4).to_polygons()[0]
        points = sh.points((edge_xy + np.roll(edge_xy, 1, axis=0)) * [-0.5, 0.5])
        assert sh.covers(sh.union_all(sh.buffer(*zip(*layers[0.2]))), points).all()
        report["rim_edges"] = len(points)
    return report




def lip_clearance(layers):
    # Inscribe a circle in the actual inner edge at every Z. Translate
    # the centre offset through the full turn. With both offsets along
    # Y, the maximum XY error is at one of the two angular endpoints.
    from . import bezel as cad
    from .bezel_checks import sphere, MAX

    centre = cad.C + sphere(MAX)[1]
    height = HEIGHT
    dz = []
    dr = []
    for z, roads in layers.items():
        lines, radius = roof_audit.geometry(roads)
        y = cad.LIP_Y if z <= height else 0.0
        edge = (sh.distance(sh.Point(0, y), lines) - radius).min()
        offset = max(
            np.linalg.norm(centre[:2] - cad.g.rot_z(a)[:2, :2] @ [0, y])
            for a in (-cad.TURN, 0)
        )
        dr.append(edge - offset)
        dz.append(centre[2] + height - z)

    def bound(push):
        return np.hypot(dr, np.asarray(dz) - push).min() - MAX

    roof_audit.require(bound(0) >= .44 and bound(.4) > .25,
                       "Insufficient swept lip clearance")
    return float(bound(0))


def audit(objects, supports, brim, gcode):
    from .bezel_checks import sliced_mechanics

    labels = {label: (part, origin) for label, (part, origin, *_) in objects.items()}
    paths = profile_paths(gcode, labels)
    cup_layers, = [layers for part, _, layers, _ in objects.values() if part in CUPS]
    clips, seats = ceramic_roads.clips(cup_layers)
    positions = [position for _, position, _, _ in seats]
    parts = {}
    for part, origin, layers, feeds in objects.values():
        local = [(a - origin, b - origin, w, kind) for a, b, w, kind in brim]
        stats, _ = ceiling_check(part, layers, supports, feeds, gcode, local)
        air = air_check(layers, supports)
        roof_audit.require(stats["passed"] and air["passed"], str(stats["failures"] + air["failures"]))
        parts[part] = dict(layers=len(layers), air_mm=air["total_mm"],
                           weak_mm=stats["longest_weak"]["weak_mm"])
        clearance = ceramic_roads.gaps(layers, part == FACE, positions)
        parts[part]["sphere_gaps"] = clearance
        roof_audit.require(min(clearance["worst_mm"]) > 0, f"Locked pinch: {part} {clearance}")
        if part in CUPS:
            roof_audit.require(min(clearance["seated_mm"] + clearance["raised_mm"]) >= RIM_MIN,
                               f"Socket rim too close: {clearance}")
            parts[part]["clips"] = clips
            parts[part]["focus_mm"] = [[lens, pcb] for _, _, lens, pcb in seats]
            parts[part]["brim_gap_mm"] = stats["brim_gap_mm"]
            roof_audit.require(stats["brim_gap_mm"] < .25, "Cup brim too far away")
        else:
            roof_audit.require(roof_audit.ink(local).distance(roof_audit.ink(layers[.2])) > 5,
                               "Brim near bezel")
            parts[part].update(face_beads(layers, part), clearance_mm=lip_clearance(layers))
    cup_name, = CUPS.keys() & parts.keys()
    cup, face = (profiles(paths[part], part) for part in (cup_name, FACE))
    m = sliced_mechanics(cup, face)
    low, high = min(m["stop_radial_lower_bound_mm"]), max(m["locked_radial_mm"])
    roof_audit.require(.027 <= low <= high <= .031 and m["lock_bias_Nmm"] > 0,
                       f"Cam outside lock range: {low}..{high}")
    # Positive bias all the way into hard contact leaves no free rotation.
    return dict(components=parts, preload_N=m["preload_total_N"], release_Nmm=m["release_Nmm_by_mu"],
                axial_play_mm=m["free_play_mm"], free_rotation_deg=m["free_rotation_deg"], strain_pct=m["peak_strain_pct"],
                cam_mm=[low, high], stop_deg=m["stop_overtravel_bound_deg"], poses=m["turn_samples"],
                shoe_overlap_mm=m["min_floor_overlap_mm"])
