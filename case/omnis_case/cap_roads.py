"""Audit of a sliced plate: every layer, every road and every move, from the G-code itself."""

import itertools
import json
import os
import re
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from zipfile import ZipFile

import numpy as np
import shapely as sh
from manifold3d import Manifold
from omnis_case import bezel_support, roof_audit

from . import cap_plates as plates, cap_stand as stand, cap_mechanics
from . import keycaps
from .keycaps import ARM, CROSSES, DOWN, GAP, RING, require, POST, roof, TIP, KINDS, P

PITCH = 0.025  # distance of the samples along a road
LEAST = 0.60  # share of the width of a road that must lie on the layer below
CLEAR_FROM = 2.0  # above this height the nozzle may not cross a wall or travel far without lifting
SLOW = 30.0  # mm/s, for every stretch longer than FREE with less than half of its width on plastic
FREE = 0.50
LONG = 1.0



# ---- G-code ----------------------------------------------------------------------------


def read(archive, *, bed_temperature=plates.BED_TEMP):
    """Header, roads as (start, end, width, feature, mm/s) by object and height, and moves without a lift."""
    with ZipFile(archive) as z:
        raw = z.read("Metadata/plate_1.gcode").decode()
    header = dict(re.findall(r"^; (\w+) = (.*)$", raw, re.MULTILINE))
    require(header["use_relative_e_distances"] == "1" and header["enable_arc_fitting"] == "0", "G-code dialect")
    bed = [
        (i, float(m[1]))
        for i, line in enumerate(raw.splitlines())
        if (m := re.match(r"M1(?:40|90)\s+S([0-9.]+)", line))
    ]
    first = last = None
    layers, travels, lifts = defaultdict(lambda: defaultdict(list)), [], Counter()
    for i, z, obj, feature, width, feed, a, b, args, command in bezel_support.moves(raw):
        if a[:2] == b[:2]:
            continue
        require(all(0 <= v <= 180 for p in (a, b) for v in p[:2]), "off the bed", i, a, b)
        if args.get("E", 0) > 0:
            require(command in ("G0", "G1") and abs(b[2] - z) <= 0.002 and width, i, a, b, feature)
            require(all(width / 2 <= v <= 180 - width / 2 for p in (a, b) for v in p[:2]),
                    "extrusion outside the bed", i, a, b, width)
            first, last = i if first is None else first, i
            layers[obj][round(z, 3)].append((a[:2], b[:2], width, feature, feed / 60))
        elif max(a[2], b[2]) <= z + 0.001:
            travels.append((float(np.hypot(b[0] - a[0], b[1] - a[1])), z, a[:2], b[:2]))
        elif z >= CLEAR_FROM:
            lifts[f"{min(a[2], b[2]) - z:.2f}"] += 1
    require(bed and bed[0][0] < first and all(t == bed_temperature for i, t in bed if i <= last),
            "bed temperature", bed)
    return header, {k: dict(v) for k, v in layers.items()}, travels, dict(lifts)


def crossings(travels, groups):
    """Moves without a lift that cross a wall of their own layer."""
    by_height = defaultdict(list)
    for _, z, a, b in travels:
        by_height[z].append((a, b))
    count = 0
    for z, lines in by_height.items():
        walls = [r[:2] for layers in groups.values() for r in layers.get(z, []) if "wall" in r[3].lower()]
        if walls:
            tree = sh.STRtree(sh.linestrings(walls))
            count += tree.query(sh.linestrings(lines), predicate="crosses").shape[1]
    return count


# ---- support ---------------------------------------------------------------------------


def contact(roads, below, pitch=PITCH):
    """Share of the width that lies on the layer below, in sections across every road."""
    xy, idx, step = roof_audit.samples(roads, pitch)
    a, b = np.array([r[:2] for r in roads], float).transpose(1, 0, 2)
    n = (b - a)[:, ::-1] * [1, -1]
    n /= np.linalg.norm(n, axis=1)[:, None]
    width = np.array([r[2] for r in roads])[idx]
    return xy, idx, step, bezel_support.contact_width(xy, n[idx], width, below) / width


BRIDGE = 1.60  # longest free run of a road between two ends that lie on plastic: the end of the socket
NICK = 0.15  # shorter weak places at a corner are no overhang: less than a third of the width of a road
LEVELS = 1 + round(stand.SAG / stand.LAYER)  # layers from the post down to the prop


def paths(roads):
    """Number of the unbroken path of each road."""
    joined = [a[1] == b[0] for a, b in itertools.pairwise(roads)]
    return np.r_[0, np.cumsum(~np.array(joined, bool))] if joined else np.zeros(1, int)


def runs(weak, path, step):
    """Weak samples in a row: length, and whether both neighbours on the same path are good."""
    edge = np.flatnonzero(np.diff(np.r_[False, weak, False].astype(int)))
    for a, b in edge.reshape(-1, 2):
        cuts = [a, *(np.flatnonzero(np.diff(path[a:b])) + a + 1), b]
        for u, v in itertools.pairwise(cuts):
            held = u > 0 and v < len(weak) and path[u - 1] == path[u] and path[v] == path[u] and not (weak[u - 1] or weak[v])
            yield u, v, float(step[u:v].sum()), held


def support(layers, prop=None):
    """Every sample above the first layer lies on the layer below, on the prop, or in a short bridge.

    prop(height, roads) picks the roads of the stand. Plastic of the key above the prop is counted
    apart: it lies over a planned gap of stand.SAG. Nothing else is left out.
    """
    samples = weak = air = commands = islands = bridged = over_gap = nicks = 0
    lowest, longest, bad = 1.0, 0.0, []
    levels = sorted(layers)
    for i, high in enumerate(levels[1:], 1):
        roads, below = layers[high], layers[levels[i - 1]]
        xy, idx, step, share = contact(roads, below)
        samples, commands = samples + len(share), commands + len(roads)
        low = share < LEAST - 1e-8
        if prop and i >= LEVELS and low.any():
            under = prop(levels[i - LEVELS], layers[levels[i - LEVELS]])
            gone = np.unique(idx[low])
            if under:
                part = np.isin(idx, gone)
                _, _, _, full = contact([roads[k] for k in gone], below + under)
                rests = np.zeros(len(share), bool)
                rests[part] = full >= LEAST - 1e-8
                over_gap += int((low & rests).sum())
                low &= ~rests
        for u, v, length, held in runs(low, paths(roads)[idx], step):
            if held and length <= BRIDGE:
                bridged += v - u
                longest = max(longest, length)
            elif length <= NICK:
                nicks += 1
            else:
                weak += v - u
                air += int((share[u:v] < 1e-6).sum())
                k = u + int(np.argmin(share[u:v]))
                bad.append((round(length, 3), round(float(share[k]), 2), *np.round(xy[k], 2).tolist(), high))
        if (~low).any():
            lowest = min(lowest, share[share >= LEAST - 1e-8].min(initial=1.0))
        base = roof_audit.ink(below)
        islands += sum(p.intersection(base).area <= 1e-9 for p in sh.get_parts(roof_audit.ink(roads)))
    return {
        "samples": samples,
        "commands": commands,
        "below_60": int(weak),
        "in_air": air,
        "islands": islands,
        "lowest_pct": round(100 * float(lowest), 2),
        "corner_nicks": nicks,
        "bridged_samples": int(bridged),
        "longest_bridge_mm": round(longest, 3),
        "over_planned_gap": over_gap,
        "worst": sorted(bad, reverse=True)[:6],
    }


# ---- geometry of the print ---------------------------------------------------------------


def shift(item):
    """Bed position of the switch seat."""
    name, x, y = item
    return np.array([x, y, stand.offset(name)[2]])


def to_key(item, points):
    """Points of the bed in the coordinates of the key."""
    return (np.asarray(points) - shift(item)) @ stand.pose(item[0])


def middles(layers):
    """Height of the layer, height of its middle, roads."""
    low = 0.0
    for z in sorted(layers):
        yield z, (z + low) / 2, layers[z]
        low = z


def placed(item, part=stand.printable):
    return part(item[0]).translate((*shift(item)[:2], 0))


def key_solid(item):
    return placed(item, lambda name: stand.to_print(stand.shape(name), name))


outline = stand.outline


def owners(layers, item):
    """Roads of the key and of the stand in each layer. A road belongs to the solid it lies in."""
    key, rest = key_solid(item), placed(item, stand.stand)
    out = {}
    for z, mid, roads in middles(layers):
        spots = sh.points([np.add(r[0], r[1]) / 2 for r in roads])
        a, b = (sh.distance(spots, outline(m, mid)) if m.slice(mid).area() else np.full(len(roads), np.inf) for m in (key, rest))
        own = a <= b
        out[z] = [r for r, k in zip(roads, own, strict=True) if k], [r for r, k in zip(roads, own, strict=True) if not k]
    return out


def held(owned, item):
    """Printed section of the ties: every layer whose roads run through from the key to the stand.

    The design height is no guide here. The round ends of the roads close the narrow gap above and
    below a tie, so that more layers join than were drawn.
    """
    out = {}
    levels = [(z, mid, roads) for z, mid, roads in middles(owned["all"])]
    for name, x, z in stand.ties(item[0]):
        w, h = stand.size(item[0], z)
        joined, rows = [], []
        for i, (_, mid, roads) in enumerate(levels):
            if not z - 0.5 < mid < z + h + 0.5:
                continue
            u = item[1] + x
            cut = lambda q, mid=mid: item[2] + float(stand.at(item[0], q, mid)[0])  # noqa: E731
            box = (u - STRIP, cut(-stand.POCKET - 0.20), u + STRIP, cut(stand.APART + 0.55))
            ink = roof_audit.ink([r for r in roads if near(r, box)]).intersection(sh.box(*box))
            through = [p for p in sh.get_parts(ink) if p.bounds[1] < box[1] + 1e-6 and p.bounds[3] > box[3] - 1e-6]
            if through:
                spans = [sh.LineString([(box[0], cut(q)), (box[2], cut(q))]) for q in np.linspace(-stand.POCKET, stand.APART, 15)]
                joined.append(i)
                rows.append(min(sum(p.intersection(s).length for p in through) for s in spans))
        drawn = round(h / stand.LAYER)
        whole = bool(rows) and joined[-1] - joined[0] == len(joined) - 1
        require(whole and len(rows) == drawn + stand.JOINED and min(rows) >= 0.75 * w, item, name, joined, rows)
        out[name] = {"layers": len(rows), "width_mm": round(min(rows), 3), "area_mm2": round(sum(rows) * stand.LAYER, 3)}
    return out


STRIP = 0.69  # half width of the strip in which a tie is looked for: less than its pocket


def reach(high, low, layers):
    """Shortest way between the surfaces of roads that lie a number of layers apart.

    The section of a road is flat above and below and round at the sides, over the height of a layer.
    """
    a, ra = roof_audit.geometry(high)
    b, rb = roof_audit.geometry(low)
    i, j = sh.STRtree(b).query(a, predicate="dwithin", distance=1.2)
    if not len(i):
        return np.inf
    flat = np.maximum(0, sh.distance(a[i], b[j]) - ra[i] - rb[j] + 2 * HALF)
    return float((np.hypot(flat, layers * stand.LAYER) - 2 * HALF).min())


def voice_clearance(first, side, brim):
    require(first >= .15 and side >= .25 and brim <= 1.1, "voice clearance", first, side, brim)


def apart(owned, item):
    """Nothing but the ties and the tabs joins key and stand: empty layers and shortest way between both.

    In the lowest layers the round corners of the key grow over the edge of the pad, like over a brim.
    """
    side, stack, brim, over, way = np.inf, np.inf, 0.0, 0.0, np.inf
    levels = sorted(owned["all"])
    flat = stand.FIRST + stand.PLY * stand.LAYER + 1e-6
    boxes = []
    for _, x, z in stand.ties(item[0]):
        room = stand.pocket(item[0], x, z).translate((item[1], item[2], 0)).bounding_box()
        boxes.append((sh.box(room[0], room[1] - 1.0, room[3], room[4] + 0.3), room[2], room[5]))
    ink = {}
    for z in levels:
        cut = sh.union_all([b for b, low, high in boxes if low < z < high])
        ink[z] = [roof_audit.ink(r).difference(cut) if r else sh.Polygon() for r in (owned["key"][z], owned["stand"][z])]
    key, pad = ink[levels[0]]
    joints = [sh.affinity.translate(t, *item[1:]) for t in stand.tabs(item[0])]
    tabs = [key.buffer(1e-3).intersection(pad).intersection(t.buffer(0.3)).area for t in joints]
    near_tabs = sh.union_all(joints).buffer(0.6)
    first = float(key.distance(pad.difference(near_tabs)))
    for i, z in enumerate(levels[1:], 1):
        a, b = ink[z]
        if a.is_empty:
            continue
        if not b.is_empty:
            side = min(side, a.distance(b))
        blocked = False
        for k in range(1, min(i, 4) + 1):
            below = levels[i - k]
            common = a.intersection(ink[below][1]).area
            if below <= flat:
                brim += a.intersection(ink[below][1].difference(near_tabs)).area if k == 1 else 0
                continue
            if k <= EMPTY:
                over = max(over, common)
            if common > 1e-9 and not blocked:
                stack, blocked = min(stack, k - 1), True
        if z > flat:
            box = sh.box(item[1] - 2.0, item[2] - 9.0, item[1] + 2.0, item[2] + 4.0).bounds
            mine = [r for r in owned["key"][z] if near(r, box, 0) and to_key(item, (*np.add(r[0], r[1]) / 2, z))[2] < roof(item[0]) - 0.35]
            for k in range(1, min(i, 4) + 1):
                rest = [r for r in owned["stand"][levels[i - k]] if near(r, box, 0)]
                if mine and rest and levels[i - k] > flat:
                    way = min(way, reach(mine, rest, k))
    if item[0] == "voice":
        voice_clearance(first, side, brim)
    require(first >= 0.07 and side >= 0.12 and stack >= EMPTY and over <= 1e-9 and brim <= 1.5, item, "fused", first, side, stack, over, brim)
    require(np.isfinite(way) and stack == EMPTY, item, "missing prop", way, stack)
    require(way >= WAY, item, "post close to the prop", way)
    require(min(tabs) > 0.05, item, "tabs of the first layer", tabs)
    return {
        "first_layer_gap_mm": round(first, 3),
        "first_layer_tabs_mm2": [round(float(t), 3) for t in tabs],
        "over_pad_mm2": round(float(brim), 3),
        "side_gap_mm": round(float(side), 3),
        "empty_layers_below_post": int(stack) if np.isfinite(stack) else None,
        "overlap_in_empty_layers_mm2": round(float(over), 4),
        "post_to_prop_mm": round(way, 3) if np.isfinite(way) else None,
    }


EMPTY = round(stand.SAG / stand.LAYER)
WAY = 0.14  # shortest way from the roads of the prop to those of the post


def slow(layers):
    """Fastest speed on, and length of the longest, stretch with less than half of its width on plastic.

    A stretch goes on over all commands of an unbroken path. So it does not matter into how many
    short pieces the slicer has cut it.
    """
    top = longest = 0.0
    for low, high in itertools.pairwise(sorted(layers)):
        roads = layers[high]
        _, idx, step, share = contact(roads, layers[low])
        speed = np.array([r[4] for r in roads])[idx]
        for u, v, length, _ in runs(share < 0.5, paths(roads)[idx], step):
            longest = max(longest, length)
            if length > FREE:
                top = max(top, speed[u:v].max())
    return float(top), round(longest, 3)


def near(road, box, margin=1.0):
    (a, b), (c, d) = road[:2]
    return (
        max(a, c) > box[0] - margin
        and min(a, c) < box[2] + margin
        and max(b, d) > box[1] - margin
        and min(b, d) < box[3] + margin
    )


def rays(roads, origin, direction):
    """Distance from the origin to the first plastic along +direction, for one layer."""
    d = np.asarray(direction, float)
    turn = np.array([d, [-d[1], d[0]]])
    lines = np.array([r[:2] for r in roads]) - origin
    a, b = (lines @ turn.T).transpose(1, 0, 2)
    r = np.array([road[2] for road in roads]) / 2
    # Along the ray, each road covers an interval: ends of its caps, or where the ray cuts its sides.
    lo, hi = np.full(len(r), np.inf), np.full(len(r), -np.inf)
    for p in (a, b):
        half = np.sqrt(np.maximum(0, r**2 - p[:, 1] ** 2))
        hit = abs(p[:, 1]) <= r
        lo, hi = np.where(hit, np.minimum(lo, p[:, 0] - half), lo), np.where(hit, np.maximum(hi, p[:, 0] + half), hi)
    run = b - a
    length = np.maximum(np.hypot(*run.T), 1e-12)
    for sign in (-1, 1):
        normal = sign * np.c_[-run[:, 1], run[:, 0]] / length[:, None] * r[:, None]
        t = -(a + normal)[:, 1] / np.where(abs(run[:, 1]) < 1e-12, np.inf, run[:, 1])
        hit = (t > 0) & (t < 1)
        x = (a + normal)[:, 0] + t * run[:, 0]
        lo, hi = np.where(hit, np.minimum(lo, x), lo), np.where(hit, np.maximum(hi, x), hi)
    covered = (lo < 0) & (hi > 0)
    if covered.any():
        return 0.0
    ahead = lo[(lo >= 0) & (lo < np.inf)]
    return ahead.min() if len(ahead) else np.inf


HALF = 0.04  # of a layer
CONTACT = {1.27: 0.0, 1.30: 0.020}  # how far a road may reach into the switch cross, by its width
PASS = 1.270  # widest arm that goes in without touching any road, at the least


def slot(owned, item):
    """Opening of the cross socket between the printed roads of the key."""
    layers = owned["key"]
    at, pose = shift(item), stand.pose(item[0])
    long, wide = P.stem_slot
    side, length = [], []
    columns = defaultdict(list)
    for _, z, roads in middles(layers):
        hub = pose @ [0, 0, (POST + TIP) / 2] + at
        close = [r for r in roads if near(r, (hub[0], hub[1], hub[0], hub[1]), 6.0)]
        if not close:
            continue
        for deep in (3.0, 3.8, 4.6, 5.4, 6.1):
            y = (z - at[2] - pose[2, 2] * deep) / pose[2, 1]
            start = (pose @ [0, y, deep] + at)[:2]
            if 0.8 < abs(y) < 1.95:
                if y > 0 or abs(y) < 1.95:
                    side.append(sum(rays(close, start, (s, 0)) for s in (-1, 1)))
            if abs(y) < 0.5:
                length.append(sum(rays(close, start, (s, 0)) for s in (-1, 1)))
            if abs(y) < 1.6:
                lines, radii = roof_audit.geometry(close)
                for x in (-1.98, -1.4, 1.4, 1.98):
                    spot = sh.Point(start[0] - x, start[1])
                    columns[x, deep].append((y, bool((sh.distance(lines, spot) < radii).any())))
    height = []
    for (x, _), found in columns.items():
        free = [y for y, full in found if not full and abs(y) < 0.8]
        full = [y for y, f in found if f]
        low, high = min(y for y in full if y > 0.4), max((y for y in full if y < -0.4), default=-1.6)
        require(free, item, "closed socket")
        if abs(x) > 1.9:
            height.append((low - high) - stand.LAYER / -pose[2, 1])
    side, length = np.array(side), np.array(length)
    require(side.min() >= wide - 0.05 and length.min() >= ARM, item, "socket", side.min(), length.min())
    deepest = {}
    for w, most in CONTACT.items():
        deep, spot = intrusion(layers, item, w)
        require(deep <= most, item, "cross", w, deep, spot)
        deepest[f"contact_{w:.2f}_mm"] = round(max(0.0, deep), 4)
        deepest[f"contact_{w:.2f}_at"] = np.round(spot, 2).tolist()
    for title, turn in (("along", 90), ("lateral", 0)):
        wide_ = passage(layers, item, turn)
        require(wide_ >= PASS, item, title, "arm", wide_)
        deepest[f"passes_{title}_mm"] = floor3(wide_)
    deepest["passes_cross_mm"] = min(deepest["passes_along_mm"], deepest["passes_lateral_mm"])
    seat = bearing(layers, item)
    require(abs(seat - TIP) < 0.12, item, "seat", seat)
    return {
        "width_mm": [round(float(f(side)), 3) for f in (np.min, np.median, np.max)],
        "length_mm": [round(float(f(length)), 3) for f in (np.min, np.median, np.max)],
        "height_at_ends_mm": [round(float(f(height)), 3) for f in (np.min, np.median, np.max)],
        "seat_above_cross_mm": round(float(seat - TIP), 3),
        **deepest,
    }


def bearing(layers, item):
    """Lowest plastic above the middle of the cross, clear of all walls: there its tip comes to rest."""
    at, pose = shift(item), stand.pose(item[0])
    u = np.linspace(-0.55, 0.55, 23)
    grid = np.array(list(itertools.product(u, u, [0.0])))
    seat = np.inf
    for _, z, roads in middles(layers):
        p = grid.copy()
        p[:, 2] = (z - at[2] - p @ pose[2]) / pose[2, 2]
        p = p[(p[:, 2] > POST + 0.5) & (p[:, 2] < TIP + 0.5)]
        if len(p):
            spots = sh.points((p @ pose.T + at)[:, :2])
            box = sh.total_bounds(spots)
            close = [r for r in roads if near(r, box)]
            if not close:
                continue
            lines, radii = roof_audit.geometry(close)
            i, j = sh.STRtree(lines).query(spots, predicate="dwithin", distance=0.7)
            hit = i[sh.distance(spots[i], lines[j]) < radii[j]]
            seat = min(seat, p[hit, 2].min(initial=np.inf))
    return seat


def probe(layers, item):
    """A test: does any road reach into a box of the key's coordinates, given in the print, and where?

    Distances between whole roads, with their round ends, and the whole section of the box at a
    height. The sides of a road are round over the height of a layer, and the walls of the box lean
    in the print, so each road is measured at the height within its layer at which it is nearest.
    The box is convex and the round side too, so there is one such height. A floor below an arm
    touches from below, so a depth within the layer would say nothing about it.
    """
    at, pose = shift(item), stand.pose(item[0])
    box = (at[0] - 3, at[1] - 9, at[0] + 3, at[1] + 1)
    near_by = [(z, r) for _, z, roads in middles(layers) if (r := [q for q in roads if near(q, box)])]
    lines, radii = roof_audit.geometry([r for _, roads in near_by for r in roads])
    level = np.repeat([z for z, _ in near_by], [len(r) for _, r in near_by])
    cos, sin = -pose[2, 1], -pose[2, 2]  # height above the bed: at[2] - cos * y - sin * z

    def touched(half_x, half_y, z0, z1):
        low = np.maximum(level - HALF, at[2] - cos * half_y - sin * z1)
        high = np.minimum(level + HALF, at[2] + cos * half_y - sin * z0)
        k = np.flatnonzero(low <= high)

        def section(u):
            """The rectangle in which the box cuts each height u above the bed."""
            down = at[2] - u
            # y of the print is sin * y - cos * z of the key.
            y0 = np.maximum((-half_y - cos * down) / sin, (sin * down - z1) / cos)
            y1 = np.minimum((half_y - cos * down) / sin, (sin * down - z0) / cos)
            return sh.box(at[0] - half_x, at[1] + y0, at[0] + half_x, at[1] + np.maximum(y0, y1))

        def room(u, k):
            side = HALF - np.sqrt(np.maximum(0, HALF**2 - (u - level[k]) ** 2))
            return sh.distance(lines[k], section(u)) - radii[k] + side

        k = k[sh.distance(lines[k], sh.box(at[0] - half_x, at[1] - 9, at[0] + half_x, at[1] + 1)) < radii[k]]
        if not len(k):
            return None
        a, b = low[k], high[k]
        for _ in range(26):
            p, q = (2 * a + b) / 3, (a + 2 * b) / 3
            nearer = room(p, k) < room(q, k)
            a, b = np.where(nearer, a, p), np.where(nearer, q, b)
        u = (a + b) / 2
        left = room(u, k)
        i = int(np.argmin(left))
        if left[i] >= 0:
            return None
        return to_key(item, np.r_[sh.get_coordinates(sh.shortest_line(section(u[i]), lines[k[i]]))[0], u[i]])

    return touched


def passage(layers, item, turn):
    """Width of the widest arm of a cross, over its whole length and depth, that touches no road."""
    touched = probe(layers, item)
    low, high = 1.0, 1.5
    while high - low > 0.0002:
        middle = (low + high) / 2
        arm = (ARM / 2, middle / 2)
        low, high = (middle, high) if touched(*(arm[::-1] if turn else arm), POST - 1, TIP) is None else (low, middle)
    return low


def intrusion(layers, item, width=CROSSES[1]):
    """How far the sides of the switch cross must move inwards to clear every road, and the last contact."""
    test = probe(layers, item)

    def touched(less):
        w, a = width / 2 - less, ARM / 2 - less
        spot = test(a, w, POST - 1, TIP - less)
        return test(w, a, POST - 1, TIP - less) if spot is None else spot

    low, high, spot = 0.0, 0.16, touched(0.0)
    if spot is None:
        return 0.0, np.zeros(3)
    require(touched(high) is None, item, "blocked socket", width, touched(high))
    while high - low > 0.0005:
        middle = (low + high) / 2
        found = touched(middle)
        low, high, spot = (low, middle, spot) if found is None else (middle, high, found)
    return high, spot


RING_GAP = 0.10  # between the roads of the post and the bore of the switch, for each side, before rounding
RING_TOP = P.sw_top + P.sw_height_tol + DOWN  # upper edge of the bore on the key that is pressed to the limit


def floor3(value):
    """Three digits, never more than the value itself: for the numbers that promise "at least"."""
    return float(np.floor(value * 1000) / 1000)


def ring(layers, item):
    """Smallest room between the roads of the post and the bore, for each side, and where.

    A road is a flat strip with round ends, and a round side of half a layer in radius all around it.
    Seen from a line across the bed at y, the strip is farthest out at one of its two edges there,
    so the search runs along y only, over the straight part and the round ends alike. Plastic above
    the edge of the bore still reaches it with the lower part of its round side.
    """
    least, where = np.inf, None
    for z, mid, roads in middles(layers):
        lines = np.array([r[:2] for r in roads]).reshape(-1, 2, 2) - item[1:]
        half = round(z - mid, 6)
        w = np.array([r[2] for r in roads]) / 2 - half
        t = np.linspace(0, 1, 21)[:, None, None]
        along = lines[:, 0] + t * (lines[:, 1] - lines[:, 0])
        k = to_key(item, np.dstack([along + item[1:], np.full(along.shape[:2], mid)]))
        core = ((np.hypot(k[..., 0], k[..., 1]) < stand.fit(item[0], "round") + 0.3) & (k[..., 2] < RING_TOP + half + w)).any(0)
        if not core.any():
            continue
        (a, b), w = lines[core].transpose(1, 0, 2), w[core]
        run = b - a
        length = np.maximum(np.hypot(*run.T), 1e-12)

        def room(y, i, side, a=a, w=w, run=run, length=length, mid=mid, half=half):
            """Of the edge at y of the strips i, on the side -1 or 1 along x."""
            x0, y0, dx, dy = a[i, 0], a[i, 1], run[i, 0], run[i, 1]
            level = abs(dy) < 1e-9
            up = np.where(level, 1, dy)
            t = np.where(level, side * dx > 0, np.clip((y - y0) / up + side * dx * w[i] / (abs(up) * length[i]), 0, 1))
            x = x0 + t * dx + side * np.sqrt(np.maximum(0, w[i] ** 2 - (y - y0 - t * dy) ** 2))
            p = to_key(item, np.stack([x + item[1], y + item[2], np.full(np.shape(x), mid)], -1))
            over = np.maximum(0, p[..., 2] - RING_TOP)
            gap = RING / 2 - np.hypot(p[..., 0], p[..., 1]) - np.sqrt(np.maximum(0, half**2 - over**2))
            return np.where(over < half, gap, np.inf), p

        low, high = np.minimum(a[:, 1], b[:, 1]) - w, np.maximum(a[:, 1], b[:, 1]) + w
        i, side = (v.ravel() for v in np.meshgrid(np.arange(len(w)), (-1, 1)))
        low, high = low[i], high[i]
        u = np.linspace(0, 1, 401)
        for turn in range(5):
            y = low[:, None] + (high - low)[:, None] * u
            gap, p = room(y, i[:, None], side[:, None])
            j = np.unravel_index(int(np.argmin(gap)), gap.shape)
            if gap[j] < least:
                least, where = float(gap[j]), p[j]
            if not turn:  # every dip on the first grid that could still become the smallest
                walled = np.pad(gap, ((0, 0), (1, 1)), constant_values=np.inf)
                dip = (gap <= walled[:, :-2]) & (gap <= walled[:, 2:]) & (gap < least + 0.002)
                m, n = np.nonzero(dip)
            else:
                m, n = np.arange(len(y)), gap.argmin(1)
            if not len(m):
                break
            i, side = i[m], side[m]
            low, high = y[m, np.maximum(n - 1, 0)], y[m, np.minimum(n + 1, len(u) - 1)]
    return least, where


def to_housing(points):
    """Distance from points of the key, pressed to the limit, to the outside of the tallest switch."""
    x, y, z = abs(points[:, 0]), abs(points[:, 1]), points[:, 2] - DOWN
    up = P.sw_height_tol
    out = np.full(len(points), np.inf)
    for half, top in ((P.sw_flange / 2, P.sw_flange_t + up), (P.sw_body / 2, P.sw_shoulder + up)):
        out = np.minimum(out, np.sqrt(np.maximum(0, x - half) ** 2 + np.maximum(0, y - half) ** 2 + np.maximum(0, z - top) ** 2))
    # The crown narrows evenly, so the distance to its square section at a height has one minimum.
    a, b = P.sw_body / 2, P.sw_crown / 2
    low, high = np.zeros(len(points)), np.ones(len(points))

    def section(t):
        half = a + (b - a) * t
        height = P.sw_shoulder + up + (P.sw_top - P.sw_shoulder) * t
        return np.sqrt(np.maximum(0, x - half) ** 2 + np.maximum(0, y - half) ** 2 + (z - height) ** 2)

    for _ in range(30):
        p, q = (2 * low + high) / 3, (low + 2 * high) / 3
        nearer = section(p) < section(q)
        low, high = np.where(nearer, low, p), np.where(nearer, q, high)
    return np.minimum(out, section((low + high) / 2))


def housing(layers, item):
    """Room between the surfaces of the printed roads and the switch, with the key pressed to the limit.

    A road is a flat strip with round sides, half a layer in radius: points on the strip, less that radius.
    """
    turn = np.linspace(0, 2 * np.pi, 73)[:-1]
    disk = np.vstack([np.c_[np.cos(turn), np.sin(turn)], 0.5 * np.c_[np.cos(turn), np.sin(turn)][::3], [[0, 0]]])
    least, where = np.inf, None
    for z, mid, roads in middles(layers):
        if not roads:
            continue
        half = round(z - mid, 6)
        xy, idx, _ = roof_audit.samples(roads, 0.10)
        ends = np.array([p for r in roads for p in r[:2]])
        xy, idx = np.vstack([xy, ends]), np.r_[idx, np.repeat(np.arange(len(roads)), 2)]
        r = np.array([q[2] for q in roads])[idx] / 2 - half
        middle = to_key(item, np.c_[xy, np.full(len(xy), mid)])
        core = np.hypot(middle[:, 0], middle[:, 1]) < stand.fit(item[0], "round") + 0.3
        close = np.where(core, (middle[:, 2] < P.sw_top + P.sw_height_tol + DOWN + 0.4), to_housing(middle) < 3.0)
        if not close.any():
            continue
        spots = (xy[close, None] + r[close, None, None] * disk).reshape(-1, 2)
        points = to_key(item, np.c_[spots, np.full(len(spots), mid)])
        inner = np.repeat(core[close], len(disk))
        if (~inner).any():
            away = to_housing(points[~inner]) - half
            if away.min() < least:
                least, where = float(away.min()), points[~inner][int(away.argmin())]
    post, spot = ring(layers, item)
    require(least >= GAP and RING_GAP <= post < np.inf, item, "switch", least, where, post, spot)
    return {
        "limit_gap_mm": round(least, 3),
        "limit_gap_at": np.round(where, 2).tolist(),
        "post_in_ring_mm": floor3(post),
        "post_in_ring_at": np.round(spot, 2).tolist(),
    }


def fragmented_post_wall(cap, post, height, section, core, ink, layer=stand.LAYER):
    """A wall can break into separate beads even when the gap is narrower than one road.

    Count connected deposits at full extrusion width. The prop can enter the search
    cylinder, so count only pieces that overlap the designed key. At a transition
    the post can meet the roof partway through the layer.
    """
    if core.is_empty:
        return False
    design = section & core
    pieces = sum((piece & design).area > 0 for piece in sh.get_parts(ink & core))
    if pieces <= sh.get_num_geometries(design):
        return False
    return all(pieces > sh.get_num_geometries(outline(cap, z) & outline(post, z))
               for z in (height - layer, height))


class ShellRaster:
    """Flood the actual bead widths, stacked in print order, at 40 µm XY.

    Stop at the first continuous rim just inside the hem bevel. Below it
    the cavity and blind socket are intentionally open to the outside.
    The CAD-section coverage test in shape() also checks the skirt below
    this virtual seal, including the centre extension on Voice.
    """
    pitch = .04

    def __init__(self, item, cap):
        self.item = item
        self.name = item[0]
        self.origin = shift(item)
        self.pose = stand.pose(self.name)
        x0, y0, _, x1, y1, _ = cap.bounding_box()
        self.x = np.arange(x0 - .5, x1 + .5, self.pitch)
        self.y = np.arange(y0 - .5, y1 + .5, self.pitch)
        self.air = []
        self.seeds = []

    def layer(self, mid, ink):
        # Inverse rotation about X. Every X in this scanline has the same key Y and Z.
        y, z = (self.y - self.origin[1], mid - self.origin[2])
        rear = y * self.pose[1, 1] + z * self.pose[2, 1]
        height = y * self.pose[1, 2] + z * self.pose[2, 2]
        rim = keycaps.rim_height(self.name, rear)
        air = np.zeros((len(y), len(self.x)), bool)
        above = height > rim + keycaps.SOFT + .03
        air[above] = ~sh.intersects_xy(ink, self.x, self.y[above, None])
        # Probe the open cavity on both sides of the post, away from the stand ribs.
        row = np.argmin(abs(height - (roof(self.name) - .45)))
        if abs(rear[row]) < 2:
            for dx in (-4.6, 4.6):
                col = np.argmin(abs(self.x - self.origin[0] - dx))
                if air[row, col]:
                    self.seeds.append((len(self.air) + 1, row, col))
        self.air.append(air)

    def verify(self):
        from scipy import ndimage

        require(self.seeds, self.item, "missing cavity")
        volume = np.pad(self.air, ((1, 1), (0, 0), (0, 0)), constant_values=True)
        labels, _ = ndimage.label(volume, np.ones((3, 3, 3), bool))
        exterior = labels[0, 0, 0]
        require(all(labels[point] != exterior for point in self.seeds), self.item, "open shell")
        return len(self.seeds)


def wall_speeds(layers, item):
    maxima = {}
    for feature in ("Inner wall", "Outer wall"):
        speeds = [r[4] for roads in layers.values() for r in roads if r[3] == feature]
        require(speeds and all(0 < v <= 30.0001 for v in speeds), item, "fast wall", feature)
        maxima[feature] = max(speeds)
    return maxima


def shape(layers, item):
    """Missing plastic in the key, and plastic outside of key and stand: thickest strip of all layers.

    The post is given apart: the layer that closes the lateral arm leaves a short gap in one bead.
    """
    solid, cap = placed(item), key_solid(item)
    shell = ShellRaster(item, cap)
    post = Manifold.cylinder(9.7, 3.0, 3.0, 48).translate((0, 0, POST - 2))
    post = placed(item, lambda name: stand.to_print(post, name))
    breaks = []
    missing = inside = extra = 0.0
    for height, z, roads in middles(layers):
        ink = roof_audit.ink(roads)
        shell.layer(z, ink)
        section, core = outline(cap, z), outline(post, z)
        if fragmented_post_wall(cap, post, height, section, core, ink, 2 * (height - z)):
            breaks.append(height)
        gone = section - ink
        missing = max(missing, thickness(gone - core))
        inside = max(inside, thickness(gone & core))
        extra = max(extra, thickness(ink - outline(solid, z)))
    require(not breaks, item, "fragmented post wall", breaks)
    require(missing < 0.35 and inside < 0.47 and extra < 0.20, item, "shape", missing, inside, extra)
    return {"cavity_probes": shell.verify(), "missing_in_cap_mm": round(missing, 3), "missing_in_post_mm": round(inside, 3),
            "extra_mm": round(extra, 3), "fragmented_post_layers": len(breaks)}


def thickness(area):
    """Diameter of the largest circle, to 0.01 mm."""
    low, high = 0.0, 0.5
    while high - low > 0.005:
        mid = (low + high) / 2
        low, high = (low, mid) if area.buffer(-mid / 2, quad_segs=2).is_empty else (mid, high)
    return low


def check_support(layers, item, prop=None):
    """Reject unsupported islands, missing foundations and fast, weakly supported paths."""
    found = support(layers, prop)
    speed, length = slow(layers)
    require(speed <= SLOW, item, "overhang", speed)
    require(not (found["below_60"] or found["in_air"] or found["islands"]) and found["corner_nicks"] <= 12,
            item, "foundation", found)
    return found, speed, length


def one(job):
    layers, item = job
    speeds = wall_speeds(layers, item) if item[0] in keycaps.BAR_HEM else None
    parts = owners(layers, item)
    owned = {"all": layers, "key": {z: k for z, (k, _) in parts.items()}, "stand": {z: r for z, (_, r) in parts.items()}}
    found, speed, length = check_support(layers, item, lambda z, roads: owned["stand"][z])
    found["least_foot_mm2"] = round(roof_audit.ink(owned["key"][min(layers)]).area, 1)
    ties = held(owned, item)
    return {
        "item": list(item),
        "layers": len(layers),
        "support": found,
        "bar_wall_max_mm_s": speeds,
        "fastest_overhang_mm_s": speed,
        "longest_weak_run_mm": length,
        "ties": ties,
        "apart": apart(owned, item),
        "slot": slot({"key": {z: r for z, r in owned["key"].items() if r}}, item),
        "shape": shape(layers, item),
        "housing": housing(owned["key"], item),
    }


# ---- plate -------------------------------------------------------------------------------


def match(groups, plate, seats=None):
    """Name and seat of every printed object, from the extent of its first layer."""
    left = list(plates.seats(plate) if seats is None else seats)
    for layers in groups.values():
        spots = np.array([p for r in layers[min(layers)] for p in r[:2]])
        middle = (spots.max(0) + spots.min(0)) / 2
        box = [np.add((x, y), np.reshape(plates.footprint(n).bounds, (2, 2)).mean(0)) for n, x, y in left]
        away = np.linalg.norm(np.array(box) - middle, axis=1)
        require(min(away) < 0.3, "stray object", min(away))
        yield layers, left.pop(int(np.argmin(away)))


def check_project_bed(path):
    """Check both the editable project and the slicer's re-export."""
    import build_3mf as bs
    from xml.etree import ElementTree as ET

    with ZipFile(path) as z:
        cfg = json.loads(z.read(bs.SETTINGS))
        model = ET.fromstring(z.read(bs.CONFIG))
    (plate,) = model.findall("plate")
    require(cfg["curr_bed_type"] == plates.BED, path, cfg["curr_bed_type"])
    require(cfg["filament_settings_id"] == [plates.MATERIAL], path, "material")
    changed = cfg["different_settings_to_system"][1].split(";")
    require({"hot_plate_temp", "hot_plate_temp_initial_layer"} <= set(changed), path, "overrides")
    for key in plates.BED_KEYS:
        require(cfg[key] == [str(plates.BED_TEMP)], path, key)
    # A per-plate selection could take precedence over the project setting.
    overrides = bs.metadata(plate).keys() & (plates.BED_KEYS | {"bed_type", "curr_bed_type"})
    require(not overrides, path, overrides)


def check_bed_cycle(raw):
    """Inspect executable lines, not the commented copy of the machine profile."""
    first = raw.index("; CHANGE_LAYER\n")
    second = raw.index("; CHANGE_LAYER\n", first + 1)
    end = raw.index("; MACHINE_END_GCODE_START")
    commands = re.finditer(
        r"^[ \t]*(?:N\d+[ \t]*)?(G29\.1(?!\d)|M140|M190|M851|M206|M290|G92)(?!\d)([^;\r\n]*)",
        raw,
        re.MULTILINE | re.IGNORECASE,
    )
    bed = []
    for match in commands:
        command, args = match[1].upper(), match[2].strip().upper()
        if command in ("M140", "M190"):
            bed.append((command, args, match.start()))
        else:
            require(command != "G29.1" and "Z" not in args, "Z offset", match[0])
    target = f"S{plates.BED_TEMP}"
    require(
        [(cmd, args) for cmd, args, _ in bed] == [("M140", target), ("M190", target), ("M140", "S0")]
        and bed[1][2] < first < second < end < bed[2][2],
        "bed cycle",
        bed,
    )
    require(f";curr_bed_type={plates.BED}\n" in raw[:first], "start plate")
    require(re.search(r"^M109 S220\b", raw[:first], re.MULTILINE), "nozzle")
    # P3 is chamber ventilation. Check actual print cooling independently.
    last = max(raw.rfind("; object ids of this layer", second, end), raw.rfind("; OBJECT_ID:", second, end))
    fan = list(re.compile(r"^[ \t]*M106 (?:P1 )?S([\d.]+)", re.MULTILINE).finditer(raw, first, last))
    require(fan and fan[0].start() < second and float(fan[0][1]) == 0, "first layer fan")
    require(
        len(fan) > 1
        and second < fan[1].start() < raw.index("; OBJECT_ID:", second)
        and all(float(m[1]) > 0 for m in fan[1:]),
        "part fan stopped",
    )
    return {"bed_commands": [f"{cmd} {args}" for cmd, args, _ in bed], "second_fan": fan[1][0]}


def check_layers(raw, items, variable, other=()):
    levels = np.array([float(s) for s in re.findall(r"^; Z_HEIGHT: (.+)$", raw, re.MULTILINE)])
    require(len(levels) == raw.count("; CHANGE_LAYER\n") == int(re.search(r"total layer number: (\d+)", raw)[1]),
            "layer count")
    # A layer of another copy must never disguise a missing layer of a key.
    require(np.array_equal(levels, sorted(set().union(*(ls for ls, _ in items), *other))), "empty layer")
    for layers, item in items:
        heights = np.array(sorted(layers))
        steps = np.diff(np.r_[0.0, heights]).round(3)
        require(steps[0] == stand.FIRST, "first layer", item)
        bands = plates.coarse_bands(item[0]) if variable else ()
        for height, step in zip(heights[1:], steps[1:], strict=True):
            thick = any(a < height <= b for a, b in bands)
            require(step == (0.12 if thick else stand.LAYER), "empty layer or wrong layer height", item, height, step)
        require(abs(max(layers) - stand.printable(item[0]).bounding_box()[-1]) < 1.5 * stand.LAYER,
                item, "height")
    steps = np.diff(np.r_[0.0, levels]).round(3)
    return dict(layers=len(levels), heights_mm=Counter(steps.tolist()))


def settings(path, header):
    import build_3mf as bs
    process, filament, machine = plates.presets()
    wanted = process | filament | machine
    with ZipFile(path) as project:
        config = json.loads(project.read(bs.SETTINGS))
        objects = bs.ET.fromstring(project.read(bs.CONFIG)).findall("object")
    for key, value in wanted.items():
        require(config[key] == value, path.name, key, config[key])
    for obj in objects:
        own = bs.metadata(obj)
        part = own.pop("name").removesuffix(".stl")
        own.pop("extruder")
        require(part in KINDS and own == bs.object_settings(part, process), part, own)
    wanted |= {
        "nozzle_diameter": "0.4",
        "printer_model": "Bambu Lab A1 mini",
        "printable_area": "0x0,180x0,180x180,0x180",
        "filament_type": "PLA",
    }
    for key, value in wanted.items():
        require(header[key].strip('"') == (value[0] if isinstance(value, list) else value), key, header[key])


def first_layer(groups):
    """Use actual bead widths, including the support pad and breakaway tabs of each key."""
    footprints = [roof_audit.ink(roads) for roads in groups]
    separation = min((a.distance(b) for a, b in itertools.combinations(footprints, 2)), default=None)
    require(separation is None or separation > 0, "overlapping first layers", separation)
    ink = sh.union_all(footprints)
    require(min(ink.bounds) > 0 and max(ink.bounds) < 180, "bed", ink.bounds)
    return ink, separation


def verify(path, archive, result, seats=None):
    """Check every copy on a sliced project, matching actual footprints to switch seats."""
    seats = plates.seats(path.stem) if seats is None else seats
    header, groups, travels, lifts = read(archive)
    with ZipFile(archive) as z:
        raw = z.read("Metadata/plate_1.gcode").decode()
    checks = {}
    check_project_bed(path)
    check_project_bed(archive)
    require((archive.parent / "plate_1.gcode").read_bytes() == raw.encode(), "G-code mismatch")
    checks.update(check_bed_cycle(raw))
    require(result["filaments"][0]["filament_id"] == "GFL01", result["filaments"])
    settings(path, header)
    items = list(match(groups, path.stem, seats))
    require(len(items) == len(seats), "objects", len(items))
    first = [r for layers, _ in items for r in layers[min(layers)]]
    features = Counter(r[3] for layers, _ in items for roads in layers.values() for r in roads)
    require(result["warning_message"] == "", result["warning_message"])
    require(not any("support" in f.lower() for f in features), features)
    checks.update(check_layers(raw, items, True))
    for layers, item in items:
        for feature in ("Inner wall", "Outer wall"):
            limit = float(header[feature.lower().replace(" ", "_") + "_speed"])
            require(all(r[4] <= limit + 1e-4 for group in layers.values() for r in group if r[3] == feature),
                    item, "fast wall", feature)
    ink, separation = first_layer([layers[min(layers)] for layers in groups.values()])
    fastest = max(r[4] for r in first)
    require(fastest <= 25.0, "first layer", fastest)
    high = [t for t in travels if t[1] >= CLEAR_FROM]
    move = {
        "without_lift": len(high),
        "without_lift_1mm": sum(t[0] >= LONG for t in high),
        "longest_without_lift_mm": round(max((t[0] for t in high), default=0.0), 3),
        "walls_crossed": crossings(high, groups),
        "lifts_mm": lifts,
    }
    require(not move["without_lift_1mm"] and not move["walls_crossed"], move)
    # A layer change consumes one layer of the programmed hop.
    require(lifts and min(map(float, lifts)) >= float(header["z_hop"]) - max(checks["heights_mm"]) - 1e-6, lifts)
    if len(items) == 1:
        objects = [one(items[0])]
    else:
        with ProcessPoolExecutor(min(len(items), 8, max(1, (os.cpu_count() or 1) - 2))) as pool:
            objects = list(pool.map(one, items))
    for o in objects:
        sections = tuple((k, v["area_mm2"]) for k, v in o["ties"].items())
        o["mechanics"] = cap_mechanics.evaluate(o["item"][0], sections)
    contact_area = ink.area / len(items)
    require(contact_area >= 500, "bed contact", contact_area)
    return {
        **checks,
        "minutes": round(result["total_predication"] / 60, 1),
        "printing_minutes": round(result["main_predication"] / 60, 1),
        "grams": round(result["filaments"][0]["total_used_g"], 1),
        "warning": result["warning_message"],
        "supports": 0,
        "first_layer_gap_mm": separation,
        "bed_contact_mm2_per_key": round(contact_area),
        "bed_bounds_mm": [round(v, 1) for v in ink.bounds],
        "features": dict(features),
        "moves_from_2mm": move,
        "objects": objects,
    }
