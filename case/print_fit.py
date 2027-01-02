"""Closed layer slabs in STL print coordinates, before toolpath compensation.

The 3MF placements are translations only (checked by build_3mf). Extrude the
mid-plane section over each *whole* layer. A 0.04 mm residual first-layer
spread is a sensitivity allowance, not an estimate of the printer's flow.
"""

import json
from typing import NamedTuple
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import shapely as sh

import build_3mf as bs
from omnis_case import bezel, ceramic, ceramic_checks, ceramic_roads, geom, left_corner as corner
from omnis_case.journal_roads import MODULE, PIN, WHEEL
from omnis_case.roof_audit import require

FOOT = .04
EPS = 1e-5


class Slab(NamedTuple):
    lo: float
    hi: float
    section: object


def schedules():
    """Use the shipped first/normal heights and one-based object ranges."""
    result = {}
    targets = {MODULE, PIN, WHEEL, bs.BEZEL, "right_ball_cup", "right_ball_bezel"}
    for plate, items in bs.PLATES.items():
        names = list(dict.fromkeys(k for k, _, _ in items))
        if targets.isdisjoint(names):
            continue
        path = bs.PROJECTS / (plate + ".3mf")
        bs.check_project(path, items)
        with ZipFile(path) as z:
            settings = json.loads(z.read(bs.SETTINGS))
            ranges = ET.fromstring(z.read(bs.RANGES)) if bs.RANGES in z.namelist() else []
            for index, name in enumerate(names, 1):
                if name not in targets:
                    continue
                bands = [(float(r.get("min_z")), float(r.get("max_z")),
                          float(r.find("option[@opt_key='layer_height']").text))
                         for obj in ranges if int(obj.get("id")) == index for r in obj]
                result[name] = (float(settings["initial_layer_print_height"]),
                                float(settings["layer_height"]), bands)
    require(result.keys() == targets, "造形プレートの対象部品")
    return result


def layers(solid, first, step, bands=()):
    low, top = solid.bounding_box()[2::3]
    require(abs(low) < EPS and first > 0 and step > 0, "造形面と層高")
    z = 0.
    while z < top - EPS:
        dz = first if z == 0 else next((h for a, b, h in bands if a <= z < b), step)
        end = round(z + dz, 6)
        require(end > z, "積層ピッチ")
        section = geom.planar_slice(solid, (z + end) / 2)
        if not section.is_empty:
            yield Slab(z, end, section)
        z = end


def bridged(span, region, prior, max_bridge, max_reach):
    """A continuous strip must cross the gap and land at both ends."""
    corners = np.asarray(span.minimum_rotated_rectangle.exterior.coords)
    axes = np.diff(corners, axis=0)
    axis = axes[np.linalg.norm(axes, axis=1).argmax()]
    axis *= max_bridge / np.linalg.norm(axis)
    center = np.asarray(span.centroid.coords)[0]
    line = sh.LineString([center-axis, center+axis])
    for run in sh.get_parts(line - prior):
        if run.length <= 0 or run.length > max_bridge or not region.covers(run):
            continue
        ends = sh.points(sh.get_coordinates(run)[[0, -1]])
        if sh.distance(ends, prior).max() <= EPS and run.buffer(max_reach).covers(span):
            return True
    return False


def layer_bearing(stack, max_reach, max_bridge):
    """Check each connected cross-section in the variable-height stack.

    Use a 60% bearing strip across a 0.4 mm nozzle as the CAD probe.
    The separate G-code audit measures the full deposited roads including
    narrow details, tiny islands, bridges and single-bead protrusions.
    """
    radius = .4 * .60 / 2
    minimum = 1.
    prior = None
    last = 0.
    for slab in stack:
        require(abs(slab.lo-last) < EPS, "empty layer")
        last = slab.hi
        body = slab.section.buffer(-radius, quad_segs=4).buffer(radius, quad_segs=4)
        require(not body.is_empty, "missing bearing section")
        if prior is not None:
            limit = prior.buffer(max_reach, quad_segs=32)
            for region in sh.get_parts(body):
                contact = (region & prior).area / region.area
                require(contact >= .60, f"low bearing at {slab.hi}: {contact}")
                if not limit.covers(region):
                    for span in sh.get_parts(region - limit):
                        require(bridged(span, region, prior, max_bridge, max_reach),
                                f"overhanging edge at {slab.hi}")
                minimum = min(minimum, contact)
        prior = body
    require(prior is not None, "empty stack")
    return minimum


def radial_layers(stack, origin, front):
    """Return closed assembly X intervals and full-turn radial bounds.

    Straight edges attain maximum radius at a vertex. The minimum may
    instead be in the middle of an edge, or zero inside material.
    """
    for lo, hi, section in stack:
        shape = section.buffer(FOOT) if lo == 0 else section
        outer = np.linalg.norm(sh.get_coordinates(shape) - origin, axis=1).max()
        yield front - hi, front - lo, shape.distance(sh.Point(origin)), outer


def axial_radial(pin, drum):
    # Minimise over every annulus pair, including closed endpoints.
    axial = radial = np.inf
    for x, end, inner, outer in pin:
        for a, b, hole, rim in drum:
            if outer >= hole - EPS and inner <= rim + EPS:
                axial = min(axial, x - b)
            if x <= b + EPS and end >= a - EPS:
                radial = min(radial, hole - outer)
    require(EPS < axial < np.inf, f"軸方向の接触 {axial:.4f} mm")
    require(.08 <= radial < np.inf, f"全周の径方向すき間 {radial:.4f} mm")
    return axial, radial


def bearing(p, journal, wheel):
    _, origin = corner.dial_frame(p)
    front = origin[0] + p.dial_t
    pin = list(radial_layers(journal, origin[[2, 1]], corner.JOURNAL_BED))
    drum = list(radial_layers(wheel, (0, 0), front))
    axial, radial = axial_radial(pin, drum)
    # The running land must still enter the blind hole. The Ø6.5 flange
    # must stop the wheel even when the tip has ample room.
    land = max(r for x, end, _, r in pin if x < front - EPS)
    collar = min(x for x, end, _, r in pin if r >= 3.2)
    require(abs(land - 2.02) < .005 and 0 < collar - front <= .4, "固定軸とフランジ")
    rear = min(front - hi for _, hi, section in wheel if section.covers(sh.Point(5, 0)))
    body = origin[0] - p.encoder_tip + p.encoder_whd[2]
    # Same stack as satellite_checks.check_journal: board, seating, web, slide.
    residual = axial + rear - body - (.02 + .04 + .06 + .16)
    require(residual >= .15 - EPS, f"積層後の軸方向の残り {residual:.4f} mm")
    return axial, radial, residual


def slide(journal, module, frame):
    """Enclose the full insertion path, including the corners of the bed face."""
    bounds = np.array([s.section.bounds for s in journal])
    first = bounds[0]
    low = bounds[:, :2].min(axis=0)
    high = bounds[:, 2:].max(axis=0)
    relief = min(*(first[:2] - low), *(high - first[2:])) - FOOT
    require(relief >= .25 - EPS, f"軸受初層の四辺の面取り {relief:.4f} mm")
    bed = corner.JOURNAL_BED
    path = sh.box(bed - journal[-1].hi, low[1], bed, high[1])
    # Separate the slot floor from the walls by its measured extent at
    # the centre. Any raised island elsewhere is tested as a side wall.
    floor = max((hi for _, hi, shape in module if shape.covers(sh.Point(bed - .5, -11))), default=0)
    walls = [shape for _, hi, shape in module if hi > floor]
    side = min(path.distance(shape) for shape in walls)
    bottom = low[0] - floor
    lip = min(np.hypot(path.distance(shape), max(0, low[0] + bezel.HEIGHT - hi))
              for _, hi, shape in frame)
    require(0 < floor and side >= .15 - EPS and bottom >= .30 - EPS and lip > EPS,
            f"軸受溝の側壁 {side:.3f}、底 {bottom:.3f}、04b {lip:.3f} mm")
    return side, bottom, lip, relief


def sphere_gap(stack, center, radius):
    point = sh.Point(center[:2])
    gap = min(np.hypot(max(0., shape.distance(point) - (FOOT if lo == 0 else 0.)),
                       max(0., lo - center[2], center[2] - hi))
              for lo, hi, shape in stack) - radius
    require(gap >= .25, f"積層後の球のすき間 {gap:.4f} mm")
    return gap


def support(stack, direction):
    """Recover the floor and two rigid stops in the actual print frame."""
    rear = abs(direction[0]) > .1
    if rear:
        from omnis_case import rear_seat_checks
        sign, origin = rear_seat_checks.frame(direction)
        rot = np.diag(sign)
    else:
        rot, origin = ceramic.frame(bezel.C, direction)
    stock = []
    for a, b, section in stack:
        lo, hi = a - origin[2], b - origin[2]
        if hi < -3.6 or lo > 1.51:
            continue
        local = sh.transform(section, lambda xy: (xy * [-1, 1] - origin[:2]) @ rot[:2, :2])
        rigid = list(sh.get_parts(local))
        if rear:
            lands = [local & sh.box(.92, -5, 5, 5), local & sh.box(-5, -5, .92, 0),
                     local & sh.box(-5, 0, .92, 5)]
            shapes = np.array([land for land in lands if land.area > 0])
            if len(shapes):
                stock.append((lo, hi, shapes, np.zeros(len(shapes))))
            continue
        # bearing_center accepts filled regions with zero added bead radius.
        # Split the two lands so it can solve each contact independently.
        halves = [sh.intersection(part, sh.box(x, -4, x + 4, 4))
                  for part in rigid for x in (-4, 0)]
        shapes = np.array([q for q in halves if q.area > 0])
        if len(shapes):
            stock.append((lo, hi, shapes, np.zeros(len(shapes))))
    if rear:
        return origin + rot @ rear_seat_checks.bearing(stock, direction)
    xy, contacts = ceramic_roads.bearing_center(stock)
    ceramic_checks.check_load(direction, contacts)
    return origin + rot @ [*xy, 0]


def trackball(p, cup, face):
    centers = np.array([support(cup, u) for u in bezel.SEATS])
    gaps = []
    for radius, center, *_ in ceramic_checks.focus(centers, p):
        # Inverse of the X reflection and the locked bezel's bed translation.
        q = center * [-1, 1, 1]
        gaps.append((sphere_gap(cup, q, radius),
                     sphere_gap(face, q + [0, 0, bezel.HEIGHT - ceramic_checks.LIFT], radius)))
    return np.min(gaps, axis=0)


def inspect(rep, p, solid):
    stacks = {k: list(layers(solid(k), *schedule)) for k, schedule in schedules().items()}
    journal = stacks[PIN]
    axial, radial, residual = bearing(p, journal, stacks[WHEEL])
    side, bottom, lip, relief = slide(journal, stacks[MODULE], stacks[bs.BEZEL])
    cup, lock = trackball(p, stacks["right_ball_cup"], stacks["right_ball_bezel"])
    rep.add("## 造形姿勢で各層の中央断面を層厚分積み上げたときのすき間")
    rep.add(f"- 軸方向 {axial:.3f} mm、公差を引いた前後の遊び {residual:.3f} mm、"
            f"全周の径方向 {radial:.3f} mm。初層の広がりを片側 {FOOT:.2f} mm と仮定した。")
    rep.add(f"- 軸受の初層の面取り {relief:.3f} mm、04a の側壁 {side:.3f} mm、"
            f"溝の底 {bottom:.3f} mm、04b まで {lip:.3f} mm。")
    rep.add(f"- 直径 3 mm の支持球 3 個で支えた大球からカップまで {cup:.3f} mm、"
            f"0.20 mm 浮かせたときのロック位置の開口まで {lock:.3f} mm。")
    return radial
