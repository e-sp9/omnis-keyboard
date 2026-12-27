"""Check the two pin prints against the deposited walls of the existing slide and drum."""

from collections import defaultdict
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import shapely as sh

from . import left_corner, rear_roads, roof_audit, toolpaths
from .satellite_roads import require

PIN = "left_wheel_journal"
MODULE = "left_corner_module"
WHEEL = "left_wheel"


def read(path, items, offsets):
    """Recover each instance in its own STL frame. Never assume a slicer object ID."""
    with ZipFile(path) as z:
        plate = ET.fromstring(z.read("Metadata/slice_info.config")).find("plate")
        targets = {}
        for obj, (part, _, _), offset in zip(plate.findall("object"), items, offsets, strict=True):
            require(obj.get("name") == part + ".stl" and obj.get("skipped") == "false", part)
            if part in (PIN, MODULE, WHEEL, "keycap_voice"):
                targets[int(obj.get("identify_id"))] = part, np.array(offset), defaultdict(list)

        def collect(label, level, a, b, width, kind, feed):
            if label in targets and kind not in ("Brim", "Skirt"):
                _, origin, layers = targets[label]
                layers[level].append((a - origin, b - origin, width, kind))

        _, supports = toolpaths._segments(z, (), collect=collect)
        require(not supports, "サポート")
        return {name: layers for name, _, layers in targets.values()}


def slide(module):
    """Project every occupied module layer onto XY, including the insertion path."""
    from .params import DEFAULT

    shift = np.array([DEFAULT.dial_x, 0.0])
    window = sh.box(3, -19, 7.5, -3)
    floor = 0.
    walls = []
    for z, roads in sorted(module.items()):
        lines, radii = roof_audit.geometry([(a - shift, b - shift, w, k) for a, b, w, k in roads])
        near = sh.dwithin(lines, window, radii)
        if not near.any():
            continue
        material = sh.union_all(sh.buffer(lines[near], radii[near], quad_segs=16))
        if material.intersects(sh.Point(6.3, -11)):
            floor = z
        else:
            walls.append(material)
    require(.39 < floor < .41 and len(walls) >= 60, "軸受溝の底と側壁")
    return floor, sh.union_all(walls)


def bore(wheel):
    """The distance to the nearest bead includes the seam and the first layer."""
    radii = []
    for z in (.2, .4, .6, .8, 1.):
        lines, widths = roof_audit.geometry(wheel[z])
        radii.append(float(min(sh.distance(lines, sh.Point(0, 0)) - widths)))
    require(radii[-1] <= 0 and min(radii[:-1]) > 2., "固定軸の止まり穴")
    # 05L seat X=-7.30, 1.60 card, 5.80 body. At r=5 the drum's rear
    # annulus ends at layer 4.00, giving 0.10 clearance to the body.
    def covers_stop(roads):
        lines, radii = roof_audit.geometry(roads)
        return sh.dwithin(lines, sh.Point(5, 0), radii).any()

    rear = max(h for h, roads in wheel.items() if covers_stop(roads))
    require(rear == 4., "ドラムの奥のスラスト面")
    return radii[:-1]


def pin_radius(roads):
    # The farthest point on a straight bead is on one of its two end caps.
    return max(np.linalg.norm(p - np.array([6.8, -11.])) + w / 2
               for a, b, w, _ in roads for p in (a, b))


def measure(layers, slot, radii, first, step):
    floor, walls = slot
    expected = np.arange(first, 2.601, step)
    require(len(layers) == len(expected) and np.allclose(sorted(layers), expected, atol=.001), "軸受の積層")
    rear_roads.adhesion(layers, None)
    # Enclose the whole pin print, even the first layer, in its swept box.
    # The journal is printed with module Z along bed X and module X down.
    bed = left_corner.JOURNAL_BED
    paths = {h: roof_audit.ink(roads) for h, roads in layers.items()}
    low, left, high, right = sh.total_bounds(list(paths.values()))
    gap = walls.distance(sh.box(bed - max(paths), left, bed, right))
    require(gap >= 0.183 - 1e-6 and low - floor >= 0.50 - 1e-6, "軸受溝のすき間")
    require(paths[first].bounds[0] - low >= .29, "初層の面取り")
    tongue = sh.box(5.4, -14, 7.16, -8)
    reach = max(h for h, shape in paths.items() if shape.distance(tongue) > .05)
    require(reach >= .55 and all(q.distance(tongue) > .05 for h, q in paths.items() if h <= reach),
            "基板の抜け止め")
    # The thrust stop must be present and must not grow a layer towards the drum.
    collar = max(h for h, shape in paths.items() if shape.covers(sh.Point(6.8, -8.2)))
    require(abs(collar - 1.80) < .001, "スラスト面")
    # Include the blind end even if the hub contact ring is in the right place.
    front_room = min(bed - collar - 4.20, bed - max(paths) - (4.20 - .80))
    residual = .10 + front_room - (.02 + .04 + .06 + .16)
    require(residual >= .15, "軸方向のすき間")
    pin = [pin_radius(roads) for h, roads in layers.items() if h > 1.80]
    radius = max(pin)
    clearance = min(radii) - radius
    require(.08 <= clearance and max(radii) - radius <= .14 and pin[0] <= 1.92
            and pin[-1] < radius - .02, "固定軸径と面取り")
    torque = 1.5 * .25 * radius  # N mm = mN m, full radial load at this bearing
    require(torque < .8, "軸受の摩擦")
    return dict(size_mm=[high-low, right-left, max(paths)], diameter_mm=2*radius,
                residual_mm=residual,
                slide_mm=gap, floor_mm=low-floor, radial_mm=clearance, torque_mNm=torque)


def compare(a, b):
    delta = np.abs(np.subtract([*a["size_mm"], a["diameter_mm"]], [*b["size_mm"], b["diameter_mm"]]))
    require(max(delta) <= .03, f"軸受のプレート間寸法差 {delta}")
    return delta.tolist()
