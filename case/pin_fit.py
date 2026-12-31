"""Two-pin insertion gauges for the production projects, in print coordinates."""

from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
import tempfile
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import shapely as sh

import build_3mf as bs
from omnis_case import assembly, fasteners, geom, plate_audit, rear_checks, satellite_roads, toolpaths, workdir
from omnis_case.params import DEFAULT
from omnis_case.roof_audit import ink, require


def read_layers(archive, items, offsets):
    plate, = ET.fromstring(archive.read("Metadata/slice_info.config")).findall("plate")
    objects = {}
    for obj, (part, _, _), origin in zip(plate.findall("object"), items, offsets, strict=True):
        label = int(obj.get("identify_id"))
        require(obj.get("name") == part + ".stl" and obj.get("skipped") == "false"
                and label not in objects, f"Missing or duplicate instance: {part}")
        objects[label] = (part, np.asarray(origin), defaultdict(list))

    def collect(label, level, a, b, width, feature, feed):
        if feature != "Brim":
            part, origin, layers = objects[label]
            if part in ("left_corner_module", "plate_key", "left_plate", "right_plate"):
                layers[level].append((a - origin, b - origin, width, feature))

    toolpaths._segments(archive, (), collect=collect)
    return [(part, layers) for part, _, layers in objects.values() if layers]


@dataclass(frozen=True)
class Gauge:
    diameter: float
    tolerance: float
    shrink: float
    receiver_pitch: float
    print_pitch: float
    minimum: float
    maximum_play: float
    free_rotation: bool = False

    @property
    def bore(self):
        return self.diameter - self.tolerance - self.shrink


# Case acceptance limits in mm, not measured printer accuracy. The 04a
# receiver must pass the existing Ø1.45 / ±0.10 gauge even after closure.
# For the removable keys, centre the heads before tightening. The sockets
# have their own measured layer-by-layer shrink and play check below.
CORNER = Gauge(1.76, .08, .23, .10, .02, .015, .30)
PLATE = Gauge(1.682, .020, .010, .020, .020, .010, .050, free_rotation=True)


def envelope(points, radii, axis, gauge):
    """Support of vertices or round-ended beads, relative to the nominal pin.

    Both the projected width and distance from a displaced bore centre
    attain their maxima at segment endpoints. Testing both pitch extremes
    therefore includes every intermediate mismatch and oblique contact.
    """
    axes = np.array([axis, [-axis[1], axis[0]]])
    widths = 2 * np.max(np.abs(points @ axes.T) + radii[:, None], axis=0)
    shift = (gauge.receiver_pitch + gauge.print_pitch) / 2
    reach = max((np.linalg.norm(points + d * axis, axis=1) + radii).max()
                for d in (-shift, shift))
    return widths, gauge.bore / 2 - reach


def simultaneous(label, sites, pins, profiles, gauge):
    """Straight through holes swept over the complete pin height, at both pitch limits."""
    a, b = np.asarray(sites)
    span = np.linalg.norm(b - a)
    axis = (b - a) / span
    require(len(pins) == len(profiles) == 2, f"{label} ピン本数")
    worst = np.inf
    widths = np.zeros((2, 2))
    for q, pin, layers in zip((a, b), pins, profiles, strict=True):
        require(not pin.is_empty() and layers, f"{label} ピン欠落 {q}")
        xy = pin.to_mesh64().vert_properties[:, :2] - q
        lines = [road for layer in layers for road in layer]
        points = np.vstack([road[:2] for road in lines])
        radii = np.repeat([road[2] / 2 for road in lines], 2)
        for i, (pts, r) in enumerate(((xy, np.zeros(len(xy))), (points, radii))):
            size, gap = envelope(pts, r, axis, gauge)
            if gauge.free_rotation:
                # Loose keys may rotate freely before the screws are tight.
                reach = (np.linalg.norm(pts, axis=1) + r).max()
                gap = gauge.bore / 2 - reach - (gauge.receiver_pitch + gauge.print_pitch) / 2
            widths[i] = np.maximum(widths[i], size)
            worst = min(worst, gap)
            require(gap >= gauge.minimum, f"{label} 同時挿入 {q} 片側 {gap:.5f} mm")
            require((gauge.diameter - size.min()) / 2 <= gauge.maximum_play,
                    f"{label} 位置決めの遊び {q}")
    # No axial sampling: subtract both through holes over the entire path.
    pair = geom.union_all(pins)
    low, high = pair.bounding_box()[2::3]
    delta = axis * (gauge.receiver_pitch + gauge.print_pitch) / 2
    for d in (-delta, delta):
        holes = fasteners.repeated(fasteners.shaft(gauge.bore, low - 1, high + 1), (a - d, b + d))
        require(abs((pair - holes).volume()) < 1e-5, f"{label} 挿入経路の干渉")
    return (f"- {label} {span:.3f} mm、穴径下限 {gauge.bore:.3f} mm、ピッチずれ"
            f" ±{gauge.receiver_pitch + gauge.print_pitch:.3f} mm。ピッチ方向／直交方向の最大径は"
            f" CAD {widths[0,0]:.4f}／{widths[0,1]:.4f} mm、造形線 {widths[1,0]:.4f}／{widths[1,1]:.4f} mm。"
            f"同時挿入の片側最小 {worst:.5f} mm、干渉 0.000 mm³。")


def corner(rep, p, module, layers):
    satellite_roads.corner_pins(layers, p)
    # Start just above the rounded STL datum to exclude coplanar seat faces.
    pins, profiles = [], []
    for q in DEFAULT.corner_locators:
        pins.append(module ^ fasteners.shaft(2., p.corner_datum + 1e-5, p.corner_datum + 1.5, q))
        profile = []
        for i in range(1, 8):
            roads = [(a - q, b - q, w, kind)
                     for a, b, w, kind in layers[round(p.corner_datum + i * p.layer, 3)]
                     if min(np.linalg.norm(a - q), np.linalg.norm(b - q)) < 1]
            require(roads, f"04a {q} ピンの層欠落")
            profile.append(roads)
        profiles.append(profile)
    rep.add(simultaneous("04a", DEFAULT.corner_locators, pins, profiles, CORNER))


def key_profile(layers, p):
    require(sorted(layers) == [round(i * p.layer, 3) for i in range(1, 15)], "段付きキーの層欠落")
    profile = plate_audit.profile(layers, "plate_key", p, assembly.layout(p, "left"))
    recesses = {}
    for level in sorted(layers):
        shape = ink(layers[level])
        # Only shallow, outward-open dimples at the two free ends are
        # possible. All bearing sections must be filled to the axis.
        recess = 0.
        if level <= p.key_head_lead:
            recess = .21
        elif level > p.key_head_h + p.pcb_t - p.key_tip_lead:
            recess = .29 if level < max(layers) else .19
        require(shape.geom_type == "Polygon" and len(shape.interiors) <= 1 and
                sh.Polygon(shape.exterior).contains(sh.Point(0, 0)) and
                all(sh.Point(0, 0).buffer(recess).covers(sh.Polygon(r)) for r in shape.interiors),
                f"段付きキー Z={level} 中空または孤立")
        if shape.interiors:
            recesses[level] = sh.Polygon(shape.interiors[0])
    for level, pocket in recesses.items():
        if min(layers) < level < max(layers):
            outside = recesses.get(round(level + p.layer, 3))
            require(outside is not None and outside.intersection(pocket).area > 0,
                    f"段付きキー Z={level} 閉じた空洞")
    return profile["key_outer_radii_mm"], [layers[z] for z in sorted(layers) if z > p.key_head_h]


def plates(rep, p, solid, sliced):
    require(p.plate_locators == DEFAULT.plate_locators, "プレート位置決め穴のピッチ")
    keys = [key_profile(layers, p) for part, layers in sliced if part == "plate_key"]
    require(len(keys) == 6, "段付きキー6本")
    raw = solid("plate_key")
    stem = raw.trim_by_plane((0, 0, 1), p.key_depth)
    seated = raw.rotate((180, 0, 0)).translate((0, 0, p.key_depth))
    path = rear_checks.travel(seated, 2, -p.key_depth, 0.)
    for label, side in (("02a", "left"), ("02b", "right")):
        name = side + "_plate"
        layers, = (group for part, group in sliced if part == name)
        bores = plate_audit.profile(layers, name, p, assembly.layout(p, side))["key_inner_radii_mm"]
        require(len(bores) == 2, f"{label} 受け穴の数")
        sites = np.array(DEFAULT.plate_locators) * (1 if side == "left" else -1, 1)
        plate = solid(name)
        require(abs((plate ^ fasteners.repeated(path, sites)).volume()) < 1e-5,
                f"{label} 段付きキーの挿入経路")
        for inner in bores:
            for outer, _ in keys:
                plate_audit.fit(inner, outer, p.layer)
        # A single worst envelope over all six copies covers any assignment
        # to either socket, including the two spares.
        profile = [layer for _, group in keys for layer in group]
        pins = [stem.translate((*q, 0)) for q in sites]
        rep.add(simultaneous(label, sites, pins, [profile, profile], PLATE))


def inspect(rep, p, solid):
    root = workdir.scratch()
    root.mkdir(parents=True, exist_ok=True)
    sliced = []
    with tempfile.TemporaryDirectory(dir=root) as tmp:
        for name, items in bs.PLATES.items():
            if not name.startswith(("02a_", "02b_", "04a_", "04c_")):
                continue
            path = bs.PROJECTS / f"{name}.3mf"
            offsets = bs.check_project(path, items)
            with ZipFile(bs.slice_project(path, Path(tmp).resolve() / name)) as archive:
                sliced.extend(read_layers(archive, items, offsets))
    rep.add("## 位置決めピン2本の同時挿入")
    module, = (layers for name, layers in sliced if name == "left_corner_module")
    corner(rep, p, solid("left_corner_module"), module)
    plates(rep, p, solid, sliced)
