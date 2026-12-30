"""Inspect the actual layer schedule, support, seams and solid crosses of both tray projects."""

from collections import defaultdict
import json
import re
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage
from scipy.spatial import cKDTree
import shapely as sh
from shapely import affinity

import keycap_tray as tray
from omnis_case import cap_roads, geom, keycaps, rear_roads, toolpaths
from omnis_case.keycaps import require


def mesh_check(project, stl):
    """Compare all triangles after restoring Studio's local mesh origin."""
    mesh, _ = keycaps.load_stl(stl)
    require(mesh.body_count == 1, stl)
    with ZipFile(project) as z:
        model = ET.fromstring(z.read("3D/3dmodel.model"))
        component, = model.findall(".//{*}component")
        item, = model.findall(".//{*}item")
        offset = sum(np.fromstring(node.get("transform"), sep=" ")[9:] for node in (component, item))
        data = ET.fromstring(z.read("3D/Objects/object_1.model"))
    vertices = np.array([[float(v.get(k)) for k in "xyz"] for v in data.findall(".//{*}vertex")])
    faces = np.array([[int(f.get(k)) for k in ("v1", "v2", "v3")] for f in data.findall(".//{*}triangle")])
    distance, indices = cKDTree(mesh.vertices).query(vertices + offset - [90, 90, 0])

    def oriented(f):
        return sorted(tuple(np.roll(row, -row.argmin())) for row in f)

    require(distance.max() < 1e-5 and oriented(indices[faces]) == oriented(mesh.faces), project, "STL mismatch")


def support(layers):
    """Measure every connected patch separately, including letters, deck, pedestals and tips."""
    previous = None
    minimum = 1.
    scale = 16
    for z, roads in sorted(layers.items()):
        image = Image.new("1", (180*scale, 180*scale))
        draw = ImageDraw.Draw(image)
        for a, b, width, _ in roads:
            u, v = a*scale, b*scale
            pixels = max(1, round(width*scale))
            radius = (pixels - 1)/2
            draw.line((*u, *v), 1, width=pixels)
            for x, y in (u, v):
                draw.ellipse((x-radius, y-radius, x+radius, y+radius), 1)
        mask = np.asarray(image)
        labels, count = ndimage.label(mask)
        require(count > 0, "Empty raster", z)
        if previous is not None:
            scores = np.bincount(labels[previous], minlength=count+1)[1:] / np.bincount(labels.ravel())[1:]
            minimum = min(minimum, float(scores.min()))
            require(minimum >= .60, "Low local support", z, minimum)
        previous = mask
    return minimum


def perimeter(roads):
    outer = [(a, b) for a, b, _, feature in roads if feature == "Outer wall"]
    require(len(outer) >= 4 and all(np.array_equal(b, a) for (_, b), (a, _) in
                                    zip(outer, outer[1:] + outer[:1])), "Broken perimeter")
    loop = sh.LineString([a for a, _ in outer] + [outer[-1][1]])
    require(loop.is_ring and sh.Polygon(loop).contains(sh.Point(0, 0)), "Invalid perimeter")
    return outer[0][0]


def solid_cross(ink, width, taper):
    """Require positive-width connections and material along all four arms, even on the lead."""
    require(ink.geom_type == "Polygon" and not ink.interiors, "Void or isolated path")
    half = tray.SPAN/2 - .24*taper
    # Inscribe straight strips up to the rounded ends, allowing for bead corner rounding.
    arm = width/2 - .12*taper
    core = sh.box(-half, -arm, half, arm) | sh.box(-arm, -half, arm, half)
    require(ink.contains(core.buffer(-.14)), "Missing arm or centre")


def inspect_posts(layers, flat, stl, fit):
    seats = list(tray.seats())
    positions = tray.positions(fit)
    centres = np.array([(x+90, y+90) for x, y, _ in positions])
    tree = cKDTree(centres)
    deck = tray.FIT_DECK if fit else tray.DECK
    seat = round(deck + tray.RISE, 2)
    for z, a, b in flat:
        if z > deck:
            require(tree.query(a)[1] == tree.query(b)[1] and z <= seat, "Unlifted travel", z, a, b)

    sockets = {}
    for kind, file in keycaps.FILES.items():
        _, cap = keycaps.load_stl(stl / f"{file}.stl")
        sockets[kind] = geom.planar_slice(cap, cap.bounding_box()[2] + .5)
    roots = crosses = 0
    for z, roads in sorted(layers.items()):
        if z <= deck:
            continue
        bins = defaultdict(list)
        for i, (a, b, width, feature) in zip(tree.query([r[0] for r in roads])[1], roads, strict=True):
            a, b = a - centres[i], b - centres[i]
            require(max(np.linalg.norm(a), np.linalg.norm(b)) < tray.ROOT, "Stray path", z)
            bins[i].append((a, b, width, feature))
        for i, (_, _, width) in enumerate(positions):
            paths = bins[i]
            x, y = perimeter(paths)
            if z <= seat:
                roots += 1
                continue
            require(y > 1.4 and abs(x) < .36, "Seam on socket flank", i, z, x, y)
            a, b, widths, _ = zip(*paths)
            lines = sh.linestrings(np.stack((a, b), axis=1))
            ink = sh.union_all(sh.buffer(lines, np.asarray(widths)/2, quad_segs=12))
            taper = max(0, 1 - (seat + tray.LENGTH - z + tray.LAYER/2)/tray.LEAD)
            solid_cross(ink, width, taper)
            if not fit:
                ink = affinity.rotate(ink, -seats[i].turn, (0, 0))
            for kind in sockets if fit else [seats[i].kind]:
                require(ink.disjoint(sockets[kind]), "Socket contact", kind, i, z)
            crosses += 1
    require(roots == len(positions)*round(tray.RISE/tray.LAYER)
            and crosses == len(positions)*round(tray.LENGTH/tray.LAYER), "Incomplete posts")
    return dict(pedestal_loops=roots, solid_cross_loops=crosses)


def audit(project, sliced, stl, fit):
    import build_3mf as bs

    result = json.loads((sliced.parent / "result.json").read_text())
    report, = result["sliced_plates"]
    require(result["return_code"] == 0 and not report["warning_message"], report["warning_message"])
    for path in (project, sliced):
        cap_roads.check_project_bed(path)
    layers, flat = defaultdict(list), []
    with ZipFile(sliced) as z:
        plate, = ET.fromstring(z.read("Metadata/slice_info.config")).findall("plate")
        info = bs.metadata(plate)
        require(info["outside"] == info["support_used"] == "false", "Bed or support")
        notices = [w.get("msg") for w in plate.findall("warning")]
        require(set(notices) <= {"not_support_traditional_timelapse"}, notices)
        raw = z.read("Metadata/plate_1.gcode").decode()
        _, supports = toolpaths._segments(
            z, (), collect=lambda label, h, a, b, w, f, v: layers[h].append((a, b, w, f)),
            travel=lambda h, m, pts: flat.append((h, pts[0], pts[-1])))
    require(not supports and not re.search("floating regions|empty layers|; FEATURE: (Support|Bridge|Sparse)", raw, re.I),
            "Unexpected unsupported extrusion")
    header = dict(re.findall(r"^; (\w+) = (.+)$", raw, re.M))
    process, filament, machine = bs.tray_presets()
    for key, value in (process | filament | machine | {"nozzle_diameter": "0.4",
                       "printer_settings_id": bs.estimate.MACHINE, "printable_area": "0x0,180x0,180x180,0x180"}).items():
        require(header[key].strip('"') == (value[0] if isinstance(value, list) else value), key, header[key])
    bed = cap_roads.check_bed_cycle(raw)
    top = (tray.FIT_DECK if fit else tray.DECK) + tray.RISE + tray.LENGTH
    levels = [round(i*tray.LAYER, 3) for i in range(1, round(top/tray.LAYER)+1)]
    require(levels == sorted(layers) == list(map(float, re.findall(r"^; Z_HEIGHT: (.+)$", raw, re.M)))
            and len(levels) == raw.count("; CHANGE_LAYER\n") == int(re.search(r"total layer number: (\d+)", raw)[1]),
            "Missing or shifted layers")
    return dict(seconds=int(info["prediction"]), grams=float(info["weight"]), bed=bed, notices=notices,
                warning_message=report["warning_message"], support_paths=supports,
                **rear_roads.adhesion(layers, tray.LAYER), minimum_contact=support(layers),
                **inspect_posts(layers, flat, stl, fit))
