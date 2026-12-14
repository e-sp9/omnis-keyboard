"""Generate unsliced A1 mini projects, or round-trip the existing projects with --verify."""

import argparse
import json
import re
import subprocess
import tempfile
import uuid
import zipfile
from collections import Counter
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from xml.etree import ElementTree as ET

import estimate
from omnis_a import manifest, workdir

HERE = Path(__file__).resolve().parent
STL = HERE / "stl"
PROJECTS = HERE / "3mf"
MODEL = "3D/3dmodel.model"
SETTINGS = "Metadata/project_settings.config"
CONFIG = "Metadata/model_settings.config"
PRODUCTION = "http://schemas.microsoft.com/3dmanufacturing/production/2015/06"
P_UUID = f"{{{PRODUCTION}}}UUID"
P_PATH = f"{{{PRODUCTION}}}path"
ET.register_namespace("p", PRODUCTION)
CORE = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
ET.register_namespace("", CORE)
COLORS = {"silver": "#B7BCC1", "black": "#27282B", "copper": "#BD7549"}


def row(part, count=1, y=90, pitch=24, x=90):
    """XY centres of STL bounding boxes, in mm. Never rotate on arrange."""
    return [(part, x + (i - (count - 1) / 2) * pitch, y) for i in range(count)]


PLATES = {
    "01a_silver_left_base": row("left_base"),
    "01b_silver_right_base": row("right_base"),
    "02a_black_left_plate": row("left_plate"),
    "02b_black_right_plate": row("right_plate"),
    "02c_black_left_foot": row("left_foot"),
    "02d_black_right_foot": row("right_foot"),
    "03_black_corner": row("left_corner_module", y=106) + row("left_encoder_retainer", y=52),
    "04_black_small": (
        row("plate_key", 6, 56, 15) + row("rear_switch_slider", 4, 74, 21)
        + row("left_corner_clamp", 2, 96, 21, 69) + row("left_corner_washer", 2, 96, 21, 111)
        + row("left_wheel", y=124)
    ),
    "05_black_cap_delta": row("keycap_enter", 2, 76, 32) + row("keycap_1u", 2, 104, 32),
    "06a_black_caps": (
        [item for y in (44, 67, 90, 113, 136) for item in row("keycap_1u", 6, y)]
        + row("keycap_1u", 4, 159)
        + row("keycap_space", 2, 21, 104) + row("keycap_enter", 2, 21, 32)
    ),
    "06b_copper_voice": row("keycap_voice"),
    "06c_black_ball_cup": row("right_ball_cup"),
    "07a_black_insert_fit": row("insert_fit_test"),
    "07b_black_rear_fit": row("rear_fit_test"),
    "07c_black_dial_fit": row("dial_fit_test"),
    "07d_black_fit": row("fit_test"),
    "07e_black_cap_fit": row("cap_fit_test"),
    "08a_black_left_mock": (
        row("left_main_pcb_mock", y=113) + row("left_corner_pcb_mock", y=42, x=55)
        + row("left_encoder_mock", y=42, x=111)
    ),
    "08b_black_right_mock": (
        row("right_main_pcb_mock", y=113, x=63) + row("right_aa_mock", 2, 113, 26, 143)
        + row("right_ball_pcb_mock", y=42, x=35) + row("right_sensor_mock", y=42, x=75)
        + row("rear_usb_pcb_mock", 2, 42, 46, 130)
    ),
}


def walls(items):
    settings = estimate.reinforcement(items[0][0])
    require(all(estimate.reinforcement(name) == settings for name, _, _ in items), "Mixed presets")
    return settings


def run_cli(work, *args):
    cmd = [estimate.APP, "--datadir", work / "data", "--outputdir", work, *args]
    subprocess.run(cmd, cwd=work, check=True, timeout=1200)


def metadata(node):
    return {m.get("key"): m.get("value") for m in node.findall("metadata") if m.get("key")}


def new_model():
    root = ET.Element(f"{{{CORE}}}model", {
        "unit": "millimeter", "xml:lang": "en-US", "requiredextensions": "p",
        "xmlns:BambuStudio": "http://schemas.bambulab.com/package/2021",
    })
    ET.SubElement(root, "metadata", name="BambuStudio:3mfVersion").text = "1"
    return root


def xml(node):
    for child in node.iter():
        child.attrib = dict(sorted(child.attrib.items()))
    ET.indent(node)
    return ET.tostring(node, encoding="utf-8", xml_declaration=True)


def check_entries(entries):
    for name, data in entries.items():
        if not re.fullmatch(r"(?:\[Content_Types\]\.xml|_rels/\.rels|3D/_rels/3dmodel\.model\.rels|"
                            r"3D/3dmodel\.model|3D/Objects/object_\d+\.model|"
                            r"Metadata/(?:model|project)_settings\.config)", name):
            raise ValueError(f"Unexpected ZIP entry: {name}")
        text = data.decode()
        # Only 3MF package targets may start with a slash. XML namespace URLs are not paths.
        if re.search(r"""(?i)(?:["'\s=]/(?!3D/)[\w.-]+/|/(?:Users|tmp|private|home|Volumes|var|opt|Applications|mnt)/|"""
                     r"\b[A-Z]:[\\/]|file:|~/|\\\\[^\s]+\\)", text) or str(Path.home()) in text:
            raise ValueError(f"Local path in {name}")


def write_project(path, entries):
    check_entries(entries)
    with zipfile.ZipFile(path, "w") as out:
        for name, data in sorted(entries.items()):
            info = zipfile.ZipInfo(name)  # 1980-01-01, independent of source mtime
            info.create_system = 3
            out.writestr(info, data, compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)


def generate(work, target, name, items):
    # Export each distinct STL once. Reuse its mesh for repeated build items.
    names = list(dict.fromkeys(part for part, _, _ in items))
    run_cli(work, "--load-settings", f"{work}/machine.json;{work}/process.json",
            "--load-filaments", work / "filament.json", "--orient", "0", "--arrange", "0",
            "--export-3mf", "raw.3mf", *(STL / f"{part}.stl" for part in names))
    with zipfile.ZipFile(work / "raw.3mf") as z:
        entries = project_entries(z, name, items)
    write_project(target / f"{name}.3mf", entries)


def relationships(paths):
    root = ET.Element("Relationships", xmlns="http://schemas.openxmlformats.org/package/2006/relationships")
    for n, path in enumerate(paths, 1):
        ET.SubElement(root, "Relationship", Target="/" + path, Id=f"rel-{n}",
                      Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel")
    return xml(root)


def project_entries(raw, name, items):
    """Use the CLI's mesh and preset data, never its resource order, IDs or UUIDs."""
    names = list(dict.fromkeys(part for part, _, _ in items))
    types = ET.Element("Types", xmlns="http://schemas.openxmlformats.org/package/2006/content-types")
    ET.SubElement(types, "Default", Extension="rels",
                  ContentType="application/vnd.openxmlformats-package.relationships+xml")
    ET.SubElement(types, "Default", Extension="model", ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml")
    entries = {"[Content_Types].xml": xml(types), "_rels/.rels": relationships([MODEL])}
    settings = json.loads(raw.read(SETTINGS))
    values = walls(items)
    settings["different_settings_to_system"][0] = ";".join(k for k, v in values.items() if settings[k] != v)
    settings.update(values)
    settings["filament_colour"] = [COLORS[name.split("_")[1]]]
    entries[SETTINGS] = json.dumps(settings, sort_keys=True, indent=1).encode()

    # Resolve all old references before assigning new IDs. Each input is a single-volume STL.
    source = ET.fromstring(raw.read(MODEL))
    objects = ET.fromstring(raw.read(CONFIG)).findall("object")
    by_name = {Path(metadata(obj)["name"]).stem: obj for obj in objects}
    require(len(objects) == len(names) and by_name.keys() == set(names), "Unexpected STL names")
    components = {o.get("id"): o.find("{*}components/{*}component")
                  for o in source.findall("{*}resources/{*}object")}
    templates = {item.get("objectid"): item for item in source.findall("{*}build/{*}item")}

    def uid(key):
        return str(uuid.uuid5(uuid.NAMESPACE_URL, f"{name}/{key}"))

    root = new_model()
    application = source.find("{*}metadata[@name='Application']")
    ET.SubElement(root, "metadata", name="Application").text = application.text
    resources = ET.SubElement(root, "resources")
    build = ET.SubElement(root, "build", {P_UUID: uid("build")})
    config = ET.Element("config")
    placements = {}
    paths = []
    for n, part in enumerate(names, 1):
        obj = by_name[part]
        old_id = obj.get("id")
        component = components[old_id]
        mesh_file = ET.fromstring(raw.read(component.get(P_PATH).lstrip("/")))
        mesh, = mesh_file.findall("{*}resources/{*}object")
        volume, = obj.findall("part")
        require(mesh.get("id") == component.get("objectid") == volume.get("id"), f"Mesh link: {part}")

        # Odd IDs are volumes, even IDs are their parents. The path and both ends
        # of each link are derived from the same ordinal, including OPC relationships.
        oid, vid = str(2 * n), str(2 * n - 1)
        path = f"3D/Objects/object_{n}.model"
        paths.append(path)
        mesh_root = new_model()
        mesh.attrib = {"id": vid, P_UUID: uid(f"mesh/{part}"), "type": "model"}
        ET.SubElement(mesh_root, "resources").append(mesh)
        ET.SubElement(mesh_root, "build")
        entries[path] = xml(mesh_root)

        parent = ET.SubElement(resources, "object", {"id": oid, P_UUID: uid(f"object/{part}"), "type": "model"})
        transform = component.get("transform")
        ET.SubElement(ET.SubElement(parent, "components"), "component",
                      {P_PATH: "/" + path, "objectid": vid, P_UUID: uid(f"component/{part}"), "transform": transform})
        cx, cy, _ = map(float, transform.split()[9:])
        placements[part] = oid, cx, cy, templates[old_id].get("transform").split()[-1]

        obj.set("id", oid)
        volume.set("id", vid)
        volume.set("uuid", uid(part))
        volume.find("metadata[@key='source_file']").set("value", f"{part}.stl")
        for key in ("source_object_id", "source_volume_id"):
            volume.find(f"metadata[@key='{key}']").set("value", "0")
        for key, value in values.items():
            ET.SubElement(obj, "metadata", key=key, value=value)
        for node in (obj, volume):
            node[:] = sorted(node, key=lambda child: (child.tag != "metadata", child.get("key", "")))
        config.append(obj)

    entries["3D/_rels/3dmodel.model.rels"] = relationships(paths)
    plate = ET.SubElement(config, "plate")
    for key, value in (("plater_id", "1"), ("plater_name", ""), ("locked", "false"),
                       ("filament_map_mode", "Auto For Flush")):
        ET.SubElement(plate, "metadata", key=key, value=value)
    counts = Counter()
    for label, (part, x, y) in enumerate(items, 101):
        oid, cx, cy, z = placements[part]
        ET.SubElement(build, "item", {"objectid": oid, P_UUID: uid(label), "printable": "1",
                                     "transform": f"1 0 0 0 1 0 0 0 1 {x-cx:.7f} {y-cy:.7f} {z}"})
        instance = ET.SubElement(plate, "model_instance")
        for key, value in (("object_id", oid), ("instance_id", counts[part]), ("identify_id", label)):
            ET.SubElement(instance, "metadata", key=key, value=str(value))
        counts[part] += 1
    ET.SubElement(config, "assemble")
    entries[MODEL] = xml(root)
    entries[CONFIG] = xml(config)
    return entries


def build(target):
    target.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=workdir.scratch()) as folder:
        work = Path(folder).resolve()
        for kind, profile in (("machine", estimate.MACHINE), ("process", estimate.PROCESS),
                              ("filament", estimate.FILAMENT)):
            preset = estimate.resolve(kind, profile)
            if kind == "process":
                preset["enable_support"] = "0"
            (work / f"{kind}.json").write_text(json.dumps(preset))
        for name, items in PLATES.items():
            generate(work, target, name, items)
            print(name, len(items), flush=True)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check_project(path, items):
    with zipfile.ZipFile(path) as z:
        entries = {key: z.read(key) for key in z.namelist()}
        require(len(entries) == len(z.namelist()), "Duplicate ZIP entries")
    check_entries(entries)
    settings = json.loads(entries[SETTINGS])
    values = walls(items)
    for key, value in dict(values, printer_settings_id=estimate.MACHINE, print_settings_id=estimate.PROCESS,
                           filament_settings_id=[estimate.FILAMENT], enable_support="0",
                           filament_colour=[COLORS[path.stem.split("_")[1]]]).items():
        require(settings[key] == value, key)
    different = settings["different_settings_to_system"][0].split(";")
    for key, default in (("wall_generator", "classic"), ("wall_loops", "2")):
        require((key in different) == (values[key] != default), f"Preset difference: {key}")
    if "top_shell_layers" in values:
        require("top_shell_layers" in different, "Missing solid top override")
    config = ET.fromstring(entries[CONFIG])
    plate, = config.findall("plate")
    objects = {obj.get("id"): metadata(obj) for obj in config.findall("object")}
    root = ET.fromstring(entries[MODEL])
    counts = Counter()
    offsets = []
    for item, instance, (part, x, y) in zip(root.findall(".//{*}build/{*}item"),
                                            plate.findall("model_instance"), items, strict=True):
        oid = item.get("objectid")
        obj = objects[oid]
        require(obj["name"] == f"{part}.stl" and values.items() <= obj.items(), f"Object settings: {part}")
        meta = metadata(instance)
        require(meta["object_id"] == oid and int(meta["instance_id"]) == counts[oid], "Instance mismatch")
        counts[oid] += 1
        component = root.find(f".//{{*}}object[@id='{oid}']/{{*}}components/{{*}}component")
        transform = list(map(float, item.get("transform").split()))
        local = list(map(float, component.get("transform").split()))
        require(transform[:9] == local[:9] == [1, 0, 0, 0, 1, 0, 0, 0, 1] and
                abs(transform[11]) < 0.0001 and item.get("printable") == "1", f"Orientation: {part}")
        require(abs(transform[9] + local[9] - x) < 0.001 and abs(transform[10] + local[10] - y) < 0.001,
                f"Position: {part}")
        offsets.append(transform[9:11])
    return offsets


def check_header(gcode, values):
    settings = dict(re.findall(r"^; (\w+) = (.*)$", gcode, re.M))
    for key, value in dict(values, enable_support="0", initial_layer_line_width="0.5", nozzle_diameter="0.4", layer_height="0.2",
                           printable_area="0x0,180x0,180x180,0x180", print_settings_id=estimate.PROCESS,
                           printer_settings_id=estimate.MACHINE, filament_settings_id=estimate.FILAMENT).items():
        require(settings[key].strip('"') == value, f"G-code {key}: expected {value}, got {settings[key]}")


def inspect_plate(z, items, offsets, p):
    from collections import defaultdict
    from itertools import combinations

    import numpy as np
    from omnis_a import pad_checks, toolpaths

    plate, = ET.fromstring(z.read("Metadata/slice_info.config")).findall("plate")
    info = metadata(plate)
    require(info["outside"] == info["support_used"] == "false", "Outside bed or support used")
    gcode = z.read("Metadata/plate_1.gcode").decode()
    check_header(gcode, walls(items))
    require("; FEATURE: Support" not in gcode, "Support sections")
    # BambuStudio assigns fresh labels to copies. Read them from the re-export.
    objects = {}
    for obj, (part, _, _), offset in zip(plate.findall("object"), items, offsets, strict=True):
        label = int(obj.get("identify_id"))
        require(obj.get("name") == f"{part}.stl" and obj.get("skipped") == "false"
                and label not in objects, f"Missing or duplicate instance: {part}")
        objects[label] = (part, np.array(offset), defaultdict(list), defaultdict(list))

    def collect(label, level, a, b, width, feature, feed):
        _, origin, layers, feeds = objects[label]
        layers[level].append((a - origin, b - origin, width, feature))
        feeds[level].append(feed)

    _, support = toolpaths._segments(z, (), collect=collect)
    require(not support, "Support extrusion")
    boxes, results = [], []
    for part, origin, layers, feeds in objects.values():
        # A disjoint XY bounding box per copy is stricter than testing individual layers.
        roads = [road for layer in layers.values() for road in layer]
        require(roads and any(r[3] == "Outer wall" for r in roads), f"No walls: {part}")
        points = np.array([r[:2] for r in roads]) + origin
        radius = np.array([r[2] for r in roads])[:, None, None] / 2
        low = (points - radius).min(axis=(0, 1))
        high = (points + radius).max(axis=(0, 1))
        require(np.all(low >= 5) and np.all(high <= 175), f"Bed margin: {part} {low}, {high}")
        boxes.append((low, high))
        lines = toolpaths.inspect(z, part, p, STL / f"{part}.stl", roads=(layers, feeds))
        require(not estimate.failed_roads(lines, part), f"Road audit: {part} {lines}")
        if part == "cap_fit_test":
            require(lines["cap_fit_layers"]["count"] and len(lines["cap_fit_posts"]) == 12 and
                    all(r["empty_layers"] < r["layers"] for r in lines["cap_fit_posts"]), "Missing posts")
        if part.endswith("_foot"):
            lines["pad_bridge_ends"] = pad_checks.bridge_ends(layers, part, p)
        results.append((part, lines))
    for (a, b), (c, d) in combinations(boxes, 2):
        require(np.maximum(c - b, a - d).max() >= 3, f"Object spacing: {a}..{b}, {c}..{d}")
    return results, dict(seconds=int(info["prediction"]), grams=float(info["weight"]),
                         margin_mm=min(min(lo.min(), 180-hi.max()) for lo, hi in boxes))


def audit_parts(parts, files, p):
    from omnis_a import plate_audit, rear_roads

    results = {files[name]: values for name, values in parts}
    require(set(results) == set(files.values()), "Incomplete STL set")
    holes = sum(values.get("inserts", 0) for _, values in parts)
    require(holes == 47, f"Insert count: {holes}")
    print(f"{holes} inserts, sparse and missing area 0.00000 mm²")
    # Check every copy, then group identical reports (including any variation).
    for name, audit, args in (("plate_key", plate_audit.audit, (files, p.layer)),
                              ("rear_switch_slider", rear_roads.audit, ())):
        reports = Counter()
        for part, values in parts:
            if part == name:
                results[files[name]] = values
                with redirect_stdout(StringIO()) as output:
                    audit(results, *args)
                reports[output.getvalue()] += 1
        for report, count in reports.items():
            print(f"{name} x {count}\n{report}", end="")


def slice_project(path, work):
    work.mkdir(parents=True, exist_ok=True)
    output = work / "out.3mf"
    output.unlink(missing_ok=True)
    run_cli(work, "--slice", "0", "--export-3mf", output.name, path)
    return output


def verify(folder, p, files):
    require({path.stem for path in folder.glob("*.3mf")} == PLATES.keys(), "Project list")
    parts, report = [], {}
    for name, items in PLATES.items():
        print(name, flush=True)
        path = folder / f"{name}.3mf"
        offsets = check_project(path, items)
        sliced = slice_project(path, workdir.scratch("roundtrip", name).resolve())
        with zipfile.ZipFile(sliced) as z:
            results, report[name] = inspect_plate(z, items, offsets, p)
            negative_controls(path, items, offsets, p, z.read("Metadata/plate_1.gcode").decode())
        plate, = json.loads((sliced.parent / "result.json").read_text())["sliced_plates"]
        require(plate["warning_message"] == "", f"{name}: {plate['warning_message']}")
        report[name]["warning_message"] = plate["warning_message"]
        report[name]["adhesion_layers"] = sum(r["adhesion_layers"] for _, r in results)
        report[name]["floating_islands"] = sum(r["floating_islands"] for _, r in results)
        for _, lines in results:
            if "pad_bridge_ends" in lines:
                report[name]["pad_bridge_ends"] = lines["pad_bridge_ends"]
        parts.extend(results)
        print(report[name], flush=True)
    audit_parts(parts, files, p)
    workdir.scratch("plates.json").write_text(json.dumps(report, indent=2))


def wall_extrusion(gcode):
    """Relative filament length of inner walls per object in the A1 mini G-code."""
    lengths = Counter()
    label = None
    inner = False
    for line in gcode.splitlines():
        if line.startswith("; OBJECT_ID:"):
            label = int(line.split(":")[1])
        elif line.startswith("; FEATURE:"):
            inner = line == "; FEATURE: Inner wall"
        elif inner and line.startswith(("G1 ", "G2 ", "G3 ")) and (" X" in line or " Y" in line):
            match = re.search(r" E([.\d]+)", line)
            if match:
                lengths[label] += float(match[1])
    return lengths


def negative_controls(path, items, offsets, p, original):
    """Independently revert each nonstandard setting at both scopes and reslice."""
    expected = walls(items)
    positive = wall_extrusion(original)
    for key, default in (("wall_loops", "2"), ("wall_generator", "classic")):
        if expected[key] == default:
            continue
        work = workdir.scratch("controls", path.stem, key).resolve()
        work.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(path) as z:
            entries = {k: z.read(k) for k in z.namelist()}
        settings = json.loads(entries[SETTINGS])
        settings[key] = default
        settings["different_settings_to_system"][0] = ";".join(
            k for k in settings["different_settings_to_system"][0].split(";") if k != key)
        entries[SETTINGS] = json.dumps(settings).encode()
        config = ET.fromstring(entries[CONFIG])
        for obj in config.findall("object"):
            obj.remove(obj.find(f"metadata[@key='{key}']"))
        entries[CONFIG] = xml(config)
        control = work / path.name
        write_project(control, entries)
        print(f"Negative control: {path.stem}, {key}={default}", flush=True)
        with zipfile.ZipFile(slice_project(control, work)) as z:
            gcode = z.read("Metadata/plate_1.gcode").decode()
            name = items[0][0]
            if key == "wall_generator" and name in estimate.SILVER:
                from omnis_a import rear_roads, toolpaths

                # The re-export recentres the STL in a component. Keep the
                # original build translation, as in inspect_plate.
                layers = {0.2: [], 0.4: []}
                origin, = offsets

                def collect(label, level, a, b, width, feature, feed):
                    if level in layers:
                        layers[level].append((a - origin, b - origin, width, feature))

                toolpaths._segments(z, (), collect=collect)
                count = rear_roads.classic_control(layers, name, p)
                print(f"{name}: missing first layer and {count} floating islands at Z=0.4")
        check_header(gcode, {**expected, key: default})
        try:
            check_header(gcode, expected)
        except ValueError as error:
            require(key in str(error), str(error))
        else:
            raise ValueError(f"Missed negative control: {key}")
        negative = wall_extrusion(gcode)
        require(positive.keys() == negative.keys() and len(positive) == len(items), "Wall count mismatch")
        for label, amount in positive.items():
            delta = amount - negative[label]
            require((delta if key == "wall_loops" else abs(delta)) > 0.01,
                    f"No change in inner walls: {key} {label} {delta}")
            print(f"Rejected {key}={default}, object {label}, inner wall delta {delta:.3f} mm")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--verify", action="store_true", help="slice and audit existing projects without presets")
    mode.add_argument("--render-preview", action="store_true", help="draw the projects using the README estimates")
    parser.add_argument("--dir", type=Path, default=PROJECTS, help="project directory")
    args = parser.parse_args()
    _, p, files = manifest.load_intact_set(STL, None, None)
    require(manifest.fingerprint(STL, files) == "7dd578f1174f", "Expected A-5.7.4 with 3.0 mm pilots")
    workdir.scratch().mkdir(parents=True, exist_ok=True)
    if args.verify:
        verify(args.dir.resolve(), p, files)
    elif args.render_preview:
        from omnis_a.bambu_preview import render

        render(args.dir.resolve(), PLATES, HERE / "README.md", HERE / "preview/bambu_plates.png")
    else:
        build(args.dir.resolve())


if __name__ == "__main__":
    main()
