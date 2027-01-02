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

from omnis_case.params import DEFAULT

import cap_seams
import estimate
import keycap_tray as tray
from omnis_case import manifest, workdir, cap_plates, cap_stand, keycaps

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
FILAMENT_COLOUR = "#50545A"


def row(part, count=1, y=90, pitch=24, x=90):
    """XY centres of STL bounding boxes, in mm. Never rotate on arrange."""
    return [(part, x + (i - (count - 1) / 2) * pitch, y) for i in range(count)]


def battery_parts(side, x, y):
    return [(f"{side}_battery_{part}", x + dx, y)
            for part, dx in (("cap", 0), ("roof", 41), ("leaf", 76))]


KEEPER = "right_ball_keeper"
KEEPERS = [(KEEPER, 29, 86 + 11 * i) for i in range(3)]
PLATES = {
    "01a_left_case": row("left_base"),
    "01b_right_case": row("right_base"),
    "02a_left_plate": row("left_plate"),
    "02b_right_plate": row("right_plate"),
    "03a_left_bottom": row("left_foot"),
    "03b_right_bottom": row("right_foot"),
    "03c_battery_parts": battery_parts("left", 51, 58) + battery_parts("right", 51, 122),
    "04a_left_corner_module": row("left_corner_module"),
    "04b_left_corner_bezel": row("left_control_frame"),
    "04c_small_parts": (
        row("plate_key", 6, 56, 15) + row("rear_switch_slider", 4, 74, 21)
        + row("left_corner_clamp", 2, 96, 21, 69) + row("left_corner_bridge", x=112, y=92)
        + row("left_corner_latch", x=147, y=96)
        + row("left_wheel", x=61, y=124) + row("left_encoder_retainer", x=107, y=127) + row("left_wheel_journal", x=141, y=124)
    ),
    # Rear socket changes the bounding box. Keep the old bayonet centre in bed coordinates.
    "05_right_trackball": row("right_ball_cup", x=90.0002, y=129.43916)
                          + row("right_ball_bezel", y=48) + KEEPERS,
    **{name: cap_plates.items(name) for name in cap_plates.ROWS},
}


ACCESSORIES = {tray.PROJECT: row(tray.PART)}
TRAYS = (tray.PART, tray.FIT)
LID = "left_battery_cap"
LID_ITEMS = row(LID)
POWER_HOSTS = ("left_foot", "right_foot", "rear_fit_test")
POWER_PROJECTS = {
    "03a_left_bottom_45C": PLATES["03a_left_bottom"],
    "03b_right_bottom_45C": PLATES["03b_right_bottom"],
    "rear_switch_slider_45C": row("rear_switch_slider", 2, pitch=18),
    "rear_power_test_45C": row("rear_fit_test", y=95) + row("rear_switch_slider", 2, 78, 18),
}
LID_SURFACE = {"wall_loops": "0", "bottom_surface_pattern": "concentric"}
CORNER_45C = "04a_left_corner_module_45C"
CORNER_ITEMS = PLATES["04a_left_corner_module"]


LATCH_45C = "left_upper_latch_4parts_45C"
LATCH_ITEMS = [("left_control_frame", 48, 48), ("left_corner_module", 48, 125),
               ("left_corner_bridge", 118, 40), ("left_corner_latch", 118, 75)]


def lid_presets():
    return (walls(LID_ITEMS) | dict(curr_bed_type=cap_plates.BED, enable_support="0"),
            cap_plates.FILAMENT, {})


def power_presets(items, pilot_d):
    process = walls(items, pilot_d) | dict(
        curr_bed_type=cap_plates.BED, timelapse_type="1", enable_prime_tower="1",
        prime_tower_width="6", prime_tower_brim_width="0", enable_support="0")
    if items == POWER_PROJECTS["rear_switch_slider_45C"]:
        # Classic / two walls are the system defaults.
        del process["wall_generator"], process["wall_loops"]
        process["initial_layer_speed"] = [process["initial_layer_speed"]]
    return process, cap_plates.FILAMENT, key_presets()[2] | dict(z_hop=["0.26"])


def corner_presets(pilot_d, items=CORNER_ITEMS):
    # The A1 mini warns on traditional timelapse or a missing purge tower.
    process = walls(items, pilot_d) | dict(
        curr_bed_type=cap_plates.BED, timelapse_type="1", enable_prime_tower="1",
        prime_tower_width="18", prime_tower_brim_width="0", enable_support="0", infill_direction="40",
    )
    machine = key_presets()[2].copy()
    if items == LATCH_ITEMS:
        machine.update(z_hop=["0.6"])
    return process, cap_plates.FILAMENT, machine


def tray_presets():
    process = cap_plates.PROCESS | {
        "layer_height": str(tray.LAYER), "initial_layer_print_height": str(tray.LAYER),
        "top_shell_layers": "7", "bottom_shell_layers": "11", "wall_loops": "4",
        "outer_wall_line_width": "0.56", "inner_wall_line_width": "0.48",
        "outer_wall_speed": ["45"], "inner_wall_speed": ["90"], "resolution": "0.001",
        "elefant_foot_compensation": "0.12", "min_feature_size": "50%",
    }
    return process, cap_plates.FILAMENT, cap_plates.MACHINE | {"z_hop": ["0.42"]}


PROFILE = "Metadata/layer_heights_profile.txt"
VARIABLE = estimate.UPPER_CASES
CUPS = ("right_ball_cup",)
CUP_45C = "right_ball_cup_45C"
TRACKBALL = PLATES["05_right_trackball"]
CUP_ITEMS = TRACKBALL[:1] + KEEPERS


def cup_presets():
    process = walls(CUP_ITEMS) | dict(curr_bed_type=cap_plates.BED, timelapse_type="1", enable_prime_tower="1",
                   prime_tower_width="8", prime_tower_brim_width="0")
    machine = {k: [v] for k, v in machine_settings(CUPS[0]).items()}
    return process, cap_plates.FILAMENT, machine



RANGES = "Metadata/layer_config_ranges.xml"


BEZEL = "left_control_frame"
SMALL = "plate_key"
KEY_ITEMS = row(SMALL, 6, pitch=9)
MODULE = "left_corner_module"
BAR_SEATS = (("macro", 62, 119), ("voice", 110, 119))


def corner_key_items():
    return [(keycaps.FILES[n], *(cap_plates.middle(n) + [x, y])) for n, x, y in BAR_SEATS]


def key_presets():
    process = estimate.KEY_SETTINGS | dict(
        curr_bed_type=cap_plates.BED, enable_support="0", brim_type="no_brim", brim_width="0",
        # The A1 mini reports a warning for traditional timelapse or a missing purge tower.
        timelapse_type="1", enable_prime_tower="1", prime_tower_width="18", prime_tower_brim_width="0",
        initial_layer_speed="20", initial_layer_infill_speed="25", small_perimeter_speed="100%",
        bottom_shell_layers="6", top_shell_layers="6", reduce_infill_retraction_mode="Disabled",
    )
    speeds = {"initial_layer_speed", "initial_layer_infill_speed", "small_perimeter_speed",
              "outer_wall_speed", "inner_wall_speed"}
    return ({k: [v] if k in speeds else v for k, v in process.items()}, cap_plates.FILAMENT,
            dict(z_hop=["0.4"], z_hop_types=["Normal Lift"], retraction_minimum_travel=["0"]))


def layer_ranges(part, count=1):
    # BambuStudio uses one-based ordinal object indices for variable layers.
    root = ET.Element("objects")
    bands = ([(.2, 1., .08)],) * count if part == BEZEL else (
        [(17.2, 20.8, .08), (26.4, 37.8, .10)],
    )
    for i, spans in enumerate(bands, 1):
        obj = ET.SubElement(root, "object", id=str(i))
        for lo, hi, step in spans:
            band = ET.SubElement(obj, "range", min_z=f"{lo:g}", max_z=f"{hi:g}")
            ET.SubElement(band, "option", opt_key="layer_height").text = str(step)
    if part in CUPS:
        for key, value in (("inner_wall_line_width", "0.55"), ("wall_loops", "16")):
            ET.SubElement(root[0][-1], "option", opt_key=key).text = value
        root[0][-1][:] = sorted(root[0][-1], key=lambda opt: opt.get("opt_key"))
    return xml(root)


def cap_profiles(names):
    # Studio indexes both files by distinct object, starting at one (not by instance or XML id).
    root, lines = ET.Element("objects"), []
    for i, part in enumerate(names, 1):
        group = ET.SubElement(root, "object", id=str(i))
        name = keycaps.KINDS[part]
        points = [0, cap_stand.LAYER]
        for lo, hi, options in cap_plates.bands(name):
            band = ET.SubElement(group, "range", min_z=str(lo), max_z=str(hi))
            for field, value in options.items():
                ET.SubElement(band, "option", opt_key=field).text = value
            if (lo, hi) in cap_plates.coarse_bands(name):
                points.extend([lo, 0.08, lo, 0.12, hi, 0.12, hi, 0.08])
        points.extend([cap_stand.printable(name).bounding_box()[-1], 0.08])
        lines.append(f"object_id={i}|" + ";".join(map(str, points)) + "\n")
    return {RANGES: xml(root), PROFILE: "".join(lines).encode()}


def apply_presets(settings, groups):
    root = estimate.APP.parents[1] / "Resources/profiles/BBL"
    preset = estimate.resolve("filament", cap_plates.MATERIAL, root=root)
    require(estimate.MACHINE in preset["compatible_printers"], "Incompatible filament")
    # Replace the complete single-filament profile, retaining Studio's project encoding.
    for key, value in preset.items():
        if isinstance(settings.get(key), list) and isinstance(value, list) and len(value) == 1:
            settings[key] = value
    for key in ("pre_start_fan_time", "fins_extrude_safe_temp"):
        if key not in preset:
            settings.pop(key, None)
    settings["filament_ids"] = [preset["filament_id"]]
    settings["filament_settings_id"] = [cap_plates.MATERIAL]
    settings["filament_colour"] = [cap_plates.CHARCOAL]
    settings.update({key: [str(cap_plates.BED_TEMP)] for key in cap_plates.BED_KEYS})
    for slot, group in enumerate(groups):
        keys = group
        if slot == 1:
            keys = cap_plates.BED_OVERRIDES
            require(group.items() <= settings.items(), "PolyTerra profile changed")
        settings["different_settings_to_system"][slot] = ";".join(sorted(keys))
        settings.update(group)


def object_settings(part, values, items=None):
    if part == "rear_switch_slider" and items and items[0][0] == "rear_fit_test":
        return walls(PLATES["04c_small_parts"]) | dict(bottom_shell_layers="3", xy_contour_compensation="0")
    if part == LID:
        return values | dict(seam_position="back", seam_gap="0%")
    if part == SMALL:
        return estimate.reinforcement(part) | estimate.KEY_SETTINGS | {"initial_layer_speed": values["initial_layer_speed"]}
    if part in TRAYS:
        return {}
    if part in keycaps.KINDS:
        if keycaps.KINDS[part] in keycaps.LETTERS:
            return {"min_bead_width": "80%", "min_feature_size": "90%"}
        if keycaps.KINDS[part] in keycaps.BAR_HEM:
            return dict(min_bead_width="55%", min_feature_size="51%", resolution="0.001",
                        outer_wall_speed="30", inner_wall_speed="30",
                        seam_position="aligned" if part == keycaps.FILES["voice"] else "back")
        return {"min_bead_width": "75%", "min_feature_size": "85%"}
    if part == KEEPER:
        return dict(outer_wall_line_width="0.42", inner_wall_line_width="0.45",
                    elefant_foot_compensation="0.018", xy_hole_compensation="0",
                    outer_wall_speed="30", inner_wall_speed="45", initial_layer_speed="20",
                    wall_loops="5", brim_type="no_brim", seam_gap="0%")
    if part in CUPS:
        return values | dict(xy_hole_compensation="0.035", elefant_foot_compensation="0.1",
                             outer_wall_line_width="0.59", brim_type="outer_only", brim_width="5",
                             brim_object_gap="0.15", inner_wall_speed="300")
    if part in ("left_wheel", "left_encoder_retainer", "left_wheel_journal"):
        return estimate.reinforcement(part)
    if part == "left_corner_module" and items == LATCH_ITEMS:
        return estimate.reinforcement(part) | dict(outer_wall_line_width="0.42", seam_gap="10%")
    if part in estimate.LOCK or part == "left_corner_module":
        return estimate.reinforcement(part)
    if part == "right_ball_bezel":
        return values | dict(wall_loops="12")
    return values | estimate.latch_settings(part)


def profile(part, items=None):
    if part == BEZEL:
        # Smooth timelapse needs one common layer schedule across the plate.
        ends = (21.4885, 26.375, 7.4, 20.35) if items == LATCH_ITEMS else (21.4885,)
        return "".join(f"object_id={i}|0;0.2;0.2;0.2;0.2;0.08;1;0.08;1;0.2;{end};0.2\n"
                       for i, end in enumerate(ends, 1)).encode()
    if part in CUPS:
        first = ("object_id=1|0;0.2;"
                 "17.2;0.2;17.2;0.08;20.8;0.08;20.8;0.2;26.4;0.2;26.4;0.1;37.8000;0.1\n")
        if len(items) == 1:
            return first.encode()
        face = "" if items == CUP_ITEMS else "object_id=2|0;0.2;0.2;0.2;5.2;0.2\n"
        return (first + face + f"object_id={3 if face else 2}|0;0.2;0.2;0.2;1.4;0.2\n").encode()
    start, end = 54, 75.6360855
    return f"object_id=1|0;0.2;{start};0.2;{start};0.12;{end};0.12\n".encode()


def walls(items, pilot_d=DEFAULT.insert_hole_d):
    if items == KEY_ITEMS:
        return estimate.reinforcement(SMALL) | {
            k: v[0] if isinstance(v, list) else v for k, v in key_presets()[0].items()
        }
    if items[0][0] in TRAYS:
        require(items == row(items[0][0]), "Expected one centred tray")
        return {k: v[0] if isinstance(v, list) else v for k, v in tray_presets()[0].items()}
    if any(part in keycaps.KINDS for part, _, _ in items):
        require(all(name in keycaps.KINDS for name, _, _ in items), "Mixed cap presets")
        return {k: v[0] if isinstance(v, list) else v for k, v in cap_plates.presets()[0].items()}
    if items == POWER_PROJECTS["rear_power_test_45C"]:
        return walls(PLATES["03a_left_bottom"], pilot_d)
    if items == POWER_PROJECTS["rear_switch_slider_45C"]:
        return walls(PLATES["04c_small_parts"], pilot_d)
    settings = estimate.reinforcement(items[0][0], pilot_d)
    part = items[0][0]
    if part == SMALL:
        # Preserve the standard small fasteners. The wheel and retainer
        # carry their own wall generator, speeds and shell counts.
        return settings | dict(resolution="0.001", enable_arc_fitting="0", initial_layer_speed="25")
    if items == LATCH_ITEMS:
        return walls(row(BEZEL), pilot_d)
    require(all(estimate.reinforcement(name, pilot_d) == settings for name, _, _ in items), "Mixed presets")
    if part == LID:
        # A1 mini reports traditional timelapse warnings even when the
        # result JSON is clean. Keep a smooth timelapse tower on both plates.
        settings.update(resolution="0.001", enable_arc_fitting="0", initial_layer_line_width="0.5",
                        timelapse_type="1", enable_prime_tower="1", prime_tower_width="6", prime_tower_brim_width="0")
    if part == BEZEL:
        settings.update(bottom_shell_layers="10", seam_gap="0%", outer_wall_line_width="0.52", resolution="0.001",
                        enable_arc_fitting="0", overhang_1_4_speed="40", overhang_2_4_speed="30",
                        overhang_3_4_speed="25", overhang_4_4_speed="20")
    if part in VARIABLE:
        settings.update(wall_generator="arachne", sparse_infill_pattern="crosshatch",
                        brim_type="outer_only", brim_width="8",
                        brim_object_gap="0.15", bridge_speed="25", overhang_1_4_speed="75",
                        overhang_2_4_speed="35", overhang_3_4_speed="22", overhang_4_4_speed="12")
        settings.update(enable_support="1", support_type="tree(manual)", support_on_build_plate_only="0",
                        raft_first_layer_expansion="0.1", raft_first_layer_density="100%",
                        support_base_pattern="rectilinear-grid")
        # A sparse core leaves the crest roof bridging at Z=74.64 on the left.
        settings.update(reduce_infill_retraction_mode="Disabled", minimum_sparse_infill_area="5000")
    if part == "right_base":
        settings.update(outer_wall_line_width="0.43")
    if part in estimate.UPPER_CASES:
        settings.update(support_interface_spacing="0.1",
                        support_object_xy_distance="0.32" if part == "right_base" else "0.34",
                        tree_support_branch_diameter="3.2",
                        support_interface_top_layers="3", independent_support_layer_height="0",
                        tree_support_wall_count="2")
    if part == "left_base":
        settings.update(support_speed="70", support_interface_speed="40",
                        reduce_infill_retraction_mode="Disabled")
    if part in CUPS:
        settings.update(
            minimum_sparse_infill_area="5000",
            brim_type="no_brim",
            wall_loops="5",
            seam_gap="0%",
            xy_hole_compensation="0.025",
            elefant_foot_compensation="0.045",
            wall_generator="arachne",
            filter_out_gap_fill="1",
            bridge_speed="25",
            internal_solid_infill_speed="180",
            top_surface_speed="130",
            inner_wall_speed="240",
            overhang_1_4_speed="40",
            overhang_2_4_speed="30",
            overhang_3_4_speed="20",
            overhang_4_4_speed="12",
            travel_speed="300",
            reduce_infill_retraction_mode="Disabled",
            top_surface_pattern="concentric",
            top_surface_line_width="0.49",
            outer_wall_speed="200",
            outer_wall_line_width="0.46",
            internal_solid_infill_pattern="concentric",
            default_acceleration="6000",
            outer_wall_acceleration="5000",
            travel_acceleration="10000",
        )
    return settings


def machine_settings(part):
    if part == SMALL:
        return {"slow_down_min_speed": "25"}
    # Lift vertically between the four isolated bezel hooks as well.
    settings = {"z_hop": "0.6"} if part in (*VARIABLE, *CUPS, BEZEL) or part.endswith("_plate") else {}
    if settings:
        settings.update(z_hop_types="Normal Lift", retraction_minimum_travel="0")
    return settings


def enforcers(part, inset=1.):
    if part not in estimate.UPPER_CASES:
        return
    from omnis_case.params import DEFAULT

    x, y, _ = DEFAULT.rear_origin
    # The reflection in rear_frame cancels the final right-hand STL reflection.
    origin = x if part == "left_base" else -x
    # Shift the left rear tree away from the brim so each trunk releases separately.
    rear_y = y + (1.75 if part == "left_base" else 1.50)
    yield "3", "Bezel", (origin + 6.05, rear_y, 5.2), (24.0 - inset, 0.60, 10.4)
    sign = 1 if part == "left_base" else -1
    yield "5", "Web", (69 * sign, 11.1, 55.8), (4, 12, 8)
    if part == "right_base":
        # The cropped crest needs a shorter fork to release the tree past the rim.
        # X sets where the branch to the rib leaves the trunk. Keep it mid-channel (X=-73..-63).
        yield "6", "Wing", (-72.1, -13.5, 69), (23, 23, 10)
    else:
        # Share one broad root with the rib. A longer fork catches under the lip.
        yield "6", "Wing", (69, -15.6, 68.9), (22, 18.8, 10)


def volumes_for(part):
    if part in POWER_HOSTS:
        from omnis_case import rear
        x, y = rear.legend_center(DEFAULT, part)
        yield "13", "Power ON", (x, y, .1), (12.2, 4.65, .2)
    if part == LID:
        # 03c uses IDs 1..12 for its six bodies and parents.
        yield "13", "OMNIS", (19, 0, .1), (10, 30, .2)
    yield from enforcers(part)


def add_volumes(part, mesh_root, parent, obj, path, uid):
    import trimesh

    for vid, name, (x, y, z), size in volumes_for(part):
        box = trimesh.creation.box(size)
        resource = ET.SubElement(mesh_root.find("resources"), "object",
                                 {"id": vid, P_UUID: uid("mesh/" + name), "type": "model"})
        mesh = ET.SubElement(resource, "mesh")
        vertices = ET.SubElement(mesh, "vertices")
        for point in box.vertices:
            ET.SubElement(vertices, "vertex", dict(zip("xyz", map(str, point))))
        triangles = ET.SubElement(mesh, "triangles")
        for face in box.faces:
            ET.SubElement(triangles, "triangle", dict(zip(("v1", "v2", "v3"), map(str, face))))
        ET.SubElement(parent.find("components"), "component",
                      {P_PATH: "/" + path, "objectid": vid, P_UUID: uid("component/" + name),
                       "transform": f"1 0 0 0 1 0 0 0 1 {x} {y} {z}"})
        volume = ET.SubElement(obj, "part", id=vid, subtype="support_enforcer", uuid=uid(name))
        ET.SubElement(volume, "metadata", key="name", value=name)
        ET.SubElement(volume, "metadata", key="matrix", value=f"1 0 0 {x} 0 1 0 {y} 0 0 1 {z} 0 0 0 1")
        if part in (*POWER_HOSTS, LID):
            volume.set("subtype", "modifier_part")
            for key, value in LID_SURFACE.items():
                ET.SubElement(volume, "metadata", key=key, value=value)
        ET.SubElement(volume, "mesh_stat", face_count="12")


def run_cli(work, *args, timeout=1200):
    cmd = [estimate.APP, "--datadir", work / "data", "--outputdir", work, *args]
    subprocess.run(cmd, cwd=work, check=True, timeout=timeout)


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
                            r"Metadata/layer_config_ranges\.xml|Metadata/layer_heights_profile\.txt|Metadata/(?:model|project)_settings\.config)", name):
            raise ValueError(f"Unexpected ZIP entry: {name}")
        text = data.decode()
        # Only 3MF package targets may start with a slash. XML namespace URLs are not paths.
        if re.search(r"""(?i)(?:["'\s=]/(?!3D/)[\w.-]+/|/(?:Users|tmp|private|home|Volumes|var|opt|Applications|mnt)/|"""
                     r"\b[A-Z]:[\\/]|file:|~/|\\\\[^\s]+\\)", text) or str(Path.home()) in text:
            raise ValueError(f"Local path in {name}")
        if re.search(r'(?i)[\w+-]+@[\w.-]+\.[a-z]{2,}|(?:key|name)="(?:author|designer|creator)"', text):
            raise ValueError(f"Personal metadata in {name}")


def write_project(path, entries):
    check_entries(entries)
    with zipfile.ZipFile(path, "w") as out:
        for name, data in sorted(entries.items()):
            info = zipfile.ZipInfo(name)  # 1980-01-01, independent of source mtime
            info.create_system = 3
            out.writestr(info, data, compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)


def generate(work, target, name, items, stl, pilot_d):
    # Export each distinct STL once. Reuse its mesh for repeated build items.
    names = list(dict.fromkeys(part for part, _, _ in items))
    if names[0] == tray.PART:
        from tray_checks import load
        load(stl)
    if any(part in keycaps.KINDS for part in names):
        require(all(part in keycaps.KINDS for part in names), "Mixed cap presets")
        for part in names:
            kind = keycaps.KINDS[part]
            # The print solid includes the stand. Refuse a stale finished STL.
            require(keycaps.to_mesh(cap_stand.shape(kind)).export(file_type="stl") ==
                    (stl / f"{part}.stl").read_bytes(), f"Unexpected keycap: {part}")
            keycaps.to_mesh(cap_stand.printable(kind)).export(work / f"{part}.stl")
    run_cli(work, "--load-settings", f"{work}/machine.json;{work}/process.json",
            "--load-filaments", work / "filament.json", "--orient", "0", "--arrange", "0",
            "--export-3mf", "raw.3mf", *((work if part in manifest.CAPS.values() else stl) / f"{part}.stl" for part in names))
    with zipfile.ZipFile(work / "raw.3mf") as z:
        entries = project_entries(z, name, items, pilot_d)
    write_project(target / f"{name}.3mf", entries)


def relationships(paths):
    root = ET.Element("Relationships", xmlns="http://schemas.openxmlformats.org/package/2006/relationships")
    for n, path in enumerate(paths, 1):
        ET.SubElement(root, "Relationship", Target="/" + path, Id=f"rel-{n}",
                      Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel")
    return xml(root)


def project_entries(raw, name, items, pilot_d):
    """Use the CLI's mesh and preset data, never its resource order, IDs or UUIDs."""
    names = list(dict.fromkeys(part for part, _, _ in items))
    types = ET.Element("Types", xmlns="http://schemas.openxmlformats.org/package/2006/content-types")
    ET.SubElement(types, "Default", Extension="rels",
                  ContentType="application/vnd.openxmlformats-package.relationships+xml")
    ET.SubElement(types, "Default", Extension="model", ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml")
    entries = {"[Content_Types].xml": xml(types), "_rels/.rels": relationships([MODEL])}
    settings = json.loads(raw.read(SETTINGS))
    values = walls(items, pilot_d)
    settings["different_settings_to_system"][0] = ";".join(k for k, v in values.items() if settings[k] != v)
    part = names[0]
    if part in (*CUPS, BEZEL):
        entries[RANGES] = layer_ranges(part, len(items))
    settings["curr_bed_type"] = "Textured PEI Plate"
    if part in (*VARIABLE, *CUPS, BEZEL):
        entries[PROFILE] = profile(part, items)
    if machine_settings(part) and items != KEY_ITEMS:
        for key, value in machine_settings(part).items():
            settings[key] = [value]
        for slot, keys in ((1, ["slow_down_layer_time", "slow_down_min_speed"]), (2, ["z_hop", "z_hop_types", "retraction_minimum_travel"])):
            overrides = [k for k in keys if k in machine_settings(part)]
            if overrides:
                settings["different_settings_to_system"][slot] = ";".join(overrides)
    for key, value in values.items():
        settings[key] = [value] if isinstance(settings[key], list) else value
    settings["filament_colour"] = [FILAMENT_COLOUR]
    if name in POWER_PROJECTS:
        require(items == POWER_PROJECTS[name], "Power plate contents")
        apply_presets(settings, power_presets(items, pilot_d))
        settings.update(wipe_tower_x=["156"], wipe_tower_y=["145"])
    if part in CUPS:
        require(items == {CUP_45C: CUP_ITEMS, "right_ball_cup": CUP_ITEMS[:1],
                          "05_right_trackball": TRACKBALL}[name], "Trackball contents")
        apply_presets(settings, cup_presets())
        settings.update(wipe_tower_x=["135"], wipe_tower_y=["135"])
    if part == LID:
        settings.update(wipe_tower_x=["146"], wipe_tower_y=["145"])
    if items == LID_ITEMS:
        apply_presets(settings, lid_presets())
    if name in (CORNER_45C, LATCH_45C):
        require(items == (LATCH_ITEMS if name == LATCH_45C else CORNER_ITEMS), "Corner plate contents")
        apply_presets(settings, corner_presets(pilot_d, items))
        settings.update(wipe_tower_x=["126" if items == LATCH_ITEMS else "81"], wipe_tower_y=["140"])
    if part in TRAYS:
        apply_presets(settings, tray_presets())
    if items == KEY_ITEMS:
        apply_presets(settings, key_presets())
        settings.update(wipe_tower_x=["81"], wipe_tower_y=["110"])
    if part in keycaps.KINDS:
        apply_presets(settings, cap_plates.presets())
        entries.update(cap_profiles(names))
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

        parent = ET.SubElement(resources, "object", {"id": oid, P_UUID: uid(f"object/{part}"), "type": "model"})
        transform = component.get("transform")
        ET.SubElement(ET.SubElement(parent, "components"), "component",
                      {P_PATH: "/" + path, "objectid": vid, P_UUID: uid(f"component/{part}"), "transform": transform})
        cx, cy, cz = map(float, transform.split()[9:])
        if part in keycaps.KINDS:
            for triangle, colour in cap_seams.paint(keycaps.KINDS[part], mesh.find("{*}mesh"), (cx, cy, cz)):
                if colour:
                    triangle.set("paint_seam", colour)
        placements[part] = oid, cx, cy, templates[old_id].get("transform").split()[-1]

        obj.set("id", oid)
        volume.set("id", vid)
        volume.set("uuid", uid(part))
        volume.find("metadata[@key='source_file']").set("value", f"{part}.stl")
        for key in ("source_object_id", "source_volume_id"):
            volume.find(f"metadata[@key='{key}']").set("value", "0")
        for key, value in object_settings(part, values, items).items():
            ET.SubElement(obj, "metadata", key=key, value=value)
        for node in (obj, volume):
            node[:] = sorted(node, key=lambda child: (child.tag != "metadata", child.get("key", "")))
        add_volumes(part, mesh_root, parent, obj, path, uid)
        entries[path] = xml(mesh_root)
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


def build(target, stl, pilot_d, plates=None):
    target.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=workdir.scratch()) as folder:
        work = Path(folder).resolve()
        for kind, profile in (("machine", estimate.MACHINE), ("process", estimate.PROCESS),
                              ("filament", estimate.FILAMENT)):
            preset = estimate.resolve(kind, profile)
            if kind == "process":
                preset["enable_support"] = "0"
            (work / f"{kind}.json").write_text(json.dumps(preset))
        if plates is None:
            plates = PLATES | ACCESSORIES
        for name, items in plates.items():
            generate(work, target, name, items, stl, pilot_d)
            print(name, len(items), flush=True)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check_project(path, items, pilot_d=DEFAULT.insert_hole_d, *, corner_45c=False, power_45c=False):
    with zipfile.ZipFile(path) as z:
        entries = {key: z.read(key) for key in z.namelist()}
        require(len(entries) == len(z.namelist()), "Duplicate ZIP entries")
    check_entries(entries)
    settings = json.loads(entries[SETTINGS])
    values = walls(items, pilot_d)
    part = items[0][0]
    caps = part in keycaps.KINDS
    storage = part in TRAYS
    require(not corner_45c or items in (CORNER_ITEMS, LATCH_ITEMS), "Corner plate contents")
    require(not power_45c or items in POWER_PROJECTS.values(), "Power plate contents")
    polyterra = power_45c or caps or storage or items in (KEY_ITEMS, CUP_ITEMS, TRACKBALL, LID_ITEMS) or corner_45c
    for key, value in dict(values, printer_settings_id=estimate.MACHINE, print_settings_id=estimate.PROCESS,
                           filament_settings_id=[cap_plates.MATERIAL if polyterra else estimate.FILAMENT],
                           filament_colour=[cap_plates.CHARCOAL if polyterra else FILAMENT_COLOUR]).items():
        require(settings[key] == ([value] if key in values and isinstance(settings[key], list) else value), key)
    if items == KEY_ITEMS:
        require(settings["wipe_tower_x"] == ["81"] and settings["wipe_tower_y"] == ["110"], "Tower position")
    if storage:
        obj, = ET.fromstring(entries[CONFIG]).findall("object")
        require(metadata(obj).keys() == {"name", "extruder"}, "Unexpected tray object overrides")
    if caps or polyterra:
        if items in (CUP_ITEMS, TRACKBALL):
            groups = cup_presets()
            require(settings["wipe_tower_x"] == settings["wipe_tower_y"] == ["135"], "Tower position")
        elif power_45c:
            groups = power_presets(items, pilot_d)
        elif corner_45c:
            groups = corner_presets(pilot_d, items)
        elif items == LID_ITEMS:
            groups = lid_presets()
        elif items == KEY_ITEMS:
            groups = key_presets()
        else:
            groups = tray_presets() if storage else cap_plates.presets()
        for slot, group in enumerate(groups):
            keys = cap_plates.BED_OVERRIDES if polyterra and slot == 1 else group
            require(group.items() <= settings.items() and
                    settings["different_settings_to_system"][slot] == ";".join(sorted(keys)), "Preset overrides")
    if part in estimate.UPPER_CASES:
        require(settings["reduce_crossing_wall"] == "0", "reduce_crossing_wall")
    expected = cap_profiles(dict.fromkeys(n for n, _, _ in items)) if caps else {}
    if part in (*VARIABLE, *CUPS, BEZEL):
        expected[PROFILE] = profile(part, items)
    if part in (*CUPS, BEZEL):
        expected[RANGES] = layer_ranges(part, len(items))
    for field, label in ((PROFILE, "Layer profile"), (RANGES, "Layer ranges")):
        require(entries.get(field) == expected.get(field), label)
    require(settings["curr_bed_type"] == (cap_plates.BED if polyterra else "Textured PEI Plate"), "Bed type")
    for key, value in ({} if items == KEY_ITEMS else machine_settings(part)).items():
        require(settings[key] == [value] and key in settings["different_settings_to_system"][1 if key.startswith("slow_down_") else 2].split(";"), key)
    different = settings["different_settings_to_system"][0].split(";")
    for key, default in (("wall_generator", "classic"), ("wall_loops", "2")):
        require((key in different) == (values[key] != default), f"Preset difference: {key}")
    if part in VARIABLE:
        require(set(values) - {"support_on_build_plate_only"} <= set(different), "Missing process overrides")
    if "minimum_sparse_infill_area" in values:
        require("minimum_sparse_infill_area" in different, "Missing solid fill for small insert pockets")
    if "top_shell_layers" in values:
        require("top_shell_layers" in different, "Missing solid top override")
    require(settings["enable_support"] == values.get("enable_support", "0"), "Support mode")
    if "support_type" in values:
        require({"enable_support", "support_type", "raft_first_layer_expansion"} <= set(different), "Missing manual support overrides")
    config = ET.fromstring(entries[CONFIG])
    plate, = config.findall("plate")
    objects = {obj.get("id"): metadata(obj) for obj in config.findall("object")}
    if caps:
        require(len(objects) == len(config.findall("object")) == len({name for name, _, _ in items})
                and all(Path(obj["name"]).stem in keycaps.KINDS for obj in objects.values()),
                "Mixed cap objects")
    root = ET.fromstring(entries[MODEL])
    if part in CUPS:
        require(items in (CUP_ITEMS, TRACKBALL), "Trackball configuration")
        for entries_to_count, tag in [(root.findall(".//{*}build/{*}item"), "objectid"),
                                      (plate.findall("model_instance"), None)]:
            ids = [item.get(tag) if tag else metadata(item)["object_id"] for item in entries_to_count]
            require(sum(objects[oid]["name"] == KEEPER + ".stl" for oid in ids) == 3,
                    "Trackball keeper count")
    counts = Counter()
    offsets = []
    for item, instance, (part, x, y) in zip(root.findall(".//{*}build/{*}item"),
                                            plate.findall("model_instance"), items, strict=True):
        oid = item.get("objectid")
        obj = objects[oid]
        require(obj["name"] == f"{part}.stl" and object_settings(part, values, items).items() <= obj.items(), f"Object settings: {part}")
        if caps:
            require(obj.keys() == {"name", "extruder"} | object_settings(part, values, items).keys(),
                    f"Unexpected keycap overrides: {part}")
        meta = metadata(instance)
        require(meta["object_id"] == oid and int(meta["instance_id"]) == counts[oid], "Instance mismatch")
        counts[oid] += 1
        component, *boxes = root.findall(f".//{{*}}object[@id='{oid}']/{{*}}components/{{*}}component")
        body, *volumes = config.findall(f"object[@id='{oid}']/part")
        require(body.get("id") == component.get("objectid"), "Missing body")
        for box, volume, (vid, _, xyz, size) in zip(boxes, volumes, volumes_for(part), strict=True):
            import numpy as np

            require(box.get("objectid") == volume.get("id") == vid and
                    volume.get("subtype") == ("modifier_part" if part in (*POWER_HOSTS, LID) else "support_enforcer"),
                    "Volume link")
            if part in (*POWER_HOSTS, LID):
                require(LID_SURFACE.items() <= metadata(volume).items(), "Logo modifier")
            model = ET.fromstring(entries[box.get(P_PATH).lstrip("/")])
            mesh = model.find(f".//{{*}}object[@id='{vid}']/{{*}}mesh")
            points = np.array([[float(v.get(k)) for k in "xyz"] for v in mesh.find("{*}vertices")])
            require(len(points) == 8 and np.allclose(np.abs(points) * 2, size) and
                    len(mesh.find("{*}triangles")) == 12, "Enforcer geometry")
            matrix = np.fromstring(metadata(volume)["matrix"], sep=" ").reshape(4, 4)
            expected = np.eye(4)
            expected[:3, 3] = xyz
            require(np.allclose(matrix, expected) and
                    np.allclose(np.fromstring(box.get("transform"), sep=" "), expected[:3].T.flatten()),
                    "Enforcer placement")
        transform = list(map(float, item.get("transform").split()))
        local = list(map(float, component.get("transform").split()))
        require(transform[:9] == local[:9] == [1, 0, 0, 0, 1, 0, 0, 0, 1] and
                abs(transform[11]) < 0.0001 and item.get("printable") == "1", f"Orientation: {part}")
        require(abs(transform[9] + local[9] - x) < 0.001 and abs(transform[10] + local[10] - y) < 0.001,
                f"Position: {part}")
        if part in keycaps.KINDS and counts[oid] == 1:
            model = ET.fromstring(entries[component.get(P_PATH).lstrip("/")])
            mesh = model.find(f".//{{*}}object[@id='{body.get('id')}']/{{*}}mesh")
            colours = set()
            for triangle, colour in cap_seams.paint(keycaps.KINDS[part], mesh, local[9:]):
                colours.add(colour)
                require(triangle.get("paint_seam") == colour, f"Unexpected paint_seam: {part}")
            require(colours == {None, "4", "8"}, f"Incomplete paint_seam: {part}")
        offsets.append(transform[9:11])
    return offsets


def check_header(gcode, values, filament=estimate.FILAMENT):
    settings = dict(re.findall(r"^; (\w+) = (.*)$", gcode, re.M))
    for key, value in dict({"enable_support": "0", **values}, initial_layer_line_width="0.5", nozzle_diameter="0.4", layer_height="0.2",
                           printable_area="0x0,180x0,180x180,0x180", print_settings_id=estimate.PROCESS,
                           printer_settings_id=estimate.MACHINE, filament_settings_id=filament).items():
        require(settings[key].strip('"') == value, f"G-code {key}: expected {value}, got {settings[key]}")


def support_audit(roads, layers, part, p, *, tree=False):
    """Check actual interface ink beneath each bridge, in rear PCB coordinates."""
    import numpy as np
    from omnis_case import geom, rear_roads

    high = [(a, b) for h, group in roads.items() if h > 10.2 for a, b, *_ in group]
    length = sum(np.linalg.norm(a - b) for a, b in high)
    require(not high, f"High support: {len(high)} segments, {length:.3f} mm")
    if part not in estimate.UPPER_CASES:
        require(not roads, "Unexpected support")
        return {"support_segments": 0}
    require(roads, "Missing local support")
    x, y, _ = p.rear_origin
    offset = np.array([x if part == "left_base" else -x, y])
    points = np.array([road[:2] for group in roads.values() for road in group]) - offset
    require(np.all(points >= [-10, -4]) and np.all(points <= [21.5, 7]), "Support outside rear openings")
    require(min(roads) == .2 and max(roads) == 10, "Missing bezel support")
    from omnis_case import roof_audit
    pad = roof_audit.ink(roads[.2])
    require(pad.area < 210, "Oversized bezel pad")
    if tree:
        # Three tree trunks support the same continuous rear interface.
        import shapely as sh
        pads = sh.get_parts(pad)
        require(len(pads) == 3 and min(sh.area(pads)) > 60, "Missing rear tree trunk")
    else:
        require(pad.geom_type == "Polygon", "Split bezel pad")
    previous, gap = 0., np.inf
    levels = sorted(layers)
    for z, group in sorted(roads.items()):
        body = [road for lo, hi in zip([0] + levels, levels) if lo < z and hi > previous
                for road in layers[hi] if max(road[0][1], road[1][1]) > y - 6]
        if body:
            gap = min(gap, roof_audit.ink(body).distance(roof_audit.ink(group)))
        previous = z
    require(.15 <= gap < np.inf, f"Bezel support touches shell: {gap:.4f}")
    coverage, widest = [], []
    window = (*offset - [10, 4], *offset + [22, 7])
    for h, cx, cy, span in ((10., 6.05, 1.32, 29.66), (10., 6.05, 1.68, 29.66)):
        level = min(roads, key=lambda z: abs(z - h))
        require(abs(level - h) < p.layer / 2, f"Missing local support at {h}")
        interface = [(a, b, w, "ink") for a, b, w, kind in roads[level] if kind == "Support interface"]
        below = rear_roads.ink(interface, offset, window)
        bridge = rear_roads.ink(layers.get(round(h + 0.4, 2), ()), offset, window)
        strip = geom.rect(cx, cy, span, 0.02)
        require((strip - bridge).area() < 1e-5, f"Missing bridge above {h}")
        gaps = [piece.bounds()[2] - piece.bounds()[0] for piece in (strip - below).decompose()
                if not piece.is_empty()]
        covered = (strip ^ below).area() / 0.02
        # Check across the entire width, including both short end spans.
        require(covered >= 12 and max(gaps, default=0) <= 2.5,
                f"Missing local support at {h}: {covered}, {gaps}")
        coverage.append(round(covered, 3))
        widest.append(round(max(gaps, default=0), 3))
    return dict(support_segments=sum(map(len, roads.values())), max_support_z=max(roads),
                high_segments=len(high), high_mm=length, coverage_mm=coverage, max_gaps_mm=widest,
                bezel_gap_mm=round(gap, 4))


def check_brim(brim, layers, rear):
    from omnis_case import roof_audit

    edge, body, pad = map(roof_audit.ink, (brim, layers[.2], rear[.2]))
    gap, overlap = edge.distance(body), edge.intersection(pad).area
    require(gap >= .10, f"Brim too close to body: {gap:.4f} mm")
    require(0 < overlap <= .75, f"Unexpected brim-to-support joint: {overlap:.4f} mm²")
    return dict(body_gap_mm=gap, pad_overlap_mm2=overlap)


def split_trees(supports):
    """Separate the rear USB supports from the shared window and rib tree."""
    from collections import defaultdict

    rear, trees = defaultdict(list), defaultdict(list)
    for h, group in supports.items():
        for road in group:
            (rear if road[0][1] > 30 else trees)[h].append(road)
    return rear, trees


def inspect_plate(z, items, offsets, p, stl, *, corner_45c=False, power_45c=False):
    from collections import defaultdict
    from itertools import combinations

    import numpy as np
    from omnis_case import pad_checks, toolpaths

    plate, = ET.fromstring(z.read("Metadata/slice_info.config")).findall("plate")
    info = metadata(plate)
    from omnis_case import roof_audit
    host = items[0][0]
    variable = host in VARIABLE
    boxes = list(enforcers(host))
    require(info["outside"] == "false" and info["support_used"] == str(bool(boxes)).lower(), "Bed or support")
    if host in (*CUPS, LID):
        require(not plate.findall(".//warning"), f"{host} plate warning")
    if host in (*POWER_HOSTS, LID):
        modifier, = ET.fromstring(z.read(CONFIG)).findall("object/part[@subtype='modifier_part']")
        require(LID_SURFACE.items() <= metadata(modifier).items(), "Lost logo modifier")
    if host in (*CUPS, BEZEL, SMALL, "left_corner_module", LID):
        # The CLI serializes config objects in either order. Match by name,
        # then independently verify instance IDs and real layer heights.
        configs = [metadata(obj) for obj in ET.fromstring(z.read(CONFIG)).findall("object")]
        by_name = {obj["name"]: obj for obj in configs}
        require(len(configs) == len(by_name) == len({part for part, _, _ in items}), "Duplicate re-exported object")
        for part, _, _ in items:
            expected = object_settings(part, walls(items, p.insert_hole_d), items)
            require(expected.items() <= by_name[f"{part}.stl"].items(), f"Lost {part} object settings")
    if host in (*CUPS, BEZEL):
        def ranges(data):
            return [(obj.get("id"), float(span.get("min_z")), float(span.get("max_z")),
                     opt.get("opt_key"), float(opt.text))
                    for obj in ET.fromstring(data) for span in obj for opt in span]
        require(ranges(z.read(RANGES)) == ranges(layer_ranges(host, len(items))), "Lost cup or bezel layer ranges")
        for actual, expected in zip(z.read(PROFILE).decode().splitlines(), profile(host, items).decode().splitlines(), strict=True):
            key, vals = actual.split("|")
            name, steps = expected.split("|")
            require(key == name and np.allclose(np.fromstring(vals, sep=";"), np.fromstring(steps, sep=";")),
                    "Lost variable layers")
    if variable:
        actual = z.read(PROFILE).decode().strip().split("|")
        expected = profile(host, items).decode().strip().split("|")
        require(actual[0] == expected[0] and np.allclose(np.fromstring(actual[1], sep=";"),
                np.fromstring(expected[1], sep=";"), atol=1e-6, rtol=0), "Lost layer profile")
        obj, = ET.fromstring(z.read(CONFIG)).findall("object")
        require(walls(items, p.insert_hole_d).items() <= metadata(obj).items(), "Lost object settings on re-export")
        require([part.get("subtype") for part in obj.findall("part")] ==
                ["normal_part"] + ["support_enforcer"] * len(boxes), "Lost support enforcers on re-export")
    supports = defaultdict(list)
    gcode = z.read("Metadata/plate_1.gcode").decode()
    expected = walls(items, p.insert_hole_d)
    if items in (KEY_ITEMS, CUP_ITEMS, TRACKBALL, LID_ITEMS) or corner_45c or power_45c:
        from omnis_case import cap_roads
        cap_roads.check_bed_cycle(gcode)
        expected.update(hot_plate_temp="45", hot_plate_temp_initial_layer="45",
                        nozzle_temperature="220", nozzle_temperature_initial_layer="220")
        check_header(gcode, expected, cap_plates.MATERIAL)
    else:
        expected.update(machine_settings(host))
        if variable:
            expected["reduce_crossing_wall"] = "0"
        expected.update(curr_bed_type="Textured PEI Plate", textured_plate_temp="65",
                        textured_plate_temp_initial_layer="65")
        check_header(gcode, expected)
    brim = []

    # BambuStudio assigns fresh labels to copies. Read them from the re-export.
    objects = {}
    for obj, (part, _, _), offset in zip(plate.findall("object"), items, offsets, strict=True):
        label = int(obj.get("identify_id"))
        require(obj.get("name") == f"{part}.stl" and obj.get("skipped") == "false"
                and label not in objects, f"Missing or duplicate instance: {part}")
        objects[label] = (part, np.array(offset), defaultdict(list), defaultdict(list))

    tower = defaultdict(list)

    def collect(label, level, a, b, width, feature, feed):
        if feature == "Prime tower" and (items in (KEY_ITEMS, CUP_ITEMS, TRACKBALL) or corner_45c or power_45c or host == LID):
            tower[level].append((a, b, width, feature))
            return
        if feature == "Brim":
            require(level == 0.2, "Brim above bed")
            brim.append((a, b, width, feature))
            return
        if "support" in feature.lower():
            supports[level].append((a - offsets[0], b - offsets[0], width, feature))
            return
        _, origin, layers, feeds = objects[label]
        layers[level].append((a - origin, b - origin, width, feature))
        feeds[level].append(feed)

    _, support = toolpaths._segments(z, (), collect=collect)
    require(bool(support) == bool(supports), "Support count")
    layers = next(iter(objects.values()))[2]
    if variable:
        start, end = 54, 75.6
        heights = np.r_[np.arange(.2, start + .01, .2), np.arange(start + .12, end + .01, .12)]
        require(sorted(layers) == heights.round(3).tolist(), "Wrong model layer heights")
        require(brim, "Missing outer brim")
        edge = np.array([r[:2] for r in brim])
        require(edge.min() >= 5.25 and edge.max() <= 174.75, "Brim too close to bed edge")
    high = sum(len(group) for h, group in supports.items() if h > 73.6)
    require(not high, f"High support above 73.6 mm: {high}")
    if supports:
        from omnis_case import bezel_support

        rear, trees = split_trees(supports)
        audit = support_audit(rear, layers, host, p, tree=True)
        audit.update(estimate.verify_support(z))
        audit.update(bezel_support.tree_extraction(layers, supports))
        gap = roof_audit.support_gap(layers, trees)
        require(.15 <= gap < np.inf, f"Tree clearance {gap:.4f} mm")
        audit.update(roof_audit.tree_travel(gcode, offsets[0], layers))
        if variable:
            if host == "right_base":
                audit.update(bezel_support.frame_roads(layers))
            audit.update(bezel_support.tree_web(trees))
            audit.update(bezel_support.tree_air(layers, supports))
            audit.update(roof_audit.walls(layers, trees, tree=True))
            counts = roof_audit.travel_audit(z, offsets[0], host, stl)
            roof_audit.check_travel(counts)
            audit.update(counts)
            local = [(a - offsets[0], b - offsets[0], w, kind) for a, b, w, kind in brim]
            audit.update(first_layer=check_brim(local, layers, rear), rear_max_z=max(rear))
        audit.update(above_73_6=high, support_segments=sum(map(len, supports.values())),
                     tree_gap_mm=gap, max_support_z=max(supports))
    else:
        require(not boxes, "Missing local support")
        audit = estimate.verify_support(z, **estimate.support_options(part for part, _, _ in items))
    if power_45c or corner_45c or host in CUPS or host == LID:
        from omnis_case import layer_support
        require(tower and all(130 < pt[1] < 175 and 5 < pt[0] < 175
                              for lines in tower.values() for a, b, *_ in lines for pt in (a, b)), "Tower clearance")
        if host == LID:
            require(all(pt[0] > 143 for lines in tower.values() for a, b, *_ in lines for pt in (a, b)),
                    "Battery tower clearance")
        contacts = []
        groups = [(n, group) for n, _, group, _ in objects.values()]
        if tower:
            groups.append(("tower", tower))
        for part, group in groups:
            heights = sorted(group)
            require(heights and heights[0] == p.layer and max(np.diff(heights)) <= p.layer + 1e-5,
                    f"Missing layers: {part}")
            contact = layer_support.contact(group)
            require(not contact["below_60"], f"Low support: {contact}")
            contacts.append(contact["minimum"][0])
        require(not tower or max(tower) == max(max(group) for _, _, group, _ in objects.values()), "Tower height")
        audit["minimum_contact"] = min(contacts)
    if items == KEY_ITEMS:
        from omnis_case import layer_support
        require(tower and all(103 < pt[1] < 145 and 50 < pt[0] < 130
                              for lines in tower.values() for a, b, *_ in lines for pt in (a, b)), "Tower clearance")
        for group in [tower] + [obj[2] for obj in objects.values()]:
            require(sorted(group) == [i / 5 for i in range(1, 15)], "Missing key or tower layers")
            require(not layer_support.contact(group)["below_60"], "Low layer contact")
    if host == LID:
        from omnis_case import battery_logo_checks
        audit.update(battery_logo_checks.first_layer(layers[.2]))
    if host in CUPS:
        from omnis_case import bezel_roads
        from check import load_manifold
        cup = load_manifold(stl / "right_ball_cup.stl")[1].mirror((1, 0, 0))
        audit["bayonet"] = bezel_roads.audit(objects, supports, brim, gcode, cup)
    if host.endswith("_plate"):
        from omnis_case import layer_support, plate_audit
        contact = layer_support.contact(layers)
        require(not contact["below_60"], f"Low contact: {contact}")
        require(not any(roof_audit.crossings(group) for group in layers.values()), "Infill crossing")
        audit.update(roof_audit.tree_travel(gcode, offsets[0], layers))
        audit.update(minimum_contact=contact["minimum"][0],
                     pocket_roofs=plate_audit.roofs(layers, host, p))
    audit["brim_segments"] = len(brim)
    from omnis_case import satellite_roads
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
        lines = toolpaths.inspect(z, part, p, stl / f"{part}.stl", roads=(layers, feeds), variable=variable or host in (*CUPS, BEZEL))
        from omnis_case.layer_audit import roads as audit_layers
        from check import load_manifold
        body = load_manifold(stl / f"{part}.stl")[1] if variable or host in (*CUPS, BEZEL) else None
        lines.update(audit_layers(layers, body))
        if items == CORNER_ITEMS:
            import pin_fit
            from check import Report
            module = load_manifold(stl / (MODULE + ".stl"))[1]
            heights = np.arange(p.layer, module.bounding_box()[-1] + p.layer / 2, p.layer)
            require(sorted(layers) == heights.round(3).tolist(), "Module layer schedule")
            gauge = Report()
            pin_fit.corner(gauge, p, module, layers)
            print(*gauge.lines)
        if part in (*POWER_HOSTS, "rear_switch_slider"):
            from omnis_case import power_checks
            lines.update(power_checks.roads(layers, part, p))
        if part in (BEZEL, "left_corner_module"):
            audit["voice_webs"] = satellite_roads.voice_webs(layers, p, part == BEZEL)
        if part == BEZEL:
            audit["window_walls"] = satellite_roads.window_walls(layers, p)
            audit["bezel_webs"] = satellite_roads.bezel_webs(layers, p)
        if part == "left_wheel":
            audit["tooth_layers"] = satellite_roads.tooth_walls(layers, feeds, p)
            audit["bore"] = {k: lines[k] for k in ("dial_flats_mm", "hub_layers")}
        require(not lines["floating_islands"] and not estimate.failed_roads(lines, part), f"Road audit: {part} {lines}")
        if part == "right_foot":
            audit["optical_inserts"] = optical_inserts(layers, p)
        if part.endswith("_foot"):
            lines["pad_bridge_ends"] = pad_checks.bridge_ends(layers, part, p)
        results.append((part, lines))
    for (a, b), (c, d) in combinations(boxes, 2):
        require(np.maximum(c - b, a - d).max() >= 3, f"Object spacing: {a}..{b}, {c}..{d}")
    return results, dict(**audit, seconds=int(info["prediction"]), grams=float(info["weight"]),
                         margin_mm=min(min(lo.min(), 180-hi.max()) for lo, hi in boxes))


def optical_inserts(layers, p):
    from omnis_case import assembly, insert_audit

    # Both optical fasteners terminate in the bottom, not in the removable cup.
    zones = list(insert_audit.bands(p, assembly.layout(p, "right"), "right_foot", mate="ball_pcb"))
    metrics = insert_audit.inspect(zones, layers, p.layer)
    check_inserts([("right_foot", metrics)], expected=2)
    return metrics


def check_inserts(parts, expected=33):
    bands = [values for _, values in parts if values.get("inserts")]
    holes = sum(row["inserts"] for row in bands)
    require(holes == expected, f"Insert count: {holes}")
    for key in ("sparse_mm2", "missing_road_mm2"):
        area = sum(row[key] for row in bands)
        require(area == 0, f"Insert {key}: {area:.5f}")
        print(f"{holes} inserts, {key}: {area:.5f} mm²")


def audit_parts(parts, files, p):
    from omnis_case import plate_audit, rear_roads

    results = {files[name]: values for name, values in parts}
    require(set(results) == set(files.values()), "Incomplete STL set")
    for name, values in parts:
        if name in ("left_foot", "right_foot"):
            require(abs(values["guide_front"] - .319) < .002, f"Wrong guide edge: {name}")
    check_inserts(parts)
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
    # Concurrent CLI launches can stall before creating a profile. Only retry
    # a timeout. Slicer errors and warnings must still fail verification.
    for attempt in range(2):
        output.unlink(missing_ok=True)
        (work / "result.json").unlink(missing_ok=True)
        try:
            run_cli(work, "--slice", "0", "--export-3mf", output.name, path, timeout=150)
            return output
        except subprocess.TimeoutExpired:
            if attempt:
                raise
            print(f"Retrying stalled slice: {path.name}", flush=True)


def verify_plate(args):
    folder, name, p, stl = args
    items = PLATES[name]
    print(name, flush=True)
    path = folder / f"{name}.3mf"
    offsets = check_project(path, items, p.insert_hole_d)
    sliced = slice_project(path, workdir.scratch("roundtrip", name).resolve())
    if name in cap_plates.ROWS:
        summary = estimate.audit_caps(path, sliced)
        by_seat = {seat: part for seat, (part, _, _) in zip(cap_plates.seats(name), items, strict=True)}
        results = [(by_seat[tuple(o["item"])], o) for o in summary["objects"]]
        print(name, summary["seconds"], summary["grams"], flush=True)
        return name, results, summary
    with zipfile.ZipFile(sliced) as archive:
        with archive.open("Metadata/plate_1.gcode") as code:
            target = 45 if items == TRACKBALL else 65
            require(any(re.match(rb"M190 S%d(?:;|\s|$)" % target, line) for line in code), f"{name}: expected M190 S{target}")
    with zipfile.ZipFile(sliced) as z:
        results, summary = inspect_plate(z, items, offsets, p, stl)
        negative_controls(path, items, offsets, p, z.read("Metadata/plate_1.gcode").decode(), stl)
    plate, = json.loads((sliced.parent / "result.json").read_text())["sliced_plates"]
    require(plate["warning_message"] == "", f"{name}: {plate['warning_message']}")
    summary["warning_message"] = plate["warning_message"]
    if name.startswith("04"):
        from omnis_case import layer_support
        contact = layer_support.inspect(sliced)
        require(len(contact) == len(items), f"Incomplete layer audit: {name}")
        for item in contact.values():
            require(not item["below_60"], f"Low support: {item}")
        summary["minimum_contact"] = min(item["minimum"][0] for item in contact.values())
    summary["adhesion_layers"] = sum(r["adhesion_layers"] for _, r in results)
    summary["floating_islands"] = sum(r["floating_islands"] for _, r in results)
    for key in ("bridge_runs", "tied_later", "unanchored_ends", "wall_samples", "single_3layers_samples"):
        summary[key] = sum(r[key] for _, r in results)
    for part, lines in results:
        if lines["unanchored_ends"] or lines["single_3layers_samples"]:
            print(name, part, lines["bridge_examples"], lines["single_zones"], flush=True)
        if "pad_bridge_ends" in lines:
            summary["pad_bridge_ends"] = lines["pad_bridge_ends"]
    print(name, summary, flush=True)
    return name, results, summary


def check_walls(parts, stl, *, strict):
    for part, values in parts:
        if part in keycaps.KINDS:
            require(values["shape"] and values["slot"] and values["housing"], f"Missing cap audit: {part}")
            continue
        count = values["single_3layers_samples"]
        require(not count, f"Single extrusion across 3 layers: {part} ({count} samples)")


def verify(folder, p, files, stl, *, strict=False, estimates=None):
    require({path.stem for path in folder.glob("*.3mf")} == (PLATES | ACCESSORIES).keys(), "Project list")
    parts, report = [], {}
    from concurrent.futures import ProcessPoolExecutor

    with ProcessPoolExecutor(max_workers=3) as pool:
        for name, results, summary in pool.map(verify_plate, ((folder, k, p, stl) for k in PLATES)):
            report[name] = summary
            parts.extend(results)
    audit_parts(parts, files, p)
    for name, plate in report.items():
        if name in cap_plates.ROWS:
            require(len(plate["objects"]) == len(PLATES[name]), "Incomplete keycap audit")
            continue
        require(not plate["unanchored_ends"], f"Unsupported bridge end: {name} {plate}")
    check_walls(parts, stl, strict=strict)
    # Keep the part counts above strictly scoped to one keyboard.
    report[tray.PROJECT] = tray_project(stl, folder, tray.PROJECT, verify_only=True)
    for name, summary in report.items():
        summary["timing"] = estimate.plate_timing(folder / f"{name}.3mf", workdir.scratch("roundtrip", name))
    (estimates or workdir.scratch("plates.json")).write_text(json.dumps(report, indent=2))
    if estimates is None and p.insert_hole_d == DEFAULT.insert_hole_d:
        estimate.verify_plate_table(report, (HERE / "README.md").read_text())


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


def reject_control(z, key, items, offsets, p):
    from collections import defaultdict
    from omnis_case import assembly, insert_audit, rear_roads, toolpaths

    plate, = ET.fromstring(z.read("Metadata/slice_info.config")).findall("plate")
    objects = {int(obj.get("identify_id")): (part, offset, defaultdict(list))
               for obj, (part, _, _), offset in zip(plate.findall("object"), items, offsets, strict=True)}
    supports = defaultdict(list)

    def collect(label, h, a, b, w, kind, feed):
        if kind == "Brim":
            return
        if "support" in kind.lower():
            supports[h].append((a - offsets[0], b - offsets[0], w, kind))
        else:
            _, origin, layers = objects[label]
            layers[h].append((a - origin, b - origin, w, kind))

    toolpaths._segments(z, (), collect=collect)
    reasons = {"enable_support": "Missing local support", "support_type": "Missing rear tree trunk",
               "short_bezel": "Missing rear tree trunk", "raft_first_layer_expansion": "Oversized bezel pad"}
    for name, _, layers in objects.values():
        if key in reasons:
            try:
                rear, _ = split_trees(supports)
                support_audit(rear, layers, name, p, tree=True)
            except ValueError as error:
                require(str(error).startswith(reasons[key]), str(error))
                print(f"Rejected {key}: {error}")
                return
        elif key == "top_shell_layers":
            if items[0][0] == SMALL and name != "left_encoder_retainer":
                continue
            bands = list(insert_audit.bands(p, assembly.layout(p, "left"), name))
            result = insert_audit.inspect(bands, layers, p.layer)
            if result["sparse_mm2"] or result["missing_road_mm2"]:
                print(f"Rejected {key}: {result}")
                return
        elif key == "xy_contour_compensation" and name in estimate.BEZELS:
            # The thicker returns print without islands even with compensation off.
            # Measure the actual guide edge, where the -0.009 mm correction applies.
            front = rear_roads.bezel(layers, name, p)["guide_front"]
            require(abs(front - .310) < .002, f"Unexpected uncorrected guide: {front}")
            print(f"Rejected {key}: guide edge {front:.4f} instead of 0.319 mm")
            return
        elif islands := rear_roads.floating_islands(layers, p.layer):
            print(f"Rejected {key}: {name} {islands[:3]}")
            return
    raise ValueError(f"Missed negative control: {key}")


def resize_enforcers(entries, boxes):
    """Change the boxes for a control without touching print settings."""
    root = ET.fromstring(entries[MODEL])
    config = ET.fromstring(entries[CONFIG])
    for vid, _, (x, y, z), size in boxes:
        component = root.find(f".//{{*}}component[@objectid='{vid}']")
        component.set("transform", f"1 0 0 0 1 0 0 0 1 {x} {y} {z}")
        matrix = config.find(f"object/part[@id='{vid}']/metadata[@key='matrix']")
        matrix.set("value", f"1 0 0 {x} 0 1 0 {y} 0 0 1 {z} 0 0 0 1")
        path = component.get(P_PATH).lstrip("/")
        model = ET.fromstring(entries[path])
        for vertex in model.findall(f".//{{*}}object[@id='{vid}']/{{*}}mesh/{{*}}vertices/{{*}}vertex"):
            for axis, length in zip("xyz", size):
                vertex.set(axis, str(length / 2 if float(vertex.get(axis)) > 0 else -length / 2))
        entries[path] = xml(model)
    entries[MODEL], entries[CONFIG] = xml(root), xml(config)


def roof_controls(path, offsets, part, stl):
    """Reslice each fault and require a physical toolpath symptom."""
    from collections import defaultdict
    from omnis_case import roof_audit, toolpaths

    for key in ("travel_reset", "wing", "profile", "sparse_infill_pattern", "brim_type", "brim_object_gap", "short_web", "web"):
        with zipfile.ZipFile(path) as z:
            entries = {k: z.read(k) for k in z.namelist()}
        if key == "profile":
            del entries[PROFILE]
        elif key == "travel_reset":
            settings = json.loads(entries[SETTINGS])
            settings.update(z_hop_types=["Auto Lift"], z_hop=["0.4"], retraction_minimum_travel=["1"],
                            reduce_infill_retraction_mode="Auto")
            overrides = settings["different_settings_to_system"]
            overrides[0] = overrides[0].replace(";reduce_infill_retraction_mode", "")
            overrides[2] = ""
            entries[SETTINGS] = json.dumps(settings).encode()
        elif key == "short_web":
            # Move just the free edge from Y=5.1 to 6.7, keeping Y=17.1 fixed.
            x = 69 if part == "left_base" else -69
            resize_enforcers(entries, [("5", "Web", (x, 11.9, 55.8), (4, 10.4, 8))])
        elif key in ("web", "wing"):
            volume = "5" if key == "web" else "6"
            for file, parent, selector in (
                (MODEL, ".//{*}components", "{*}component[@objectid='VOLUME']"),
                ("3D/Objects/object_1.model", "{*}resources", "{*}object[@id='VOLUME']"),
                (CONFIG, "object", "part[@id='VOLUME']"),
            ):
                root = ET.fromstring(entries[file])
                node = root.find(parent)
                node.remove(node.find(selector.replace("VOLUME", volume)))
                entries[file] = xml(root)
        else:
            value = {"sparse_infill_pattern": "grid", "brim_type": "no_brim", "brim_object_gap": "0.05"}[key]
            settings = json.loads(entries[SETTINGS])
            config = ET.fromstring(entries[CONFIG])
            changes = {key: value}
            if key == "sparse_infill_pattern":
                # A solid roof has no sparse lines to cross. Restore the standard
                # sparse-area threshold on this intentionally faulty grid sample.
                changes["minimum_sparse_infill_area"] = "15"
            settings.update(changes)
            entries[SETTINGS] = json.dumps(settings).encode()
            for prop, val in changes.items():
                config.find(f"object/metadata[@key='{prop}']").set("value", val)
            entries[CONFIG] = xml(config)
        work = workdir.scratch("controls", path.stem, key).resolve()
        work.mkdir(parents=True, exist_ok=True)
        write_project(work / path.name, entries)
        layers, supports, brim = defaultdict(list), defaultdict(list), []

        def collect(label, z, a, b, width, kind, feed):
            if kind == "Brim":
                brim.append((a - offsets[0], b - offsets[0], width, kind))
            elif z >= 44 or (z == .2 and key == "brim_object_gap"):
                group = supports if "support" in kind.lower() else layers
                group[z].append((a - offsets[0], b - offsets[0], width, kind))

        with zipfile.ZipFile(slice_project(work / path.name, work)) as sliced:
            if key == "travel_reset":
                counts = roof_audit.travel_audit(sliced, offsets[0], part, stl)
                require(counts["flat_3_to_9"] and counts["flat_1mm"], f"Missed reset: {counts}")
                print(f"Rejected {path.stem} {key}: {counts}", flush=True)
                continue
            if key == "wing":
                try:
                    estimate.verify_support(sliced)
                except ValueError as error:
                    require(str(error).startswith(("Floating overhang", "Cantilevered wall")), str(error))
                    print(f"Rejected {path.stem} {key}: {error}", flush=True)
                    continue
                raise ValueError("Missed missing roof support")
            toolpaths._segments(sliced, (), collect=collect)
        require(layers, "Empty control")
        if key == "profile":
            levels = sorted(layers)
            count = sum(roof_audit.bends(layers[z], layers[prev])
                        for prev, z in zip(levels, levels[1:]) if z >= 45)
        elif key == "sparse_infill_pattern":
            count = sum(roof_audit.crossings(g) for z, g in layers.items() if z >= 45)
        elif key == "brim_type":
            count = int(not brim)
        elif key in ("short_web", "web"):
            _, trees = split_trees(supports)
            try:
                roof_audit.walls(layers, trees, tree=True)
            except ValueError as error:
                require(str(error).startswith("Missing wedge interface"), str(error))
                print(f"Rejected {path.stem} {key}: {error}", flush=True)
                continue
            count = 0
        elif key == "brim_object_gap":
            rear, _ = split_trees(supports)
            try:
                check_brim(brim, layers, rear)
            except ValueError as error:
                require(str(error).startswith("Brim too close"), str(error))
                print(f"Rejected {path.stem} {key}: {error}", flush=True)
                continue
            count = 0
        else:
            raise ValueError(key)
        require(count, f"Missed roof control: {key}")
        print(f"Rejected {path.stem} {key}: {count}", flush=True)


def right_controls(path, host, offsets):
    """Reslice the native project with one safety feature removed."""
    from omnis_case import bezel_support
    from collections import defaultdict
    from omnis_case import roof_audit, toolpaths

    controls = ("support_type", "enable_support") if host == "right_base" else ("layer_profile", "brim")
    for key in controls:
        work = workdir.scratch("controls", path.stem, key).resolve()
        work.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(path) as z:
            entries = {k: z.read(k) for k in z.namelist()}
        config = ET.fromstring(entries[CONFIG])
        if key == "layer_profile":
            del entries[PROFILE], entries[RANGES]
        elif key == "brim":
            config.find("object/metadata[@key='brim_type']").set("value", "no_brim")
        else:
            value = "0" if key == "enable_support" else "normal(manual)"
            settings = json.loads(entries[SETTINGS])
            settings[key] = value
            entries[SETTINGS] = json.dumps(settings).encode()
            config.find(f"object/metadata[@key='{key}']").set("value", value)
        entries[CONFIG] = xml(config)
        write_project(work / path.name, entries)
        with zipfile.ZipFile(slice_project(work / path.name, work)) as z:
            gcode = z.read("Metadata/plate_1.gcode").decode()
            if key == "support_type":
                count = sum(length >= 1 and z > .2 for z, length in bezel_support.flat_travel(gcode))
            else:
                layers = defaultdict(list)
                def collect(label, h, a, b, width, kind, feed):
                    layers[h].append((a - offsets[0], b - offsets[0], width, kind))
                toolpaths._segments(z, (), collect=collect)
                heights = sorted(layers)
                if key == "enable_support":
                    count = sum(roof_audit.bends(layers[h], layers[prev])
                                for prev, h in zip(heights, heights[1:]) if h >= 45)
                elif key == "layer_profile":
                    count = sum(z not in layers for z in (17.28, 19.68, 19.76))
                else:
                    count = int(not any(r[3] == "Brim" for r in layers[.2]))
        require(count, f"Missed negative control {path.stem} {key}")
        print(f"Rejected {path.stem} {key}: {count}", flush=True)


def negative_controls(path, items, offsets, p, original, stl):
    """Independently revert each nonstandard setting at both scopes and reslice."""
    if items[0][0] in (*CUPS, "right_base"):
        right_controls(path, items[0][0], offsets)
        return
    expected = walls(items, p.insert_hole_d)
    positive = wall_extrusion(original)
    if items[0][0] in estimate.UPPER_CASES:
        roof_controls(path, offsets, items[0][0], stl)
        work = workdir.scratch("controls", path.stem, "short_bezel").resolve()
        work.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(path) as z:
            entries = {k: z.read(k) for k in z.namelist()}
        resize_enforcers(entries, enforcers(items[0][0], inset=14))
        write_project(work / path.name, entries)
        print(f"Negative control: {path.stem}, short_bezel", flush=True)
        with zipfile.ZipFile(slice_project(work / path.name, work)) as z:
            check_header(z.read("Metadata/plate_1.gcode").decode(), expected)
            reject_control(z, "short_bezel", items, offsets, p)
    defaults = dict(wall_loops="2", wall_generator="classic", top_shell_layers="5",
                    xy_contour_compensation="0", filter_out_gap_fill="0", support_type="tree(auto)",
                    enable_support="0", raft_first_layer_expansion="-1")
    if items[0][0] == SMALL:
        # The bar of the retainer must be solid round its two inserts. Print it with
        # a single wall and no shells, then inspect the printed bands.
        work = workdir.scratch("controls", path.stem, "retainer").resolve()
        work.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(path) as z:
            entries = {k: z.read(k) for k in z.namelist()}
        config = ET.fromstring(entries[CONFIG])
        obj, = [o for o in config.findall("object") if metadata(o)["name"] == "left_encoder_retainer.stl"]
        for key, value in (("wall_loops", "1"), ("top_shell_layers", "0"), ("bottom_shell_layers", "0"),
                           ("minimum_sparse_infill_area", "0")):
            obj.find(f"metadata[@key='{key}']").set("value", value)
        entries[CONFIG] = xml(config)
        write_project(work / path.name, entries)
        with zipfile.ZipFile(slice_project(work / path.name, work)) as z:
            reject_control(z, "top_shell_layers", items, offsets, p)
    if items[0][0] == "left_corner_module":
        # Its insert axes are vertical. The horizontal bore control runs on 04c.
        del defaults["top_shell_layers"]
    for key, default in defaults.items():
        if expected.get(key, default) == default:
            continue
        work = workdir.scratch("controls", path.stem, key).resolve()
        work.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(path) as z:
            entries = {k: z.read(k) for k in z.namelist()}
        settings = json.loads(entries[SETTINGS])
        reset = {key: default}
        if key == "top_shell_layers" and "minimum_sparse_infill_area" in expected:
            # Restore a sparse core too. Fully solid fill masks the loss of
            # material above the insert when only the top skin is thinned.
            reset["minimum_sparse_infill_area"] = "15"
        settings.update(reset)
        settings["different_settings_to_system"][0] = ";".join(
            k for k in settings["different_settings_to_system"][0].split(";") if k not in reset)
        entries[SETTINGS] = json.dumps(settings).encode()
        config = ET.fromstring(entries[CONFIG])
        for obj in config.findall("object"):
            for prop in reset:
                obj.remove(obj.find(f"metadata[@key='{prop}']"))
        entries[CONFIG] = xml(config)
        control = work / path.name
        write_project(control, entries)
        print(f"Negative control: {path.stem}, {key}={default}", flush=True)
        with zipfile.ZipFile(slice_project(control, work)) as z:
            gcode = z.read("Metadata/plate_1.gcode").decode()
            check_header(gcode, expected | reset)
            if key not in ("wall_loops", "wall_generator"):
                reject_control(z, key, items, offsets, p)
                continue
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


def render_preview(folder, readme, output):
    from PIL import Image, ImageDraw, ImageFont

    from omnis_case.bambu_preview import render

    total, = [row for row in readme.read_text().splitlines() if row.startswith("| **合計** | **12枚**")]
    duration, weight = (cell.strip(" *") for cell in total.split("|")[-3:-1])
    with tempfile.TemporaryDirectory(dir=workdir.scratch()) as temporary:
        path = Path(temporary) / output.name
        render(folder, PLATES, readme, path)
        with Image.open(path) as image:
            draw = ImageDraw.Draw(image)
            # Keep the model label and make room for the total beside the printer label.
            draw.rectangle((400, 0, image.width, 65), fill=image.getpixel((0, 0)))
            draw.text((669, 39), "A1 mini  /  180 x 180 mm  /  PLA Basic  +  PolyTerra (05, 06)",
                      font=ImageFont.load_default(18), fill="#193344", anchor="mm")
            draw.text((1137, 39), f"Total    {duration}    {weight} g",
                      font=ImageFont.load_default(20), fill="#193344", anchor="mm")
            image.save(output, optimize=True)


def replacement(path, stl, p, verify_only, *, name, items):
    """Only publish a replacement plate after auditing its actual slice."""
    from omnis_case import cap_roads

    path = path.expanduser().resolve()
    require(path.suffix == ".3mf" and PROJECTS not in path.parents, "Choose a .3mf outside case/3mf")
    corner = name in (CORNER_45C, LATCH_45C)
    power = name in POWER_PROJECTS
    with tempfile.TemporaryDirectory(dir=workdir.scratch()) as tmp:
        work = Path(tmp).resolve()
        if items[0][0] == "rear_fit_test":
            from build import write_stl
            from omnis_case import rear

            write_stl(rear.coupon(p), work / "rear_fit_test.stl")
            slider = "rear_switch_slider.stl"
            (work / slider).write_bytes((stl / slider).read_bytes())
            stl = work
        if not verify_only:
            build(work, stl, p.insert_hole_d, {name: items})
        project = path if verify_only else work / f"{name}.3mf"
        offsets = check_project(project, items, p.insert_hole_d, corner_45c=corner, power_45c=power)
        sliced = slice_project(project, work / name)
        for source in (project, sliced):
            cap_roads.check_project_bed(source)
        plate, = json.loads((sliced.parent / "result.json").read_text())["sliced_plates"]
        require(not plate["warning_message"], plate["warning_message"])
        with zipfile.ZipFile(sliced) as z:
            require(not ET.fromstring(z.read("Metadata/slice_info.config")).findall(".//warning"), "Slice warning")
            results, report = inspect_plate(z, items, offsets, p, stl, corner_45c=corner, power_45c=power)
        require(bool(report["brim_segments"]) == (items in (LATCH_ITEMS, CUP_ITEMS)), "Unexpected brim")
        if items == CUP_ITEMS:
            require(not any(row.get("inserts") for _, row in results), "Unexpected insert in replacement cup")
            check_walls(results, stl, strict=True)
            require(not any(row["unanchored_ends"] for _, row in results), "Unsupported bridge end")
            print(report["bayonet"])
        elif power:
            check_walls(results, stl, strict=True)
            require(not any(row["unanchored_ends"] or row["floating_islands"] for _, row in results),
                    "Unsupported power replacement")
            if items[0][0] == "rear_fit_test":
                from omnis_case import rear_roads
                host, *sliders = results
                report["push_mm"] = min(rear_roads.guide(host[0], host[1], slider)["tilted_push"]
                                        for _, slider in sliders)
            print(report)
        elif corner:
            _, groups, travels, _ = cap_roads.read(sliced)
            require(not cap_roads.crossings(travels, groups), "Unlifted travel across a wall")
            check_inserts(results, expected=5 if items == LATCH_ITEMS else 4)
            check_walls(results, stl, strict=True)
            lines = dict(results)["left_corner_module"]
            report.update(lines)
            for part, metrics in results:
                if "m2_clearance_mm" in metrics:
                    print(part, "M2", metrics["m2_clearance_mm"])
            print("04L pin diameters by layer (mm)", lines["corner_pin_diameters_mm"])
        elif items == LID_ITEMS:
            require(not results[0][1]["unanchored_ends"], "Unsupported lid bridge")
            check_walls(results, stl, strict=True)
            print(report)
        else:
            report["diameters_mm"] = [lines["key_diameters_mm"] for _, lines in results]
        if not verify_only:
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_bytes(project.read_bytes())
        print(path, estimate.clock(report["seconds"]), f"{report['grams']:.2f} g")
        return report


def plate_keys(path, stl, p, verify_only):
    return replacement(path, stl, p, verify_only, name="plate_keys", items=KEY_ITEMS)


def left_corner_45c(path, stl, p, verify_only):
    return replacement(path, stl, p, verify_only, name=CORNER_45C, items=CORNER_ITEMS)


def corner_keycaps_45c(path, stl, p, verify_only):
    """The same supported keys and per-object process as 06, on a separate bed."""
    from omnis_case import layer_support

    path = path.expanduser().resolve()
    require(path.suffix == ".3mf" and PROJECTS not in path.parents, "Choose a .3mf outside case/3mf")
    items = corner_key_items()
    with tempfile.TemporaryDirectory(dir=workdir.scratch()) as directory:
        work = Path(directory)
        project = path
        if not verify_only:
            name = "left_corner_keycaps_45C"
            build(work, stl, p.insert_hole_d, {name: items})
            project = work / f"{name}.3mf"
        check_project(project, items, p.insert_hole_d)
        sliced = slice_project(project, work / "slice")
        report = estimate.audit_caps(project, sliced, BAR_SEATS)
        contacts = layer_support.inspect(sliced)
        require(len(contacts) == len(items) and all(not c["below_60"] for c in contacts.values()),
                f"Layer contact: {contacts}")
        report.update(contacts=contacts)
        if not verify_only:
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_bytes(project.read_bytes())
        print(path, estimate.clock(report["seconds"]), f"{report['grams']:.2f} g", contacts, report["moves_from_2mm"])
        return report


def tray_project(stl, folder, name, *, verify_only=False, reference=None):
    from build import write_stl
    import tray_roads

    fit = name == tray.FIT
    items = row(tray.FIT if fit else tray.PART)
    path = folder / f"{name}.3mf"
    with tempfile.TemporaryDirectory(dir=workdir.scratch()) as tmp:
        source = Path(tmp).resolve() if fit else stl
        if fit:
            write_stl(tray.make(True), source / f"{tray.FIT}.stl")
        if not verify_only:
            # A failed slice must not replace an existing project.
            build_root = Path(tmp).resolve()
            build(build_root, source, DEFAULT.insert_hole_d, {name: items})
            project = build_root / f"{name}.3mf"
        else:
            project = path
        check_project(project, items)
        tray_roads.mesh_check(project, source / f"{items[0][0]}.stl")
        sliced = slice_project(project, workdir.scratch("roundtrip", name).resolve())
        report = tray_roads.audit(project, sliced, reference or stl, fit)
        workdir.scratch(f"{name}.json").write_text(json.dumps(report, indent=2))
        if not verify_only:
            folder.mkdir(parents=True, exist_ok=True)
            path.write_bytes(project.read_bytes())
        print(path, estimate.clock(report["seconds"]), f"{report['grams']:.2f} g", flush=True)
        return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--keycap-tray-fit", action="store_true", help="build and audit a fit coupon in scratch/out")
    options.add_argument("--keycap-tray", action="store_true", help="build and audit only the storage tray")
    options.add_argument("--left-corner-keys-45c", nargs="?", const=True, help=argparse.SUPPRESS)
    options.add_argument("--left-corner-keycaps-45c", type=Path, help="build and audit Voice and Macro at 45 °C")
    options.add_argument("--left-upper-latch-45c", type=Path, help="build and slice all four upper latch parts at 45 °C")
    options.add_argument("--right-ball-cup-45c", type=Path, help="build and audit the cup and three keepers on Smooth PEI at 45 °C")
    options.add_argument("--left-corner-45c", type=Path, help="build and slice 04a on Smooth PEI at 45 °C")
    options.add_argument("--left-battery-cap-45c", type=Path, help="build and audit the left lid on Smooth PEI at 45 °C")
    options.add_argument("--rear-power-45c", type=Path, help="directory for both bottoms, slider pair and test at 45 °C")
    options.add_argument("--rear-power-test-45c", type=Path, help="build and audit only the rear coupon and sliders")
    options.add_argument("--plate-keys", type=Path, help="build and slice six replacement plate keys")
    options.add_argument("--voice-journal", nargs="?", const=True, help=argparse.SUPPRESS)
    parser.add_argument("--verify", action="store_true", help="slice and audit existing projects without presets")
    parser.add_argument("--render-preview", action="store_true", help="draw the projects using the README estimates")
    parser.add_argument("--strict-walls", action="store_true",
                        help="require no persistent thin walls (also checked by default)")
    parser.add_argument("--dir", type=Path, default=PROJECTS, help="project directory")
    parser.add_argument("--stl-dir", type=Path, default=STL, help="complete STL set with build.json")
    args = parser.parse_args()
    if args.left_corner_keys_45c is not None:
        parser.error("Use --left-corner-keycaps-45c and --left-corner-45c on separate plates")
    if args.voice_journal is not None:
        parser.error("Use --left-corner-keycaps-45c and 04c_small_parts.3mf on separate plates")
    stl = args.stl_dir.resolve()
    # --keycap-tray can consume the single STL emitted by build.py --keycap-tray.
    reference = STL if args.keycap_tray and not (stl / manifest.NAME).exists() else stl
    _, p, files = manifest.load_intact_set(reference, None, None)
    fingerprints = {3.22: "4c046b25a50c", 3.24: "9c9e0ad9613e", 3.25: "ad65064797f3"}
    require(manifest.fingerprint(reference, files) == fingerprints.get(p.insert_hole_d),
            f"Unexpected {manifest.MODEL} STL fingerprint or pilot diameter")
    if p.insert_hole_d != DEFAULT.insert_hole_d:
        require(args.dir.resolve() != PROJECTS and not args.render_preview,
                "Use a separate --dir for non-default pilots. The preview uses the default table.")
    workdir.scratch().mkdir(parents=True, exist_ok=True)
    if args.strict_walls and not args.verify:
        parser.error("--strict-walls requires --verify")
    if args.keycap_tray_fit or args.keycap_tray:
        if args.render_preview or args.strict_walls:
            parser.error("Use the tray options separately from production previews and wall checks")
        if args.keycap_tray_fit:
            out = workdir.scratch("out").resolve()
            require(HERE.parent not in out.parents, "Set OMNIS_SCRATCH outside the repository")
            tray_project(stl, out, tray.FIT, verify_only=args.verify)
        else:
            tray_project(stl, args.dir.resolve(), tray.PROJECT, verify_only=args.verify, reference=reference)
        return
    if args.rear_power_45c or args.rear_power_test_45c:
        if args.render_preview or args.strict_walls:
            parser.error("Use power replacements separately from production previews and wall checks")
        for name, items in POWER_PROJECTS.items():
            if args.rear_power_test_45c and name != "rear_power_test_45C":
                continue
            path = args.rear_power_test_45c or args.rear_power_45c / f"{name}.3mf"
            replacement(path, stl, p, args.verify, name=name, items=items)
        return
    if args.left_corner_keycaps_45c:
        if args.render_preview:
            parser.error("No production preview for the corner replacement set")
        return corner_keycaps_45c(args.left_corner_keycaps_45c, stl, p, args.verify)
    if args.left_upper_latch_45c:
        if args.render_preview:
            parser.error("No production preview for the upper latch set")
        return replacement(args.left_upper_latch_45c, stl, p, args.verify, name=LATCH_45C, items=LATCH_ITEMS)
    if args.right_ball_cup_45c:
        if args.render_preview:
            parser.error("No production preview for the replacement cup")
        return replacement(args.right_ball_cup_45c, stl, p, args.verify, name=CUP_45C, items=CUP_ITEMS)
    if args.left_corner_45c:
        if args.render_preview:
            parser.error("--left-corner-45c is separate from production preview and wall checks")
        return left_corner_45c(args.left_corner_45c, stl, p, args.verify)
    if args.left_battery_cap_45c:
        if args.render_preview or args.strict_walls:
            parser.error("--left-battery-cap-45c is separate from production preview and wall checks")
        return replacement(args.left_battery_cap_45c, stl, p, args.verify, name=LID + "_45C", items=LID_ITEMS)
    if args.plate_keys:
        if args.render_preview or args.strict_walls:
            parser.error("--plate-keys is separate from production preview and wall checks")
        return plate_keys(args.plate_keys, stl, p, args.verify)
    if args.verify:
        verify(args.dir.resolve(), p, files, stl, strict=args.strict_walls)
    if args.render_preview:
        render_preview(args.dir.resolve(), HERE / "README.md", HERE / "preview/bambu_plates.png")
    elif not args.verify:
        build(args.dir.resolve(), stl, p.insert_hole_d)


if __name__ == "__main__":
    main()
