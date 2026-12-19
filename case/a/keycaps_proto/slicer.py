"""BambuStudio CLI helpers: unsliced project 3MFs with per-object settings, round-trip slicing, G-code reading.

Nothing is sent to a printer.  The CLI runs in a scratch work folder with its own --datadir, so the user's
BambuStudio settings are only read (system presets) and never written.
"""

from __future__ import annotations

import json
import re
import subprocess
import uuid
import zipfile
from collections import Counter, defaultdict
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

import common  # noqa: F401
import build_3mf as b3
import estimate
from omnis_a import toolpaths

APP = estimate.APP
BED_TYPE = "Textured PEI Plate"      # A1 mini default plate (machine model default_bed_type)
SETTINGS = b3.SETTINGS
CONFIG = b3.CONFIG
MODEL = b3.MODEL
PROFILE = "Metadata/layer_heights_profile.txt"


def presets(work: Path) -> dict:
    work.mkdir(parents=True, exist_ok=True)
    out = {}
    for kind, name in (("machine", estimate.MACHINE), ("process", estimate.PROCESS), ("filament", estimate.FILAMENT)):
        data = estimate.resolve(kind, name)
        if kind == "process":
            data["enable_support"] = "0"
        path = work / f"{kind}.json"
        path.write_text(json.dumps(data))
        out[kind] = path
    return out


def run(work: Path, *args, timeout: int = 1800) -> subprocess.CompletedProcess:
    cmd = [str(APP), "--datadir", str(work / "data"), "--outputdir", str(work), *map(str, args)]
    res = subprocess.run(cmd, cwd=work, capture_output=True, text=True, timeout=timeout)
    if res.returncode != 0:
        tail = " / ".join((res.stdout + res.stderr).strip().splitlines()[-4:])
        raise RuntimeError(f"BambuStudio exited {res.returncode}: {tail}")
    return res


def raw_export(work: Path, stls: list[Path], pre: dict) -> Path:
    raw = work / "raw.3mf"
    raw.unlink(missing_ok=True)
    run(work, "--load-settings", f"{pre['machine']};{pre['process']}", "--load-filaments", pre["filament"],
        "--orient", "0", "--arrange", "0", "--export-3mf", raw.name, *stls)
    return raw


def _uid(project: str, key: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_URL, f"omnis-keycaps/{project}/{key}"))


def make_project(target: Path, objects: list[dict], plate: dict, work: Path, colour: str = "#27282B") -> dict:
    """Write an unsliced A1 mini project.

    objects: dicts with ``name`` (unique), ``stl`` (Path), ``x``, ``y`` (bed centre of the STL bounding box) and
    ``settings`` (per-object overrides written into model_settings.config).  ``profile`` (optional) is a
    variable layer height list [z0, h0, z1, h1, ...] for that object.
    plate: project-level overrides (process keys) written into project_settings.config.
    Returns {name: (x_offset, y_offset)} so that bed = STL point + offset.
    """
    pre = presets(work)
    stls = []
    for o in objects:
        if o["stl"] not in stls:
            stls.append(o["stl"])
    raw = raw_export(work, stls, pre)
    with zipfile.ZipFile(raw) as z:
        entries, offsets = _entries(z, target.stem, objects, plate, colour)
    b3.write_project(target, entries)
    return offsets


def _entries(raw: zipfile.ZipFile, project: str, objects: list[dict], plate: dict, colour: str):
    types = ET.Element("Types", xmlns="http://schemas.openxmlformats.org/package/2006/content-types")
    ET.SubElement(types, "Default", Extension="rels",
                  ContentType="application/vnd.openxmlformats-package.relationships+xml")
    ET.SubElement(types, "Default", Extension="model",
                  ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml")
    entries = {"[Content_Types].xml": b3.xml(types), "_rels/.rels": b3.relationships([MODEL])}
    settings = json.loads(raw.read(SETTINGS))
    changed = []
    for key, value in dict(plate, curr_bed_type=BED_TYPE).items():
        if key not in settings:
            raise KeyError(f"unknown project setting {key}")
        new = [value] if isinstance(settings[key], list) else value
        if settings[key] != new:
            changed.append(key)
        settings[key] = new
    diff = [k for k in settings["different_settings_to_system"][0].split(";") if k]
    settings["different_settings_to_system"][0] = ";".join(sorted(set(diff) | (set(changed) - {"curr_bed_type"})))
    settings["filament_colour"] = [colour]
    entries[SETTINGS] = json.dumps(settings, sort_keys=True, indent=1).encode()

    source = ET.fromstring(raw.read(MODEL))
    configs = ET.fromstring(raw.read(CONFIG)).findall("object")
    by_file = {b3.metadata(c)["name"]: c for c in configs}
    components = {o.get("id"): o.find("{*}components/{*}component") for o in source.findall("{*}resources/{*}object")}
    templates = {i.get("objectid"): i for i in source.findall("{*}build/{*}item")}

    root = b3.new_model()
    app = source.find("{*}metadata[@name='Application']")
    ET.SubElement(root, "metadata", name="Application").text = app.text
    resources = ET.SubElement(root, "resources")
    build = ET.SubElement(root, "build", {b3.P_UUID: _uid(project, "build")})
    config = ET.Element("config")
    paths, offsets, profiles = [], {}, []
    for n, o in enumerate(objects, 1):
        src = by_file[o["stl"].name]
        component = components[src.get("id")]
        mesh_file = ET.fromstring(raw.read(component.get(b3.P_PATH).lstrip("/")))
        mesh, = mesh_file.findall("{*}resources/{*}object")
        oid, vid = str(2 * n), str(2 * n - 1)
        path = f"3D/Objects/object_{n}.model"
        paths.append(path)
        mesh_root = b3.new_model()
        mesh = ET.fromstring(ET.tostring(mesh))
        mesh.attrib = {"id": vid, b3.P_UUID: _uid(project, f"mesh/{o['name']}"), "type": "model"}
        ET.SubElement(mesh_root, "resources").append(mesh)
        ET.SubElement(mesh_root, "build")
        entries[path] = b3.xml(mesh_root)
        parent = ET.SubElement(resources, "object", {"id": oid, b3.P_UUID: _uid(project, f"object/{o['name']}"),
                                                     "type": "model"})
        transform = component.get("transform")
        ET.SubElement(ET.SubElement(parent, "components"), "component",
                      {b3.P_PATH: "/" + path, "objectid": vid, b3.P_UUID: _uid(project, f"component/{o['name']}"),
                       "transform": transform})
        cx, cy, _cz = map(float, transform.split()[9:])
        z_item = templates[src.get("id")].get("transform").split()[-1]
        ET.SubElement(build, "item", {"objectid": oid, b3.P_UUID: _uid(project, f"item/{o['name']}"),
                                      "printable": "1",
                                      "transform": f"1 0 0 0 1 0 0 0 1 {o['x'] - cx:.7f} {o['y'] - cy:.7f} {z_item}"})
        offsets[o["name"]] = (o["x"] - cx, o["y"] - cy)
        obj = ET.fromstring(ET.tostring(src))
        obj.set("id", oid)
        volume, = obj.findall("part")
        volume.set("id", vid)
        volume.set("uuid", _uid(project, f"volume/{o['name']}"))
        for m in obj.findall("metadata"):
            if m.get("key") == "name":
                m.set("value", o["name"])
        for m in volume.findall("metadata"):
            if m.get("key") == "name":
                m.set("value", o["name"])
            if m.get("key") == "source_file":
                m.set("value", o["stl"].name)
            if m.get("key") in ("source_object_id", "source_volume_id"):
                m.set("value", "0")
        for key, value in sorted(o.get("settings", {}).items()):
            ET.SubElement(obj, "metadata", key=key, value=str(value))
        for node in (obj, volume):
            node[:] = sorted(node, key=lambda c: (c.tag != "metadata", c.get("key", "")))
        config.append(obj)
        if o.get("profile"):
            profiles.append(f"object_id={n}|" + ";".join(f"{v:g}" for v in o["profile"]))
    entries["3D/_rels/3dmodel.model.rels"] = b3.relationships(paths)
    plate_el = ET.SubElement(config, "plate")
    for key, value in (("plater_id", "1"), ("plater_name", ""), ("locked", "false"),
                       ("filament_map_mode", "Auto For Flush")):
        ET.SubElement(plate_el, "metadata", key=key, value=value)
    for n, o in enumerate(objects, 1):
        inst = ET.SubElement(plate_el, "model_instance")
        for key, value in (("object_id", str(2 * n)), ("instance_id", "0"), ("identify_id", str(100 + n))):
            ET.SubElement(inst, "metadata", key=key, value=value)
    ET.SubElement(config, "assemble")
    entries[MODEL] = b3.xml(root)
    entries[CONFIG] = b3.xml(config)
    if profiles:
        entries[PROFILE] = ("\n".join(profiles) + "\n").encode()
    return entries, offsets


def slice_project(project: Path, work: Path) -> tuple[Path, dict]:
    """Round trip: slice the project exactly as saved (no --load-settings)."""
    work.mkdir(parents=True, exist_ok=True)
    out = work / "out.3mf"
    out.unlink(missing_ok=True)
    (work / "result.json").unlink(missing_ok=True)
    run(work, "--slice", "0", "--export-3mf", out.name, project)
    result, = json.loads((work / "result.json").read_text())["sliced_plates"]
    return out, result


# ---- G-code ---------------------------------------------------------------------------------------------

def object_names(z: zipfile.ZipFile) -> dict[int, str]:
    plate, = ET.fromstring(z.read("Metadata/slice_info.config")).findall("plate")
    return {int(o.get("identify_id")): o.get("name") for o in plate.findall("object")}


def plate_info(z: zipfile.ZipFile) -> dict:
    plate, = ET.fromstring(z.read("Metadata/slice_info.config")).findall("plate")
    info = b3.metadata(plate)
    fil = plate.find("filament")
    out = {"seconds": int(info["prediction"]), "grams": float(info["weight"]), "outside": info.get("outside"),
           "support_used": info.get("support_used")}
    if fil is not None:
        out["filament_m"] = float(fil.get("used_m", 0))
        out["filament_g"] = float(fil.get("used_g", 0))
    return out


def gcode_header(z: zipfile.ZipFile) -> dict:
    text = z.read("Metadata/plate_1.gcode").decode()
    return dict(re.findall(r"^; (\w+) = (.*)$", text, re.M))


def roads(z: zipfile.ZipFile, offsets: dict[str, tuple[float, float]]):
    """Per object: {z: [(a, b, width, feature, feed)]} in STL (print-frame) coordinates, plus
    the extruded volume estimate and the support road count."""
    names = object_names(z)
    layers = {n: defaultdict(list) for n in offsets}
    other = Counter()
    support = Counter()

    def collect(label, level, a, b, width, feature, feed):
        name = names.get(label)
        if "support" in feature.lower():
            support[name] += 1
            return
        if feature in ("Skirt", "Brim") or name is None:
            other[feature] += 1
            return
        off = np.asarray(offsets[name])
        layers[name][level].append((a - off, b - off, width, feature, feed))

    toolpaths._segments(z, (), collect=collect)
    return layers, support, other


def extruded_mm3(z: zipfile.ZipFile) -> dict[str, float]:
    """Filament volume per object from the E values (relative extrusion), for splitting the plate weight."""
    names = object_names(z)
    out = Counter()
    label = None
    for line in z.read("Metadata/plate_1.gcode").decode().splitlines():
        if line.startswith("; start printing object, unique label id:"):
            label = int(line.rsplit(":", 1)[1])
        elif line.startswith("; stop printing object"):
            label = None
        elif line.startswith(("G1 ", "G2 ", "G3 ")) and " E" in line and label is not None:
            m = re.search(r" E([-+.\d]+)", line.split(";")[0])
            if m and float(m.group(1)) > 0:
                out[names.get(label)] += float(m.group(1))
    area = np.pi * (1.75 / 2) ** 2
    return {k: v * area for k, v in out.items()}
