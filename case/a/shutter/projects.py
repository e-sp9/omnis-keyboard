"""A1 mini, unsliced projects and re-opened G-code in STL coordinates."""

import json
import sys
import xml.etree.ElementTree as ET
import zipfile
from hashlib import sha256

import estimate
import numpy as np
from build_3mf import run_cli
from check import load_manifold
from omnis_a import pad_checks, rear_roads
from omnis_a import toolpaths as tp
from omnis_a.params import DEFAULT as P
from scipy.spatial import cKDTree

import roads
from iris import F, xy
from make import OUT, STL, stamp
from mount import read
from shape_base import AY

K = OUT / "projects"


def screw(n):
    return n.endswith("frame") or n in ("post", "test_outer")


def build_project(n):
    dest = OUT / "slice" / n
    dest.mkdir(parents=True, exist_ok=True)
    K.mkdir(exist_ok=True)
    stl = STL / (n + ".stl")
    cfg = {}
    for key, name in [
        ("machine", estimate.MACHINE),
        ("filament", estimate.FILAMENT),
        ("process", estimate.PROCESS),
    ]:
        data = estimate.resolve(key, name)
        if key == "process":
            data.update(
                enable_support="0",
                wall_generator="arachne",
                wall_loops="5" if n.endswith("carrier") or n in ("handle", "retainer") else "2",
                xy_contour_compensation="-0.009",
                sparse_infill_density="15%",
            )
        cfg[key] = dest / (key + ".json")
        cfg[key].write_text(json.dumps(data))
    if screw(n):
        control = estimate.slice_stl(stl, dest, cfg, P)
        print(n, "unmodified STL", control.get("error"), flush=True)
        (dest / "control.json").write_text(json.dumps(control, indent=2))
    raw = dest / "raw.3mf"
    run_cli(
        dest,
        "--load-settings",
        f"{dest}/machine.json;{dest}/process.json",
        "--load-filaments",
        dest / "filament.json",
        "--orient",
        "0",
        "--arrange",
        "1",
        "--export-3mf",
        raw.name,
        stl,
    )
    project = K / (n + ".3mf")
    with zipfile.ZipFile(raw) as src, zipfile.ZipFile(project, "w", zipfile.ZIP_DEFLATED) as out:
        for k in src.namelist():
            data = src.read(k)
            if k == "3D/3dmodel.model":
                # Keep the printed X axis horizontal when the packer tries to rotate a lone part.
                import re

                c = np.array(read(n).bounding_box()).reshape(2, 3).mean(0)
                tr = f"1 0 0 0 1 0 0 0 1 {90 - c[0]:.8f} {90 - c[1]:.8f} 0"
                data = re.sub(
                    r'(<item [^>]*transform=")[^"]+', lambda m: m.group(1) + tr, data.decode()
                ).encode()
            if k.endswith("model_settings.config"):
                tree = ET.fromstring(data)
                for tag in tree.iter("metadata"):
                    if tag.get("key") == "source_file":
                        tag.set("value", stl.name)
                data = ET.tostring(tree, encoding="utf-8", xml_declaration=True)
            out.writestr(k, data)
        if screw(n):
            out.writestr(
                "Metadata/layer_config_ranges.xml",
                """<?xml version="1.0" encoding="utf-8"?>
<objects><object id="1"><range min_z="8.8" max_z="9">
<option opt_key="layer_height">0.2</option><option opt_key="outer_wall_line_width">0.63</option>
<option opt_key="inner_wall_line_width">0.63</option></range></object></objects>""",
            )
    return project


def register(f, n):
    mesh, o = load_manifold(STL / (n + ".stl"))
    assert mesh.is_volume and mesh.body_count == 1
    model = ET.fromstring(f.read("3D/3dmodel.model"))
    item = np.fromstring(model.find(".//{*}build/{*}item").get("transform"), sep=" ")
    assert np.allclose(item[:9], np.eye(3).ravel())
    meta = {
        a.get("key"): a.get("value")
        for a in ET.fromstring(f.read("Metadata/model_settings.config"))
        .find("object/part")
        .findall("metadata")
    }
    d = np.array([float(meta["source_offset_" + k]) for k in "xyz"])
    archive = tp.archive_shape(f)
    if "Metadata/plate_1.gcode" not in f.namelist():
        d = np.zeros(3)
    xyz = archive.to_mesh().vert_properties[:, :3] + d
    err = max(cKDTree(xyz).query(mesh.vertices)[0].max(), cKDTree(mesh.vertices).query(xyz)[0].max())
    assert (
        err < 0.0001 and abs(o.volume() - archive.volume()) < 0.1 and archive.num_tri() == o.num_tri()
    ), (err, o.volume() - archive.volume())
    if screw(n):
        rg = ET.fromstring(f.read("Metadata/layer_config_ranges.xml")).find("object/range")
        assert (float(rg.get("min_z")), float(rg.get("max_z"))) == (8.8, 9)
        assert [float(k.text) for k in rg if k.get("opt_key").endswith("line_width")] == [0.63, 0.63]
    return d, err


def paths(f, n):
    d, err = register(f, n)
    ll, s = tp._segments(f, None)
    return {z: [(i + d[:2], j + d[:2], w, k) for i, j, w, k in row] for z, row in ll.items()}, s, err


def inspect_project(n, project):
    dest = OUT / "slice" / n
    dest.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(project) as src:
        assert not any(k.endswith(".gcode") for k in src.namelist())
        register(src, n)
    run_cli(dest, "--slice", "0", "--export-3mf", "check.3mf", project)
    warnings = json.loads((dest / "result.json").read_text())["sliced_plates"][0]["warning_message"]
    with zipfile.ZipFile(dest / "check.3mf") as f:
        ll, s, err = paths(f, n)
        info = {
            u.get("key"): u.get("value")
            for u in ET.fromstring(f.read("Metadata/slice_info.config")).iter()
            if u.get("key")
        }
        raw = tp.inspect(f, n, P, STL / (n + ".stl"), roads=(ll, {}))
        assert len(f.read("Metadata/plate_1.gcode")) > 1000
    o = read(n)
    q = rear_roads.ink(ll[0.2], np.zeros(2), (-200, -200, 200, 200))
    rec = dict(
        project=sha256(project.read_bytes()).hexdigest(),
        mesh_error=err,
        grams=float(info["weight"]),
        seconds=int(info["prediction"]),
        centroid=roads.centre(ll).tolist(),
        support=s,
        empty=[i for i in range(1, round(max(ll) * 5) + 1) if not ll.get(i / 5)],
        first=[p.area() for p in q.decompose()],
        dry=[p.area() for p in o.slice(0.1).decompose() if (p ^ q).is_empty()],
        warnings=warnings,
        raw=raw,
    )
    side = n.split("_")[0]
    if n.endswith("frame"):
        rec["pads"] = pad_checks.bridge_ends(ll, side + "_foot", P)
    sig = np.array([1 if side == "left" else -1, 1])
    if n.endswith("door"):
        rec["arm"] = [
            min(
                tp._walls(ll[z], xy(k, -3.36) * sig * [1, -1], xy(k, 3.36) * sig * [1, -1])
                for z in [0.2, 0.4, 0.6, 0.8, 1, 1.2]
            )
            for k in range(8, 20)
        ]
        rec["tooth"] = [
            tp._walls(ll[z], xy(29.6) * sig * [1, -1], xy(32.4) * sig * [1, -1])
            for z in (1.4, 1.6, 1.8, 2.0, 2.2)
        ]
        rec["rim"] = [
            tp._walls(ll[z], (F + [2.10, 0]) * sig * [1, -1], (F + [4.4, 0]) * sig * [1, -1])
            for z in (1.4, 1.6, 1.8, 2.0)
        ]
    if n.endswith("carrier"):
        rec["wall"] = [
            tp._walls(ll[z], sig * [11.95, AY + 3], sig * [13.10, AY + 3]) for z in np.arange(1, 12) / 5
        ]
        rec["well"] = [
            (z, np.linalg.norm(i - j), k, i.tolist(), j.tolist())
            for z, row in ll.items()
            if z <= 4.2
            for i, j, w, k in row
            if 8.5 < abs(i[0]) < 12.3
            and -12.25 < i[1] < 9.55
            and k in ("Overhang wall", "Bridge")
            and np.linalg.norm(i - j) >= 1
        ]
    rec.update(
        chains=roads.chains(ll),
        direct=roads.support(ll, n),
        layers=roads.per_layer(ll, o),
        walls=tp.unsupported_walls(ll, shape=o),
    )
    rec["failed"] = bool(
        estimate.failed_roads(raw | rec["walls"], n) or warnings or s or rec["empty"] or rec["dry"]
    )
    (OUT / (n + "-print.json")).write_text(json.dumps(rec, indent=2))
    print(n, rec["grams"], rec["seconds"], rec["failed"], rec["walls"], warnings, flush=True)
    return rec


if __name__ == "__main__":
    print(stamp())
    for n in sys.argv[1:] or json.loads((OUT / "build.json").read_text()):
        inspect_project(n, build_project(n))
