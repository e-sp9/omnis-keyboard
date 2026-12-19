"""A1 mini comparison plate: unsliced project 3MFs and the round-trip G-code proof (results/plate.json).

    python plate.py

Writes 3mf/keycaps_A1mini_all.3mf (all 25 caps, one bed) and one project per family (A, B, C) for reprints.
Each project is re-sliced by the BambuStudio CLI exactly as saved (no --load-settings) and the G-code is read
back per object: support roads, the slicer warning, floating islands, the per-object layer heights, the cross
socket, the homing features, the engraved ID, time and filament.
"""

from __future__ import annotations

import json
import sys
import zipfile
from statistics import median

import numpy as np
from shapely import affinity
from shapely.geometry import Polygon

import caps
import catalog
import common
import experiments
import gcode
import slicer

OUT = common.RESULT_DIR / "plate.json"
PROJECTS = {"keycaps_A1mini_all": None, "keycaps_A1mini_A": "A", "keycaps_A1mini_B": "B", "keycaps_A1mini_C": "C"}


def objects(manifest: dict, family: str | None) -> list[dict]:
    out = []
    for code, rec in manifest["caps"].items():
        spec = rec["spec"]
        if family and spec["family"] != family:
            continue
        prof = catalog.profile(caps.Spec(**{k: v for k, v in spec.items() if k in caps.Spec.__dataclass_fields__}),
                               rec["print_height"]) if spec["dish"] else None
        out.append(dict(name=rec["file"], stl=common.STL_DIR / rec["file"], x=rec["x"], y=rec["y"],
                        settings=rec["settings"], profile=prof, code=code))
    return out


def spec_of(rec: dict) -> caps.Spec:
    d = {k: v for k, v in rec["spec"].items() if k in caps.Spec.__dataclass_fields__}
    d["edge"] = caps.Edge(**d["edge"])
    d["relief"] = tuple((side, caps.Edge(**e)) for side, e in d["relief"])
    return caps.Spec(**d)


def inspect(z: zipfile.ZipFile, offsets: dict, manifest: dict, objs: list[dict]) -> dict:
    layers, support, other = slicer.roads(z, offsets)
    vol = slicer.extruded_mm3(z)
    info = slicer.plate_info(z)
    total_v = sum(vol.values())
    per = {}
    for o in objs:
        rec = manifest["caps"][o["code"]]
        spec = spec_of(rec)
        pts = rec["points"]
        L = layers[o["name"]]
        zs = sorted(L)
        hs = gcode.layer_heights(L)
        fine = sorted({round(h, 3) for z_, h in hs.items() if z_ > 0.2 + 1e-6})
        r = dict(position=rec["position"], layers=len(L), z_top=zs[-1], layer_heights=fine,
                 settings=rec["settings"], floating=len(gcode.floating(L)),
                 support_roads=int(support.get(o["name"], 0)),
                 grams_share=info["grams"] * vol.get(o["name"], 0.0) / total_v if total_v else None,
                 bridges=gcode.bridges(L))
        r["socket"] = experiments.socket_of(L, pts)
        feeds = [f for z_ in zs for a, b, w, k, f in L[z_] if k == "Outer wall"
                 and z_ > min(pts["tip_z"], pts["hole_end_z"]) and z_ <= max(pts["tip_z"], pts["hole_end_z"])
                 and np.hypot(*(np.asarray(a) - np.asarray(pts["axis"]))) < 3.2]
        r["post_outer_wall_feed_median"] = median(feeds) if feeds else None
        if "homing" in pts:
            h = pts["homing"]
            if h["kind"] == "dimple":
                if spec.orient == "down":
                    rep = gcode.dimple(L, h["centre"], caps.DIMPLE["d"], zs[0], h["surface_z"] + caps.DIMPLE["depth"] + 0.25)
                else:
                    rep = gcode.dimple(L, h["centre"], caps.DIMPLE["d"], h["surface_z"] - caps.DIMPLE["depth"] - 0.25, zs[-1])
            else:
                fp = Polygon(caps._stadium(caps.BAR["length"], caps.BAR["width"], 0, 0)) if h["kind"] == "bar" \
                    else Polygon(caps._disc(caps.DOT["d"], 0, 0))
                fp = affinity.translate(fp, *h["centre"])
                rep = gcode.bump(L, h["centre"], h["surface_z"], fp)
            r["homing"] = {k: v for k, v in rep.items()}
            r["homing"]["kind"] = h["kind"]
        e = pts["engrave"]
        boxes = [Polygon(b) for b in e["boxes"]]
        band = [z_ for z_ in zs if e["z_lo"] - 1e-6 < z_ - hs[z_] / 2 < e["z_hi"] + 1e-6]
        r["engrave"] = [gcode.engraving(L, boxes, z_) for z_ in band]
        per[o["code"]] = r
    return dict(per_object=per, plate=info, other_features=dict(other))


def build_and_verify(manifest: dict) -> dict:
    res = {}
    common.MF_DIR.mkdir(exist_ok=True)
    for name, family in PROJECTS.items():
        objs = objects(manifest, family)
        target = common.MF_DIR / f"{name}.3mf"
        work = common.scratch("plate", name)
        offsets = slicer.make_project(target, objs, {}, work / "build")
        sliced, result = slicer.slice_project(target, work / "roundtrip")
        with zipfile.ZipFile(sliced) as z:
            rep = inspect(z, offsets, manifest, objs)
            header = slicer.gcode_header(z)
            cfg = z.read("Metadata/model_settings.config").decode()
        with zipfile.ZipFile(target) as z:
            names = z.namelist()
        rep["warning_message"] = result["warning_message"]
        rep["support_roads_total"] = sum(r["support_roads"] for r in rep["per_object"].values())
        rep["floating_total"] = sum(r["floating"] for r in rep["per_object"].values())
        rep["header"] = {k: header.get(k) for k in ("printer_settings_id", "print_settings_id", "filament_settings_id",
                                                     "nozzle_diameter", "curr_bed_type", "enable_support",
                                                     "layer_height", "initial_layer_print_height", "printable_area")}
        rep["kept_object_settings"] = all(f'key="layer_height" value="{o["settings"]["layer_height"]}"' in cfg
                                          for o in objs)
        rep["entries"] = names
        rep["objects"] = len(objs)
        res[name] = rep
        print(name, len(objs), "warning", repr(rep["warning_message"]), "support", rep["support_roads_total"],
              "floating", rep["floating_total"], rep["plate"], flush=True)
    return res


def main() -> None:
    manifest = json.loads((common.STL_DIR / "manifest.json").read_text())
    res = build_and_verify(manifest)
    common.RESULT_DIR.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(res, indent=1, default=float, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
