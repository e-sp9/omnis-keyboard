"""Slicing experiments that settle the print choices (BambuStudio CLI, A1 mini 0.4 mm, PLA Basic).

    python experiments.py            # all experiments, results/experiments.json
    python experiments.py A B        # only some (A orientation, B dish, C tilt, D socket width)

Every case is a one-object project built with slicer.make_project and re-sliced without --load-settings,
like the final plate.  A second slice with automatic support switched on (support audit) shows whether the
slicer would ask for support anywhere.
"""

from __future__ import annotations

import json
import math
import sys
import zipfile
from dataclasses import replace

import numpy as np
from shapely.geometry import Polygon

import caps
import catalog
import common
import gcode
import slicer

OUT = common.RESULT_DIR / "experiments.json"


def section_poly(m, z: float) -> Polygon:
    cs = m.slice(z)
    polys = [Polygon(p) for p in cs.to_polygons()]
    polys = [p for p in polys if p.is_valid and p.area > 0.1]
    outer = max(polys, key=lambda p: p.area)
    return outer


def run_case(tag: str, spec, settings: dict, prof=None, audit: bool = True, stl_override=None) -> dict:
    work = common.scratch("exp", tag)
    use = caps.build(spec) if stl_override is None else None
    if stl_override is None:
        printed, matrix = caps.to_print(spec, use)
        pts = catalog.frame_points(spec, matrix)
    else:
        printed, matrix, pts = stl_override
    stl = work / f"{tag}.stl"
    catalog.write_stl(printed, stl)
    height = float(printed.bounding_box()[5])
    obj = dict(name=f"{tag}.stl", stl=stl, x=90.0, y=90.0, settings=settings,
               profile=prof(height) if callable(prof) else prof)
    res = {"tag": tag, "settings": settings, "print_height": height}
    for mode in (("std", {}),) + ((("audit", {"enable_support": "1"}),) if audit else ()):
        name, plate = mode
        project = work / f"{tag}_{name}.3mf"
        offsets = slicer.make_project(project, [obj], plate, work / f"build_{name}")
        out, result = slicer.slice_project(project, work / f"rt_{name}")
        with zipfile.ZipFile(out) as z:
            layers, support, _other = slicer.roads(z, offsets)
            info = slicer.plate_info(z)
        L = layers[obj["name"]]
        if name == "audit":
            res["audit_support_roads"] = int(sum(support.values()))
            res["audit_warning"] = result["warning_message"]
            if res["audit_support_roads"]:
                zs = sorted({round(z_, 2) for z_, roads in L.items()})
            continue
        res.update(warning=result["warning_message"], support_roads=int(sum(support.values())),
                   seconds=info["seconds"], grams=info["grams"], layers=len(L),
                   z_first=min(L), z_last=max(L), floating=len(gcode.floating(L)),
                   features={k: round(v, 1) for k, v in gcode.features(L).items()})
        res["socket"] = socket_of(L, pts)
        res["bridges"] = gcode.bridges(L)
        if "homing" in pts:
            h = pts["homing"]
            if h["kind"] == "dimple":
                zs = sorted(L)
                if spec.orient == "down":
                    rep = gcode.dimple(L, h["centre"], caps.DIMPLE["d"], zs[0], h["surface_z"] + caps.DIMPLE["depth"] + 0.25)
                else:
                    rep = gcode.dimple(L, h["centre"], caps.DIMPLE["d"], h["surface_z"] - caps.DIMPLE["depth"] - 0.25,
                                       zs[-1])
                res["homing"] = {k: v for k, v in rep.items() if k != "rows"} | {"rows": rep["rows"]}
            else:
                if h["kind"] == "bar":
                    fp = Polygon(caps._stadium(caps.BAR["length"], caps.BAR["width"], 0, 0))
                else:
                    fp = Polygon(caps._disc(caps.DOT["d"], 0, 0))
                from shapely import affinity
                fp = affinity.translate(fp, h["centre"][0], h["centre"][1])
                rep = gcode.bump(L, h["centre"], h["surface_z"], fp)
                res["homing"] = rep
        if "engrave" in pts:
            e = pts["engrave"]
            boxes = [Polygon(b) for b in e["boxes"]]
            zs = [z_ for z_ in sorted(L) if e["z_lo"] - 1e-6 < z_ - gcode.layer_heights(L)[z_] / 2 < e["z_hi"] + 1e-6]
            res["engrave"] = [gcode.engraving(L, boxes, z_) for z_ in zs] if zs else "no layer in band"
        res["_layers"] = L
        res["_printed"] = printed
        res["_points"] = pts
    return res


def axis_line(pts):
    return ((*pts["axis"], pts["hole_end_z"]), (*pts.get("axis_tip", pts["axis"]), pts["tip_z"]))


def socket_of(L, pts) -> dict:
    lo, hi = min(pts["tip_z"], pts["hole_end_z"]), max(pts["tip_z"], pts["hole_end_z"])
    rep = gcode.socket(L, pts["axis"], lo, hi, line=axis_line(pts))
    return {k: v for k, v in rep.items() if k != "rows"}


def strip(r: dict) -> dict:
    return {k: v for k, v in r.items() if not k.startswith("_")}


# ---- A: orientation of the flat family --------------------------------------------------------------------

def exp_a() -> dict:
    out = {}
    base = caps.family("A", "R2", homing_v=catalog.HOMING_V, code="A2")
    cases = {
        "down_0.20_dimple": (replace(base, homing="dimple"), {"layer_height": "0.20"}),
        "down_0.12_dimple": (replace(base, homing="dimple"), {"layer_height": "0.12"}),
        "up_0.20_iron_bar": (replace(base, orient="up", homing="bar"), {"layer_height": "0.20", "ironing_type": "top"}),
        "up_0.12_iron_bar": (replace(base, orient="up", homing="bar"), {"layer_height": "0.12", "ironing_type": "top"}),
        "up_0.12_iron_dot": (replace(base, orient="up", homing="dot"), {"layer_height": "0.12", "ironing_type": "top"}),
        "up_0.12_iron_dimple": (replace(base, orient="up", homing="dimple"), {"layer_height": "0.12", "ironing_type": "top"}),
        "up_0.12_noiron_bar": (replace(base, orient="up", homing="bar"), {"layer_height": "0.12"}),
    }
    for tag, (spec, st) in cases.items():
        r = run_case(f"A_{tag}", spec, st)
        L, printed = r["_layers"], r["_printed"]
        zs = sorted(L)
        if spec.orient == "down":
            face = section_poly(printed, 0.05)
            first = gcode.ink(L[zs[0]], face.bounds).intersection(face)
            r["top_face_cover"] = first.area / face.area
            r["top_face_kind"] = "first layer on the textured PEI plate"
            depth = max(e.depth for e in [spec.edge])
            r["edge"] = {k: v for k, v in gcode.edge_steps(L, depth + 0.3).items()}
        else:
            face = section_poly(printed, spec.top_centre - spec.rim - 0.03)
            # the top flat (inside the 45-degree land) at the last body layer
            body_top = max(z for z in zs if z <= spec.top_centre - spec.rim + 1e-6)
            ironed = gcode.ink(L[body_top], face.bounds, features=("Ironing",)).intersection(face)
            skin = gcode.ink(L[body_top], face.bounds, features=("Top surface",)).intersection(face)
            r["top_face_cover"] = skin.area / face.area
            r["ironing_cover"] = ironed.area / face.area
            r["top_face_kind"] = f"top skin at z={body_top}"
        r["engagement"] = spec.engagement
        out[tag] = strip(r)
        print("A", tag, {k: out[tag][k] for k in ("seconds", "grams", "warning", "floating", "audit_support_roads")},
              flush=True)
    return out


# ---- B: dish sweep -----------------------------------------------------------------------------------------

def exp_b() -> dict:
    out = {}
    for dish in ("cyl", "sph"):
        for depth in (0.3, 0.5, 0.7):
            for layer in ("0.08", "0.12", "0.20", "adaptive"):
                spec = caps.family("B", "R2", dish=dish, dish_depth=depth, code="")
                st = {"layer_height": "0.20" if layer == "adaptive" else layer, "ironing_type": "top"}
                prof = (lambda h: [0.0, 0.2, round(h - catalog.ADAPTIVE_TOP, 4), 0.2, round(h - catalog.ADAPTIVE_TOP, 4),
                                   catalog.ADAPTIVE_FINE, h, catalog.ADAPTIVE_FINE]) if layer == "adaptive" else None
                tag = f"B_{dish}_{depth}_{layer}"
                r = run_case(tag, spec, st, prof, audit=False)
                L, printed = r["_layers"], r["_printed"]
                flat_w = spec.width / 2 - spec.edge.inset_top - spec.dish_land
                flat_d = caps.CAP_D / 2 - spec.edge.inset_top - spec.dish_land
                region = Polygon([(-flat_w, -flat_d), (flat_w, -flat_d), (flat_w, flat_d), (-flat_w, flat_d)])
                t = gcode.terraces(L, region)
                hs = gcode.layer_heights(L)
                dish_layers = [row for row in t["rows"]]
                widths = [row["band_width_on_axis"] for row in dish_layers if row["band_width_on_axis"] > 0]
                steps = sorted({round(hs[row["z"]], 3) for row in dish_layers})
                r["dish"] = dict(top_layers=t["count"], step_heights=steps,
                                 max_step=max(steps) if steps else None,
                                 band_min=min(widths) if widths else None, band_max=max(widths) if widths else None,
                                 bands_on_axis=len(widths), rows=dish_layers)
                out[tag] = strip(r)
                print("B", tag, out[tag]["seconds"], out[tag]["dish"]["top_layers"], out[tag]["dish"]["max_step"],
                      out[tag]["warning"], flush=True)
    return out


# ---- C: row-1 tilt and row-3 reverse tilt, printed top-down ---------------------------------------------

def exp_c() -> dict:
    out = {}
    for tilt in (0.0, 4.0, 5.5, 8.0, 10.0, -5.5):
        spec = caps.family("C", "R1" if tilt >= 0 else "R3", tilt=tilt, code="C1")
        r = run_case(f"C_tilt_{tilt:+.1f}", spec, {"layer_height": f"{catalog.LAYERS['down']:.2f}"})
        L, pts = r["_layers"], r["_points"]
        # where the cross hole starts to open and where it is fully open (inclined floor)
        rows = gcode.socket(L, pts["axis"], 0.0, pts["tip_z"], line=axis_line(pts))["rows"]
        opened = [row["z"] for row in rows if row["closed"]]
        r["hole_open_first_z"] = min(opened) if opened else None
        r["hole_floor_design_z"] = pts["hole_end_z"]
        r["top_centre"] = spec.top_centre
        out[f"{tilt:+.1f}"] = strip(r)
        print("C", tilt, out[f"{tilt:+.1f}"]["socket"], out[f"{tilt:+.1f}"]["warning"], flush=True)
    return out


# ---- D: cross socket width against the current printed cap ---------------------------------------------

def exp_d() -> dict:
    from manifold3d import Manifold, Mesh
    import trimesh
    out = {}
    cur = trimesh.load(common.CASE_STL / "keycap_1u.stl")
    m = Manifold(Mesh(vert_properties=np.asarray(cur.vertices, dtype=np.float32),
                      tri_verts=np.asarray(cur.faces, dtype=np.uint32)))
    x0, y0, z0, x1, y1, z1 = m.bounding_box()
    m = m.translate((-(x0 + x1) / 2, -(y0 + y1) / 2, -z0))
    top = caps.CURRENT_TOP
    pts = dict(axis=[0.0, 0.0], axis_tip=[0.0, 0.0], tip_z=top - (caps.STEM_TOP - caps.P.stem_depth),
               hole_end_z=top - caps.STEM_TOP)
    for layer in ("0.20", "0.12"):
        r = run_case(f"D_current_{layer}", None, {"layer_height": layer}, audit=False,
                     stl_override=(m, np.eye(4), pts))
        out[f"current_keycap_1u_{layer}"] = strip(r)
    cases = {
        "A_down_0.12": (caps.family("A", "R2"), {"layer_height": "0.12"}),
        "A_down_0.20": (caps.family("A", "R2"), {"layer_height": "0.20"}),
        "A_up_0.12": (caps.family("A", "R2", orient="up"), {"layer_height": "0.12", "ironing_type": "top"}),
        "B_up_adaptive": (caps.family("B", "R2", **catalog.DISH), {"layer_height": "0.20", "ironing_type": "top"}),
        "C_R1_down_0.12": (caps.family("C", "R1", tilt=catalog.ROW1_TILT), {"layer_height": "0.12"}),
        "C_T_down_0.12": (caps.family("C", "T", relief=(("front", caps.RELIEF_C),)), {"layer_height": "0.12"}),
    }
    for tag, (spec, st) in cases.items():
        prof = (lambda h: catalog.profile(spec, h)) if spec.dish else None
        r = run_case(f"D_{tag}", spec, st, prof, audit=False)
        out[tag] = strip(r)
    for k, v in out.items():
        print("D", k, {q: round(w, 4) if isinstance(w, float) else w for q, w in v["socket"].items()}, flush=True)
    return out


def main(which: list[str]) -> None:
    done = json.loads(OUT.read_text()) if OUT.exists() else {}
    for key, fn in (("A", exp_a), ("B", exp_b), ("C", exp_c), ("D", exp_d)):
        if not which or key in which:
            done[key] = fn()
    common.RESULT_DIR.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(done, indent=1, default=float, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main(sys.argv[1:])
