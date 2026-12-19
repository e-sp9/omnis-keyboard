"""The comparison set: which caps go on the A1 mini plate, how each one is printed, and the derived choices.

Choices that experiments.py and finger.py settled (re-run them to reproduce):
    ROW1_TILT     +5.5 deg   finger.py: tilt that gives row 1 the home-row press obliquity (minimax over 8 hands)
    ROW3_TILT     -5.5 deg   finger.py: smallest obliquity mismatch with row 3 no taller than row 1
    HOMING_V      -1.0 mm    finger.py: middle of the contact drift during a 3.2 mm press
    DISH          see DISH   experiments.py (family B sweep)
    LAYERS        see LAYERS experiments.py (family A orientation sweep, socket audit)
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass, replace

import numpy as np
import trimesh

import caps
import common
from caps import Spec

ROW1_TILT = 5.5
ROW3_TILT = -5.5
HOMING_V = -1.0
DISH = dict(dish="cyl", dish_depth=0.5)
# layer heights per print orientation.  A layer_heights_profile is used for the dish (0.20 below, 0.08 in the
# top ADAPTIVE_TOP mm).  Values are re-checked by experiments.py.
LAYERS = {"down": 0.12, "up": 0.12, "dish": "adaptive"}
ADAPTIVE_TOP = 1.4
ADAPTIVE_FINE = 0.08


@dataclass(frozen=True)
class Item:
    code: str           # engraved ID and plate label
    spec: Spec
    position: str       # where it goes on the keyboard
    x: float            # bed centre of the STL bounding box
    y: float

    @property
    def name(self) -> str:
        return f"{self.code}_{self.spec.family}_{self.spec.row}_{self.spec.orient}" + \
               (f"_{self.spec.homing}" if self.spec.homing else "") + ".stl"


def specs() -> dict[str, tuple[Spec, str]]:
    a = lambda row, **kw: caps.family("A", row, homing_v=HOMING_V, **kw)
    b = lambda row, **kw: caps.family("B", row, homing_v=HOMING_V, **{**DISH, **kw})
    c = lambda row, **kw: caps.family("C", row, homing_v=HOMING_V, **kw)
    c1 = dict(tilt=ROW1_TILT)
    c3 = dict(tilt=ROW3_TILT)
    ct = dict(relief=(("front", caps.RELIEF_C),))
    return {
        "A1": (a("R1"), "人差し指 上段"), "A2": (a("R2", homing="dimple"), "人差し指 中段（F/J、くぼみ）"),
        "A3": (a("R3"), "人差し指 下段"), "A4": (a("R1"), "中指 上段"), "A5": (a("R2"), "中指 中段"),
        "A6": (a("R3"), "中指 下段"), "A7": (a("T"), "親指 1.25u（Space／Enter）"),
        "A8": (a("R2", orient="up", homing="bar"), "人差し指 中段の差し替え（横バー、正立）"),
        "A9": (a("R2", orient="up", homing="dot"), "人差し指 中段の差し替え（丸ドット、正立）"),
        "b1": (b("R1"), "人差し指 上段"), "b2": (b("R2", homing="bar"), "人差し指 中段（F/J、横バー）"),
        "b3": (b("R3"), "人差し指 下段"), "b4": (b("R1"), "中指 上段"),
        "b5": (b("R2", homing="dot"), "中指 中段（丸ドットの比較）"), "b6": (b("R3"), "中指 下段"),
        "b7": (b("T"), "親指 1.25u（Space／Enter）"),
        "C1": (c("R1", **c1), "人差し指 上段（+5.5°）"), "C2": (c("R2", homing="dimple"), "人差し指 中段（F/J、くぼみ）"),
        "C3": (c("R3", **c3), "人差し指 下段（−5.5°）"), "C4": (c("R1", **c1), "中指 上段（+5.5°）"),
        "C5": (c("R2"), "中指 中段"), "C6": (c("R3", **c3), "中指 下段（−5.5°）"),
        "C7": (c("T", **ct), "親指 1.25u（Space／Enter）"),
        "C8": (c("R2", orient="up", homing="bar"), "人差し指 中段の差し替え（横バー、正立）"),
        "C9": (c("R2", orient="up", homing="dot"), "人差し指 中段の差し替え（丸ドット、正立）"),
    }


# Plate map: three bands (A top, B middle, C bottom), two rows each, columns 32 mm apart.
COLS = (26.0, 58.0, 90.0, 122.0, 154.0)
ROWS = {"A": (157.0, 134.0), "b": (103.0, 80.0), "C": (49.0, 26.0)}
LAYOUT = {
    "A": (("A1", "A2", "A3", "A7", "A8"), ("A4", "A5", "A6", None, "A9")),
    "b": (("b1", "b2", "b3", "b7", None), ("b4", "b5", "b6", None, None)),
    "C": (("C1", "C2", "C3", "C7", "C8"), ("C4", "C5", "C6", None, "C9")),
}


def items() -> list[Item]:
    sp = specs()
    out = []
    for fam, rows in LAYOUT.items():
        for row, y in zip(rows, ROWS[fam]):
            for code, x in zip(row, COLS):
                if code is None:
                    continue
                spec, where = sp[code]
                out.append(Item(code, replace(spec, code=code), where, x, y))
    return out


def object_settings(spec: Spec) -> dict:
    """Per-object slicer overrides."""
    if spec.dish:
        s = {"layer_height": "0.2"}
    else:
        s = {"layer_height": f"{LAYERS[spec.orient]:.2f}"}
    if spec.orient == "up":
        s["ironing_type"] = "top"
    return s


def profile(spec: Spec, height: float) -> list[float] | None:
    if not spec.dish:
        return None
    start = round(height - ADAPTIVE_TOP, 4)
    return [0.0, 0.2, start, 0.2, start, ADAPTIVE_FINE, height, ADAPTIVE_FINE]


# ---- meshes --------------------------------------------------------------------------------------------

def mesh_of(m) -> trimesh.Trimesh:
    me = m.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3].astype(np.float64), np.asarray(me.tri_verts),
                           process=False)


def write_stl(m, path) -> str:
    tm = mesh_of(m)
    path.parent.mkdir(parents=True, exist_ok=True)
    tm.export(path)
    return hashlib.sha256(path.read_bytes()).hexdigest()


def frame_points(spec: Spec, matrix: np.ndarray) -> dict:
    """Points of interest in the print frame."""
    def tx(p):
        return (matrix @ np.r_[np.asarray(p, dtype=float), 1.0])[:3]
    axis_top = tx((0.0, 0.0, caps.STEM_TOP))
    axis_tip = tx((0.0, 0.0, spec.tip))
    out = dict(axis=[float(axis_top[0]), float(axis_top[1])], axis_tip=[float(axis_tip[0]), float(axis_tip[1])],
               hole_end_z=float(axis_top[2]),
               tip_z=float(axis_tip[2]), ceiling_z=float(tx((0.0, 0.0, spec.ceil_z(0, 0)))[2]))
    if spec.homing:
        z = caps.surface_z(spec, 0.0, spec.homing_v)
        p = tx((0.0, spec.homing_v, z))
        out["homing"] = dict(kind=spec.homing, centre=[float(p[0]), float(p[1])], surface_z=float(p[2]))
    if spec.code:
        _w, h, _s, _g = caps.GLYPH
        boxes = []
        for x0, x1, y0, y1 in caps.glyph_boxes(spec.code):
            corners = []
            for gx, gy in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
                u, v = gx, caps.ID_V - (gy - h / 2)
                corners.append([float(c) for c in tx((u, v, spec.ceil_z(u, v)))[:2]])
            boxes.append(corners)
        lo = tx((0.0, caps.ID_V, spec.ceil_z(0, caps.ID_V)))[2]
        hi = tx((0.0, caps.ID_V, spec.ceil_z(0, caps.ID_V) + caps.ENGRAVE))[2]
        out["engrave"] = dict(boxes=boxes, z_lo=float(min(lo, hi)), z_hi=float(max(lo, hi)))
    return out


def spec_json(spec: Spec) -> dict:
    d = asdict(spec)
    d["engagement"] = spec.engagement
    d["top_centre"] = spec.top_centre
    d["rim"] = spec.rim
    return d


def build_all(out_dir=None) -> dict:
    out_dir = out_dir or common.STL_DIR
    manifest = {"model": common.MODEL, "caps": {}}
    plate_meshes = []
    for it in items():
        use = caps.build(it.spec)
        printed, matrix = caps.to_print(it.spec, use)
        path = out_dir / it.name
        sha = write_stl(printed, path)
        bb = printed.bounding_box()
        manifest["caps"][it.code] = dict(file=it.name, sha256=sha, position=it.position, x=it.x, y=it.y,
                                         volume=float(use.volume()), print_height=float(bb[5]),
                                         matrix=matrix.tolist(), spec=spec_json(it.spec),
                                         settings=object_settings(it.spec), points=frame_points(it.spec, matrix))
        tm = mesh_of(printed)
        tm.apply_translation((it.x, it.y, 0.0))
        plate_meshes.append(tm)
    plate = trimesh.util.concatenate(plate_meshes)
    plate_path = out_dir / "plate_A1mini_all.stl"
    plate.export(plate_path)
    manifest["plate_stl"] = dict(file=plate_path.name, sha256=hashlib.sha256(plate_path.read_bytes()).hexdigest())
    (out_dir / "manifest.json").write_text(json.dumps(manifest, indent=1, ensure_ascii=False) + "\n")
    return manifest


if __name__ == "__main__":
    import sys
    m = build_all()
    print(len(m["caps"]), "caps written to", common.STL_DIR, file=sys.stderr)
