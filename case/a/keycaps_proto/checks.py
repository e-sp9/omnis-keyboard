"""Geometry checks for the keycap prototypes, run on the written STLs (results/checks.json).

    python checks.py               # everything
    python checks.py shape fit     # some of: shape, fit, light

shape  every STL is closed, consistently wound, one body, volume > 0, and rebuilds byte-identical
fit    full-stroke interference on all 18 + 18 key positions of the real plates (case/a/stl), for each family
       and for the current cap: plate (switch openings, wells, top), Kailh Choc V2 housing at nominal height
       and +0.10 mm, neighbouring caps for every pair of press depths; clearances and heights
light  status light of the 1.25u keys (light.py)
"""

from __future__ import annotations

import hashlib
import json
import math
import sys
import tempfile
from itertools import product
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

import caps
import catalog
import common
from common import P
from omnis_a import assembly, geom, parts

PRESSES = (0.0, 1.0, 2.0, 3.2, 3.4)          # the requested stroke steps
TOL_END = P.travel_max + P.sw_stem_tol          # 3.60: cap_checks "公差の端" (travel +0.25, stem -0.15)
HEIGHT_TOL = P.sw_height_tol                    # housing +0.10
TOUCH = 1e-6                                    # mm^3
NEAR = 26.0                                     # neighbour pairs: centres closer than this
OUT = common.RESULT_DIR / "checks.json"


def load(path: Path) -> Manifold:
    tm = trimesh.load(path)
    return Manifold(Mesh(vert_properties=np.asarray(tm.vertices, dtype=np.float32),
                         tri_verts=np.asarray(tm.faces, dtype=np.uint32)))


def use_frame(code: str, manifest: dict) -> Manifold:
    """Read a printed STL back into the use frame (inverse of the stored print transform)."""
    rec = manifest["caps"][code]
    m = load(common.STL_DIR / rec["file"])
    inv = np.linalg.inv(np.asarray(rec["matrix"]))
    return m.transform(inv[:3, :])


def current_cap(name: str) -> Manifold:
    """The current cap from case/a/stl, back in the use frame (cap_checks.printed_cap)."""
    return load(common.CASE_STL / f"{name}.stl").translate((0.0, 0.0, -P.cap_top)).rotate((180.0, 0.0, 0.0))


# ---- shape ---------------------------------------------------------------------------------------------

def shape(manifest: dict) -> dict:
    out = {}
    for code, rec in manifest["caps"].items():
        path = common.STL_DIR / rec["file"]
        tm = trimesh.load(path)
        m = load(path)
        out[code] = dict(watertight=bool(tm.is_watertight), winding=bool(tm.is_winding_consistent),
                         volume=float(tm.volume), bodies=len(m.decompose()), file=rec["file"],
                         sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    with tempfile.TemporaryDirectory(dir=common.scratch()) as tmp:
        again = catalog.build_all(Path(tmp))
    same = {code: again["caps"][code]["sha256"] == rec["sha256"] for code, rec in manifest["caps"].items()}
    plate_same = again["plate_stl"]["sha256"] == manifest["plate_stl"]["sha256"]
    ok = all(r["watertight"] and r["winding"] and r["volume"] > 0 and r["bodies"] == 1 for r in out.values())
    return dict(per_cap=out, all_closed=ok, rebuild_identical=all(same.values()) and plate_same,
                rebuild=same, plate_rebuild_identical=plate_same)


# ---- fit -------------------------------------------------------------------------------------------------

def plate_local(side: str) -> Manifold:
    m = load(common.CASE_STL / f"{side}_plate.stl")
    if side == "right":
        m = m.mirror((1.0, 0.0, 0.0))
    return m.translate((0.0, 0.0, -P.seat_t))


def housing(tall: float = 0.0) -> Manifold:
    upper, lower = parts.switch(P, tall)
    return upper + lower - parts.stem(P).translate((0.0, 0.0, -3.0))


def family_caps(fam: str, manifest: dict, alternate: bool = False) -> dict:
    """Shapes per key role.  alternate=True swaps the home row for the upright bump caps (rim 4.6)."""
    if fam == "now":
        one, wide = current_cap("keycap_1u"), current_cap("keycap_enter")
        return {"R1": one, "R2": one, "R3": one, "H": one, "T": wide, "T1": one}
    codes = {"A": dict(R1="A1", R2="A5", R3="A3", H="A2", T="A7"),
             "B": dict(R1="b1", R2="b5", R3="b3", H="b2", T="b7"),
             "C": dict(R1="C1", R2="C5", R3="C3", H="C2", T="C7")}[fam]
    if alternate and fam in ("A", "C"):
        codes = dict(codes, R2=codes["R2"][0] + "9", H=codes["R2"][0] + "8")
    out = {role: use_frame(code, manifest) for role, code in codes.items()}
    out["T1"] = out["R2"]
    return out


def role(key) -> str:
    if key.kind == "thumb":
        return "T" if key.cap_w > P.cap + 1e-9 else "T1"
    row = int(key.name[-1])
    if key.name == "c3r1":
        return "H"
    return {2: "R1", 1: "R2", 0: "R3"}[row]


def fit(manifest: dict) -> dict:
    up_nom, up_tall = housing(0.0), housing(HEIGHT_TOL)
    sets = [("now", False), ("A", False), ("A", True), ("B", False), ("C", False), ("C", True)]
    report = {}
    for fam, alt in sets:
        shapes = family_caps(fam, manifest, alt)
        tag = fam + ("_upright_home" if alt else "")
        worst = dict(plate=0.0, housing=0.0, housing_tall=0.0, pairs=0.0, other_housing=0.0)
        rows = []
        pair_rows = []
        for side in assembly.SIDES:
            lay = assembly.layout(P, side)
            plate = plate_local(side)
            keys = [k for k in lay.keys if k.kind != "voice"]
            placed = {}
            for k in keys:
                cap = shapes[role(k)]
                placed[k.name] = (k, cap)
                crop = plate ^ geom.box(k.u - 14, k.u + 14, k.v - 14, k.v + 14, -6, 20)
                hn = parts.place_on_key(P, k, up_nom)
                ht = parts.place_on_key(P, k, up_tall)
                rec = dict(side=side, key=k.name, role=role(k))
                for press in PRESSES + (TOL_END,):
                    c = parts.place_on_key(P, k, cap, press)
                    vp = (c ^ crop).volume()
                    vh = (c ^ hn).volume()
                    vt = (c ^ ht).volume()
                    worst["plate"] = max(worst["plate"], vp)
                    worst["housing"] = max(worst["housing"], vh)
                    worst["housing_tall"] = max(worst["housing_tall"], vt)
                    rec[f"overlap_{press:.1f}"] = max(vp, vh, vt)
                c32 = parts.place_on_key(P, k, cap, P.sw_travel)
                cend = parts.place_on_key(P, k, cap, TOL_END)
                rec["ceiling_3.2"] = ceiling_gap(cap, P.sw_travel, 0.0)
                rec["ceiling_3.4"] = ceiling_gap(cap, 3.4, 0.0)
                rec["ceiling_end_tall"] = ceiling_gap(cap, TOL_END, HEIGHT_TOL)
                rec["clear_3.2_nominal"] = c32.min_gap(hn, 3.0)
                rec["clear_3.2_tall"] = c32.min_gap(ht, 3.0)
                rec["clear_end_tall"] = cend.min_gap(ht, 3.0)
                rec["plate_gap_end"] = cend.min_gap(crop, 3.0)
                rec["plate_gap_rest"] = parts.place_on_key(P, k, cap, 0.0).min_gap(crop, 3.0)
                rows.append(rec)
            names = list(placed)
            for i, a in enumerate(names):
                for b in names[i + 1:]:
                    ka, ca = placed[a]
                    kb, cb = placed[b]
                    if math.hypot(ka.u - kb.u, ka.v - kb.v) > NEAR:
                        continue
                    worst_pair, gaps = 0.0, {}
                    for pa, pb in product(PRESSES, PRESSES):
                        ma = parts.place_on_key(P, ka, ca, pa)
                        mb = parts.place_on_key(P, kb, cb, pb)
                        worst_pair = max(worst_pair, (ma ^ mb).volume())
                        if (pa, pb) in ((0.0, 0.0), (3.4, 0.0), (0.0, 3.4), (3.4, 3.4)):
                            gaps[f"{pa:.1f}/{pb:.1f}"] = ma.min_gap(mb, 3.0)
                    # caps against the neighbour's switch housing at the tolerance end
                    oh = max((parts.place_on_key(P, ka, ca, TOL_END) ^ parts.place_on_key(P, kb, up_tall)).volume(),
                             (parts.place_on_key(P, kb, cb, TOL_END) ^ parts.place_on_key(P, ka, up_tall)).volume())
                    worst["pairs"] = max(worst["pairs"], worst_pair)
                    worst["other_housing"] = max(worst["other_housing"], oh)
                    pair_rows.append(dict(side=side, a=a, b=b, overlap=worst_pair, gaps=gaps))
        report[tag] = dict(worst=worst, keys=rows, pairs=pair_rows,
                           min_pair_gap=min(min(r["gaps"].values()) for r in pair_rows),
                           min_clear_32=min(r["clear_3.2_nominal"] for r in rows),
                           ceiling_32=min(r["ceiling_3.2"] for r in rows),
                           ceiling_34=min(r["ceiling_3.4"] for r in rows),
                           ceiling_end_tall=min(r["ceiling_end_tall"] for r in rows),
                           min_clear_32_tall=min(r["clear_3.2_tall"] for r in rows),
                           min_clear_end_tall=min(r["clear_end_tall"] for r in rows),
                           min_plate_gap_end=min(r["plate_gap_end"] for r in rows),
                           pair_count=len(pair_rows), key_count=len(rows),
                           passed=all(v <= TOUCH for v in worst.values()))
        print(tag, report[tag]["worst"], "pairs", len(pair_rows), "clear3.2", round(report[tag]["min_clear_32"], 3),
              flush=True)
    return report


def ceiling_gap(cap: Manifold, press: float, tall: float) -> float:
    """Vertical gap between the ceiling underside and the flat housing top (12.4 mm square, stem bore excluded)
    with the cap pressed by ``press`` and the housing ``tall`` mm higher than nominal (key frame)."""
    crown = geom.rect(0.0, 0.0, P.sw_crown, P.sw_crown)
    bore = geom.grow(geom.rect(0.0, 0.0, 0.01, 0.01), 3.25 + 0.005, round_=True)
    probe = geom.prism(crown - bore, P.sw_top + tall - 2.0, 40.0)
    part = cap.translate((0.0, 0.0, -press)) ^ probe
    if part.is_empty():
        return math.inf
    return part.bounding_box()[2] - (P.sw_top + tall)


# ---- heights -------------------------------------------------------------------------------------------

def heights(manifest: dict) -> dict:
    """Top height above the switch plate and above the case top (bezel, w = 4.5), per family and row."""
    out = {}
    bezel = P.top
    now_one = current_cap("keycap_1u")
    now_wide = current_cap("keycap_enter")
    rows = {"now": {"R1": now_one, "R2": now_one, "R3": now_one, "T": now_wide}}
    for fam, codes in (("A", dict(R1="A1", R2="A5", R3="A3", T="A7", H="A2", Hb="A8", Hd="A9")),
                       ("B", dict(R1="b1", R2="b5", R3="b3", T="b7", H="b2")),
                       ("C", dict(R1="C1", R2="C5", R3="C3", T="C7", H="C2", Hb="C8", Hd="C9"))):
        rows[fam] = {r: use_frame(c, manifest) for r, c in codes.items()}
    for fam, shapes in rows.items():
        out[fam] = {}
        for r, m in shapes.items():
            top = m.bounding_box()[5]
            centre = top_at(m, 0.0, 0.0)
            spec = None
            out[fam][r] = dict(top_max=top, top_centre=centre, above_bezel_max=top - bezel,
                               above_bezel_centre=centre - bezel,
                               cut_vs_now_max=P.cap_top - top, cut_vs_now_centre=P.cap_top - centre,
                               rim=m.bounding_box()[2] if fam == "now" else rim_of(m),
                               rim_above_bezel=(rim_of(m) - bezel))
    return out


def rim_of(m: Manifold) -> float:
    """Lowest point of the skirt (outside the post)."""
    ring = m - Manifold.cylinder(40.0, 3.0, 3.0, 64).translate((0.0, 0.0, -10.0))
    return ring.bounding_box()[2]


def top_at(m: Manifold, u: float, v: float) -> float:
    probe = m ^ geom.box(u - 0.05, u + 0.05, v - 0.05, v + 0.05, -5, 30)
    return probe.bounding_box()[5]


def roof(manifest: dict) -> dict:
    """Thinnest roof over the cavity: vertical distance from the ceiling to the top, sampled on a grid."""
    out = {}
    for code, rec in manifest["caps"].items():
        m = use_frame(code, manifest)
        spec = rec["spec"]
        w = spec["width"] / 2 - caps.WALL - caps.INNER_CHAMFER - 0.2
        d = caps.CAP_D / 2 - caps.WALL - caps.INNER_CHAMFER - 0.2
        thin = math.inf
        where = None
        for u in np.linspace(-w, w, 23):
            for v in np.linspace(-d, d, 23):
                if math.hypot(u, v) < caps.POST_D / 2 + 0.3:
                    continue
                col = m ^ geom.box(u - 0.02, u + 0.02, v - 0.02, v + 0.02, 5.0, 30.0)
                if col.is_empty():
                    continue
                pieces = col.decompose()
                top_piece = max(pieces, key=lambda q: q.bounding_box()[5])
                bb = top_piece.bounding_box()
                t = bb[5] - bb[2]
                if t < thin:
                    thin, where = t, (float(u), float(v))
        out[code] = dict(min_roof=thin, at=where)
    return out


def main(which: list[str]) -> None:
    manifest = json.loads((common.STL_DIR / "manifest.json").read_text())
    res = json.loads(OUT.read_text()) if OUT.exists() else {}
    if not which or "shape" in which:
        res["shape"] = shape(manifest)
        print("shape", res["shape"]["all_closed"], res["shape"]["rebuild_identical"], flush=True)
    if not which or "fit" in which:
        res["fit"] = fit(manifest)
    if not which or "heights" in which:
        res["heights"] = heights(manifest)
        res["roof"] = roof(manifest)
    if not which or "light" in which:
        import light
        res["light"] = light.run(manifest)
        res["exposure"] = light.exposure(manifest)
    common.RESULT_DIR.mkdir(exist_ok=True)
    OUT.write_text(json.dumps(res, indent=1, default=float, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main(sys.argv[1:])
