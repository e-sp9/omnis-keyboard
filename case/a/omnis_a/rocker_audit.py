"""Extra #46 slice and load evidence. Run after estimate.py --rocker."""

import argparse
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from . import rear_roads, rocker_plate, rocker_rods, toolpaths
from . import rocker as r


def spring():
    # Samini No. 12-0632, stainless compression spring. Catalog values,
    # not an assumed coil count or measured fatigue limit.
    free, wire, mean, rate, solid_stroke = 20.0, 0.60, 5.40, 0.81, 12.9
    index = mean / wire
    wahl = (4 * index - 1) / (4 * index - 4) + 0.615 / index
    rows = []
    for press in (-1.0, 0, r.KEY, r.KEY + 1.30):
        compressed = free - (r.SPRING_WALL - r.SPRING_SEAT - press)
        load = rate * compressed
        rows.append(
            {
                "travel_mm": press,
                "stroke_mm": compressed,
                "force_N": load,
                "shear_MPa": wahl * 8 * load * mean / (np.pi * wire**3),
                "to_solid_mm": solid_stroke - compressed,
            }
        )
    return {"part": "12-0632", "rate_N_mm": rate, "loads": rows}


def forces():
    from .rocker_checks import press_curve

    curve = np.asarray(press_curve(r.door(), r.lock()))
    # Friction against the entry slope during push-to-close. Never use
    # this oblique surface for the retention load.
    radius = r.AX - r.EDGE
    slope = np.max(-np.diff(curve[:, 1]) / np.diff(np.radians(curve[:, 0]))) / radius
    rows = spring()["loads"]
    nominal = rows[2]["force_N"]
    return {
        "press_N": nominal,
        "min_N": rows[0]["force_N"] * 0.9,
        "max_N": rows[-1]["force_N"] * 1.1,
        "slope": slope,
        "push_edge_N": [
            radius / (r.AX - r.SIDE) * nominal * (slope + u) / (1 - slope * u) for u in (0.1, 0.25, 0.4)
        ],
        "axial_due_to_5N": 0.0,
        "misaligned_5deg_N": 5 * (r.AX - r.SIDE) / radius * np.tan(np.radians(5)),
    }


def stack(fields):
    # Front of a fully shifted cell under 5 N for each thickness;
    # plate and supports unchanged relative to the outside plane.
    gap = min(q["margin_mm"] for f in fields for q in f["cases"].values())
    return [{"lift_mm": h, "margin_mm": gap + (h - r.D)} for h in (4.8, 5.0, 5.2, 5.4, 5.6)]


def unbacked(rows, below):
    """Continuous bridge-centre run with no contact to previous extrusion.

    Approximate the road below by samples spaced <= 0.05 mm, discounted by
    half the pitch. Require overlap even at that conservative radius.
    """
    from scipy.spatial import cKDTree

    def points(a, b):
        return np.linspace(a, b, 1 + int(np.ceil(np.linalg.norm(b - a) / 0.05)))

    clouds = []
    for a, b, w, kind in below:
        if kind.startswith("Support"):
            continue
        x = points(a, b)
        clouds.append(np.column_stack([x, np.full(len(x), w / 2 - 0.025)]))
    cloud = np.vstack(clouds)
    tree = cKDTree(cloud[:, :2])
    longest = 0.0
    for a, b, w in rows:
        xy = points(a, b)
        d, i = tree.query(xy)
        gap = (d > cloud[i, 2] + w / 2).astype(int)
        edges = np.flatnonzero(np.diff(np.r_[0, gap, 0]))
        if len(edges):
            longest = max(longest, max(edges[1::2] - edges[::2]) * 0.05)
    return round(float(longest), 3)


def paths(name, archive):
    with ZipFile(archive) as zipfile:
        layers, _ = toolpaths._segments(zipfile, {round(i * 0.2, 1) for i in range(1, 71)})
    sign = -1 if name.startswith("turn_right_") else 1
    out = {
        "first_segments": len(layers[0.2]),
        "first_mm": sum(np.linalg.norm(a - b) for a, b, _, _ in layers[0.2]),
    }

    def count(x0, x1, y, i):
        return toolpaths._walls(layers[round(i * 0.2, 1)], (x0 * sign, y), (x1 * sign, y), 0.08)

    def coverage(z, x, y, width):
        xy = np.array([sign * x, y])
        ink = rear_roads.ink(layers[z], xy, (*tuple(xy - 3), *tuple(xy + 3)))
        return round((ink ^ r.g.rect(0, 0, width, 1)).area() / width, 4)

    if name.endswith(("_foot", "_fit")):
        out["solid_transition"] = coverage(1.0, 34.0, -31.85, 1.0)
        out["shoulder"] = [count(14, 19, -30, i) for i in range(20, 25)]
        out["weight_wall"] = [count(34.2, 35.6, 10.5, i) for i in range(39, 54)]
        out["bearing"] = [count(33.0, 34.84, -31.85, i) for i in range(7, 14)]
        if name.endswith("_foot"):
            out["low_datum"] = [count(14.75, 16.65, -24.0, i) for i in range(56, 68)]
            out["outer_stop"] = [count(34.15, 35.57, 22.95, i) for i in range(56, 68)]
        out["tie_web"] = [
            toolpaths._walls(layers[round(i * 0.2, 1)], (14.10 * sign, -25.0), (14.10 * sign, -23.0), 0.08)
            for i in range(47, 54)
        ]
    if name.endswith("_lid"):
        out["journal"] = [count(36.13, 37.60, -25, i) for i in range(8, 14)]
        out["curtain"] = [count(12.35, 14.1, -13, i) for i in range(9, 26)]
        out["entry_ramp"] = [count(6, 9, -11.1, i) for i in range(23, 36)]
        out["edge_return"] = [count(0.4, 2.1, 13.5, i) for i in range(8, 17)]
        out["window"] = [count(6.45, 9.05, -14.50, i) for i in range(8, 32)]
        out["near_rib"] = [count(16.0, 19.0, 0.0, i) for i in range(12, 18)]
        out["far_rib"] = [count(31.0, 33.8, 0.0, i) for i in range(12, 18)]
        out["crown_coverage"] = [coverage(z, r.AX, -25.0, 0.55) for z in (3.0, 3.2, 3.4)]
        out["panel_layers"] = []
        for i in range(1, 8):
            ink = rear_roads.ink(
                layers[round(i * 0.2, 1)],
                np.array([25.0 * sign, 0.0]),
                (18, -2, 32, 2) if sign > 0 else (-32, -2, -18, 2),
            )
            out["panel_layers"].append(
                [round((ink ^ r.g.rect(x * sign, 0, 1, 1)).area(), 3) for x in (0, 3, 5)]
            )
    if name.endswith("_lock"):
        out["cheek"] = [
            toolpaths._walls(layers[round(i * 0.2, 1)], (3.60 * sign, -7.9), (3.60 * sign, -6.0), 0.08)
            for i in range(1, 39)
        ]
        out["post"] = [count(8.98, 10.43, 8.0, i) for i in range(13, 32)]
        out["face"] = [count(0.38, 3.46, 1.0, i) for i in range(1, 39)]
        out["pin_lip"] = [count(6.66, 8.0, -18.0, i) for i in range(19, 25)]
    if name.endswith("_guide"):
        out["wall"] = [count(14.38, 15.66, 6.0, i) for i in range(6, 47)]
        out["ear_stop"] = [count(0.20, 2.23, -15.4, i) for i in range(5, 34)]
        out["tunnel_coverage"] = [coverage(z, 9.0, -r.CY, 1.0) for z in (8.2, 8.4, 8.6, 8.8)]
    out["bridge"] = {}
    for z, lines in layers.items():
        if z < 0.4:
            continue
        rows = [
            (a, b, w)
            for a, b, w, k in lines
            if k in ("Bridge", "Overhang wall", "Internal Bridge")
            and min(a[0] * sign, b[0] * sign) < 41
            and -34 < a[1] < 31
            and -34 < b[1] < 31
        ]
        if rows:
            out["bridge"][z] = {
                "count": len(rows),
                "longest_mm": round(max(np.linalg.norm(a - b) for a, b, _ in rows), 3),
                "unbacked_mm": unbacked(rows, layers[round(z - 0.2, 1)]),
            }
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", type=Path)
    ap.add_argument("archives", type=Path)
    ap.add_argument("report", type=Path)
    args = ap.parse_args()
    files = r.load(args.folder)
    sliced = json.loads((args.folder.parent / "slice.json").read_text())
    if sliced["fingerprint"] != r.identify(args.folder, files):
        raise ValueError("Rocker slice and geometry differ")
    rows = {k: paths(k, args.archives / (k + ".3mf")) for k in files}
    fields = [rocker_plate.analyse(h) for h in (1.0, 0.75, 0.5)]
    obj = {
        "fingerprint": r.identify(args.folder, files),
        "roads": rows,
        "plate": fields,
        "rods": rocker_rods.inspect(r.foot(r.DEFAULT, "left"), r.door()),
        "unbonded_pin": rocker_plate.analyse(0.5, free_pin=True),
        "without_ribs": rocker_plate.analyse(0.75, stiff=False),
        "spring": spring(),
        "loads_N": forces(),
        "increments": stack(fields),
    }
    args.report.write_text(json.dumps(obj, indent=2) + "\n")
    for k, row in rows.items():
        if (
            not row["first_segments"]
            or row.get("solid_transition", 1) < 0.95
            or any(
                min(value) < (0.95 if name.endswith("coverage") else 2)
                for name, value in row.items()
                if isinstance(value, list) and name != "panel_layers"
            )
            or any(min(samples) < 0.95 for samples in row.get("panel_layers", []))
        ):
            raise SystemExit(f"Wall count or contact: {k}")


if __name__ == "__main__":
    main()
