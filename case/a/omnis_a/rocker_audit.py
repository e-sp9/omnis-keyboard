"""Extra #46 slice and load evidence. Run after estimate.py --rocker."""

import argparse
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from . import rear_roads, toolpaths
from . import rocker as r


def centre_load(width, force=5.0, modulus=1500.0):
    # Uniform plate strip between shaft and positive bearing. Take the hot
    # side of the contour tolerance out of thickness when estimating bending.
    span = r.AX - 14.1
    t = r.ROCKER.skin - 0.1
    stress = 1.5 * force * span / (width * t**2)
    travel = force * span**3 / (4 * modulus * width * t**3)
    return {"width_mm": width, "stress_MPa": stress, "travel_mm": travel}


def stack():
    # Cell crown (incl. tape), +/-0.5 Z, +0.5 on the holder floor.
    # Allow .25 pin play plus .20 print stack on the hinge side,
    # and .34 clearance to the guide plus .20 on the opposite seat.
    load = centre_load(10)["travel_mm"]
    displacement = 0.45 + (0.54 - 0.45) * (r.AX - r.X + 0.75) / (r.AX - 14.1)
    out = []
    for h in np.arange(4.0, 6.41, 0.2):
        crown = r.TOP - r.D + h - 0.8 - 7.25 - 7.32 - 0.5 - 0.5
        gap = crown - (r.ROCKER.skin + 0.1) - displacement - load
        out.append({"lift_mm": round(h, 2), "crown_mm": crown, "gap_mm": gap})
    return out


def spring(returning=True):
    # Cylindrical close-coiled spring, two inactive turns, G assumed.
    if returning:
        mean, wire, coils, free, installed = 4.70, 0.60, 7, 16.23, 10.78
        steps = [-0.20, 0, r.SEAT, r.KEY, r.KEY + 0.20]
    else:
        mean, wire, coils, free, installed = 3.65, 0.22, 6, 13.92, 8.52
        steps = [-5.40, -0.20, 0, 0.20]
    rate = 79000 * wire**4 / (8 * mean**3 * coils)
    index = mean / wire
    wahl = (4 * index - 1) / (4 * index - 4) + 0.615 / index
    rows = []
    for press in steps:
        force = rate * (free - installed + press)
        rows.append(
            {
                "travel_mm": press,
                "force_N": force,
                "shear_MPa": wahl * 8 * force * mean / (np.pi * wire**3),
                "solid_gap_mm": installed - press - wire * (coils + 2),
            }
        )
    return {"rate_N_mm": rate, "loads": rows}


def forces():
    ret = spring()["loads"]
    lift = spring(False)["loads"][-1]["force_N"]
    arm = r.AX - r.EDGE
    torque = (r.AX - r.SIDE) * 5 + (r.AX - r.EJECT[0]) * lift
    return {
        "opening_moment_Nmm": torque,
        "reaction_N": torque / arm,
        "backdrive_N": torque * r.SLOPE / arm,
        "margin_N": ret[0]["force_N"] - torque * r.SLOPE / arm,
        "release_N": [ret[-1]["force_N"] + mu * lift for mu in (0.1, 0.25, 0.4)],
    }


def pickup(mass):
    from . import analysis, geom
    from .rocker_checks import lift_path

    lid = r.door()
    lever = r.AX - analysis.centroid(lid)[0][0]
    moment = mass * 0.00981 * float(lever)
    arm = r.AX - r.EJECT[0] - 2.15
    latch = r.lock().minkowski_sum(geom.box(-0.20, 0.20, -0.20, 0.20, -0.20, 0.20))
    rate = spring(False)["rate_N_mm"]
    rows = []
    for angle in (8, 9, 10, 11, 12, 13):
        z = lift_path(angle)
        rows.append(
            {
                "angle": angle,
                "lift_mm": z,
                "edge_mm": (r.AX - r.SIDE) * np.sin(np.radians(angle)),
                "return_intersection_mm3": abs((r.spin(lid, angle) ^ latch).volume()),
                "remaining_moment_Nmm": (5.40 - z) * rate * arm - moment,
            }
        )
    return {"gravity_Nmm": moment, "poses": rows}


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
        layers, _ = toolpaths._segments(zipfile, {round(i * 0.2, 1) for i in range(1, 59)})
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
        out["bearing"] = [count(33.0, 34.72, -31.85, i) for i in range(6, 16)]
    if name.endswith("_lid"):
        out["journal"] = [count(36.32, 37.60, -25, i) for i in range(9, 15)]
        out["curtain"] = [count(12.35, 14.1, -13, i) for i in range(9, 26)]
        out["edge_return"] = [count(0.4, 2.1, 13.5, i) for i in range(9, 21)]
        out["window"] = [count(6.79, 9.05, -12.6, i) for i in range(9, 31)]
        out["panel_layers"] = []
        for i in range(1, 9):
            ink = rear_roads.ink(
                layers[round(i * 0.2, 1)],
                np.array([25.0 * sign, 0.0]),
                (18, -2, 32, 2) if sign > 0 else (-32, -2, -18, 2),
            )
            out["panel_layers"].append(
                [round((ink ^ r.g.rect(x * sign, 0, 1, 1)).area(), 3) for x in (0, 3, 5)]
            )
    if name.endswith("_lock"):
        out["solid_transition"] = coverage(3.2, 9.6, 9.0, 0.72)
        out["ramp_root"] = [count(8.85, 10.47, 9.0, i) for i in range(17, 32)]
        out["face"] = [count(0.38, 3.66, 1.0, i) for i in range(1, 39)]
    if name.endswith("_guide"):
        out["wall"] = [count(13.72, 15.46, 2.0, i) for i in range(5, 45)]
        out["ear_stop"] = [count(0.20, 2.23, 16.2, i) for i in range(5, 32)]
    out["bridge"] = {}
    for z, lines in layers.items():
        if z < 0.4:
            continue
        rows = [
            (a, b, w)
            for a, b, w, k in lines
            if k == "Bridge" and min(a[0] * sign, b[0] * sign) < 41 and -34 < a[1] < 31 and -34 < b[1] < 31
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
    obj = {
        "fingerprint": r.identify(args.folder, files),
        "roads": rows,
        "pickup": pickup(max(sliced["parts"][name]["grams"] for name in ("turn_lid", "turn_right_lid"))),
        "spring": spring(),
        "ejection": spring(False),
        "loads_N": forces(),
        "increments": stack(),
        "load": [centre_load(w) for w in (10, 24, 48)],
    }
    args.report.write_text(json.dumps(obj, indent=2) + "\n")
    for k, row in rows.items():
        if (
            not row["first_segments"]
            or row.get("solid_transition", 1) < 0.95
            or any(
                min(value) < 2
                for name, value in row.items()
                if isinstance(value, list) and name != "panel_layers"
            )
            or any(min(samples) < 0.95 for samples in row.get("panel_layers", []))
        ):
            raise SystemExit(f"Wall count or contact: {k}")


if __name__ == "__main__":
    main()
