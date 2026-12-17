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
    span = 35.80 - r.AX
    t = r.ROCKER.skin - 0.1
    stress = 1.5 * force * span / (width * t**2)
    travel = force * span**3 / (4 * modulus * width * t**3)
    return {"width_mm": width, "stress_MPa": stress, "travel_mm": travel}


def stack():
    # Cell crown (incl. tape), +/-0.5 Z, +0.5 on the holder floor.
    # The far side falls 0.38 into its stop plus 0.20 worst relative
    # printing error. Give the hinge end 0.32 play and interpolation.
    load = centre_load(10)["travel_mm"]
    displacement = 0.32 + (0.58 - 0.32) * (r.X + 0.75 - r.AX) / (35.8 - r.AX)
    out = []
    for h in np.arange(4.0, 6.41, 0.2):
        crown = r.TOP - r.D + h - 0.8 - 7.25 - 7.32 - 0.5 - 0.5
        gap = crown - (r.ROCKER.skin + 0.1) - displacement - load
        out.append({"lift_mm": round(h, 2), "crown_mm": crown, "gap_mm": gap})
    return out


def spring():
    # Spring wire and shear modulus are assumptions, not vendor ratings.
    mean, wire, coils = 4.2, 0.60, 4
    rate = 79000 * wire**4 / (8 * mean**3 * coils)
    index = mean / wire
    wahl = (4 * index - 1) / (4 * index - 4) + 0.615 / index
    rows = []
    for press in (-0.20, 0, r.KEY, r.KEY + 0.20):
        force = rate * (9.9 - 8.30 + press)
        rows.append(
            {
                "travel_mm": press,
                "force_N": force,
                "shear_MPa": wahl * 8 * force * mean / (np.pi * wire**3),
                "solid_gap_mm": 8.3 - press - wire * (coils + 2),
            }
        )
    return {"rate_N_mm": rate, "loads": rows}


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

    if name.endswith("_foot"):
        out["seat"] = [count(34.1, 37.40, -5, i) for i in range(13, 57)]
        out["weight_wall"] = [count(34.2, 35.6, 10.5, i) for i in range(39, 58)]
    if name.endswith("_lid"):
        out["journal"] = [count(12.55, 14.45, 0.05, i) for i in range(11, 21)]
        out["panel_layers"] = []
        for i in range(1, 11):
            ink = rear_roads.ink(
                layers[round(i * 0.2, 1)],
                np.array([25.0 * sign, 0.0]),
                (18, -2, 32, 2) if sign > 0 else (-32, -2, -18, 2),
            )
            out["panel_layers"].append(
                [round((ink ^ r.g.rect(x * sign, 0, 1, 1)).area(), 3) for x in (0, 3, 5)]
            )
        out["cam"] = [count(9.8, 12.1, -22, i) for i in range(26, 32)]
    elif name.endswith("_lock"):
        out["keeper"] = [count(11.9, 14.5, 22.0, i) for i in range(11, 19)]
        out["spring_wall"] = [count(10.0, 11.8, 33.15, i) for i in range(11, 30)]
    else:
        out["guide"] = [count(14.1, 15.8, -23.42, i) for i in range(33, 56)]
        # Count all Bridge-labelled lines crossing the axis roof stations.
        out["bridge"] = {}
        for i in range(10, 30):
            z = round(i * 0.2, 1)
            rows = [
                (a, b, w)
                for a, b, w, k in layers[z]
                if k == "Bridge"
                and min(a[0] * sign, b[0] * sign) < 35.1
                and max(a[0] * sign, b[0] * sign) > 11.4
                and (max(a[1], b[1]) < -23 or min(a[1], b[1]) > 20)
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
    rows = {k: paths(k, args.archives / (k + ".3mf")) for k in files}
    obj = {
        "fingerprint": r.identify(args.folder, files),
        "roads": rows,
        "spring": spring(),
        "increments": stack(),
        "load": [centre_load(w) for w in (10, 24, 48)],
    }
    args.report.write_text(json.dumps(obj, indent=2) + "\n")
    for k, row in rows.items():
        if (
            not row["first_segments"]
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
