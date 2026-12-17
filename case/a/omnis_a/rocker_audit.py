"""Extra #46 slice and load evidence. Run after estimate.py --rocker."""

import argparse
import json
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from . import rear_roads, toolpaths
from . import rocker as r


def brake(wear, modulus=3.2, friction=0.25):
    """Independent compression columns normal to a replaceable silicone strip.

    On opening, x(z) is bounded by the rotated narrow edge and the face.
    Integrate the compression energy and differentiate w.r.t. angle (rad).
    Coulomb term uses 4.2 mm effective radius. No adhesion or pin friction.
    """
    a = np.deg2rad(np.linspace(0.1, 75, 750))[:, None]
    z = np.arange(0.805, 3.8, 0.01)[None, :] - 2.4
    x = np.maximum((-3.85 + z * np.sin(a)) / np.cos(a), (-2.4 - z * np.cos(a)) / np.sin(a))
    d = np.maximum(0, -3.85 - wear - x)
    stiffness = modulus * 12 / 2.15
    energy = 0.5 * stiffness * (d**2).sum(axis=1) * 0.01
    torque = np.gradient(energy, a[:, 0])
    force = stiffness * d.sum(axis=1) * 0.01
    opening = torque + friction * force * 4.2
    theta = a[:, 0]
    end = theta[np.flatnonzero(energy)[-1]]
    first = theta <= np.deg2rad(14)

    # Follows one surface point with a vertical force, up to the finger hand-off.
    def push(lever):
        arm = lever * np.cos(theta) + 2.4 * np.sin(theta)
        return max((opening / arm)[first])

    return {
        "loss_mm": wear,
        "peak_angle_deg": np.rad2deg(theta[opening.argmax()]),
        "compression_ends_deg": np.rad2deg(end),
        "travel_300_m": 2 * 300 * 4.2 * end / 1000,
        "finger_14deg_N": push(2.50),
        "edge_14deg_N": push(3.85),
        "compression_mm": d.max(),
        "work_mJ": energy.max(),
        "elastic_Nmm": torque.max(),
        "peak_N": force.max(),
        "open_Nmm": opening.max(),
        "close_Nmm": -(torque - friction * force * 4.2).min(),
    }


def centre_load(width, force=5.0, modulus=2000.0):
    """Simply supported strip, deflection by unit load with stepped thickness."""
    x = np.arange(12.505, 34.10, 0.01)
    moment = np.minimum(x - 12.5, 34.10 - x) / 2
    t = np.select([abs(x - 25) < 2.4, abs(x - 25) < 4.05], [0.6, 0.8], 1.4)
    return {
        "width_mm": width,
        "stress_MPa": max(6 * force * moment / width / t**2),
        "travel_mm": sum(moment**2 * force * 12 / modulus / width / t**3) * 0.01,
    }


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
        layers, _ = toolpaths._segments(zipfile, {round(i * 0.2, 1) for i in range(1, 29)})
    sign = -1 if name.startswith("turn_right_") else 1
    want = range(1, 24 if name.endswith("_lid") else 29)
    out = {
        "first_segments": len(layers[0.2]),
        "first_mm": sum(np.linalg.norm(a - b) for a, b, _, _ in layers[0.2]),
    }

    def count(x0, x1, y, i):
        return toolpaths._walls(layers[round(i * 0.2, 1)], (x0 * sign, y), (x1 * sign, y), 0.08)

    if name.endswith("_foot"):
        out["seat"] = [count(33.7, 35.55, 7.2, i) for i in want]
    if name.endswith("_lid"):
        out["journal"] = [count(13.0, 15.0, 0.05, i) for i in range(8, 19)]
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
    else:
        out["stop"] = [count(14.8, 16.4, 19.83, i) for i in range(18, 29)]
        # Count all Bridge-labelled lines crossing the axis roof stations.
        out["bridge"] = {}
        for i in range(17, 29):
            z = round(i * 0.2, 1)
            rows = [
                (a, b, w)
                for a, b, w, k in layers[z]
                if k == "Bridge"
                and min(a[0] * sign, b[0] * sign) < 13.6
                and max(a[0] * sign, b[0] * sign) > 11.4
                and (max(a[1], b[1]) < -25 or min(a[1], b[1]) > 20)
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
        "brake": [brake(x) for x in [0, 0.1, 0.2, 0.3, 0.4, 0.5]],
        "load": [centre_load(w) for w in (10, 24, 48)],
    }
    args.report.write_text(json.dumps(obj, indent=2) + "\n")
    for k, row in rows.items():
        if (
            not row["first_segments"]
            or min(row.get("stop", [2]) + row.get("seat", [2]) + row.get("journal", [2])) < 2
        ):
            raise SystemExit(f"Wall count or contact: {k}")


if __name__ == "__main__":
    main()
