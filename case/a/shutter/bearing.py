"""Compression-only foundation under the projected annulus, N and mm."""

import zipfile

import numpy as np
import shapely as sh
from omnis_a import rear_roads
from omnis_a import toolpaths as tp
from omnis_a.params import DEFAULT as P
from scipy.spatial import ConvexHull

from make import OUT
from motion import shp
from mount import read
from projects import paths


def react(p, step, off, cone=0.0, F=10.0):
    q = p - off
    r = (q * q).sum(1) ** 0.5
    ok = (r <= 1.74) & (r >= 1.30)
    q = q[ok]
    r = r[ok]
    d = {"area": len(q) * step**2, "active": 0, "hull": 0}
    if len(q) < 3:
        return d
    hull = ConvexHull(q)
    d["hull"] = -max(hull.equations[:, 2])
    if d["hull"] <= 0:
        return d
    A = np.column_stack([np.ones(len(q)), q])
    K = step**2 * 2160 / 1.2
    h = cone * (1.74 - r)
    v = np.ones(len(q), bool)
    for i in range(45):
        b = A[v]
        try:
            z = np.linalg.solve(b.T @ b, [F / K, 0, 0] + b.T @ h[v])
        except np.linalg.LinAlgError:
            return d
        f = K * (A @ z - h)
        if np.array_equal(v, f > 0):
            break
        v = f > 0
    f = np.maximum(f, 0)
    assert np.linalg.norm(A.T @ f - [F, 0, 0]) < 1e-6
    phi = np.arctan2(q[v, 1], q[v, 0])
    phi.sort()
    d.update(
        active=v.sum() * step**2,
        peak=max(f) / step**2,
        indent=max(f) / K,
        tilt=np.rad2deg(np.arctan(np.linalg.norm(z[1:]))),
        gap=np.rad2deg(max(np.diff(np.r_[phi, phi[0] + np.pi * 2]))),
        avg=F / (v.sum() * step**2),
    )
    return d


def pressure(ink, step=0.01):
    v = np.arange(-1.92 + step / 2, 1.92, step)
    u, w = np.meshgrid(v, v)
    ok = sh.contains_xy(shp(ink.offset(-0.10)), u, w)
    pts = np.c_[u[ok], w[ok]]
    rows = []
    for off in [0.0, 0.05, 0.10, 0.15]:
        for a in np.arange(0, 360, 5 if off else 360):
            e = off * np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])
            d = react(pts, step, e)
            rows.append(
                [
                    off,
                    a,
                    d["area"],
                    d["active"],
                    d["hull"],
                    d.get("peak", np.inf),
                    d.get("tilt", np.inf),
                ]
            )
    return np.array(rows)


def check(n):
    with zipfile.ZipFile(OUT / "slice" / n / "check.3mf") as f:
        ll, _, _ = paths(f, n)
    side = n.split("_")[0]
    for j, xy0 in enumerate(P.base_screws if n != "post" else [(0, 0)]):
        pt = np.array(xy0) * [-1 if side == "right" else 1, 1]
        local = {
            z: [
                (a - pt, b - pt, w, k)
                for a, b, w, k in row
                if min(np.linalg.norm(a - pt), np.linalg.norm(b - pt)) < 4.1
            ]
            for z, row in ll.items()
        }
        radii = []
        areas = []
        rim = []
        capped = []
        for z, row in local.items():
            if not row:
                continue
            radius = tp._free_radius(row, [(0, 0)])

            if z >= 8.8:
                areas.append(
                    [z, min([w for a, b, w, k in row if "wall" in k.lower()], default=0), radius]
                )
            if z > 3:
                tip = min((w for _, _, w, k in row if "wall" in k.lower()), default=0) / 2
                counts = [
                    tp._walls(row, np.zeros(2), 3.7 * np.array([np.cos(t), np.sin(t)]), end_radius=tip)
                    for t in np.arange(0, 2 * np.pi, np.pi / 24)
                ]
                capped.append([z, tip, min(counts), sum(v < 2 for v in counts)])
                rim.append(
                    [
                        z,
                        min(
                            tp._walls(row, np.zeros(2), 3.7 * np.array([np.cos(t), np.sin(t)]))
                            for t in np.arange(0, 2 * np.pi, np.pi / 24)
                        ),
                    ]
                )
            radii.append([z, radius, radius - (2 if z < 9 else 1.30 if z < 9.6 else 1.0)])
        print(
            n,
            j + 1,
            "bore",
            np.round(areas, 4),
            "min radial clearance",
            min(radii, key=lambda r: r[2]),
            "walls",
            min(rim, key=lambda r: r[1]),
        )
        print(
            n,
            j + 1,
            "including ends min,deficient",
            min(k[2] for k in capped),
            sum(k[3] for k in capped),
        )
        np.savetxt(OUT / f"{n}-{j}-caps.csv", capped, delimiter=",")
        np.savetxt(OUT / f"{n}-{j}-radii.csv", radii, delimiter=",")
        for kind, area in [
            ("ink", rear_roads.ink(local[9], np.zeros(2), (-5, -5, 5, 5))),
            ("cad", read(n).slice(8.9).translate(-pt)),
        ]:
            rows = pressure(area)
            print(
                n,
                j + 1,
                kind,
                "centre",
                rows[0, 3],
                "min active/hull",
                rows.min(0)[3:5],
                "max peak/tilt",
                rows.max(0)[5:],
                flush=True,
            )
            np.savetxt(
                OUT / f"{n}-{j}-{kind}.csv",
                rows,
                delimiter=",",
                header="eccentricity,angle,area,active,hull,peak,tilt",
            )


if __name__ == "__main__":
    print("R1.69 + .10, dw3.48", np.pi * max(0, 1.74**2 - 1.79**2))
    for n in ["left_frame", "right_frame", "post"]:
        check(n)
