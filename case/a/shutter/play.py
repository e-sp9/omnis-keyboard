"""Linear rigid contact bounds against CAD pads, then exact rotations in contact.py."""

import csv
import os
from itertools import product
from pathlib import Path

import numpy as np
from scipy.optimize import linprog
from scipy.spatial.transform import Rotation

O = Path(os.environ["OMNIS_SCRATCH"])
origin = np.array([24.45, -1.35, 19.3])
sign = (-1, 1)


def vec(p, k, obj=0):
    e = np.eye(3)[k]
    v = np.r_[e, np.cross(p, e)]
    if obj == 0:
        return np.r_[v, np.zeros(6)]
    if obj == 1:
        return np.r_[np.zeros(6), v]
    return np.r_[v, -v]


def params(w=17, l=57, r=0.10, dx=0.1, dy=0.1, dz=0.1):
    a, b = [], []

    def add(v, lim):
        a.append(v)
        b.append(lim)

    for s, t in product(sign, repeat=2):
        # Inner area of each bearing patch, not nominal box corners.
        for y in [18.6, 23.4] if s < 0 else [16.9, 22.2]:
            add(-vec([s * (w / 2 - 0.15), t * y, -8.1], 2), 0)
        add(vec([s * 8, t * 24.6, 0], 2, 2), 0)
        for z in [-0.05, -4.7]:
            add(s * vec([s * w / 2, t * 22.6, z], 0, 2), dx)
        for z in [-0.05, -3.4]:
            add(t * vec([s * (6.8 if t > 0 else 5.8), t * l / 2, z], 1, 2), dy)
        # Two through-guides and two blind wing slots.
        for z in [0.05, 1.35]:
            for xx, yy in [(-8.05, -34.2), (-7.45, 32.3)]:
                add(s * vec([xx, yy, z], 0, 1), r)
            for x in (9.55, 11.10):
                add(s * vec([x, 21 * t, z], 1, 1), r)
            add(vec([11.25, 22.9 * t, z], 0, 1), r)
        for xx, yy in [(-8.05, -34.2), (-7.45, 32.3), (10.95, 22.8 * t)]:
            add(vec([xx + s * 0.25, yy, 1.4], 2, 1), dz)
    return np.array(a), np.array(b)


def poses(name, **kwargs):
    a, b = params(**kwargs)
    v = {f"d{i}": v for i, v in enumerate(np.eye(12))}
    for x, y, z in product(sign, sign, [0, -14]):
        for k in range(3):
            v[f"{x}_{y}_{z}_{k}"] = vec((8.5 * x, 28.5 * y, z), k)
    for y, z in product([-30.95, 35.65], [-11.4, 0.35]):
        for k in range(3):
            v[f"K4_{y}_{z}_{k}"] = vec((0, y, z), k)
    rows = []
    with (O / (name + ".csv")).open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["degree", "min", "max", "minVec", "maxVec"])
        for k, d in v.items():
            q = [linprog(-s * d, A_ub=a, b_ub=b, bounds=(None, None), method="highs") for s in sign]
            assert all(r.success for r in q)
            bounds = [d @ r.x for r in q]
            if k in ("d3", "d4", "d5", "d9", "d10", "d11"):
                bounds = np.rad2deg(bounds)
            writer.writerow([k, *bounds, *[r.x.tolist() for r in q]])
            rows.extend(r.x for r in q)
    return np.unique(np.round(rows, 10), axis=0)


def move(o, u):
    rot = Rotation.from_rotvec(u[3:6]).as_matrix()
    return o.transform(np.column_stack([rot, origin + u[:3] - rot @ origin]))


if __name__ == "__main__":
    print(len(poses("nominal")))
    print(len(poses("loose", dx=0.13, dy=0.13, dz=0.16, r=0.13)))
    print(len(poses("uncalibrated", dx=0.25, dy=0.25, dz=0.40, r=0.40)))
