"""Unit-load calculation for an integral folded leaf. Includes bending and torsion."""

import itertools
import json
from math import sqrt

import numpy as np

from .model import BEAM, DELTA, PLANE, PRESS, ROOT, M, g
from .produce import OUT

RAD = 27.6
EDGE = 11.4
XC = -sqrt(RAD**2 - EDGE**2)
ARM = ROOT - EDGE


def segments(b=BEAM, length=ARM):
    far = EDGE + length
    return [
        ((-31.5, 7.6), (-31.5, far), b),
        ((-31.5, far), (-28.6, far), b + 0.2),
        ((-28.6, far), (-28.6, 10.2), b),
        ((-28.6, 10.2), (XC, 10.2), b + 0.2),
    ]


def beam(e=2680, b=BEAM, t=0.8, l=ARM, point=(XC, EDGE), end=3):
    # Virtual work on common members up to point. M=(y_load-y,x-x_load).
    values = []
    for j, (a, z, w) in enumerate(segments(b, l)):
        if j > end:
            break
        u = np.subtract(z, a)
        length = np.linalg.norm(u)
        u = u / length
        if j == end:
            length = np.clip(np.subtract(point, a) @ u, 0, length)
        v = u[::-1] * [1, -1]
        torsion = w * t**3 / 3 * (1 - 0.63 * t / w + 0.052 * (t / w) ** 5)

        def m(x, y, load, v=v, u=u):
            return np.array([load[1] - y, x - load[0]]) @ np.stack((v, u), axis=1)

        def slopes(load, a=a, length=length, u=u, m=m):
            return m(*a, load), m(*(a + length * u), load)

        ma, mb = slopes((XC, EDGE))
        va, vb = slopes(point)
        values.append(
            length
            * (2 * ma * va + 2 * mb * vb + ma * vb + mb * va)
            / 6
            * [12 / (e * w * t**3), 2.7 / (e * torsion)]
        )
    return np.array(values)


def flex(d=DELTA, short=None):
    # Piecewise planar strips with small-deflection vertical displacements.
    # Ignore second-order shortening; do not construe the fit as a certificate.
    c = beam().sum()

    def strip(a, b, y, j):
        return [
            [x, y, PLANE + beam(point=(x, y), end=j).sum() * d / c + i] for x in [a, b] for i in [0, 0.8]
        ]

    v = []
    for a, b, ys, j in [
        (-32.6, -30.4, np.linspace(7.6, 29.8, 24), 0),
        (-32.6, -27.5, [29.8, 32.2], 1),
        (-29.7, -27.5, np.linspace(11.4, 29.8, 21), 2),
        (-29.7, -23.0, [9.4, 11.4], 3),
    ]:
        for l, u in itertools.pairwise(ys):
            v.append(M.hull_points(np.array(strip(a, b, l, j) + strip(a, b, u, j))))
    part = g.union_all(v)
    if short is None:
        short = max(0, 0.4 + d - DELTA)

    def stub(x):
        u = (37 - x) / 20
        bend = short * (u * u * (3 - u) / 2 if u <= 1 else 1 + 1.5 * (u - 1))
        return [[x, y, PLANE + bend + i] for y in [-1.8, 1.8] for i in [0, 0.8]]

    xs = np.r_[14.8, np.linspace(17, 37, 21)]
    third = g.union_all(M.hull_points(np.array(stub(a) + stub(b))) for a, b in itertools.pairwise(xs))
    return part + part.mirror((0, 1, 0)) + third


def straight(t, d):
    # Earlier straight leaf of width 4.8, offset tip and 23.6 free length.
    e, b, l = 2680, 4.8, 23.6
    x = XC + 30
    j = b * t**3 / 3 * (1 - 0.63 * t / b + 0.052 * (t / b) ** 5)
    c = 4 * l**3 / (e * b * t**3) + x * x * l * 2.7 / (e * j) + 4 * (x - b / 2) ** 3 / (e * 2.4 * t**3)
    return {"t": t, "d": d, "force": d / c, "root": 6 * d * l / (c * b * t * t)}


def figures():
    records = []
    for e, t, b, l, pre in [
        (2680, 0.8, BEAM, ARM, DELTA),
        (2550, 0.6, 1.9, 19.3, 4.15),
        (2810, 1.0, 2.5, 19.9, 4.65),
    ]:
        c = beam(e, b, t, l)
        k = 1 / c.sum()
        for d in [pre, pre + PRESS]:
            f = d * k
            records.append(
                {
                    "e": e,
                    "t": t,
                    "b": b,
                    "l": l,
                    "d": d,
                    "compliance": c.tolist(),
                    "force_each": f,
                    "elbow": 6 * f * l / (b * t**2),
                    "root_bending": 6 * f * (EDGE - 7.6) / (b * t**2),
                    "torsion_lower": 3 * f * (XC + 31.5) / (b * t * t),
                    "energy_both": k * d * d,
                    "seat_load_min": 2 * f * (1 - XC / 32.7)
                    + e
                    * (3.6 + b - BEAM)
                    * t**3
                    / (4 * (20 + ARM - l) ** 3)
                    * max(0, 0.4 + d - DELTA)
                    * (1 - 17 / 32.7)
                    - 0.00763 * 9.81,
                }
            )
    seat = records[1]
    torques = []
    for f in [1, 2, 4, 5, 8, 10]:
        for span in [36, 48, 52]:
            for mu in [0.10, 0.20, 0.35, 0.45]:
                n = 2 * seat["force_each"]
                backup = 2680 * 3.6 * 0.8**3 / (4 * 20**3) * 1.4
                residual = f + 0.00763 * 9.81 - n - backup
                torque = mu * (RAD * n + 17 * backup + 32.7 * max(0, residual))
                torques.append(
                    [f, span, mu, bool(f >= seat["seat_load_min"]), torque, 2 * torque / (f * span)]
                )
    two_leaf_estimate = []
    for delta in (4.2, DELTA, 4.6):
        for retained in [1, 0.75, 0.5, 0.25, 0.1, 0.05, 0.0]:
            k = retained / beam().sum()
            w = 0.00763 * 9.81
            reaction = w * 32.7 / (2 * (32.7 - XC))
            remaining = max(-PRESS, delta - reaction / k) if k else -PRESS
            angle = np.arcsin((remaining + PRESS) / (32.7 - XC))
            height = 65.4 * np.sin(angle) + 1.8 * np.cos(angle) - PLANE - PRESS + 1
            two_leaf_estimate.append(
                [delta, retained, k, 2 * k * delta, remaining, float(np.degrees(angle)), float(height)]
            )
    return {
        "straight": [straight(t, d) for t in [1, 0.8] for d in [4.2, 5.2]],
        "beam": records,
        "torque": torques,
        "two_leaf_estimate": two_leaf_estimate,
    }


if __name__ == "__main__":
    r = figures()
    print(r["beam"], r["two_leaf_estimate"])
    (OUT / "spring.json").write_text(json.dumps(r, indent=2))
