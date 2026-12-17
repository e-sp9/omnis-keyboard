"""Evaluate the independent #672 routing proposal on the B11 parts.

Each CSV contains the 21 interior knots of both moving leads, positive
first, before mirroring. Each successive pair moves the upper half 2 mm.
"""

from functools import cache
from pathlib import Path

import numpy as np
from omnis_a import battery, fixtures, harness
from scipy.interpolate import CubicSpline

from . import model as m
from .audit import fixed, volume, write

N = 22


@cache
def knots(side):
    arr = np.loadtxt(Path(__file__).with_name(f"controls-{side}.csv"), delimiter=",")
    return CubicSpline(np.arange(0, 49, 2), arr.reshape(25, 2, N - 1, 3))


def tails(side):
    x = 22.04 if side == "left" else 26.86
    p = np.array([x, 32.76, 16.85])
    q = np.array([32.35, 31.02, 16.85])
    v = (q - p) / np.linalg.norm(q - p)
    t = np.linspace(0, np.pi / 2, 64)[:, None]
    pos = q + 2.73 * ((np.sin(t) - 1) * v + (1 - np.cos(t)) * [0, 0, 1])
    a = np.array([21.35, -31.2, 14.30])
    u = np.linspace(0, np.pi, 100)
    r = a + np.c_[-0.55 - 3.2 * np.sin(u), 0 * u, 3.2 * (np.cos(u) - 1)]
    t = t.ravel()
    e = np.c_[29.1 + 2.8 * np.sin(t), 0 * t - 31.2, 7.9 + 2.8 * (1 - np.cos(t))]
    return [
        np.vstack([p, pos, [32.35, 31.02, 22.5]]),
        np.vstack([a, r, e, [31.9, -31.2, 21.5]]),
    ]


@cache
def basis():
    eye = np.eye(N + 3)
    fn = CubicSpline(np.arange(N + 1), eye[:-2], bc_type=((1, eye[-2]), (1, eye[-1])))
    x, w = np.polynomial.legendre.leggauss(16)
    return fn, fn((np.arange(N)[:, None] + (x + 1) / 2).ravel(), 1), np.tile(w / 2, N)


@cache
def ends(side):
    return [battery.fixed_ends(m.P, m.assembly.layout(m.P, side), 0, i) for i in (0, 1)]


def route(side, h, n=16):
    fn, D, w = basis()
    lengths = np.array([84.0, 86.0])
    upper = ends(side)
    lower = tails(side)
    ctrl = np.stack(
        [
            np.vstack(
                [
                    lo[-1],
                    mid,
                    up[1][-1] + [0, 0, 6 + h],
                    [0, 0, L / N],
                    -up[2][-1] * L / N,
                ]
            )
            for lo, mid, up, L in zip(lower, knots(side)(h), upper, lengths)
        ]
    )
    for _ in range(5):
        v = D @ ctrl
        speed = np.linalg.norm(v, axis=-1)
        grad = D[:, 1:N].T @ (v * (w / speed)[:, :, None])
        ctrl[:, 1:N] += (
            grad * ((lengths - speed @ w) / np.sum(grad**2, axis=(1, 2)))[:, None, None]
        )
    u = np.linspace(0, N, N * n + 1)
    p, v, a = [fn(u, i) @ ctrl for i in range(3)]
    radius = np.linalg.norm(v, axis=-1) ** 3 / np.maximum(
        1e-12, np.linalg.norm(np.cross(v, a), axis=-1)
    )
    paths = [
        np.vstack([lo[:-1], q, up[1][-2::-1] + [0, 0, 6 + h]])
        for lo, q, up in zip(lower, p, upper)
    ]
    return paths, np.linalg.norm(D @ ctrl, axis=-1) @ w, radius.min(axis=1)


def wires(side, h=0):
    from omnis_a import fasteners

    pair = [fixtures.cable_tube(p, 1.7) for p in route(side, h)[0]]
    pair[1] += (
        fasteners.shaft(0.60, -0.25, 0.60)
        .rotate((0, 90, 0))
        .translate(tails(side)[1][0])
    )
    return pair


def terminals():
    return (
        m.B(20.1, 28.8, 27.25, 34.30, 17.35, 19.65)
        + m.B(23.10, 25.8, 27.15, 27.61, 17.35, 19.65)
        + m.B(21.60, 27.30, -32.3, -29.85, 8.95, 19.65)
    )


def inspect(side):
    from .service import metal

    s, f, tr, _, plate = fixed(side)
    lay = m.assembly.layout(m.P, side)
    upper = m.assembly.half(m.P, side, knurl=False)
    static = {
        "carrier": tr,
        "frame": f,
        "seat": s,
        "plate": plate,
        "film": m.sling(),
        "weight": m.g.union_all(metal(side)),
        "rear": upper["rear_pcb"].translate((0, 0, 6)),
        "holder": m.box(),
        "terminals": terminals(),
    }
    table = []
    for h in np.linspace(0, 48, 193):
        _path, length, r = route(side, h, 24)
        table.append([h, *length, *r])
    trials = {}
    for h in range(0, 49, 6):
        obs = {
            **static,
            "U5": m.zone(side).translate((0, 0, h)),
            **(
                {
                    "rear7": harness.tube(m.P, lay, 1, h).translate((0, 0, 6)),
                    "rear4": harness.tube(m.P, lay, 2, h).translate((0, 0, 6)),
                }
                if h in (0, 48)
                else {}
            ),
            **{
                k: o.translate((0, 0, 6 + h))
                for k, o in upper.items()
                if k
                not in (
                    "battery",
                    "foot",
                    "rear_pcb",
                    "ball",
                    "ball_cup",
                    "ball_pcb",
                    "sensor_chip",
                )
            },
        }
        pair = wires(side, h)
        trials[h] = [
            {
                k: [o.min_gap(v, 30 if k == "U5" else 3), volume(o, v)]
                for k, v in (obs | {"other": pair[1 - i]}).items()
            }
            for i, o in enumerate(pair)
        ]
        print(
            side,
            h,
            [
                {k: v for k, v in b.items() if v[1] > 1e-5 or k == "U5"}
                for b in trials[h]
            ],
            flush=True,
        )
    return {
        "moving": table,
        "envelope": trials,
        "terminals": {
            k: volume(terminals(), v) for k, v in static.items() if k != "terminals"
        },
    }


if __name__ == "__main__":
    write("leads", {s: inspect(s) for s in m.assembly.SIDES})
