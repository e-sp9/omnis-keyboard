from functools import cache
from pathlib import Path

import numpy as np
from omnis_a import battery
from scipy.interpolate import CubicSpline

import foundation as m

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


def terminals():
    return (
        m.B(20.1, 28.8, 27.25, 34.30, 17.35, 19.65)
        + m.B(23.10, 25.8, 27.15, 27.61, 17.35, 19.65)
        + m.B(21.60, 27.30, -32.3, -29.85, 8.95, 19.65)
    )
