from math import acos, atan2, cos, degrees, pi, radians, sin

import numpy as np
from omnis_a import geom as g
from scipy.optimize import brentq

import iris as i
from foundation import AX as X
from foundation import AY as Y
from foundation import B
from grip import A, P, band, vec


def at(a):
    return np.array([cos(a), sin(a)])


def arc(o, r, a, b, n):
    return o + r * np.array([at(t) for t in np.linspace(a, b, n + 1)])


def tang(c, o, s):
    u = o - c
    return atan2(u[1], u[0]), acos(min(1, s / np.linalg.norm(u)))


def route(a, dx, dz, h=0, d=14.5, cx=X, cz=0):
    r = d / 2 + 0.28e-1
    C = np.array([cx, 18.44 - d / 2 + cz - h])
    b = np.array([32.8, 6.5])
    rb = 0.59
    # clamped left shoulder at x35.90
    q = vec(a, 14.88, 3.46, dx, dz)
    rq = 0.64
    p, w = tang(C, b, r + rb)
    al = p + w
    p, w = tang(C, q, r + rq)
    be = (p - w) % (2 * pi)
    fix = arc(b, rb, pi * 1.5, pi + al, 31)
    bot = arc(C, r, al, be, 140)
    end = arc(q, rq, be - pi, -pi / 2 - radians(a), 59)
    pts = np.vstack(([35.90, 5.91], fix, bot, end))
    length = (
        3.1
        + rb * (pi / 2 - al)
        + np.linalg.norm(bot[0] - fix[-1])
        + r * (be - al)
        + np.linalg.norm(end[0] - bot[-1])
        + rq * (be - pi / 2 + radians(a))
    )
    return length, pts, al, be


L = route(0, 0, 0)[0]


def solve(a, x, z, d=14.5, cx=X, cz=0, L=L):
    def test(h):
        return route(a, x, z, h, d, cx, cz)[0] - L

    if test(0) <= 0:
        return 0
    for h in range(1, 20):
        if test(h) <= 0:
            return brentq(test, h - 1, h)
    return float("nan")


def stage(a):
    return (
        a,
        *[
            np.interp(a, [0, 31, 36, 42, 46, 50, 55, 65, 80, 90], s)
            for s in (
                [0, 0, 0.21, 0.94, 1.8, 2.75, 3.45, 3.74, 3.76, 3.78],
                [0, 0, -0.56, -1.38, -2, -3, -4, -5, -6, -6.9],
            )
        ],
    )


def pull(h, d=14.5, dx=3.78):
    return (90, dx, brentq(lambda z: route(90, dx, z, h, d)[0] - L, -45, 0))


if __name__ == "__main__":
    print("L", L)
    for a in range(0, 91, 5):
        p = stage(a)
        h = solve(*p)
        l, pts, u, v = route(*p, h)
        print(
            a, round(h, 3), round(route(*p)[0] - L, 3), np.round([degrees(u), degrees(v), *pts[-1]], 3)
        )
    for h in range(4, 17):
        p = pull(h)
        l, pts, u, v = route(*p, h)
        print(
            h,
            round(p[-1], 2),
            np.round(
                [degrees(u), degrees(v), cos(u) - cos(v), (sin(u) - sin(v)) / (cos(u) - cos(v))], 3
            ),
        )
from shapely.geometry import LineString
from shapely.geometry.polygon import orient


def move(o, p):
    return o.translate((-A, 0, -P)).rotate((0, p[0], 0)).translate((A + p[1], 0, P + p[2]))


def head(t, x=36.4, z=5.91, a=0):
    return B(-0.5, 0.5, -3.2, 3.2, -0.025, 0.025).rotate((a, 0, 0)).translate((x, Y + 14 * t, z))


def legs(p, h, d=14.5, cx=X, cz=0, bridge=True):
    l, r, u, v = route(*p, h, d, cx, cz)
    section = orient(LineString(r).buffer(0.025, quad_segs=4), 1)
    piece = i.prism(section, 0, 3.5).rotate((90, 0, 0))
    pts = [piece.translate((0, Y + 14 * t + 1.75, 0)) for t in [-1, 1]]
    if bridge:
        pts.append(move(band(13.45, 14.89, 15.75, 2.795, 2.845), p))
    return g.union_all([*pts, head(1), head(-1)])
