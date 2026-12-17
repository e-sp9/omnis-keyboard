import numpy as np
from shapely.affinity import rotate
from shapely.geometry import Point, Polygon, box

import foundation as b

O = Polygon(b.shell.foot_outline(b.P, b.assembly.layout(b.P, "left")).to_polygons()[0])
S = np.array(b.P.base_screws)
AY = b.AY
from shapely import union_all
from shapely.geometry import LineString

x, y, a = 33, -39, 71.45
R, ang = 24, 64.5


def path(r, lo, hi):
    A = np.radians(np.linspace(lo, hi, int(abs(hi - lo) * 2) + 1))
    return LineString(np.c_[x + r * np.cos(A), y + r * np.sin(A)])


def turn(o, t):
    return rotate(o, -t, origin=(x, y))


def smooth(o, r=4):
    return o.buffer(r).buffer(-r).simplify(0.01)


def rnd(x0, y0, x1, y1, r):
    return box(x0 + r, y0 + r, x1 - r, y1 - r).buffer(r)


W = smooth(
    union_all(
        [
            rnd(16.1, AY - 27.65, 32.8, AY + 27.65, 1.45),
            rnd(12.55, AY - 17.95, 36.35, AY + 17.95, 4.5),
            rnd(3.98, AY - 12.6, 27, AY + 12.6, 2.5),
        ]
    ),
    6,
)
W = W.convex_hull.simplify(0.015)
Q = path(R, ang - a, ang).buffer(5.1)
hub = Point(x, y).buffer(4.38)
discpart = Point(x + R * np.cos(np.deg2rad(ang)), y + R * np.sin(np.deg2rad(ang))).buffer(6.15)
D = smooth(
    union_all(
        [
            W.buffer(1.44),
            path(R, ang, ang + a).buffer(6.1),
            hub,
            Polygon([(24, -28), (31, -35), (33, -41), (48, -21), (46, -16), (32, -13)]),
        ]
    ),
    1.8,
)
# Retain the nominal swept blank. Relieve only the stationary lip
# toward the overlapping edge at each travel limit, with a 1.45 radius.
blank = W
W = Polygon(
    [
        (5.43, -10.10),
        (5.43, -5.9),
        (5.95, 9.58),
        (17.23, 24.28),
        (18.05, 24.85),
        (30.65, 24.85),
        (33.89, 15.40),
        (34.90, 11.95),
        (34.90, -13.75),
        (33.44, -17.6),
        (32.5, -21.4),
        (31.22, -27.55),
        (22.1, -27.55),
        (17.70, -27.03),
        (16.92, -26.55),
        (12.45, -20.8),
        (11.69, -18.9),
        (5.88, -10.85),
    ]
).buffer(1.45)
# Keep the rectangular K1 gauge in the open aperture.
gauge = (
    box(16.7, AY - 27.2, 32.2, AY + 27.2).buffer(0.20, join_style="mitre").buffer(-0.40).buffer(0.40)
)
W = (W | gauge).buffer(4).buffer(-4).simplify(0.003)
# Clearance for the 14.5 × 54.4 service gauge with a displaced cradle.
W = smooth(W | rnd(16.83, -28.91, 31.87, 26.21, 0.30), 3)
