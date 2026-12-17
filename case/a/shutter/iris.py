"""Shutter, before X reflection. mm, Z positive inward; x,y centre; t positive clockwise."""

from functools import lru_cache

import numpy as np
from manifold3d import CrossSection as C
from manifold3d import Manifold as M
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P
from shapely import union_all
from shapely.affinity import rotate, translate
from shapely.geometry import Point, Polygon, box
from shapely.geometry.polygon import orient

import foundation as b
import saddle
import seat as six
from foundation import AX, B, mirror
from shape_base import AY, D, O, W, a, ang, blank, path, turn, x, y


def polar(r, t):
    return np.array([x, y]) + r * np.array([np.cos(np.radians(t)), np.sin(np.radians(t))])


def sector(r, s, u, v):
    return Polygon([*path(r, u, v).coords, *path(s, v, u).coords])


def disc(r, u, f):
    return Point(*polar(r, u)).buffer(f, quad_segs=48)


def prism(q, z, h):
    q = orient(q, 1)
    return (
        C([np.array(p.coords[:-1]) for p in [q.exterior, *q.interiors]])
        .extrude(h - z)
        .translate((0, 0, z))
    )


def pose(obj, t, dx=0, dy=0, dz=0):
    return obj.translate((-x, -y, 0)).rotate((0, 0, -t)).translate((x + dx, y + dy, dz))


# coordinates u outward, v in opening direction
er = polar(1, ang) - [x, y]
et = polar(1, ang - 90) - [x, y]


def xy(u, v=0):
    return [x, y] + er * u + et * v


def strip(u0, u1, v0, v1):
    return Polygon([xy(u0, v0), xy(u1, v0), xy(u1, v1), xy(u0, v1)])


def roundq(q, r):
    return q.buffer(-r).buffer(r)


F = xy(24)
Z0, Z1 = 0.8, 2.0
root = 6.2
bw = 6.4
tooth = roundq(strip(29.8, 32.25, -2, 2), 0.24)
notch = roundq(strip(28, 33.15, -3.15, 2.41), 0.36)
far = roundq(strip(28, 32.95, -2.41, 2.60), 0.36)
# throat extends into circular slot, no raised wall in finger path
from shapely.affinity import scale

endcap = translate(rotate(scale(Point(0, 0).buffer(1, quad_segs=80), 6.80, 5.95), ang), *F)
Q = sector(17.20, 30.80, ang - a, ang) | endcap | turn(endcap, a) | notch | turn(far, a)
paddle = (
    (Point(*F).buffer(4.88, quad_segs=70) | roundq(strip(23, 32.6, -5.15, 5.88), 0.24))
    .buffer(0.95)
    .buffer(-0.95)
)
arm = strip(5, 24, -bw / 2, bw / 2)
leaf = (arm | paddle).buffer(1.25).buffer(-1.25)
# cut the cantilever free, preserve cover near W
slot = leaf.buffer(0.54).difference(strip(0, root, -8, 8))
base = D.intersection(box(2.23, -60, 110, 60)).intersection(Point(x, y).buffer(68.38, quad_segs=225))
base = base | strip(3.1, 18.7, -5.0, 3.35) | strip(14, 24, -6.8, 3.35)
base = base | turn(blank, -1.32).buffer(0.68).intersection(box(2.23, -60, 110, 60))
# Add hidden overlap at the two K1 corners, clear of the hard stops.
for i, j in ((16.7, AY - 27.2), (32.2, AY + 27.2)):
    base = base | (blank.buffer(1.78) & Point(i, j).buffer(6))
base = base | Point(*F).buffer(6.15)
base = base - strip(root, 36, 0, 8)
base = base - (slot.buffer(1).buffer(-1))
base = base.buffer(-0.46).buffer(0.46)
blade = (base | leaf).difference(Point(x, y).buffer(2.86, quad_segs=60))

# radius at slot ends
blade = (blade.buffer(0.245).buffer(-0.245)).simplify(0.003)
# Retain the swept 24 mm sector. Bring the finger 0.40 mm inboard
# to compensate its outward movement as the tongue bends.
R = 23.60
F = xy(R)


@lru_cache(None)
def door():
    m = prism(blade, Z0, Z1) + prism(tooth, -0.2, 1)
    m += b.drum(*F, 4.28, 0.0, 1.0)
    m -= M.sphere(7.05, 144).translate((*F, -6.21))
    return g.weld(m)


def finger(t, d=0.0, full=False):
    tip = M.sphere(7, 96).translate((*F, -6.21 + d))
    if full:
        tip = M.batch_hull([tip, M.sphere(6.8, 64).translate((F[0] + 6, F[1] - 9, -21 + d))])
    return pose(tip, t)


@lru_cache(None)
def wall():
    # Offset by more than half the chord of the 1 deg tessellation
    env = union_all([turn(blade.buffer(0.05).simplify(0.045), t) for t in np.linspace(0, a, 82)])
    q = O.difference(env.buffer(1.0)).buffer(-0.46).buffer(0.46)
    return [p.simplify(0.022) for p in (q.geoms if hasattr(q, "geoms") else [q]) if p.area > 5]


def stops():
    # flats local to the two end positions; the final edge is the hard stop
    c = box(5, -23.6, 10.4, -13)
    u = box(36, 3, 39, 12)
    return c.difference(blade.buffer(0.36)), turn(u.difference(blade.buffer(0.36)), a)


def ease():
    # Keep driving walls vertical. Cut only the outside corner of each approach.
    vv = []
    for t in [0, a]:
        p1 = turn(endcap.buffer(0.69, quad_segs=4).simplify(0.004), t)
        q = turn(endcap.buffer(-0.02).simplify(0.003), t)
        solid = M.batch_hull([prism(z, h, h + 0.01) for z, h in [(p1, -0.21), (q, 0.55)]])
        side = strip(16, 30.86, -8, -0.12) if t == 0 else strip(16, 30.86, 0.12, 8)
        solid = solid ^ prism(turn(side, t), -0.3, 0.6)
        vv.append(solid)
    return (vv[0] + vv[1]) - prism(W.buffer(0.99), -0.4, 0.7)


@lru_cache(None)
def frame(side="left"):
    m = b.outer(side, -0.2, Z0) - prism(W, -1, 1.5) - prism(Q, -1, 1.5)
    for q in wall():
        m += prism(q, 0.60, 2.40)
    m -= prism(Q, -1, 2.5)
    m -= ease()
    m += prism(O.difference(O.buffer(-1.0, join_style="mitre")), 0.6, 2.40)
    for c in b.shell.pad_centres(P, b.assembly.layout(P, side)):
        m += b.drum(*c, 4.32, 0.6, 2.4)
    for q in stops():
        m += prism(q, 0.6, 2.4)
    m += b.drum(x, y, 2.5, 0.6, 2.4)

    for i, j in P.base_screws:
        m = six.open_seat(m, i, j, plane=0.8)
    return g.weld(m - b.shell.pad_pockets(P, b.assembly.layout(P, side)).translate((0, 0, -0.2)))


@lru_cache(None)
def plate(side="left"):
    m = b.outer(side, 2.4, 6) - b.post_clearance() - b.aperture(57)
    m -= B(14.65, 17, b.AY - 17.8, b.AY + 17.8, 2, 7)
    m -= B(3.7, 19, AY - 10.8, AY + 10.8, 2, 7)
    # Clear bore envelope at the interface
    m = saddle.seats(m) - b.post_clearance()
    for sign in [-1, 1]:
        yc = AY + sign * 21.35
        m -= B(12.85, 15.65, yc - 0.46, yc + 0.46, 2.1, 2.8)
        if sign == 1:
            m -= B(13.79, 14.71, yc - 1.4, yc + 1.4, 2.1, 2.8)
    return g.weld(m)


def trough(m, r, lip, step=0.19):
    q = sector(5.25, 34.34, ang - a - 47, ang + 47)
    q = q.intersection(
        union_all([turn(leaf.buffer(1.0).simplify(0.04), t) for t in np.linspace(0, a, 102)])
        .buffer(0.22)
        .buffer(-0.22)
    )
    q = q.simplify(0.018)
    for k in range(-6, 12):
        dist = max(0.0, (k + 1) * step)
        reg = q.buffer(-dist).intersection(
            Point(x, y).buffer(r - (lip if k >= 0 else 0) - step * k, quad_segs=150)
        )
        m -= prism(reg.simplify(0.01), 3.59 + k * 0.2, 3.81 + k * 0.2)
    return g.weld(m)


@lru_cache(None)
def tray(side="left"):
    m = saddle.shell(b.tray(side))
    m += B(12.05, 13.02, AY - 10.8, AY + 10.8, 6, 8.2)
    m -= B(8.75, 12.05, AY - 10.8, AY + 10.8, 5, 8.2)
    m -= g.loft(g.rect(10.4, AY, 3.30, 21.6), 8.20, g.rect(10.4, AY, 0.10, 21.6), 10.0)
    return g.weld(m)


def original(side):
    return plate(side), frame(side), tray(side), door(), saddle.bridge()


def vol(q, s):
    return round((q ^ s).volume(), 7)


D_Z = 0.60
RAISE = 0.20
TOP = 20.7 + RAISE


def bridge(d, w=17, l=57, dh=0, rib=True):
    # Maintain lug clearance at the shortened guide feet, retain flat support under four walls.
    p = saddle.bridge(w, l, 1.4 + RAISE - d - dh).translate((0, 0, RAISE))
    p -= B(15, 34, -32.9, -29.85, 12, 15.8 + d + dh)
    if rib:
        for t in (-1, 1):
            # short webs at the two loaded corners between end guide and lateral ear
            p += saddle.pad(1, t, w / 2 + 0.1, w / 2 + 1.2, 12.2, 16.6, 16.5, TOP)
            # pocket through centre; lands on sidewalls and across both support pairs
        p -= B(19.3, 29.6, AY - 16, AY + 16, 18.8, 22)
    for xx, lo, hi in [(16.4, -35.8, -30.22), (17.0, 27.52, 31.2)]:
        p += B(xx - 1, xx + 1, lo, hi, 17.1, TOP)
    return g.weld(p)


@lru_cache(None)
def fixed_tray(side):
    import grip

    tr = grip.station(side)[2]
    for t in (-1, 1):
        tr -= saddle.pad(-1, t, AX - 16.8, AX - 15.23, 10.25, 12, 5.8, 10.56)
        tr -= saddle.pad(1, t, 7, 11.35, 18.85, 23.15, 20.5, 20.8 + RAISE)
    for cx, lo, hi in [(16.4, -36.10, -32.9), (17.0, 29.1, 31.48)]:
        tr -= B(cx - 1.25, cx + 1.25, lo - 0.1, hi + 0.1, 20.5, 20.8 + RAISE)
    # K2 reserve through the grip window. Maintain 1.41 mm axial bearing width.
    tr -= B(12.98, 35.94, AY - 10.50, AY + 10.50, 5.8, 12.60)
    tr -= g.loft(g.rect(24.46, AY, 22.96, 21), 12.59, g.rect(24.46, AY, 17.36, 21), 16.1)
    from saddle672 import saddle_support
    from window672 import io_support

    # Rebuild the open bearing with a 1:1 tangent to its round seat.
    for t in (-1, 1):
        lo, hi = grip.yr(10.50, 11.91, t)
        tr -= B(13.2, 15.3, lo - 0.01, hi + 0.01, 5.95, 7.60)
        tr += g.loft(
            g.rect(13.00, (lo + hi) / 2, 1.34, hi - lo),
            6,
            g.rect(13.78, (lo + hi) / 2, 2.90, hi - lo),
            7.70,
        )
        tr -= grip.axle(grip.A, grip.P - 0.16, 1.115, 10.1, 12.02, t)
    return mirror(
        io_support(mirror(saddle_support(tr.translate((0, 0, -6)), "left"), side), side), side
    ).translate((0, 0, 6))


def variant(side, d):
    import grip

    st, fr, tr, cap, p = grip.station(side)
    for s in (-1, 1):
        for t in (-1, 1):
            st += saddle.pad(
                s, t, 7.8, 9.05, *((18.25, 23.75) if s < 0 else (16.55, 22.55)), 10.85, 11.2 + d
            )
    st -= B(16.40, 32.50, AY - 27.75, AY + 27.75, 2.2, 4.65)
    for t in (-1, 1):
        st += saddle.pad(1, t, 4.0, 9.49, 28.9, 31.05, 2.4, 5.56) - b.post_clearance()
        st += saddle.pad(1, t, 4.0, 7.8, 30.0, 35.9, 2.4, 5.55) - b.post_clearance()
    return trough(st, 32.92, 0.02), fr, fixed_tray(side), cap, bridge(d)


def parts(side):
    return variant(side, D_Z)
