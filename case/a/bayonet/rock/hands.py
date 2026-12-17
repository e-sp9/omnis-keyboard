"""Finger clearance and static grip screening, using the printed surfaces."""

from math import cos, radians, sin

import numpy as np

from ..flat.views import pads
from . import model as m
from .audit import fixed, pose, volume, write


def ball(r, p):
    return m.M.sphere(r, 48).translate(p)


def thumb(r=6, dist=26, phi=0, t=m.STOP, tilt=m.TILT):
    local = m.rotate(ball(r, (dist, 0, m.H - r)), phi + t - m.STOP)
    return pose(local, 0, 0, tilt)


def pickup(r=6, extra=0, phi=0):
    a = radians(m.TILT)
    radial = m.R - m.SEAM
    # Choose the outward, case-facing corner at the edge of the raised skin.
    dx = -radial * cos(radians(phi)) - m.PIVOT
    h = 0.0
    x = m.PIVOT + dx * cos(a) - h * sin(a)
    z = m.PLANE + dx * sin(a) + h * cos(a)
    y = radial * sin(radians(phi))
    gap = -r - 0.1 - m.LIP - z
    # Advance to actual tangency against the raised STL, including the skid.
    cap = pose(fixed("left")[3], m.STOP, 0, m.TILT)
    f = ball(r, (x, y, -r - 0.1 - m.LIP))
    lo, hi = 0.0, r + 2.0
    for _ in range(15):
        mid = (lo + hi) / 2
        if volume(cap, f.translate((-mid, 0, 0))) > 1e-9:
            lo = mid
        else:
            hi = mid
    return f.translate((-hi - extra, 0, 0)), (x, y, z, hi, gap, r - hi)


def tab(r=5, x=8.65, z=5.58026):
    return m.M.sphere(r, 64).scale([1, 8 / r, 1]).translate((x, m.AY, z))


def opened(w=17, gap=2.05, length=57, h=14):
    box = m.box(w, length, h)
    z = m.ADD + m.BACK
    for sign in [-1, 1]:
        piece = box ^ m.B(
            *sorted([m.AX, m.AX + 12 * sign]), m.AY - 9, m.AY + 9, z - 14, z - 8.1
        )
        box = box - piece + piece.translate((sign * gap, 0, 0))
    return box


def inspect(s):
    st, fr, tr, cap, _ = fixed(s)

    frame = fr + pads(s).translate((0, 0, -m.LIP))
    raised = m.place(pose(cap, m.STOP, 0, m.TILT), s)
    tip = []
    for r in [5, 6, 7]:
        for phi in [-10, 0, 10]:
            for d in (18, 24, 25, 26, 27):
                # Both pads follow the rotation, then only the inner one stays.
                tv = [
                    volume(m.place(thumb(r, d, phi + k, t, 0), s), frame)
                    for k in [0, 180]
                    for t in range(17)
                ]
                tilt = [
                    volume(m.place(thumb(r, d, phi, m.STOP, a), s), frame + st)
                    for a in range(14)
                ]
                tip.append([r, phi, d, max(tv), max(tilt), min(tilt)])
    catch = []
    for r in [5, 6, 7]:
        for phi in [-24, -16, -8, 0, 8, 16, 24]:
            finger, p = pickup(r, 0, phi)
            route = m.M.batch_hull([finger, finger.translate((-10, 0, 0))])
            obj = m.place(route, s)
            catch.append([r, phi, *p, volume(obj, raised), volume(obj, frame + st)])
    strap = []
    for r in [5, 6, 7]:
        z = 3.115 + np.sqrt(1.3 * r - 0.65**2)
        start = tab(r, 12.98 - r, -8)
        low = tab(r, 12.98 - r, z)
        end = tab(r, 13.65 - r, z)
        route = m.M.batch_hull([start, low]) + m.M.batch_hull([low, end])
        strap.append(
            [
                r,
                z,
                *[
                    volume(route, o)
                    for o in (frame, st, tr, m.box(), m.cell(), m.sling())
                ],
            ]
        )
    return {"press": tip, "catch": catch, "tab": strap}


if __name__ == "__main__":
    data = {}
    for side in m.assembly.SIDES:
        data[side] = inspect(side)
        print(
            side,
            data[side]["tab"],
            [q for q in data[side]["catch"] if q[1] == 0],
            flush=True,
        )
        write("hands", data)
