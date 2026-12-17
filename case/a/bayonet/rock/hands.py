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
    return pose(local, 0, m.LIFT if tilt == m.TILT else 0, tilt)


def pickup(r=6, extra=0, phi=0):
    a = radians(m.TILT)
    radial = m.R - m.SEAM
    # Choose the outward, case-facing corner at the edge of the raised skin.
    dx = -radial * cos(radians(phi)) - m.PIVOT
    h = 0.0
    x = m.PIVOT + dx * cos(a) - h * sin(a)
    z = m.PLANE + dx * sin(a) + h * cos(a) + m.LIFT
    y = radial * sin(radians(phi))
    gap = -r - 0.1 - m.LIP - z
    # Advance to actual tangency against the raised STL, including the skid.
    cap = pose(fixed("left")[3], m.RELEASE, m.LIFT, m.TILT)
    f = ball(r, (x, y, -r - 0.1 - m.LIP))
    lo, hi = 0.0, r + 2.0
    for _ in range(15):
        mid = (lo + hi) / 2
        if volume(cap, f.translate((-mid, 0, 0))) > 1e-9:
            lo = mid
        else:
            hi = mid
    return f.translate((-hi - extra, 0, 0)), (x, y, z, hi, gap, r - hi)


def pinch(r=7, width=18, x=20.6, step=1.0, pull=0.0):
    # Inextensible transverse strip. Each finger rolls a circular arc of
    # film. Beyond vertical the crown gets tighter and two straight legs
    # take up the remaining length. No force or buckling direction assumed.
    R = r + 0.025
    half = 16.1
    angle = min(1.0, 2 * step) * np.pi / 2
    w = (half / angle - R) if angle else 1.0e6
    if step > 0.5:
        w += (0.45 - w) * (step - 0.5) * 2
    span = (R + w) * np.sin(angle) if angle else half
    down = 3.09 - pull
    centre = down - R
    leg = max(0.0, half - (R + w) * angle)
    digits = m.g.union_all(
        m.M.sphere(r, 64)
        .scale([width / (2 * r), 1, 1])
        .translate((x, m.AY + i * span, centre))
        for i in (-1, 1)
    )
    if not angle:
        return (
            digits,
            m.B(15.25, 21.19, m.AY - half, m.AY + half, down - 0.025, down + 0.025),
            span,
            down,
        )
    a = np.linspace(0, angle, 37)
    side = np.c_[span - R * np.sin(a), centre + R * np.cos(a)]
    top = side[-1, 1] + w * np.cos(angle) - leg
    crest = np.c_[w * np.sin(a), top - w * np.cos(a)]
    line = np.vstack([crest, side[::-1] if leg > 1.0e-6 else side[-2::-1]])
    line = np.vstack([line[:0:-1] * [-1, 1], line])
    film = m.band_profile(line, 5.94, 0).rotate((0, 0, 90)).translate((18.22, m.AY, 0))
    return digits, film, span, top - w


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
    raised = m.place(pose(cap, m.RELEASE, m.LIFT, m.TILT), s)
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
                    for a in np.linspace(0, m.UNLOCK, 10)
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
    for w in [16, 18]:
        for r in [5, 6, 7]:
            for x in [19.6, 20.6, 21.6]:
                data = []
                for step in np.linspace(0, 1, 21):
                    fingers, film, span, top = pinch(r, w, x, step)
                    data.append(
                        [
                            span,
                            top,
                            *[
                                volume(fingers, o)
                                for o in (frame, st, tr, m.box(), m.cell(), film)
                            ],
                            volume(film, st),
                        ]
                    )
                strap.append([w, r, x, *np.max(data, axis=0)[2:], span, top])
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
