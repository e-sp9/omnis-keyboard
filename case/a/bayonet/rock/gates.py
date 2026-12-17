"""Resolve the two hard stops with the springs absent, in the printed bores."""

from math import asin, cos, degrees, radians, sin

import numpy as np

from . import model as m
from .audit import fixed, pose, slot, solid, volume, write
from .contact import profile


def stop(which, dx, dy):
    # Intersect both end vertices of the radial face with the fixed radial wall.
    i = 2 if which == 0 else 3
    t, r, R, _ = m.TRACKS[i]
    a = radians(t + which + (-1 if i == 2 else 1) * m.HALF)
    slip = dy * cos(a) - dx * sin(a)
    return which + (max if i == 2 else min)(-degrees(asin(slip / q)) for q in [r, R])


def trial():
    a, b, c = sorted(solid("roundtrip").decompose(), key=lambda v: v.bounding_box()[3])
    return (
        c.translate((0, 0, m.PLANE)),
        a.translate((76, 0, -m.LIP)),
        None,
        b.translate((22, -79, m.H)),
    )


def measure(name):
    side = "left" if name == "roundtrip" else name
    st, fr, tr, cap = trial() if name == "roundtrip" else fixed(side)[:4]

    keep = st - m.place(slot(), side)
    obstacles = [keep, fr]
    if tr is not None:
        obstacles.extend([tr, m.sling() + m.box() + m.cell()])

    def locate(t, dx, dy, d=0, a=0, o=cap):
        return m.place(pose(o, t, d, a).translate((dx, dy, 0)), side)

    def hits(t, dx, dy, d=0, a=0):
        obj = locate(t, dx, dy, d, a)
        return max(volume(obj, p) for p in obstacles)

    rows = []
    for e in [0, 0.1, 0.2, 0.3, 0.44, m.SEAM - 0.002]:
        for phi in range(0, 360, 45 if e else 360):
            x, y = e * cos(radians(phi)), e * sin(radians(phi))
            lo, hi = [stop(k, x, y) for k in (0, m.STOP)]
            ts = np.linspace(lo, hi, 9)
            pulls = [volume(locate(t, x, y, -1), keep) for t in ts]
            land = locate(hi, x, y).slice(4.201) ^ keep.slice(3.799)
            areas = [p.area() for p in land.decompose() if p.area() > 0.01]
            tilt = [hits(hi, x, y, 0, a) for a in np.linspace(0.5, m.UNLOCK, 9)]
            # The closing radial wall is just below the X axis. Compute its
            # first contact with either leg of the far shoe in this pose.
            angle, ri, ro, _ = m.TRACKS[5]
            end = m.RELEASE + 0.12
            n = radians(angle + m.HALF + end)
            tangential = y * cos(n) - x * sin(n)
            second = end + min(-degrees(asin(tangential / q)) for q in (ri, ro))
            # Sample just short of contact, as well as the hard stop itself.
            release = [
                hits(t, x, y, 0, m.UNLOCK) for t in np.linspace(hi, second - 0.03, 13)
            ]
            shift = [
                hits(second - 0.03, x, y, m.lever(a, x), a)
                for a in np.linspace(m.UNLOCK, m.TILT, 11)[1:]
            ]
            slide = [
                hits(second - 0.03, x, y, d, m.TILT)
                for d in np.linspace(m.lever(m.TILT, x), -6, 13)
            ]
            rows.append(
                {
                    "e": e,
                    "phi": phi,
                    "release_stop": second,
                    "before": hits(second - 0.03, x, y, 0, m.UNLOCK),
                    "after": hits(second + 0.2, x, y, 0, m.UNLOCK),
                    "out": max(slide),
                    "stops": [lo, hi],
                    "flat": max(hits(t, x, y) for t in ts),
                    "past": [hits(lo - 0.2, x, y), hits(hi + 0.2, x, y)],
                    "pull": min(pulls),
                    "areas": areas,
                    "tilt": max(tilt),
                    "turn": max(release),
                    "lift": max(shift),
                    "preload": max(
                        profile(t, s, 0.30, x, y)["d"]
                        for t in [lo, hi]
                        for s in [-1, 1]
                    ),
                }
            )
    # Break off one actual bridge at its base. Repeat with both missing.
    damage = []
    for i in (4, 5, None):
        damaged = cap
        for j in [i] if i else [4, 5]:
            t, ri, ro, _c = m.TRACKS[j]
            damaged -= m.rotate(m.arc(ri - 0.1, ro + 0.1, -5, 5, m.SKIN, 6), t)
        damage.append(
            [
                i,
                *[
                    volume(locate(t, 0, 0, -1, 0, damaged), keep)
                    for t in [0, 8, 12, 16]
                ],
            ]
        )
    # Pry in every azimuth about the disc centre, with a small axial pull.
    pry = []
    for t in (0, 8, 16):
        for phi in range(0, 360, 15):
            obj = m.rotate(m.rotate(cap, t - phi).rotate((0, -3, 0)), phi).translate(
                (0, 0, -0.4)
            )
            pry.append([t, phi, volume(m.place(obj, side), keep)])
    # Track the second stop as the outside edge becomes the fulcrum.
    stops = []
    for a in np.linspace(m.UNLOCK, m.TILT, 18):
        lo, hi = 28.0, 32.0
        for _ in range(12):
            mid = (lo + hi) / 2
            if hits(mid, 0, 0, m.lever(a), a) > 1.0e-5:
                hi = mid
            else:
                lo = mid
        stops.append(
            [a, lo, hits(lo, 0, 0, m.lever(a), a), hits(28.32, 0, 0, m.lever(a), a)]
        )
    return {
        "samples": rows,
        "missing": damage,
        "pry": pry,
        "second": stops,
        "over": [
            [t, a, hits(t, 0, 0, 0, a)]
            for t, a in [(16, 6), (28, 4.5), (31, 4.5), (16, 9), (16, 13)]
        ],
    }


if __name__ == "__main__":
    result = {}
    for n in [*m.assembly.SIDES, "roundtrip"]:
        result[n] = measure(n)
        print(n, result[n]["missing"], result[n]["over"], flush=True)
        write("gates", result)
