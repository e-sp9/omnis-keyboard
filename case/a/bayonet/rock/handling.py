"""A second-stage press and two failure controls, independent of the turn scan."""

import numpy as np

from . import model as m
from .audit import fixed, pose, volume, write
from .contact import profile, spring
from .hands import ball, pads


def pressure(side):
    st, fr, _, _, _ = fixed(side)
    frame = fr + pads(side).translate((0, 0, -m.LIP)) + st
    poses = [(t, m.UNLOCK) for t in np.linspace(16, 28, 13)] + [
        (28, a) for a in np.linspace(5, 13, 17)
    ]
    rows = []
    for r in [5, 6, 7]:
        for phi in [-10, 0, 10]:
            for d in [23, 24, 25, 26]:
                p = m.rotate(ball(r, (d, 0, m.H - r)), phi - m.STOP)
                tests = [
                    volume(m.place(pose(p, t, m.lever(a), a), side), frame)
                    for t, a in poses
                ]
                rows.append([r, phi, d, max(tests)])
    return rows


def margins():
    from .model import BEAM, PIN, PR, ROOT, WIDTH

    rows = []
    for e in [0, 0.1, 0.2, 0.3, 0.44, 0.56]:
        for err in [-0.35, 0, 0.30]:
            records = []
            for phi in np.arange(0, 360, 45):
                x, y = e * np.array([np.cos(np.deg2rad(phi)), np.sin(np.deg2rad(phi))])
                for t in (0, 8, 16):
                    for sign in (-1, 1):
                        contact = profile(t, sign, err, x, y)
                        load = spring(contact, 0.35, 1, 2810, WIDTH + 0.15, BEAM + 0.1)
                        records.append([t, contact["clear"], contact["d"], load[2]])
            a = np.array(records)
            rows.append([e, err, min(a[a[:, 0] != 8, 1]), max(a[:, 2]), max(a[:, 3])])
    # Under a vertical fingertip force a press beyond the fulcrum requires
    # a downward reaction at the rising edge. For a bare plate the moment
    # therefore drives tipping until another contact is found.
    moments = []
    for theta in (16, 28):
        for radius in (23, 24, 25, 26):
            for phi in (-10, 0, 10):
                x = radius * np.cos(np.deg2rad(phi + theta - 16))
                pivot = 15.99 * np.cos(np.deg2rad(11)) if theta == 16 else 22.7
                moments.append([theta, radius, phi, x, 5 * (x - pivot) - 0.075 * pivot])
    return {"spring": rows, "press": moments, "pin": [PIN, ROOT, PR]}


if __name__ == "__main__":
    write("handling", {**margins(), **{s: pressure(s) for s in m.assembly.SIDES}})
