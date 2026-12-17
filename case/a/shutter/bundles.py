"""Common lift coordinate. Interpolate only where the rear mock has no recorded pose."""

import numpy as np
from omnis_a import harness
from omnis_a.params import DEFAULT as P
from omnis_a.routes import CONTROLS
from scipy.optimize import brentq

import leads
from leads import ends
from make import OUT
from scan import m, up
from wire import pair_at, poseq


def path(side, lay, i, z):
    def base(h):
        return harness.spline(harness.ends(P, lay, i, h), CONTROLS[side, i, h])

    ends = harness.ends(P, lay, i, z)
    lo, hi = base(0), base(48)
    if z in (0, 48):
        return base(z)
    u = np.linspace(0, 1, 25)[1:-1, None]

    def sample(s):
        return s(s.x[-1] * u.ravel())

    p = sample(lo) * (1 - z / 48) + sample(hi) * (z / 48)
    ref = ends[0] + u * (ends[2] - ends[0])

    def spline(k):
        return harness.spline(ends, p + k * (p - ref) * np.sin(np.pi * u))

    def error(k):
        b = spline(k)
        return (
            2 * harness.STRAIGHT
            + np.linalg.norm(np.diff(b(np.linspace(0, b.x[-1], 1501)), axis=0), axis=1).sum()
            - harness.LENGTHS[side][i]
        )

    return spline(brentq(error, -0.5, 2))


def test_all(side):
    lay = m.assembly.layout(P, side)
    qs = poseq(side, 0.60)
    rows = []
    for i, tail in enumerate(leads.tails(side)):
        lens = [np.linalg.norm(np.diff(u, axis=0), axis=1).sum() for u in (tail, ends(side)[i][1])]
        print(side, i, "fixed mm", lens, "total including joint", sum(lens) + [84, 86.60][i])
    for z in range(0, 49, 2):
        route = []
        lengths = []
        bends = []
        for i in [1, 2]:
            q = path(side, lay, i, z)
            length, bend = harness.limits(q, harness.STRAIGHT)
            L = harness.ends(P, lay, i, z)
            points = np.vstack([L[0], q(np.linspace(0, q.x[-1], 241)), L[2]])
            route.append(up(harness.envelope(points, L, harness.DIAMETERS[i]), 6))
            lengths.append(length)
            bends.append(bend)
        alt = pair_at(side, qs[0, 1:], z, False)[0]
        rows.append([z, *lengths, *bends, route[0].min_gap(route[1], 10), alt[0].min_gap(route[0], 10)])
        for q in qs[[0, 3, 23, 31, 38, 50]]:
            pair = pair_at(side, q[1:], z)[0]
            rows[-1].extend([v.min_gap(c, 10) for c in route for v in pair])
        print(side, z, np.round(rows[-1][:7], 4), "wire to harness", np.min(rows[-1][7:]), flush=True)
    np.savetxt(
        OUT / (side + "-bundles.csv"),
        rows,
        delimiter=",",
        header="lift,L1,L2,R1,R2,bundle_gap,old_left,6poses_x_2bundles_x_2leads",
    )


if __name__ == "__main__":
    for side in ("left", "right"):
        test_all(side)
