"""First contact with inward steps, allowing radial assembly play."""

import numpy as np
from omnis_a import geom as g

from actual import loaded
from fingertip import sphere
from iris import R, pose, vol
from loadcase import sections
from make import OUT
from mount import fixed
from shape_base import a
from support import axis, load


def displaced(side, t, sign, dx, dy, k=2.4):
    # Project XY corners on the stator staircase, then check both loaded solids.
    offset = (np.r_[dx, dy] @ g.rot_z(t)[:2, :2].T) @ axis
    radius = np.linalg.norm(sections + offset, axis=1)
    # 0.02 allowance for the polygon, brake at the preceding step.
    steps = np.ceil((radius + 0.02 - 32.90) / 0.19)
    depth = 1.2 - 0.2 * (steps - 1)
    T = 0.35 * 5 * sign
    for j in range(16):
        sol = load(side, t, 5, T, 0.35, k=k, ceiling=depth, dx=dx, dy=dy)
        new = sign * sol["moment"] / R
        if abs(new - T) < 0.00005:
            break
        T = new
    return sol


def run(side):
    st, fr, tr, c, p = fixed(side)
    rows = []
    for end, sign in [(0, 1), (a, -1)]:
        cases = np.loadtxt(OUT / f"{side}-xy-0-0-{end}.csv", delimiter=",")
        for j in np.unique(cases[:, 0]):
            row = cases[cases[:, 0] == j][0]
            dx, dy = row[3:5]
            for t, d in [
                (row[1], -sign),
                (row[1], sign),
                (row[1] + sign * 0.04, sign),
                (end + sign * 1.2, sign),
            ]:
                sol = displaced(side, t, d, dx, dy)
                body, leaf = loaded(side, sol)
                tip, _, skin, *_ = sphere(sol, 7, 2.4, leaf)
                tip, body, leaf = [pose(u, t, dx, dy) for u in (tip, body, leaf)]
                rows.append(
                    [
                        end,
                        j,
                        t,
                        d,
                        sol["lower"],
                        sol["moment"],
                        sol["vm"],
                        skin,
                        tip.min_gap(fr, 2),
                        vol(tip, fr),
                        vol(leaf, fr),
                        vol(body, fr),
                        vol(leaf, st),
                        vol(body, st),
                        sol["err"],
                    ]
                )
        q = np.array([r for r in rows if r[0] == end])
        print(
            side,
            end,
            "min",
            q.min(0),
            "max",
            q.max(0),
            "collisions",
            (q[:, 9:14] > 0.00001).sum(0),
            flush=True,
        )
    np.savetxt(
        OUT / (side + "-offset.csv"),
        rows,
        delimiter=",",
        header="end,index,t,sign,release,M,vm,skin,gap,tip,arm,body,arm_st,body_st,residual",
    )


if __name__ == "__main__":
    for side in ["left", "right"]:
        run(side)
