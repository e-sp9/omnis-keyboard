import numpy as np
from shapely.affinity import rotate, scale, translate
from shapely.geometry import Point

from actual import loaded
from fingertip import follow, rr, sphere
from iris import F, Q, pose, vol
from make import OUT
from mount import fixed
from shape_base import W, a, ang, turn


def check(side):
    st, fr, tr, c, p = fixed(side)
    for l in [5.95, 6.15, 6.35, 6.55]:
        end = translate(rotate(scale(Point(0, 0).buffer(1, quad_segs=80), 6.8, l), ang), *F)
        print("width", l, "web", (end | turn(end, a) | Q).distance(W))
    for end, d in [(0, -1), (a, 1)]:
        cases = np.loadtxt(OUT / f"{side}-xy-0-0-{end}.csv", delimiter=",")
        seats = np.array([cases[cases[:, 0] == i][0] for i in np.unique(cases[:, 0])])
        for k in [rr - 0.25, rr, 2.40]:
            arr = []
            for t in np.unique(seats[:, 1]):
                sol = follow(side, t, d, 0.35, k)
                body, leaf = loaded(side, sol)
                for r in [6, 7]:
                    hand, n, f, v0, z0, corr = sphere(sol, r, k, leaf)
                    for j, deg, dq, dx, dy, fits, cover in seats[seats[:, 1] == t]:
                        tip = pose(hand, t, dx, dy)
                        paddle = pose(leaf, t, dx, dy)
                        door = pose(body, t, dx, dy)
                        arr.append(
                            [
                                j,
                                deg,
                                dx,
                                dy,
                                r,
                                f,
                                v0,
                                sol["moment"],
                                sol["lower"],
                                tip.min_gap(fr, 1),
                                vol(tip, fr),
                                vol(door, fr),
                                vol(paddle, fr),
                                vol(paddle, st),
                            ]
                        )
            v = np.array(arr)
            np.savetxt(
                OUT / f"{side}-end-{end}-{k:.3f}.csv",
                v,
                header="id,t,dx,dy,r,mu_skin,offset,M,Z,gap,wall,door,paddle,seat",
                delimiter=",",
            )
            for r in [6, 7]:
                z = v[v[:, 4] == r]
                print(
                    side,
                    end,
                    k,
                    r,
                    "count,minimum z,minimum gap,maximum skin,M,wall,door,paddle,seat",
                    sum(z[:, 10] > 1e-6),
                    min(z[:, 8]),
                    min(z[:, 9]),
                    np.max(z[:, [5, 7, 10, 11, 12, 13]], 0),
                    flush=True,
                )


if __name__ == "__main__":
    for side in ["left", "right"]:
        check(side)
