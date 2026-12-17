import numpy as np

from iris import Q, blade, pose, tooth, vol
from make import OUT
from motion import shp
from mount import fixed
from shape_base import W, a, turn


def center():
    for g, w in [(0, 0), (-0.15, 0.05), (0.15, 0)]:
        for k in [0, a]:
            vv = np.loadtxt(OUT / f"left-xy-{g}-{w}-{k}.csv", delimiter=",")
            d = np.stack(
                [q[q[:, 2].argmin()] for j in np.unique(vv[:, 0]) if len(q := vv[vv[:, 0] == j])]
            )
            print(
                g,
                k,
                "stop slope",
                d[0],
                "not seated",
                d[d[:, 5] == 0, 0],
                "limits",
                min(d[:, 2]),
                max(d[:, 2]),
            )
            for ang0 in [0, 0.25, 0.5, 1]:
                u = vv[(vv[:, 2] <= ang0) & (vv[:, 5] > 0) & (vv[:, 2] >= -ang0)]
                if len(u):
                    print(ang0, "coverage", max(u[:, 6]))


def angles():
    st, fr, tr, c, p = fixed("left")
    print("web", Q.distance(W), "inset", W.distance(blade.exterior), turn(blade, a).distance(W))
    obs = shp(fr.slice(1.3))
    for t0, sign in [(0, 1), (a, -1)]:

        def find(delta):
            lo = 0
            hi = 3
            for _ in range(22):
                m = (lo + hi) / 2
                test = (
                    turn(tooth, t0 + sign * m).difference(Q).area
                    if delta
                    else turn(blade, t0 - sign * m).intersection(obs).area
                )
                if test > 1e-7:
                    hi = m
                else:
                    lo = m
            return lo

        print("unloaded free", t0, "towards", find(True), "away", find(False))
    print(
        "crown missed wall when thin", max(vol(pose(c, t, dz=0.8), fr) for t in [0, 1, 10, 35, 70, a])
    )
    print("slot backing", [(z, (Q - shp(st.slice(z))).area) for z in np.arange(3.21, 6.0, 0.20)])


if __name__ == "__main__":
    center()
    angles()
