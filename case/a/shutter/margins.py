import numpy as np

from actual import hand, loaded
from iris import polar, pose, vol
from make import OUT
from mount import fixed
from shape_base import a, x, y
from support import drag, load


def travel(side):
    st, fr, tr, c, p = fixed(side)
    sol0 = []
    for s in [-1, 1]:
        for t in [0, 0.5, 9.625, 15.96, 34, 50, 70.95, a]:
            for mu in [0.20, 0.35]:
                case = drag(side, t, 5, s, mu)
                ab, leaf = loaded(side, case)
                # ellipsoid one fixed approach depth adjusted for true contact, near or away on bore
                for r in [6, 7]:
                    l = 0
                    h = 0.5
                    for _ in range(11):
                        v = (l + h) / 2
                        if vol(hand(case, r, True, v), leaf) > 1.0e-6:
                            l = v
                        else:
                            h = v
                    u = pose(hand(case, r, True, h), t)
                    gaps = []
                    over = []
                    for dx in [0, 0.355, 0.705]:
                        hits = (
                            [
                                u.translate((*(dx * (polar(1, k) - [x, y])), 0))
                                for k in np.arange(0, 360, 30)
                            ]
                            if dx
                            else [u]
                        )
                        gaps.append(min(q.min_gap(fr, 2) for q in hits))
                        over.append(max(vol(q, fr) for q in hits))
                    sol0.append([s, t, mu, r, h, *gaps, *over])
    print("ell pressure", side, np.min(sol0, 0), np.max(sol0, 0))
    np.savetxt(
        OUT / (side + "-wide.csv"),
        sol0,
        delimiter=",",
        header="sign,t,mu,r,withdraw,centre,min355,min705,v0,v355,v705",
    )
    for end, s in [(0, 1), (a, -1)]:
        rows = []
        stop = 0.588 if not end else 0.404
        for t in [end, end - s * stop, end + s * 0.65]:
            for n in np.r_[np.arange(0.01, 0.61, 0.01), 1.0, 2.0, 3.0, 4.0, 5.0]:
                state = load(side, t, n, 0, 0.2)
                bb, ar = loaded(side, state)
                rows.append(
                    [
                        t,
                        n,
                        state["lower"],
                        state["upper"],
                        vol(pose(ar, t), fr),
                        vol(pose(ar, t), st),
                        vol(bb, ar),
                        vol(pose(bb, t), fr),
                    ]
                )
        print("release", side, end, next(q for q in rows if q[2] > 0), np.max(rows, 0))
        np.savetxt(
            OUT / f"{side}-press-{end}.csv",
            rows,
            delimiter=",",
            header="deg,z,low,top,frame,seat,self,doorFrame",
        )


if __name__ == "__main__":
    for s in ["left", "right"]:
        travel(s)
