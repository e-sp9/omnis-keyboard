import numpy as np
from manifold3d import Manifold as M

from actual import form, loaded
from iris import F, R, er, et, polar, pose, vol
from make import OUT
from mount import fixed
from shape_base import a, x, y
from support import load

# physical contact on two symmetric locations of dish lip. At contact v=k, radial offset ±sqrt(rr²-k²)
# Root of (u²/A²+(v-v0)²/r²) restricted to u²+v²=rr² has v=v0/(1-r²/A²)
# Parameterize torsion moment independently of normal-only hypothesis.
rr = np.sqrt(7.05**2 - 6.21**2)


def normal(r, k):
    A = r + 2
    v0 = k * (1 - r * r / A**2)
    dz = np.sqrt(r * r * (1 - (rr**2 - k**2) / A**2) - (k - v0) ** 2)
    return v0, dz, (k - v0) / dz


def follow(side, t, sgn, mu, k):
    T = mu * 5
    for _ in range(20):
        sol = load(side, t, 5, sgn * T, mu, k=k)
        if abs(T - sol["moment"] / R) < 0.00005:
            break
        T = sol["moment"] / R
    return sol


def sphere(sol, r, k, leaf):
    # rigid orientation, local tangent frame of flexed head.
    d = 1 if sol["T"] > 0 else -1
    v0, dz, n = normal(r, k)
    A = r + 2
    rot = form(sol)
    points = rot(np.array([np.r_[F, 0.0], np.r_[F + er, 0.0], np.r_[F + et, 0.0]]), True)
    O, u, v = points[0], points[1] - points[0], points[2] - points[0]
    u /= np.linalg.norm(u)
    v -= np.dot(u, v) * u
    v /= np.linalg.norm(v)
    w = np.cross(v, u)
    M0 = M.sphere(1, 104).scale((A, r, r)).transform(np.c_[np.c_[u, -v, w], O + v * d * v0 - w * dz])
    lo = -0.08
    hi = 0.08
    for _ in range(11):
        mid = (lo + hi) / 2
        if vol(M0.translate(w * mid), leaf) > 1.0e-6:
            hi = mid
        else:
            lo = mid
    Fneed = sol["T"] * np.r_[et, 0.0] + np.array([0.0, 0.0, 5])
    N = n * v * d + w
    N /= np.linalg.norm(N)
    fr = np.linalg.norm(Fneed - (Fneed @ N) * N) / (Fneed @ N)
    return M0.translate(w * lo), n, fr, v0, dz, lo


def test(side):
    st, fr, tr, c, p = fixed(side)
    rows = []
    for k in [rr - 0.25, rr]:
        for d in [1, -1]:
            for mu in [0.2, 0.35]:
                for t in [0, 0.6, 4, 9.55, 9.625, 9.70, 15.9, 28, 35, 50, 65, 70.85, a]:
                    sol = follow(side, t, d, mu, k)
                    body, arm = loaded(side, sol)
                    for r in [7, 6]:
                        obj, n, f, y0, z0, corr = sphere(sol, r, k, arm)
                        tip = pose(obj, t)
                        gaps = [tip.min_gap(fr, 2)]
                        hits = [vol(tip, fr)]
                        for e in [0.355, 0.705]:
                            rot = [
                                tip.translate((*(e * (polar(1, m) - [x, y])), 0))
                                for m in range(0, 360, 30)
                            ]
                            gaps.append(min(q.min_gap(fr, 2) for q in rot))
                            hits.append(max(vol(q, fr) for q in rot))
                        rows.append(
                            [
                                k,
                                d,
                                mu,
                                t,
                                r,
                                n,
                                f,
                                y0,
                                z0,
                                corr,
                                sol["moment"],
                                sol["lower"],
                                sol["vm"],
                                abs(R * sol["T"]) - sol["moment"],
                                vol(obj, body),
                                vol(obj, arm),
                                vol(pose(arm, t), st),
                                vol(pose(arm, t), fr),
                                *gaps,
                                *hits,
                            ]
                        )
        v = np.array([z for z in rows if z[0] == k])
        print(side, k, "min", v.min(0), "max", v.max(0), flush=True)
        for r in [7, 6]:
            for mu in [0.2, 0.35]:
                q = v[(v[:, 2] == mu) & (v[:, 4] == r)]
                print(
                    side,
                    k,
                    r,
                    mu,
                    "n,friction,offset,wall,over,biased",
                    q[0, 5],
                    q[:, 6].max(),
                    q[0, 7],
                    q[:, 18].min(),
                    q[:, 21].max(),
                    q[:, 22].max(),
                    q[:, 23].max(),
                    flush=True,
                )
    np.savetxt(
        OUT / f"{side}-lip.csv",
        rows,
        delimiter=",",
        header="k,sign,mu,t,r,n,skin,v0,dz,corr,M,clearance,vm,err,body,touch,roof,frame,g0,g355,g705,v0,v355,v705",
    )


if __name__ == "__main__":
    for side in ["left", "right"]:
        test(side)
