from functools import lru_cache

import numpy as np
import shapely as sh
from scipy.optimize import linprog, minimize
from shapely.affinity import translate

from iris import R, er, et, root
from loadcase import Spec, edge, nom, sections, strong, support, weak
from make import OUT
from motion import shp
from mount import fixed
from shape_base import a, turn, x, y
from zdrive import H, L, pieces

axis = np.array([er, et]).T


def hcoords(q):
    return (sh.get_coordinates(q.convex_hull.simplify(0.01))[:-1] - [x, y]) @ axis


@lru_cache(None)
def surfaces(side):
    st, fr, tr, c, p = fixed(side)
    return shp(fr.slice(0.74)), shp(st.slice(2.41)), shp(pieces(side)[0].slice(1.46))


@lru_cache(400)
def lands(side, t, dx=0, dy=0):
    fr, st, rig = surfaces(side)
    return [hcoords(turn(translate(v, -dx, -dy), -t) & rig) for v in [st, fr]]


def system(side, t, s, dx=0, dy=0):
    # unknowns blade z, tilts and endpoint elastic deflection, rotation, twist
    top, btm = lands(side, t, dx, dy)

    def rows(uv):
        return np.c_[np.ones(len(uv)), uv[:, 0] - R, uv[:, 1]]

    sta = rows(top)
    fra = rows(btm)
    plane = np.r_[sta, -fra]
    A = np.vstack((np.c_[plane, np.zeros_like(plane)], np.c_[support, support]))
    b0 = np.r_[np.full(len(sta), s.gap), np.zeros(len(fra)), np.full(len(support), s.gap + s.depth)]
    hz = np.r_[top, btm, sections]
    return A, b0, hz, len(sta), len(fra)


def limit(side, t, s):
    A, b0, hz, i, j = system(side, t, s)
    # upper bound on lowest tooth corner, rigid incl. tilt
    f = linprog(
        [0, 0, 0, -1],
        A_ub=np.r_[np.c_[A[:, :3], np.zeros(len(A))], np.c_[-edge, np.ones(len(edge))]],
        b_ub=np.r_[b0, np.zeros(len(edge))],
        bounds=(None, None),
        method="highs",
    )
    return -f.fun, f.x


def load(side, t, Fz, T, mu, s=nom, detail=False, k=None, ceiling=None, dx=0, dy=0):
    A, rhs, hz, i, j = system(side, t, s, dx, dy)
    if ceiling is not None:
        rhs[i + j :] = s.gap + ceiling
    scaling = np.zeros((6, 6))
    scaling[:3, :3] = np.diag([1.0, 0.04, 0.04])
    scaling[3:, 3:] = np.linalg.cholesky(s.C)
    U = A @ scaling
    e = np.sign(T)
    # twist at fingertip, with friction from each contact
    f0 = np.array(
        [Fz, 0, T * (s.h / 2 + 0.80) + (T * (s.radius - s.dish) if k is None else np.sign(T) * Fz * k)]
    )
    fric = np.zeros(6)
    rho = np.linalg.norm(hz, axis=1)
    unit = hz / rho[:, None]
    dirs = np.c_[-unit[:, 1], unit[:, 0]]
    for _ in range(15):
        f = scaling.T @ (np.tile(f0, 2) + fric)
        st = minimize(
            lambda v: 0.5 * v[3:] @ v[3:] - v @ f,
            np.zeros(6),
            jac=lambda v: np.r_[np.zeros(3), v[3:]] - f,
            method="SLSQP",
            constraints=[dict(type="ineq", fun=lambda v: rhs - U @ v, jac=lambda v: -U)],
            options=dict(ftol=1e-10),
        )
        assert max(U @ st.x - rhs) < 1e-6, st
        l = st.multipliers
        z = np.ones(len(l)) * s.h / 2
        z[i : i + j] *= -1
        fp = l * (-e * mu)
        mo = -np.c_[z * fp, z * fp] * dirs
        fr = np.r_[0, mo.sum(0), 0, mo[i + j :].sum(0)]
        if np.linalg.norm(fric - fr) < 1e-5:
            break
        fric = fr
    q = scaling @ st.x
    tor = slice(i + j, None)
    Q = q[:3] + q[3:]
    res = np.linalg.solve(s.C, q[3:])
    sy = max(abs(res[0] * L + res[1]), abs(res[0] * (L - H) + res[1])) * 6 / (s.w * s.h**2)
    tau = 3 * abs(res[2]) / (s.w * s.h**2 * (1 - 0.63 * s.h / s.w))
    # resultant on paddle, its lateral bend and yaw
    frbar = fp[tor, None] * dirs[tor]
    mroot = T * L + sum((sections[:, 0] - root) * frbar[:, 1] - sections[:, 1] * frbar[:, 0])
    lateral = 6 * abs(mroot) / s.h / s.w**2
    yforce = T + sum(frbar[:, 1])
    yaw = s.C[:2, :2] @ np.array([yforce, mroot - L * yforce]) * (s.h / s.w) ** 2
    shaft = np.linalg.norm(np.array([0, T]) + fp @ dirs)
    mass = 0.031
    moment = mu * (l @ rho + 2.5 * (shaft + mass) + 1.1) + 1.1
    if detail:
        print("supports", np.c_[hz, l][l > 1e-6], q, Q)
    return dict(
        moment=moment,
        lower=min(edge @ Q) - s.rise + s.wear,
        upper=max(edge @ Q) - s.rise + s.wear,
        deflect=Q[0],
        rear=sum(l[tor]),
        front=sum(l[i : i + j]),
        peak=max(l),
        vm=np.hypot(sy + lateral, np.sqrt(3) * tau),
        stress=sy,
        tau=tau,
        lat=lateral,
        q=q,
        res=res,
        yaw=yaw,
        shaft=shaft,
        T=T,
        ratio=T / Fz,
        success=st.success,
        err=np.linalg.norm(U.T @ l + np.r_[np.zeros(3), st.x[3:]] - f),
    )


def drag(side, t, Fz, sgn, mu, s=nom):
    T = mu * Fz
    for i in range(14):
        a0 = load(side, t, Fz, T * sgn, mu, s)
        new = a0["moment"] / R
        if abs(T - new) < 0.0001:
            break
        T = new
    a0["iterations"] = i
    return a0


def grid(side):
    print(
        "rigid",
        side,
        [(k, limit(side, k, nom)) for k in [0, 0.65, 2, 5, a - 5, a - 2, a - 0.65, a]],
        flush=True,
    )
    for s, name in [
        (nom, "nom"),
        (weak, "weak"),
        (strong, "strong"),
        (Spec(1345, 1.0, 6.1), "soft"),
        (Spec(3200, 1.4, 6.7), "stiff"),
    ]:
        for mu in [0.2, 0.35]:
            vv = []
            for t in np.r_[np.linspace(0, a, 16), 0.65, 2, a - 2, a - 0.65]:
                for sign in [-1, 1]:
                    info = drag(side, t, 5, sign, mu, s)
                    vals = {k: v for k, v in info.items() if np.isscalar(v)}
                    vv.append([t, sign, *vals.values(), *info["q"], *info["yaw"]])
            head = ["t", "sign", *vals, "b0", "bx", "by", "delta", "slope", "twist", "slide", "yaw"]
            arr = np.array(vv)
            print(
                side,
                name,
                mu,
                {
                    k: np.round([min(z), max(z)], 5).tolist()
                    for k, z in zip(head, arr.T)
                    if k
                    in (
                        "moment",
                        "lower",
                        "upper",
                        "deflect",
                        "front",
                        "vm",
                        "err",
                        "iterations",
                        "slide",
                        "yaw",
                        "b0",
                        "bx",
                        "by",
                    )
                },
                flush=True,
            )
            np.savetxt(OUT / f"{side}-{name}-{mu}.csv", arr, delimiter=",", header=",".join(head))


if __name__ == "__main__":
    for side in ["left", "right"]:
        grid(side)
