import numpy as np
from omnis_a.toolpaths import inside_section
from shapely import contains_xy, union_all
from shapely.geometry import box

from foundation import AX
from iris import F, blade
from mount import fixed
from shape_base import AY, a, turn

pull = union_all(
    [
        box(lo, AY + l, hi, AY + u)
        for lo, hi, l, u in [
            (9.9, 13.7, -9.5, 9.5),
            (13.7, 18.85, -17.25, 17.25),
            (18.85, 30.95, -14.1, -9.5),
            (18.85, 30.95, 9.5, 14.1),
            (30.95, 33.55, -10.48, -9.5),
            (30.95, 33.55, 9.5, 10.48),
            (33.55, 35.65, -10.48, 10.48),
        ]
    ]
)


def run(n, pitch, E, h, extra, relief=0, side="left"):
    st, fr, tr, door, p = fixed(side)
    xx, yy = np.mgrid[1:50:pitch, -44:32:pitch]
    xy = np.c_[xx.flatten(), yy.flatten()]
    xy = xy[inside_section(xy, door.slice(1.5)) & (xy[:, 1] < 28.35)]
    # include whole drive end, ignore the detent as a support
    u, v = xy.T
    band = contains_xy(pull, u, v)
    pet = (u > 13.45) & (u < 15.4) & (np.abs(v - AY) < 17.25)
    aa = (abs(u - AX) < 7.25) & (abs(v - AY) < 25)
    inside = inside_section(xy, st.slice(2.405))
    outside = inside_section(xy, fr.slice(0.74))
    mask = np.zeros(len(xy), bool)
    if relief:
        q = union_all([turn(pull, -t) for t in np.arange(0, a + 0.25, 0.5)]).buffer(0.95)
        mask = contains_xy(q, u, v)
        print(
            "relief area",
            q.intersection(blade).area,
            blade.area,
            "inner lands",
            sum(inside & mask) / sum(inside),
        )
    loc = h - relief * mask
    U = (u - 25) / 24
    V = (v + 6) / 38

    def basis(i, j):
        def pw(X, k, d, L):
            return 0 * X if k < d else np.prod([float(k - c) / L for c in range(d)]) * X ** (k - d)

        return np.array(
            [pw(U, q, i, 24) * pw(V, r, j, 38) for q in range(n + 1) for r in range(n + 1 - q)]
        ).T

    H = basis(0, 0)
    X, Y, Z = basis(2, 0), basis(0, 2), basis(1, 1)
    nu = 0.35
    D = E * loc**3 / (12 * (1 - nu**2))
    K = pitch**2 * (
        (X.T * D) @ X
        + (Y.T * D) @ Y
        + nu * ((X.T * D) @ Y + (Y.T * D) @ X)
        + 2 * (1 - nu) * (Z.T * D) @ Z
    )
    A = np.vstack([H[inside], -H[outside]])
    limit = np.r_[0.4 + extra + relief * mask[inside], np.zeros(outside.sum())]
    k = 140 * pitch**2
    print(
        "case",
        side,
        n,
        pitch,
        E,
        h,
        extra,
        relief,
        "x y N maxZ pull PET AA-gap outside-desk stress_MPa support_N residual",
    )
    for i, j in [
        (24.45, AY),
        (16.9, AY - 26.4),
        (31.8, AY - 26.4),
        (16.9, AY + 26.4),
        (31.8, AY + 26.4),
        (5, AY),
        (15, AY),
        (35, AY),
        (24, AY + 12),
        F,
    ]:
        patch = np.hypot(u - i, v - j) < 3
        for force in [5, -5]:
            f = force * H[patch].mean(axis=0)
            c = np.zeros(len(f))

            def energy(c):
                l = np.maximum(A @ c - limit, 0)
                return 0.5 * c @ K @ c - c @ f + 0.5 * k * (l @ l)

            for step in range(180):
                delta = A @ c - limit
                active = A[delta >= 0]
                contact = k * np.maximum(delta, 0)
                grad = K @ c - f + contact @ A
                if np.linalg.norm(grad) < 1e-6:
                    break
                dc = np.linalg.solve(K + k * active.T @ active + 1e-10 * np.eye(len(c)), -grad)
                alpha = 1
                while alpha > 1e-13 and energy(c + alpha * dc) > energy(c) + 1e-4 * alpha * dc @ grad:
                    alpha *= 0.5
                c += alpha * dc
            w = H @ c
            face = 2 + w - mask * relief
            Xc, Yc, Zc = X @ c, Y @ c, Z @ c
            stress = (
                E
                * loc
                / (2 * (1 - nu**2))
                * (abs((1 + nu) * (Xc + Yc) / 2) + (1 - nu) * np.hypot((Xc - Yc) / 2, Zc))
            )
            print(
                *np.round(
                    [
                        i,
                        j,
                        force,
                        max(face),
                        max(face[band]),
                        max(face[pet]),
                        min(11.19 - np.sqrt(7.25**2 - (u[aa] - AX) ** 2) - face[aa]),
                        2.6 + w.min() - (0.1 if h == 1 else 0),
                        stress.max(),
                        contact.sum(),
                        np.linalg.norm(grad),
                    ],
                    5,
                )
            )


if __name__ == "__main__":
    for side in ["left", "right"]:
        run(9, 0.65, 2680, 1.2, 0, side=side)
    run(7, 0.8, 2680, 1.2, 0)
    run(10, 0.55, 1345, 1.0, 0.25)
    run(9, 0.65, 2680, 1.2, 0, 0.4)
