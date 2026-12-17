"""Small-deflection Ritz screening model, N and mm. No tensile stops."""

import json
from math import cos, radians, sin

import numpy as np

from omnis_a.toolpaths import inside_section

from .audit import rigid
from .model import (
    ANGLES,
    AX,
    PLANE,
    SEAM,
    H,
    R,
    X,
    Y,
    assembly,
)
from .produce import OUT


def stiffness(e=2680, b=8.4, t=1.2, L=21):
    return e * b * t**3 / (4 * L**3)


def screen(side, order, pitch, E=2680, h=1.8, gap=0):
    tray_part, _, _, _, fixed, cap = rigid(side)
    radius = R - SEAM
    i = np.arange(-radius, radius + 0.01, pitch)
    x, y = np.meshgrid(i, i)
    xy = np.c_[x.flatten(), y.flatten()]
    xy = xy[np.linalg.norm(xy, axis=1) < radius]
    powers = [(a, b) for a in range(order + 1) for b in range(order + 1 - a)]

    def basis(points, i=0, j=0):
        x, y = points.T / radius

        def power(x, k, d):
            if k < d:
                return np.zeros_like(x)
            return np.prod([float(k - p) / radius for p in range(d)]) * x ** (k - d)

        return np.array([power(x, u, i) * power(y, v, j) for u, v in powers]).T

    # Integrate plate energy at the same points used to test actual stops.
    B0 = basis(xy)
    X2, Y2, Z2 = basis(xy, 2), basis(xy, 0, 2), basis(xy, 1, 1)
    nu = 0.35
    D = E * h**3 / (12 * (1 - nu**2))
    K = D * pitch**2 * (X2.T @ X2 + Y2.T @ Y2 + nu * (X2.T @ Y2 + Y2.T @ X2) + 2 * (1 - nu) * Z2.T @ Z2)
    flip = 1 if side == "left" else -1

    def radial(a, r):
        return np.array([cos(radians(a)), flip * sin(radians(a))]) * r

    bosses = basis(np.array([radial(a, 27.60) for a in ANGLES]))
    top = basis(np.array([radial(-20, 8)]))
    stops = inside_section(xy + [X, Y], fixed.slice(PLANE + 0.01))
    raised = cap.slice(2.41)
    stops &= ~inside_section(xy * [1, flip], raised)
    # Springs use the mid-span of the actual 3.70 x 1.40 shoulders. The
    # free length is the arc from the root (-6.2 degrees) to the centre.
    arm = radians(6.2) * 27.60
    kk = stiffness(E, 3.7, 1.4, arm)
    C0 = np.vstack((-bosses, top, B0[stops]))
    limits = np.r_[np.full(3, gap), -0.4 + gap, np.full(stops.sum(), 1.2 + gap)]
    k = np.r_[
        np.full(3, kk), stiffness(E, L=29 - 8 * cos(radians(20))), np.full(stops.sum(), 150 * pitch**2)
    ]
    G = np.full(len(xy), -0.00771 * 9.81 / len(xy))

    def solve(name, force):
        f = force @ B0
        u = np.zeros(len(powers))

        def energy(u):
            return 0.5 * u @ K @ u - u @ f + 0.5 * (k @ np.maximum(C0 @ u - limits, 0) ** 2)

        for step in range(120):
            delta = C0 @ u - limits
            active = delta >= 0
            contact = k * np.maximum(delta, 0)
            gradient = K @ u - f + contact @ C0
            if np.linalg.norm(gradient) < 1e-6:
                break
            A = C0[active]
            move = np.linalg.solve(K + A.T @ (k[active, None] * A) + 1.0e-9 * np.eye(len(u)), -gradient)
            alpha = 1
            while alpha > 1.0e-14 and energy(u + move * alpha) > energy(u) + 0.0001 * alpha * (
                move @ gradient
            ):
                alpha *= 0.5
            u += move * alpha
        disp = B0 @ u
        mask = (np.abs(xy[:, 0] + X - AX) < 2) & (np.abs(xy[:, 1]) < 18)
        x, y, z = X2 @ u, Y2 @ u, Z2 @ u
        stress = (
            E
            * h
            / (2 * (1 - nu**2))
            * (np.abs((1 + nu) * (x + y) / 2) + (1 - nu) * np.hypot((x - y) / 2, z))
        )
        return dict(
            case=name,
            residual=np.linalg.norm(gradient),
            desk=1.6 + H + min(disp),
            max_in=max(disp),
            max_at_tab=max(disp[mask]),
            at_shoulders=(bosses @ u).tolist(),
            reactions=contact[:4].tolist(),
            root_stress=max(contact[:3]) * 6 * arm / (3.7 * 1.4**2),
            face_stress=max(stress),
        )

    def push(a, r, f):
        patch = np.linalg.norm(xy - radial(a, r), axis=1) < 3
        return f * patch / patch.sum()

    out = [
        solve("gravity", G),
        solve("centre_in", G + push(0, 0, 5)),
        solve("centre_out", G + push(0, 0, -5)),
    ]
    for a in range(0, 360, 10):
        for key, n, other in [("in", 5, 0), ("out", -5, 0), ("couple", 5, -5)]:
            out.append(solve(key + str(a), G + push(a, 30, n) + push(a + 180, 30, other)))
    return dict(
        mesh=[order, pitch, E, h, gap],
        max_residual=max(q["residual"] for q in out),
        centre=out[:3],
        by_case={
            case: {
                k: func([q for q in out if q["case"].startswith(case)], key=lambda v: v[k])
                for k, func in [
                    ("desk", min),
                    ("max_at_tab", max),
                    ("root_stress", max),
                    ("face_stress", max),
                ]
            }
            for case in ["in", "out", "couple"]
        },
    )


if __name__ == "__main__":
    records = {}
    for side in assembly.SIDES:
        cases = []
        for args in [(6, 1.5), (8, 1.0), (8, 1.0, 2550, 1.6, 0.25)]:
            q = screen(side, *args)
            cases.append(q)
            print(
                side,
                args,
                q["max_residual"],
                [v["desk"] for v in q["centre"]],
                [[r[n][n] for n in r] for r in q["by_case"].values()],
                flush=True,
            )
        records[side] = cases
        (OUT / "loads.json").write_text(json.dumps(records, indent=2))
