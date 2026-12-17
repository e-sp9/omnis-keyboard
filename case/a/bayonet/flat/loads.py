"""Small-deflection Ritz screening model, N and mm. No tensile stops."""

import json
from math import cos, radians, sin

import numpy as np

from omnis_a.toolpaths import inside_section

from .audit import rigid
from .model import (
    ANGLES,
    AUX,
    AX,
    AY,
    PLANE,
    PRESS,
    SEAM,
    H,
    R,
    X,
    Y,
    assembly,
)
from .produce import OUT
from .spring import DELTA, EDGE, XC, beam


def stiffness(e=2680, b=8.4, t=1.2, L=21):
    return e * b * t**3 / (4 * L**3)


def screen(side, order, pitch, E=2680, h=1.8, gap=0, loss=(1, 1), inverted=False):
    _tray_part, _, _, _, fixed, cap = rigid(side)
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
    flip = 1 if side == "left" else -1
    # The two shallow relieved arcs behind the spring roots are one layer thinner.
    skin = inside_section(xy * [1, flip], cap.slice(2.39))
    D = D * np.where(skin, 1, ((h - 0.2) / h) ** 3)
    K = pitch**2 * (
        (X2.T * D) @ X2
        + (Y2.T * D) @ Y2
        + nu * ((X2.T * D) @ Y2 + (Y2.T * D) @ X2)
        + 2 * (1 - nu) * (Z2.T * D) @ Z2
    )

    def radial(a, r):
        return np.array([cos(radians(a)), flip * sin(radians(a))]) * r

    bosses = basis(np.array([radial(a, 27.60) for a in ANGLES] + [radial(AUX, 29.3)]))
    top = basis(np.array([[XC, EDGE], [XC, -EDGE], [17, 0]]))
    stops = inside_section(xy + [X, Y], fixed.slice(PLANE + 0.01))
    raised = cap.slice(2.41)
    stops &= skin
    stops &= ~inside_section(xy * [1, flip], raised)
    # Springs use the mid-span of the actual 5.16 x 1.40 shoulders. The
    # free length is the arc from the root (-4.6 degrees) to the centre.
    arm = radians(4.6) * 27.60
    kk = stiffness(E, 5.16, 1.4, arm)
    C0 = np.vstack((-bosses, top, B0[stops]))
    limits = np.r_[
        np.full(4, gap), np.full(2, -DELTA + gap), -0.4 + gap, np.full(stops.sum(), PRESS + gap)
    ]
    k = np.r_[
        np.full(3, kk),
        stiffness(E, 1.8, 1.4, radians(4.6) * 29.3),
        np.asarray(loss[:2]) / beam(E, t=0.8 - (1.8 - h)).sum(),
        stiffness(E, 3.6, 0.8 - (1.8 - h), 20) * (min(loss) if len(loss) == 2 else loss[-1]),
        np.full(stops.sum(), 150 * pitch**2),
    ]
    G = np.full(len(xy), (-1 if not inverted else 1) * 0.00763 * 9.81 / len(xy))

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
        mask = ((xy[:, 0] + X > AX - 7.4) & (xy[:, 0] + X < 41.8)) & (np.abs(xy[:, 1]) < 18)
        x, y, z = X2 @ u, Y2 @ u, Z2 @ u
        stress = (
            E
            * h
            / (2 * (1 - nu**2))
            * (np.abs((1 + nu) * (x + y) / 2) + (1 - nu) * np.hypot((x - y) / 2, z))
        )
        # Closed storage. Evaluate displacement along the actual folded handle and AA strip.
        packed = xy + [X, Y]
        ab = np.abs(packed[:, 1] - AY)
        tape = (
            ((ab < 17.8) & (packed[:, 0] >= 27.6) & (packed[:, 0] <= 31.6))
            | ((ab <= 4.9) & (packed[:, 0] > 31) & (packed[:, 0] < 41.8))
            | ((ab >= 14.2) & (ab <= 17.8) & (packed[:, 0] > 17.4) & (packed[:, 0] < 31.6))
        )
        cylinder = (ab < 25) & (abs(packed[:, 0] - AX) < 7.25)
        return {
            "band_gap": 4.015 - 2.4 - max(disp[tape]),
            "aa_gap": min(
                11.49 - np.sqrt(7.25**2 - (packed[cylinder, 0] - AX) ** 2) - 2.4 - disp[cylinder]
            ),
            "case": name,
            "residual": np.linalg.norm(gradient),
            "desk": 1.6 + H + min(disp),
            "max_in": max(disp),
            "max_at_tab": max(disp[mask]),
            "at_shoulders": (bosses @ u).tolist(),
            "reactions": contact[:7].tolist(),
            "root_stress": max(
                max(contact[:3]) * 6 * arm / (5.16 * 1.4**2),
                contact[3] * 6 * radians(4.6) * 29.3 / (1.8 * 1.4**2),
            ),
            "face_stress": max(stress),
        }

    def push(a, r, f):
        patch = np.linalg.norm(xy - radial(a, r), axis=1) < 3
        return f * patch / patch.sum()

    if inverted:
        return solve("bottom_up", G)
    out = [
        solve("gravity", G),
        solve("centre_in", G + push(0, 0, 5)),
        solve("centre_out", G + push(0, 0, -5)),
    ]
    for a in range(0, 360, 10):
        for key, n, other in [("in", 5, 0), ("out", -5, 0), ("couple", 5, -5)]:
            out.append(solve(key + str(a), G + push(a, 30, n) + push(a + 180, 30, other)))
    return {
        "mesh": [order, pitch, E, h, gap],
        "max_residual": max(q["residual"] for q in out),
        "centre": out[:3],
        "by_case": {
            case: {
                k: func([q for q in out if q["case"].startswith(case)], key=lambda v: v[k])
                for k, func in [
                    ("desk", min),
                    ("max_at_tab", max),
                    ("root_stress", max),
                    ("face_stress", max),
                    ("band_gap", min),
                    ("aa_gap", min),
                ]
            }
            for case in ["in", "out", "couple"]
        },
    }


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
        records[side + "_inverted"] = [
            screen(side, 8, 1.0, loss=p, inverted=True)
            for p in [
                (1, 1),
                (0.5, 0.5),
                (0.25, 0.25),
                (0.1, 0.1),
                (1, 0, 1),
                (0, 0),
                (0, 0, 1),
                (0.1, 0.1, 1),
            ]
        ]
        (OUT / "loads.json").write_text(json.dumps(records, indent=2))
