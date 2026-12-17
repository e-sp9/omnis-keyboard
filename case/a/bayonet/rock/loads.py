"""Small-deflection Ritz screening model, N and mm. No tensile stops."""

from math import cos, radians, sin

import numpy as np
from omnis_a.toolpaths import inside_section

from .audit import fixed, write
from .model import (
    AX,
    AY,
    LEG,
    LIP,
    PLANE,
    SEAM,
    SKIN,
    TRACKS,
    H,
    R,
    X,
    Y,
    assembly,
)


def stiffness(e=2680, b=8.4, t=1.2, L=21):
    return e * b * t**3 / (4 * L**3)


def screen(side, order, pitch, E=2680, h=SKIN - H, gap=0, lost=-1):
    seat, _, _, cap, _ = fixed(side)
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
    # Retain the full width of the printed rocking stop only. Exclude
    # isolated ear footprints when integrating the reinforcing rib.
    from .model import HALF, arc, rotate

    web = rotate(arc(27.7, 31.6, -11, 11, 1.9, 3.0), -8)
    reinforced = inside_section(xy * [1, flip], web.slice(2.90))
    rim = arc(26.7, 32, 46, 135, 1.9, 2.3) + arc(26.7, 32, -149, -87, 1.9, 2.3)
    local = h + reinforced + 0.30 * inside_section(xy * [1, flip], rim.slice(2.2))
    D = D * (local / h) ** 3
    K = pitch**2 * (
        (X2.T * D) @ X2
        + (Y2.T * D) @ Y2
        + nu * ((X2.T * D) @ Y2 + (Y2.T * D) @ X2)
        + 2 * (1 - nu) * (Z2.T * D) @ Z2
    )

    def radial(a, r):
        return np.array([cos(radians(a)), flip * sin(radians(a))]) * r

    radii = np.array([(a + b) / 2 for _, a, b, _ in TRACKS])
    widths = np.array([b - a - 2 * (LEG + c) for _, a, b, c in TRACKS])
    arm = np.deg2rad([6.7, 6.7, 4.2, 6.7, 6.7, 6.7]) * radii
    span = np.minimum(2.30, radii * radians(2 * HALF - 0.72))
    bosses = basis(np.array([radial(a, r) for (a, *_), r in zip(TRACKS, radii)]))
    stops = inside_section(xy + [X, Y], seat.slice(PLANE + 0.01))
    skid = inside_section(xy * [1, flip], cap.slice(2.59))
    stops &= ~inside_section(xy * [1, flip], cap.slice(2.61))
    C0 = np.vstack((-bosses, B0[stops]))
    limits = np.r_[
        np.full(len(TRACKS), 0.4 + gap),
        np.where(skid[stops], 0, PLANE - SKIN - local[stops] + h) + gap,
    ]
    kk = stiffness(E, widths, 1.2 - gap * 0.4, arm)
    if lost >= 0:
        kk[lost] = 0
    k = np.r_[kk, np.full(stops.sum(), 150 * pitch**2)]
    G = np.full(len(xy), -1 * 0.00560 * 9.81 / len(xy))

    def solve(name, force):
        f = force @ B0
        u = np.zeros(len(powers))

        def energy(u):
            return (
                0.5 * u @ K @ u
                - u @ f
                + 0.5 * (k @ np.maximum(C0 @ u - limits, 0) ** 2)
            )

        for step in range(120):
            delta = C0 @ u - limits
            active = delta >= 0
            contact = k * np.maximum(delta, 0)
            gradient = K @ u - f + contact @ C0
            if np.linalg.norm(gradient) < 1e-6:
                break
            A = C0[active]
            move = np.linalg.solve(
                K + A.T @ (k[active, None] * A) + 1.0e-9 * np.eye(len(u)), -gradient
            )
            alpha = 1
            while alpha > 1.0e-14 and energy(u + move * alpha) > energy(
                u
            ) + 0.0001 * alpha * (move @ gradient):
                alpha *= 0.5
            u += move * alpha
        disp = B0 @ u
        mask = ((xy[:, 0] + X > AX - 7.4) & (xy[:, 0] + X < 41.8)) & (
            np.abs(xy[:, 1]) < 18
        )
        x, y, z = X2 @ u, Y2 @ u, Z2 @ u
        stress = (
            E
            * local
            / (2 * (1 - nu**2))
            * (np.abs((1 + nu) * (x + y) / 2) + (1 - nu) * np.hypot((x - y) / 2, z))
        )
        # Closed storage. Evaluate displacement along the actual folded handle and AA strip.
        packed = xy + [X, Y]
        ab = np.abs(packed[:, 1] - AY)
        tape = (ab < 17.25) & (packed[:, 0] > 15.25) & (packed[:, 0] < 23.55)
        cylinder = (ab < 25) & (abs(packed[:, 0] - AX) < 7.25)
        return {
            "band_gap": 3.065 - 2.0 - max(disp[tape]),
            "aa_gap": min(
                10.59
                - np.sqrt(7.25**2 - (packed[cylinder, 0] - AX) ** 2)
                - 2.0
                - disp[cylinder]
            ),
            "case": name,
            "residual": np.linalg.norm(gradient),
            "desk": 1.6 + LIP + H + min(disp),
            "desk_with_stack": 1.6 + LIP + H + min(disp) - 0.3,
            "max_in": max(disp),
            "max_at_tab": max(disp[mask]),
            "at_shoulders": (bosses @ u).tolist(),
            "reactions": contact[: len(TRACKS)].tolist(),
            "pressure": (contact[: len(TRACKS)] / (widths * span)).tolist(),
            "root_stress": max(
                contact[: len(TRACKS)] * 6 * arm / (widths * (1.2 - gap * 0.4) ** 2)
            ),
            "leg_Z": max(contact[: len(TRACKS)] / (LEG * span)),
            "strain": max(stress) / E,
            "face_stress": max(stress),
        }

    def push(a, r, f):
        patch = np.linalg.norm(xy - radial(a, r), axis=1) < 3
        return f * patch / patch.sum()

    out = [
        solve("gravity", G),
        solve("inverted", -G),
        solve("centre_in", G + push(0, 0, 5)),
        solve("centre_out", G + push(0, 0, -5)),
    ]
    for a in range(0, 360, 10):
        for key, n, other in [("in", 5, 0), ("out", -5, 0), ("couple", 5, -5)]:
            out.append(
                solve(key + str(a), G + push(a, 30, n) + push(a + 180, 30, other))
            )
    return {
        "angle_sweep": [
            [q["case"], q["desk"], q["band_gap"], q["aa_gap"]] for q in out[4:]
        ],
        "out10": next(r for r in out if r["case"] == "out10"),
        "mesh": [order, pitch, E, h, gap, lost],
        "max_residual": max(q["residual"] for q in out),
        "centre": out[:4],
        "by_case": {
            case: {
                k: func(
                    [q for q in out[4:] if q["case"].startswith(case)],
                    key=lambda v: v[k],
                )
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
    data = {}
    for side in assembly.SIDES:
        data[side] = []
        for args in [
            (6, 1.5),
            (8, 1),
            (8, 1, 1345, 1.0, 0.25),
            *((8, 1, 2000, 1.2, 0, k) for k in range(len(TRACKS))),
        ]:
            q = screen(side, *args)
            data[side].append(q)
            print(
                side,
                args,
                q["max_residual"],
                q["by_case"]["out"]["desk"]["desk"],
                q["by_case"]["in"]["band_gap"]["band_gap"],
                flush=True,
            )
            write("loads", data)
