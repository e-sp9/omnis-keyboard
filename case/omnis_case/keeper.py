"""Three rigid seats and common rotary retainers in the cup frame.

Local +Z points from the large ball into the seat. The negative-X end
of the keeper carries the release tongue. Only cup features are handed.
"""

import numpy as np
from manifold3d import Manifold as M
from . import geom as g, rear_seat as rs
from .bezel import C, SEATS as U

O = C + 29 * U
box = g.box


def frame(j):
    n = g.unit([abs(U[j, 0]), 0, U[j, 2]]) if j else U[j]
    x = np.array([0, 1, 0]) if j else np.array([1, 0, 0])
    y = np.cross(n, x)
    rot = np.array([x, y, n]).T
    if j == 2:
        rot[0] *= -1
    if not j:
        rot = rot @ g.rot_z(21)
    return rot, O[j]


def place(m, j):
    return g.move(m, *frame(j))


def local(m, j):
    R, o = frame(j)
    return g.move(m, R.T, -R.T @ o)


def tube(r, z, t, top=None):
    return M.cylinder(t - z, r, r if top is None else top, 128).translate((0, 0, z))


def section(x0, x1, points):
    return g.prism(g.section(points), x0, x1).transform(
        [[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]]
    )


def sector(a, b, r, R, z, t):
    angles = np.radians(np.linspace(a, b, int((b - a) / 3) + 2))
    v = np.stack([np.cos(angles), np.sin(angles)], 1)
    return g.prism(g.section(np.vstack([R * v, r * v[::-1]])), z, t)


TOP = 37.8
F = -0.921
angles = (-139, -54, 54, 139)
D = 53

L = 15.50
H = 1.2
r = 2.60
rad = 3.50


def blade():
    # Broad leaf with return shoulder, chamfered grip and tweezer slot.
    x = -L
    s0 = [(x, -1.36), (x + 0.56, -2.02), (-5.4, -2.02), (-3, -1.27), (-1.93, -1.27)]
    a = g.prism(g.section(s0 + [(x, -y) for x, y in reversed(s0)]), F, F + 0.6)
    a += box(x + 1.77, x + 2.41, -2.02, 2.02, F + 0.5, F + 1.2)
    # Paired cheeks engage an independent axial shoulder at the end of the swing.
    s1 = [
        (-10.45, 2.45),
        (-4.06, 2.45),
        (-4.06, 1.18),
        (-3.86, 1.18),
        (-3.86, 1.99),
        (-4.32, 3.48),
        (-10.18, 3.48),
        (-10.45, 3.21),
    ]
    rail = g.prism(g.section(s1), F, F + 1.20)
    rail += box(-4.5, -3.88, 1.65, 2.70, F, F + 1.20)
    rail += box(-4.28, -3.72, 1.05, 2.08, F, F + 0.6)
    a += rail + rail.mirror((0, 1, 0))
    a -= box(x - 0.2, x + 0.82, -0.52, 0.52, F - 1, F + 2)
    # Thicker base with distributed transition
    a += box(-5.68, -3.93, -1.94, 1.94, F + 0.4, F + 0.8)
    return a


def keeper():
    k = tube(r, F, F + 0.8)
    k += blade()
    for a in angles:
        ear = sector(a - 15.75, a + 15.75, 1.87, rad, F, F + H)
        adv = 0.074
        ramp = tube(2.24 + 1.05 * adv, F, F + H, 3.50 + 1.05 * adv)
        k += (ear ^ ramp) - tube(2.12, F + 0.59, F + 1.42, 2.90)
    for a, z in [
        ((1.352**2 + 0.721**2 - 0.801**2) ** 0.5, -0.1),
        (1.56, 0.2),
        (1.70, 0.4),
        (2.18, 0.6),
    ]:
        k -= tube(a, F + z, 3)
    return g.weld(k)


def cutadd(j):
    # Self-supporting frame around the central fixed socket

    bowl = local(M.sphere(27.98, 192).translate(C), j)
    if not j:
        base = box(-16.85, 11.64, -29.05, -28.13, 5.2, 5.4)
        base += g.loft(
            rs.land(-16.85, 11.64, -29.05, -28.13),
            5.2,
            rs.land(-16.85, 11.64, -31.66, -27.65),
            10.2,
        )
        base += box(-16.85, 11.64, -31.66, -27.65, 10.2, 20.69)
        base += box(-11.64, 11.64, -30, -26.78, 20.41, 26.375) - box(
            -4.36, 4.36, -34, -23, 20.2, 27
        )
        pad = local(base - box(-2.0, 2.0, -33, -25, 13.35, 22), j)
    else:
        pad = box(-18, 6.0, -7.4, 2.4, -0.43, 3.8) - box(-1.82, 1.82, -1.66, 8, -5, 5)
        trim = box(10, 24.43, -19, 9.8, 26.42, 36.4) - box(
            22.05, 26, -20, -2.15, 26, 38
        )
        pad = local(place(pad, j) ^ trim, j)
        pad += local(
            (
                place(box(-11, -1.81, -7.6, 1.1, -0.39, 2.70), j)
                ^ g.prism(
                    g.section(
                        [
                            (16, -13),
                            (22.0, -13),
                            (22.0, -7.0),
                            (24.43, -1.18),
                            (24.43, 0),
                            (16, 0),
                        ]
                    ),
                    27,
                    36.4,
                )
            ),
            j,
        )
        pad += local(
            g.prism(
                g.section(
                    [
                        (23.53, -2.56),
                        (24.00, -2.56),
                        (24.49, -1.04),
                        (24.49, 3.95),
                        (23.53, 3.95),
                    ]
                ),
                27.9,
                31.62,
            ),
            j,
        )
        pad += local(
            g.prism(
                g.section(
                    [
                        (23.3, -3.4),
                        (23.68, -3.4),
                        (24.06, -2.50),
                        (24.06, -1.60),
                        (23.30, -1.60),
                    ]
                ),
                27.98,
                31.42,
            ),
            j,
        )
        pad += local(
            g.prism(
                g.section(
                    [
                        (20.4, -12.4),
                        (22.08, -12.4),
                        (22.08, -6.90),
                        (23.6, -3.4),
                        (23.60, -2.96),
                        (20.4, -2.96),
                    ]
                ),
                31.15,
                34.6,
            ),
            j,
        )
        pad -= local(box(24.05, 25.0, -2.15, 8.0, 29.76, 36.5), j)
    pad = pad - bowl
    pad -= box(-2, 2, -0.5, 8, 1.65, 7)
    # Fully open sector slots. The three short hooks bear on independent flanks.
    cut = tube(2.75, -6, -0.165)
    cut += tube(3.72, -6, 0.704) - tube(2.225, -0.165, 0.73, 2.875)

    cut += section(
        -19, -2.23, [(-2.26, -7), (-2.26, -0.106), (4.05, -0.106), (13, -7)][::-1]
    )
    cut += box(-19, -2.22, 2.2, 18, -7, -0.106)
    cut += box(-19, -4.0, 5.6, 18, -7, 0.56)
    teeth = g.prism(
        g.section([(-13.818, -2.3), (-13.002, -2.3), (-13.002, 2.19), (-13.818, 2.19)]),
        -7,
        0.52,
    )
    cut += teeth
    cut += box(-11.36, -3.53, -3.68, 15, -7, 0.49) - tube(3.72, -8, 2.0)
    cut += box(-4.63, -3.34, -2.72, 4.2, -7, 0.49) - tube(3.55, -8, 2.0)

    cut += box(-4.16, 4.16, 1.76, 6, -6, 0.72) - tube(2.34, -6, 2)
    cut += box(-3.6, 3.6, 2.1, 7, -6, 3.8)
    cut += box(-2.0, 2.0, 1.66, 7, -6, -0.106)

    # Build individual ribs instead of bridging the slots
    add = box(-15.55, -11.52, 2.11, 3.84, -0.106, 1.75)
    add -= teeth
    if j:
        add += box(-15.55, -11.52, 1.0, 2.4, -0.106, 1.76) - teeth
        add = local(place(add, j) ^ box(10, 23, -19, 8, 26.4, 37.72), j)
    else:
        add += box(-15.55, -11.52, 1.55, 2.2, -0.106, 1.46) - teeth
    # center aperture relief r < 2.02. lead away at 45 degrees.
    cone = tube(1.37, -1.95, 2.05, 5.57)
    for a in [-139, -54, 54]:
        if a == -139:
            support = box(-5.61, -1.94, -4.9, -1.51, -1.66, 1.92)
            support -= box(-6, 0, -2.11, 3, -5, 1.38) - tube(4.07, -6, 3)
            support -= box(-6, -3.76, -2.13, 3, -5, 3)
            support -= box(-6, 0, -2.1, 3, -5, 3) ^ g.prism(
                g.section([(-6, -4), (-5, -4), (-1, -1.18), (-1, 4), (-6, 4)]), -7, 5
            )
        elif a == -54:
            support = box(0.3, 4.30, -5.02, -1.86, -1.56, 2.15)
        else:
            support = box(1.27, 5.58, -2.4, 4.55, -1.49, 2.15)
        support -= tube(2.735, -5, 3)
        support -= tube(3.74, -6, 0.715) ^ cone
        for e in angles:
            support -= sector(e - D - 19.1, e - D + 19.1, 1.85, 3.74, -6, 0.715)
        support -= bowl
        if a == 54 and not j:
            support -= g.prism(
                g.section(
                    [
                        (-4, -6),
                        (3.85, -6),
                        (3.85, 1.99),
                        (2.45, 2.54),
                        (0.66, 2.72),
                        (-4, 3.16),
                    ]
                ),
                -6,
                3,
            ).rotate([0, 0, -21])
        if a == 54 and j:
            support -= g.prism(
                g.section([(0, -6), (3.79, -6), (3.79, 1.10), (0.6, 2.78), (0, 4.28)]),
                -6,
                3,
            )
        if j:
            if a < 0:
                support += (
                    box(-5.61, -1.94, -6.24, -4.84, -1.11, 1.74)
                    if a == -139
                    else box(0.3, 4.3, -6.24, -4.9, -1.11, 1.74)
                )
            if a < 0:
                support -= section(
                    -7,
                    7,
                    [
                        (-8, -6),
                        (-2.21, -6),
                        (-2.21, -1.38),
                        (-6.14, -0.40),
                        (-8, -0.16),
                    ],
                )
            support -= local(box(22.05, 29, -17, -2.13, 27.1, 38), j)

        if j:
            support = local(
                place(support, j) ^ box(11, 24.2, -18.5, 9.8, 26.4, 37.80), j
            )
        add += support
    # Retain the native approach to the three contact points.
    if j:
        cut += tube(3.74, -6, 0.711) - tube(1.51, -0.145, 0.73, 3.28)

        cut -= box(-2.74, 2.74, -1.88, 1.72, -0.21, 0.84) ^ tube(
            2.295, -0.21, 0.84, 2.883
        )
        cut += section(
            -3.15,
            3.15,
            [(-3.33, -0.48), (-0.59, -0.48), (-0.59, -0.205), (-3.33, 0.64)],
        ) - box(-1, 1, -3, 0, -3, 3)
        cut += box(-3.85, 3.85, 1.76, 7, -6, 1.46) - tube(2.24, -8, 3)
    else:
        cut += section(
            4.15, 6.25, [(3.65, -6), (3.65, 1.11), (7.9, -2.84), (12, -6)][::-1]
        )
        cut += box(-6.4, -4.02, 5, 14, -7, -0.10)
        cut += section(
            -12.5, -4.1, [(8.6, -8), (8.6, -0.106), (14, -5.3), (14, -8)][::-1]
        )
    if not j:
        cut += box(-12, -4.0, 5.5, 18, -6, 0.71)
        cut ^= section(
            -26,
            26,
            [
                (-13, -9),
                (-13, 5),
                (7.85, 5),
                (7.85, 0.31),
                (10.5, -0.86),
                (12, -2.05),
                (16, -8),
                (16, -9),
            ][::-1],
        ).rotate((0, 0, -21))
        cut -= box(-2.7, 2.7, 3.1, 11, -6, -4)
        cut += local(box(-0.53, 0.53, -30.93, -28.4, 16.49, 19.3), j)
        cut += box(-2.12, 2.12, 1.7, 7, -6, 4).rotate((0, 0, -21)) - tube(2.29, -8, 6)
        cut += box(-18, -2.0, 4.4, 7.8, -7, 0.70).rotate((0, 0, -21))
        cut += section(
            -16.9,
            -3.75,
            [(6, -7), (6, 0.82), (9.08, 0.51), (11.42, -1.78), (13, -7)][::-1],
        ).rotate((0, 0, -21))
        cut += section(
            -6.7, -4.0, [(4, -6), (4, 0.90), (7, 0.70), (10.4, -1.5), (13, -6)][::-1]
        ).rotate((0, 0, -21))
        cut ^= box(-17.3, 15, -10, 18, -7, 7).rotate((0, 0, -21))
        add -= box(-0.68, 0.68, 1.72, 8, -7, 6).rotate((0, 0, -21))

    if j:
        cut -= box(-0.87, 0.87, -2.80, -1.40, 0.455, 1.31) ^ tube(2.2, -0.2, 0.91, 2.92)
        cut -= (
            box(-1.0, 1.0, -2.88, -1.09, -0.21, 0.74)
            ^ tube(1.51, -0.145, 0.73, 3.28)
            ^ tube(2.34, -0.165, 0.73, 2.97)
        )
        cut += section(
            -1.0, 1.0, [(-3.9, -0.68), (-1.55, -0.68), (-1.55, -0.19), (-3.9, 0.68)]
        )
        cut -= box(-0.72, 0.72, -2.51, -1.3, 0.43, 0.86)
        add += section(
            -0.72,
            0.72,
            [
                (-3.155, 0.575),
                (-2.34, 0.38),
                (-1.93, 0.38),
                (-1.93, 1.45),
                (-3.15, 1.45),
            ],
        )
        add -= section(
            -6.2,
            -1.04,
            [(-6.5, -6), (-2.9, -6), (-2.9, -1.06), (-5.6, -0.49), (-6.5, -0.24)],
        )
        add -= local(
            g.prism(
                g.section([(21.0, 29.2), (23, 29.2), (23, 33.1), (20.6, 33.1)]), 1.96, 7
            ).transform([[1, 0, 0, 0], [0, 0, -1, O[1][1]], [0, 1, 0, 0]]),
            j,
        ) ^ box(-6, -1.96, -10, -4.35, -6, -0.59)
    if j:
        web = g.prism(
            g.section(
                [
                    (19, -5.24),
                    (23.17, -5.24),
                    (23.60, -4.23),
                    (23.92, -3.1),
                    (23.92, 3.43),
                    (19, 3.43),
                ]
            ),
            27.98,
            31.63,
        )
        add += local(web, j) - bowl
        cut += local(box(21.80, 27, -20, -16.8, 31.8, 39), j)
    # fixed bracket, hard axial limit at the end of the swing
    shoe = section(
        -10.44,
        -7.74,
        [
            (-5.20, 0.68),
            (-5.20, -1.88),
            (-2.70, -1.88),
            (-2.70, -1.029),
            (-3.68, -1.029),
            (-3.68, 0.96),
        ],
    )
    if j:
        shoe = local(place(shoe, j) ^ box(10, 22.02, -18, 5, 26.46, 36.40), j)
        shoe -= section(-12, -6, [(-6, -5), (-3.5, -5), (-3.5, -2), (-5.5, -1.11)])
    else:
        shoe -= local(box(-20, 6, -40, -22, 1, 6.03), j)
        pad += (
            local(
                g.loft(
                    rs.land(-13, -4, -29.04, -28.49),
                    5.2,
                    rs.land(-13, -4, -31.10, -28.5),
                    7.75,
                ),
                j,
            )
            - bowl
        )
    add -= box(-6.1, -3.48, -3.71, -0.98, -5, 0.515)
    add += shoe
    relief = tube(3.71, -6, 0.70) - tube(1.935, -0.18, 0.73, 2.71)
    relief += tube(2.82, -6, 0.03) - tube(1.925, -7, 2)
    if j:
        relief -= box(-2.24, 2.24, -1.0, 1.81, -0.18, 0.79) ^ tube(
            1.985, -0.185, 0.83, 2.70
        )
        relief -= box(-0.85, 0.85, -3, -1.18, -0.3, 0.75)
    cut += relief
    add -= (
        tube(3.72, -0.165, 0.71)
        - tube(1.84, -0.19, 0.73, 2.70)
        - box(-4, 4, -4, 4, -0.2, 0.32)
        - box(-0.82, 0.82, -3.3, -1.36, -0.1, 1.0)
    )
    if j:
        throat = sector(-107 - 19.3, -107 + 19.3, 2.52, 3.81, -3, -0.36)
        add -= throat
        cut += throat
    # Positive shoulder, parallel to extraction. No inclined ramp in reverse.
    stop = section(
        -14.47,
        -12.31,
        [(2.125, -0.196), (3.64, -0.196), (3.64, 0.92), (2.25, 0.92), (2.194, 0.32)],
    )
    if j:
        # Full-width stop connected to the pad on both sides of the crossbar slot from its first layer.
        stop = section(
            -14.88,
            -11.82,
            [(2.125, -0.146), (3.64, -0.146), (3.64, 0.92), (2.17, 0.92), (2.17, 0.28)],
        )
        cheek = box(-15.45, -11.53, 1.08, 2.31, -0.146, 0.89) - box(
            -13.818, -13.002, 0.6, 2.24, -1, 1
        )
        stop = local(place(stop + cheek, j) ^ box(10, 23, -19, 8, 26.4, 37.72), j)
    add += stop
    if not j:
        # Recess behind the vertical locking face. The stop is strongest nearest the entrance.
        gap = section(
            -14.38, -12.53, [(2.09, 0.108), (2.49, 0.108), (2.49, 0.98), (2.09, 0.98)]
        )
        cut += gap
        add -= gap
        add += box(-14.33, -12.52, 2.134, 3.24, -0.212, 0.108)

    # The two lands over the rails share a lintel. Inside relief allows the release leaf to rise.
    bridge = section(
        -10.48,
        -7.82,
        [
            (-4.32, -2.34),
            (-2.65, -2.34),
            (-1.3, -2.15),
            (3.44, -2.15),
            (3.44, -1.42),
            (2.61, -1.42),
            (2.18, -1.45),
            (-2.15, -1.45),
            (-2.68, -1.035),
            (-3.68, -1.035),
            (-3.68, -0.85),
            (-4.32, -0.85),
        ],
    )
    if j:
        bridge -= section(-12, -6, [(-6, -5), (-3.5, -5), (-3.5, -2), (-5.5, -1.11)])
    # short contact land at the near edge. Twist under end arch before pulling up.
    ledge = -1.159 if j else -1.065
    bridge += section(
        -8.17, -7.37, [(2.52, -1.81), (3.365, -1.81), (3.365, ledge), (2.52, ledge)]
    )
    add += bridge
    if j:
        # Join the low corner of the new lintel to the existing inclined wall before it starts.
        haunch = local(box(19.925, 20.97, -11.55, -8.80, 30.19, 31.06), j) - bowl
        add += haunch
    return cut, pad, add


def lock(m):
    for sign in [-1, 1]:
        # Close the old tool channel with a self supporting inclined anvil, leaving all three contacts.
        guard = g.prism(
            g.section(
                [
                    (1.75, 0.1),
                    (2.9, 0.1),
                    (2.9, 1.9),
                    (0.54, 1.9),
                    (0.54, 1.73),
                    (1.75, 0.52),
                ]
            ),
            -1.14,
            1.14,
        )
        m += (
            guard.transform([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]])
            .translate(O[1])
            .scale((sign, 1, 1))
        )
    for j in range(3):
        cut, pads, add = cutadd(min(j, 1))
        m = ((m + place(pads, j)) - place(cut, j)) + place(add, j)
    return max(g.weld(m).decompose(), key=lambda h: h.volume())


def installed(part, j):
    # Reflect the local symmetry plane where needed to give a proper rotation.
    R, o = frame(j)
    return g.move(part, R @ np.diag([1, np.linalg.det(R), 1]), o)


def assembly(part):
    return g.union_all(installed(part, j) for j in range(3))
