"""Underside AA hatch. All solids use assembly axes until export."""

from functools import cache

import numpy as np
from manifold3d import CrossSection, FillRule, Mesh, triangulate
from manifold3d import Manifold as M

from . import geom as g
from .params import AA_BOLTS as BOLTS
from .params import AA_LEAD, AA_LUG, AA_MOUTH, AA_PILOT, AA_PIVOT
from .params import AA_X as X
from .params import AA_Y as Y
from .params import AA_Z as Z

B = g.box


def CS(pts=()):
    return CrossSection(pts, FillRule.EvenOdd)


def xz(pts, a, b):
    return g.prism(CS([pts]), -b, -a).rotate((90, 0, 0))


def yz(pts, a, b):
    return g.prism(CS([pts]), a, b).rotate((90, 0, 90))


def clean(m):
    return g.weld(m.simplify(1e-5))


def join(ms):
    return g.union_all(ms)


# All coordinates are in left-hand assembled space.
TOP = 28.5
LOW = -26.7


def aperture():
    return CS(
        [
            [
                (3.05, -14.05),
                (15.7, LOW),
                (31.4, LOW),
                (34, -24.1),
                (34, 25.9),
                (31.4, TOP),
                (16.9, TOP),
                (3.05, 14.65),
            ]
        ]
    )


@cache
def leaf():
    m = B(32.28, 33.32, -21, 21, 2, 4.4)
    m += xz(
        [
            (31.285, 3.02),
            (32.28, 2),
            (32.6, 2),
            (32.6, 4.4),
            (32.28, 4.4),
            (31.72, 3.67),
        ],
        -2.25,
        2.25,
    )
    for a in (-23.4, 20):
        m += B(32.28, 33.32, a, a + 3.4, 4.38, 9.6) - B(
            31.9, 32.40, a - 0.02, a + 3.42, 5.31, 9.76
        )
    return clean(m.translate((-0.16, 0, 0)))


@cache
def lid(side=None):
    if side == "left":
        from . import battery_logo
        return battery_logo.engrave(blank_lid())
    return blank_lid()


@cache
def blank_lid():
    skin = g.prism(aperture().offset(-0.36), 0, 1.6)
    # Compensate the rocking clearance at the long left edge.
    skin += g.prism(aperture().offset(-0.24), 0, 1.6) ^ B(2, 3.55, -16, 16, 0, 1.6)
    lid = skin - xz([(1, -0.1), (3.45, -0.1), (3.29, 0.85), (1, 0.85)], -18, 18)
    # rocker wing, single recessed thumb dimple
    lid -= M.cylinder(0.45, 2.8, circular_segments=64).translate((6.85, 0, -0.05))
    # hooks over pivot ledges
    for y in (-20, 20):
        lid += xz(
            [
                (14.45, 1.5),
                (16.15, 1.5),
                (16.15, 5.6),
                (13.77, 5.6),
                (13.77, 4.6),
                (14.45, 3.35),
            ],
            y - 2.7,
            y + 2.7,
        )
    lid += xz(
        [
            (29.10, 1.5),
            (30.24, 1.5),
            (30.27, 2.19),
            (31.80, 4.08),
            (31.80, 4.85),
            (30.82, 5.78),
            (30.42, 5.78),
            (29.52, 4.05),
        ],
        -2.7,
        2.7,
    ).translate((0.12, 0, 0))
    return clean(lid)


def flip(m, angle, dx=0, lift=0):
    o = np.array([14.0, 0, 1.6])
    return m.translate(-o).rotate((0, angle, 0)).translate(o + [dx, 0, -lift])


def chamfer_pillars(raw, side):
    # Remove the unsupported top corners without touching the lock face.
    left = side == "left"
    lim = 23.0 if left else 18.4
    c = 9.15 if left else 16.7
    trimmed = []
    for post in raw.decompose():
        pt = [
            (-10, 12),
            (12 * 1.6 + c, 12),
            (lim * 1.6 + c, lim),
            (60, lim),
            (60, 32),
            (-10, 32),
        ]
        if post.bounding_box()[0] < 70:
            pt = [(58.27 - u, z) for u, z in pt[::-1]]
        trimmed.append(post - xz(pt, -90, -45).rotate((0, 0, 55)))

    return join(trimmed)


def insert(p, lay, m):
    from . import fasteners as b
    from . import fixtures as f

    side = lay.side
    # Relieve ends of registration rib where the baseline slices to a single bead.
    m -= B(0, 2.8, 29.05, 33.5, 5.6, 7.5) + B(0, 2.8, -38.7, -28.95, 5.6, 7.5)
    # Keep the USB bridge continuous below the seam bevel.
    m += B(43.7, 56.3, 43.05, 44.05, 14.4, 15.6)
    m -= B(33.5, 35.9, -26, -18, 5.6, 8.5) + B(33.5, 35.8, 20.6, 30, 5.6, 7.55)
    if side == "right":
        # Blunt only the upper ends of the diamond-shaped locators.
        pins = f.optical_world(p, g.move(b.optical_keys(p), *b.optical_mount(p)))
        m -= pins ^ B(40, 65, -12, 19, 46.8, 50)

    # Clearance behind the rear lip for the board, with a 0.20 mm tape seat.
    m -= B(14.0, 25.0, 36.4, 40.3, 5.60, 7.5)
    # Square off the pointed end of the diagonal registration rib.
    m -= B(7.0, 9.9, 35.95, 37.6, 5.6, 7.5)
    return frame(m) + guides()


def guides():
    # Three rails and the back of the IT-3SP slot locate the board.
    # The low rail clears the J1 lead across both face-up orientations.
    # Extend it past the far edge of the right-hand pad at Y = 38.35.
    return join(
        [
            B(14.15, 15.25, 32, 38.45, 5.5, 7.2),
            B(23.85, 24.95, 32, 40.25, 5.5, 10.2),
            B(17.6, 24.95, 39.15, 40.25, 5.5, 7.2),
            B(14.5, 21.0, -33.55, -32.55, 5.50, 10.6),
        ]
    )


def bore(x, y, z, r, h):
    return M.cylinder(h, r, circular_segments=40).translate((x, y, z))


def pilot_levels(x):
    # Keep the blind ends on whole printed layers, even under the recessed rail.
    return (1.20, 4.55) if x < 10 else (2.00, 5.60)


def pilot(x, y):
    floor, face = pilot_levels(x)
    r = AA_PILOT / 2
    taper = M.cylinder(AA_LEAD, r, AA_MOUTH / 2, 64)
    return (M.cylinder(face - floor, r, circular_segments=64).translate((x, y, floor))
            + taper.translate((x, y, face - AA_LEAD)))


def screw_head(x, y, z):
    return M.cylinder(2.00, 1.9, circular_segments=128).translate((x, y, z))


def screws():
    return join(bore(x, y, z - 5, 1, 5) + screw_head(x, y, z) for x, y, z in BOLTS)


def relief(sign, upper):
    # The eyelet, paired side lances and small centre lance all point into the cell well.
    sy = 30.2 if sign == 1 else -26.8

    def slot(x0, x1, y0, y1, z0, z1):
        ya, yb = sorted((sy - sign * y0, sy - sign * y1))
        return B(x0, x1, ya, yb, z0, z1)

    q = slot(
        19.48,
        22.97,
        -0.32,
        1.47,
        3.27 if not upper else 8.95,
        9.9 if not upper else 15.63,
    )
    if sign == 1:
        q += slot(17.47, 19.72, -0.32, 1.93, 8.1, 10.62)
    r = 3.53 if sign == 1 else 4.79
    q += (
        M.cylinder(3.0, r, circular_segments=64)
        .rotate((-90, 0, 0))
        .translate((X, 28.15 if sign == 1 else -27.3, Z))
    )
    return q


def frame(m):
    m -= g.prism(aperture(), -1, 8)
    # Keep a 0.94 mm web to the nearest weight pocket.
    m -= B(34, 34.41, -13.5, 13.5, 1.7, 5.6)
    # Recess for the continuous rocker spine.
    m -= B(2.56, 16.2, -24.95, 24.95, 4.55, 7.9)
    m -= B(31.45, 34.12, -26.9, -24.45, 5.6, 8.5)
    m -= B(10.25, 16.1, -24.95, 24.95, 2.3, 7.9)
    for y in (-22.46, 22.46):
        m += xz(
            [(31.84, 3.98), (34, 1.82), (34.44, 1.82), (34.44, 4.38), (31.84, 4.38)],
            y - 1.22,
            y + 1.22,
        )
    for x, y, _ in BOLTS:
        m -= pilot(x, y)
    for sign in [1, -1]:
        ya, yb = (28.5, 32.1) if sign > 0 else (-28.65, -25.2)
        block = B(14.9, 31.24, ya, yb, 5.5, 9.15)
        if sign < 0:
            block += yz(
                [
                    (-27.0, 0),
                    (-26.7, 0),
                    (-26.7, 1.95),
                    (-25.2, 3.5),
                    (-25.2, 5.7),
                    (-27.0, 5.7),
                ],
                14.2,
                31.3,
            )

        else:
            block += B(19.2, 23.4, 28.5, 28.75, 3.0, 9.15)
        m += block
        a, b0 = (30.5, 32.1) if sign > 0 else (-28.65, -27.1)
        m += B(15.35, 30.88, a, b0, 5.5, 15.35 if sign > 0 else 15.55)
        m += B(29.15, 30.88, ya, yb, 5.51, 9.15)
        m -= B(
            16.56, 29.15, *((29.97, 30.5) if sign > 0 else (-27.10, -26.57)), 3.3, 18
        )
        m -= B(12.0, 19.4, *((29.96, 30.5) if sign > 0 else (-27.1, -26.56)), 7.54, 18)
        m -= relief(sign, False)
        m -= B(
            19.32, 23.1, *((28.05, 30.25) if sign > 0 else (-26.85, -23.9)), 3.27, 9.5
        )

    m -= B(2.56, 16.56, 24.87, 30.21, 4.55, 5.85)
    m -= B(10.25, 13.06, 24.87, 26.55, 3.16, 8.0)
    # Follow the aperture bevel from the inside. The sloping end of the
    # dam overlaps the matching ramp on the receiver in plan.
    dam = yz(
        [(25.36, 1.9), (28.64, 1.9), (28.64, 9.15), (28.15, 9.15), (25.36, 6.36)],
        15.06,
        16.36,
    )
    dam += B(13.06, 16.36, 25.36, 28.64, 1.9, 4.55)
    edge = -11.60 / np.sqrt(2)
    m += dam ^ xz(
        [(edge - 4, 1.9), (edge, 1.9), (edge + 4, 5.9), (edge + 4, 10), (edge - 4, 10)],
        20,
        35,
    ).rotate((0, 0, -45))
    # Close the space behind the negative corbel from the fixed side of
    # the terminal slot. The spring plate can still drop in from above.
    m += xz([(16.7, 15.2), (30.88, 15.2), (30.88, 20.8), (21.4, 20.8)], -28.65, -27.1)
    return clean(m)


def arch():
    # Extruded tunnel printed standing on rear edge. The inside crease is the cell pivot.
    # Slope at the short (press) end forms the travel stop.
    def ring(y, zz):
        prof = [
            (14.15, 6.3),
            (14.15, 13.1),
            ((zz + 4.6) / 1.192, zz + 1.1),
            (33.85, zz + 1.1),
            (33.85, 5.6),
            (31.55, 5.6),
            (31.55, zz),
            ((zz + 5.4) / 1.192, zz),
            (16.05, 13.73),
            (16.05, 9.35),
            (16.05, 6.3),
        ]
        return [(u, y, z) for u, z in prof]

    # use closed sections instead of hull to preserve the channel
    rows = [ring(*a) for a in [(-26.57, 21.50), AA_PIVOT, (29.97, 16.6)]]

    faces = []
    n = len(rows[0])
    for i in range(2):
        for j in range(n):
            u = i * n + j
            v = i * n + (j + 1) % n
            faces.extend([[u, v, u + n], [v, v + n, u + n]])
    for idx in (0, 2):
        for tri in triangulate([np.array(rows[idx])[:, [0, 2]]]):
            # The two end caps point in opposite directions along Y.
            faces.append((tri if idx == 2 else tri[::-1]) + idx * n)
    m = M(Mesh(np.vstack(rows).astype("f"), np.asarray(faces, dtype="uint32")))
    return m


def marks():
    def stroke(a, b, x, end):
        return yz([(a, 4.22), (b - 0.33, 4.22), (b, 4.55), (b, 4.6), (a, 4.6)], x, end)

    return (
        stroke(12.4, 13.6, 6.2, 10.6)
        + stroke(10.8, 15.2, 7.8, 9)
        + stroke(-13.6, -12.4, 6.2, 10.6)
    )


@cache
def roof():
    m = arch() - B(13, 16.4, 28.22, 30.5, 4, 9.55) - B(13, 16.4, -27, -24.97, 4, 9.55)
    # Upper end shields and positive polarisation stop. The halves close around unmodified tabs.
    m += B(15.55, 32, 28.5, 29.97, 9.55, 16.97)
    m -= relief(1, True)
    # Carry the lance clearance through the whole guard. Closing it with
    # a wafer here would start an unsupported spiral on the seventh layer.
    m -= B(19.48, 22.97, 28.3, 30.2, 8.9, 15.63)
    # Grow the spring guard inward from both walls and the roof.
    m += g.prism(
        CS([[(15.8, -22.45), (18.65, -25.3), (18.65, -27.1), (15.8, -27.1)]]),
        9.55,
        15.7,
    )
    m += g.prism(
        CS([[(31.8, -22.45), (28.95, -25.3), (28.95, -27.1), (31.8, -27.1)]]),
        9.55,
        20.0,
    )
    m += yz(
        [(-23.3, 20.2), (-27.1, 16.4), (-27.1, 22.1), (-23.3, 20.5)], 18.6, 31.8
    ) ^ xz([(15, 12), (32, 12), (32, 23), (22.7, 23)], -28, -22)
    m += g.prism(
        CS([[(15.8, -21.8), (16.1, -21.8), (21.4, -27.1), (15.8, -27.1)]]), 13.4, 20.5
    ) ^ xz(
        [
            (15.5, 13),
            (18.65, 13),
            (18.65, 15.63),
            (22, 15.63),
            (22, 21),
            (21.5, 21),
            (15.5, 13.65),
        ],
        -28,
        -21,
    )
    # Trim all three slopes on one plane clear of the uncut spring tab.
    m -= B(12, 35, -28, -26.55, 0, 25)
    # Hinge spine and left rail.
    m += yz(
        [(-24.6, 5.35), (24.6, 5.35), (24.6, 5.6), (21.6, 8.6), (-24.6, 8.6)],
        10.9,
        15.95,
    )
    m += B(2.8, 15.95, -24.6, 29.97, 4.55, 5.60) - B(14.58, 16.5, 28.19, 30.2, 4, 7)

    m += xz(
        [(10.8, 4.7), (14, 1.6), (15.95, 1.6), (15.95, 5.6), (10.8, 5.6)], -16.8, 16.8
    ) ^ yz([(-17, 0), (12, 0), (17, 5), (17, 7), (-17, 7)], 10, 16)
    m += B(10.9, 12.75, -24.55, 26.9, 2.84, 5.56) ^ yz(
        [(-25, 2), (23.2, 2), (27, 5.8), (27, 7), (-25, 7)], 10, 16
    )
    for y in [-20, 20]:
        m -= B(12.75, 17.15, y - 3.04, y + 3.04, 1, 5.98)
        m += xz(
            [(12.25, 2.40), (14.40, 2.40), (14.34, 3.00), (14.16, 3.40), (12.25, 3.40)],
            y - 2.85,
            y + 2.85,
        )
        m += B(10.9, 12.75, y - 2.85, y + 2.85, 2.75, 4.6)
    for x, y, z in BOLTS:
        if x < 10:
            m += yz(
                [(y - 2.65, 5.54), (y + 3.6, 5.54), (y + 2.30, z), (y - 2.65, z)],
                3.6,
                10.75,
            )
        else:
            m += B(31.55, 39.1, y - 2.52, y + 2.52, 5.6, z)
            if y < 0:
                m += M.batch_hull(
                    [
                        B(31.55, 39.1, y + 2.45, y + 2.5, 5.6, z),
                        B(31.55, 33.85, y + 7.7, y + 7.75, 5.6, z),
                    ]
                )
        if x > 10 and y > 0:
            m += M.batch_hull(
                [
                    B(31.55, 39.1, y + 2.42, y + 2.52, 5.6, z),
                    B(31.55, 33.85, 29.91, 29.97, 5.6, z),
                ]
            )
        # Point the tops of transverse holes along the build axis (-Y).
        m -= bore(x, y, 3, 1.18, 9)
        m -= g.prism(
            CS([[(x - 0.95, y - 0.72), (x + 0.95, y - 0.72), (x, y - 1.92)]]), 3, 12
        )
    for y in (-21.7, 21.7):
        m += B(31.22, 34.08, y - 2.9, y + 2.9, 5.60, 10.8)
        m -= g.prism(
            CS(
                [
                    [
                        (32.09, y + 1.93),
                        (33.20, y + 1.93),
                        (33.20, y - 1.93),
                        (32.645, y - 2.485),
                        (32.09, y - 1.93),
                    ]
                ]
            ),
            4.3,
            9.82,
        )
    m -= B(37.10, 40, -12.16, -8, 5.35, 5.96)
    m -= g.prism(
        CS([[(34.17, 33), (34.17, 28.17), (35.55, 26.79), (40, 23.42), (40, 33)]]), 4, 9
    )
    # Raised legends on the protected face, outside the contact patch.
    m += marks()
    # Pass the insulated positive solder joint during vertical installation.
    m -= g.prism(
        CS([[(10.5, 30.2), (10.5, 29.56), (16.1, 23.96), (16.1, 30.2)]]), 4, 6.1
    )
    m += yz(
        [(24.25, 5.35), (27.17, 5.35), (27.17, 5.6), (25.37, 7.4), (24.25, 7.4)],
        10.9,
        15.95,
    ) ^ g.prism(CS([[(10.5, 29.56), (16.1, 23.96), (10.5, 23.96)]]), 5, 8)
    m -= yz([(28.23, 9.57), (24.91, 6.25), (24.91, 5.6), (28.23, 5.6)], 14, 16.1)
    m -= g.prism(
        CS([[(13.6, 26.8), (16.1, 26.8), (16.1, 23.15), (13.6, 25.65)]]), 5.52, 7.8
    )
    m += yz(
        [(23.96, 5.45), (28.35, 9.84), (28.35, 10.14), (23.96, 10.14)], 14.15, 16.05
    )
    # Chamfer the entering edges of the pivot ledges and their recesses.
    for y in (-20, 20):
        m -= g.prism(CS([[(12.75, y + 2.85), (14.6, y + 2.85), (14.6, y + 1.0)]]), 1, 4)
        m -= yz(
            [(y - 3.04, 5.98), (y - 7.55, 1.47), (y - 7.55, 1), (y - 3.04, 1)],
            12.75,
            16.1,
        )
        m -= yz(
            [(y + 3.0, 2.99), (y + 2.3, 2.29), (y + 2.3, 1.8), (y + 3.0, 1.8)],
            10.8,
            14.5,
        )
    # The supply and return loops run on the cell side of this fence.
    # Printed from +Y, its leading edge rises at 45 degrees.
    m += yz(
        [(-20, 17.4), (22.0, 17.4), (22.0, 17.7), (4.0, 35.7), (-20, 35.7)],
        33.12,
        34.08,
    )
    return max(clean(m).decompose(), key=lambda v: v.volume())


def cell(d, l, t=1.0):
    return M.cylinder(l - t, d / 2, circular_segments=96).rotate((-90, 0, 0)).translate(
        (X, Y - l, Z)
    ) + M.cylinder(t, 2.75, circular_segments=64).rotate((-90, 0, 0)).translate(
        (X, Y - t, Z)
    )


Y0, Z0 = AA_PIVOT
A = 23.8


def pos(a, l, r, shift):
    t = np.radians(a)
    # contact line of the cylinder and ramp. Shoulder just clears the positive guard.
    py = min(
        28.16 - (l - 1) * np.cos(t) - r * np.sin(t),
        28.16 - l * np.cos(t) - 2.75 * np.sin(t),
    )
    if a == 0:
        py = Y - l - shift
    pz = Z0 - r / np.cos(t) - (py - Y0) * np.tan(t)
    return np.array([X, py, pz])


def place(m, d, l, a, shift=0.84, run=0):
    t = np.radians(a)
    return (
        m.translate((-X, l - Y, -Z))
        .rotate((-a, 0, 0))
        .translate(pos(a, l, d / 2, shift) + [0, run * np.cos(t), -run * np.sin(t)])
    )


def motion(d, l):
    for f in np.linspace(0, 0.84, 8):
        yield 0, f, 0
    for a in np.linspace(0.25, A, 92):
        yield a, 0.84, 0
    for t in np.arange(0.5, 58, 0.5):
        yield A, 0.84, t


def pin(y, r, l):
    return (
        M.cylinder(l, r, circular_segments=60).rotate((-90, 0, 0)).translate((X, y, Z))
    )


def real_plate(side):
    # Local profile (width from tab end along X, depth into well along Y, height Z)
    # IT-3SP / IT-3SM, uncut lances and eyelets (Takachi dimension drawings).
    length = 12.0 if side == 1 else 12.1
    profile = g.rect(X - 7 + length / 2, Z, length - 2, 10).offset(
        1, circular_segments=40
    )
    plate = g.prism(profile, -0.30, 0).rotate((90, 0, 0))
    tab = B(X - 11.5, X - 6.5, 0, 0.30, Z - 1.5, Z + 1.5)

    def cyl(x, r):
        return (
            M.cylinder(0.7, r, circular_segments=48)
            .rotate((-90, 0, 0))
            .translate((x, -0.2, Z))
        )

    tab += cyl(X - 11.5, 1.5) ^ B(9, 14, 0, 0.3, 6, 13)
    plate += tab - cyl(X - 11.5, 0.55)
    for sign in [-1, 1]:
        tri = xz(
            [(X - 4, Z + sign * 6.05), (X - 4, Z + sign * 4), (X - 1, Z + sign * 6.05)],
            -0.02,
            0.33,
        )
        plate -= tri
        tongue = xz(
            [(X - 4, Z + sign * 6), (X - 4, Z + sign * 4), (X - 1.25, Z + sign * 6)],
            -1.3,
            0.4,
        )
        plate += tongue ^ yz_lance()
    if side == 1:
        plate -= B(X - 6.02, X - 4.65, -0.1, 0.38, Z - 1.0, Z + 1.0)
        plate += g.prism(
            CS(
                [
                    [
                        (X - 4.37, 0.03),
                        (X - 5.88, -0.70),
                        (X - 6, -0.428),
                        (X - 4.89, 0.09),
                        (X - 4.32, 0.09),
                    ]
                ]
            ),
            Z - 1,
            Z + 1,
        )
        # Formed boss with R0.5 edge and conical draw to diameter 6.5.
        R = 1.799
        pts = (
            [(0, -1.2), (R, -1.2)]
            + [
                (R + 0.5 * np.sin(t), -0.7 - 0.5 * np.cos(t))
                for t in np.linspace(0.03, 0.765, 10)
            ]
            + [(3.25, 0), (3.26, 0.055), (0, 0.055)]
        )
        plate += M.revolve(CS([pts]), 64).rotate((-90, 0, 0)).translate((X, 0, Z))
    if side < 0:
        plate = plate.mirror((0, 1, 0))
    return clean(plate.translate((0, 30.2 if side > 0 else -26.8, 0)))


def yz_lance():
    return g.prism(
        CS(
            [
                [
                    (X - 4.1, 0.12),
                    (X - 4.1, 0.3),
                    (X - 3.88, 0.275),
                    (X - 1.13, -0.925),
                    (X - 1.25, -1.2),
                    (X - 4, 0),
                ]
            ]
        ),
        0,
        18,
    )


@cache
def contacts():
    return dict(plus=real_plate(1), minus=real_plate(-1))


def lug_xy(side, ref):
    # KiCad offsets relative to board centre, Y down. The common assembly
    # frame is reflected in X at export on the right, cancelling the X
    # sign change from the physical half turn of this face-up board.
    dx, dy = {"J1": (-2, 1.175), "J2": (2.41, -1.985), "F1": (1.295, 0.77)}[ref]
    return 19.55 + dx, 35.675 + {"left": -dy, "right": dy}[side]


def lug(side):
    w, d, h = AA_LUG
    x, y = lug_xy(side, "F1")
    return B(15.55, 15.55 + w, 32.5, 32.5 + d, 5.8, 5.8 + h) + B(
        x - 0.875, x + 0.875, y - 1.675, y + 1.675, 7.4, 8.55
    )


@cache
def coupon():
    return frame(B(0.60, 40.25, -34.5, 41.2, 0, 5.6)) + guides()


def printpart(k, v, r):
    if k == "roof":
        v = v.rotate((-90, 0, 0))
    if k == "leaf":
        v = v.rotate((0, 90, 0))
    if r:
        v = v.mirror((1, 0, 0))
    return clean(v.translate((0, 0, -v.bounding_box()[2])))


def print_set():
    return {
        f"{side}_battery_{k}": printpart(k, v, side == "right")
        for side in ("left", "right")
        for k, v in (("roof", roof()), ("leaf", leaf()), ("cap", lid(side)))
    }


def gauge(m):
    # The AA dummy is printed vertically, standing on the flat negative end.
    return m.rotate((-90, 0, 0)).translate((X, Y - 50.5, Z))
