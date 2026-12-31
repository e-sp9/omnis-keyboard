"""Rear ceramic bearing seats, mirrored about the optical opening."""

import numpy as np
from manifold3d import Manifold as M
from . import geom as g
from .geom import box
from .params import REAR_SEAT_Z

TOP = 36.4
LAND_X, LAND_Z = -0.36, 0.60
H0 = 28.2 - REAR_SEAT_Z
TIP = -0.30
INSERT = g.unit([1.0, 0.0, 0.88])


def loft(section, zs):
    return g.union_all(g.loft(section(a), a, section(b), b) for a, b in zip(zs, zs[1:]))


def land(x0, x1, y0, y1):
    return g.rect((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0)


def rib(center):
    # Follow the 03b posts and the lower gusset with a continuous curved
    # section. The outer taper starts inside the existing printed ring.
    heights = [22, 25, 26.375, 26.8, 27.1, 27.4, 27.8, 28.2, 28.8, 29.4, 32, 34, 36.4]
    widths = [25.78, 25.45, 25.1, 24.6, 23.98, 23.23, 22.85, 22.58, 22.285, 22.16, 22.15, 22.15, 22.15]

    def section(z):
        x = np.interp(z, heights, widths)
        upper = 9.4 + np.clip((z - 25) * 0.6, 0, 0.6) - 0.55 * max(0, z - 34)
        t = np.interp(z, [27, 28.2, 29.4, 32, 34, 36.4], [0.4, 0.39, 0.44, 0.44, 0.44, 0.44])
        end = min(24.60, x + 5 * t, 23.4 + max(0, 34 - z) * 0.16)
        x0 = np.interp(z, [22, 26, 30, 33, 36.4], [20, 17, 13.8, 13.8, 13.8])
        return g.section([(x0, -8), (x, -8), (end, -3), (24.60, 1), (24.60, upper), (x0, upper)])

    def wing(z):
        x = np.interp(z, heights, widths)
        # Taper the lower edge away from the post while the case is
        # still tilted above its guides during assembly.
        x -= np.clip((z - 29.4) / 2.6, 0, 1) * 0.40
        return land(max(13.8, 20 - 0.75 * (z - 22)), x, -19, -8)

    m = loft(section, heights) + loft(wing, heights)

    def butt(z):
        x = np.interp(
            z, [22, 26.38, 26.5, 27, 27.45, 27.9, 28.6], [26.4, 26.4, 26.18, 25.84, 25.47, 24.77, 24.46]
        )
        y = np.interp(z, [22, 26.38, 26.5, 27, 27.45, 27.9, 28.6], [7, 7, 1.75, 0.24, -1.43, -3.13, -4])
        return g.section(
            [
                (22, -5.4),
                (min(x, 24.05 + max(0, 27.8 - z) * 1.3), -5.4),
                (x, min(y - 0.1, -2.5)),
                (x, y),
                (22, y),
            ]
        )

    m += loft(butt, [22, 26.38, 26.5, 27, 27.45, 27.65])
    m += box(24.15, 26.4, 1.6, 2.99, 22, 26.375)
    m -= loft(
        lambda z: g.section([(22.05, -7.99), (33, -7.99), (33, 3), (22.05 + 11 * 0.46, 3)]).translate(
            (np.interp(z, [28, 30, 33, 36.4], [0.9, 0.1, -0.37, -0.84]), 0)
        ),
        [28, 30, 33, 36.4],
    ) ^ box(22.05, 32, -10, 4, 28, 37)
    m ^= M.cylinder(8, 27.50, 33.7, 192).translate((0, 0, 22)) + box(0, 33, -20, 14, 29.9, 39)
    m += box(26.58, 27.46, 1.7, 2.88, 20.2, 22.1) + g.loft(
        land(26.58, 27.46, 1.7, 2.88), 21.8, land(25.93, 26.9, 1.7, 2.88), 22.75
    )
    # Bridge the ear relief and widen the root below the shoulder.
    m += g.loft(land(26.73, 27.86, 1.7, 3), 19.6, land(25.86, 27.27, 1.7, 3), 23.4)
    m += g.loft(land(25.86, 27.27, 1.7, 3), 23.4, land(25.25, 26.4, 1.7, 3), 24.7)
    m += box(23.3, 24.75, 0.25, 6, 25.9, 27.8)
    m -= M.sphere(27.99, 192).translate(center)
    # Keep the top end of the oblique ear clear of the sphere, including
    # the rounded closing bead at the tip of the ear.
    m -= loft(lambda z: land(12, 25.64 - 0.86 * (z - 22), 6.8, 11), [21, 27.8])
    # Continue the bowl with a tangent cone as the sphere flattens.
    m -= M.cylinder(5, 20.55, 15.70, 192).translate((0, 0, 31.65))
    # Carry the outboard toe of each spring into the shell.
    m += g.loft(land(23.55, 23.83, -4.25, -3.15), 27.5, land(23.55, 24.35, -4.25, -3.15), 28.2)
    return m


def arm(center, seat):
    X, Y, Z = center + 29 * seat
    origin = (X, Y, Z)
    web = rib(center)
    m = web - box(24.75, 28, 1.98, 9, 26.38, 26.76)

    # The grooves go through the thin part of the shell. Close each
    # opening progressively from the central spine as the bowl widens.
    def wall(z):
        back = np.interp(
            z, [-6.4, -5.9, -5.3, -4, -3, -2, -1, -0.4], [6.1, 5.8, 5.45, 4.43, 3.69, 2.9, 2.0, 1.8]
        )
        return land(-7, back, -3.56, 3.56)

    slot = loft(wall, [H0, -5.3, -4, -3, -2, -1, -0.4, 3.0])

    # Carry the floor into the bowl wall at its root. Taper the extra
    # width away before the insertion path reaches the bearing surface.
    def face(z):
        x = np.interp(
            z,
            [H0, -4, -3, -2, -1.5, -1.15, -0.9, -0.6, -0.3, 0],
            [4.30, 3.00, 2.30, 1.72, 1.50, 1.2, 1.2, 1.68, 1.74, 1.66],
        )
        half = np.interp(z, [H0, -3], [0.68, 0.56])
        return land(x, 6, -half, half)

    floor = loft(face, [H0, -4, -3, -2, -1.5, -1.15, -0.9, -0.6, -0.3, 0, 3])

    # Cut both slots to the exterior, with continuous inclined shoulders.
    for sign, start in [(-1, 30.0), (1, 29.85)]:
        profile = g.section([(0.54, 28.2), (3.56, 28.2), (3.56, start + 3.35), (0.54, start)])
        cut = g.prism(profile, 20.5, 26).transform([[0, 0, 1, 0], [sign, 0, 0, Y], [0, 1, 0, 0]])
        m -= cut
    m -= slot.translate(origin)
    m += floor.translate(origin) ^ web

    # Both shoulder edges touch above the equator. The slope leaves
    # the previous full-height bead outside the sphere as well.
    def top(z):
        x = LAND_X
        r2 = 1.5**2 - LAND_Z**2
        y = np.sqrt(r2 - x * x)

        def line(t):
            return (r2 - t * x) / y + max(0, LAND_Z - z) * 1.01

        a = np.interp(z, [-1.2, 0.85], [1.095, -0.94])
        return g.section([(a, line(a)), (1.9, line(1.9)), (1.9, 4.9), (a, 4.9)])

    roof = loft(top, [-2.4, -1.2, LAND_Z, 0.85, TOP - Z])
    m += (roof + roof.mirror((0, 1, 0))).translate(origin) ^ web
    # pin travels through an open groove
    m -= box(X + 0.04, X + 2.06, Y - 0.66, Y + 0.66, Z + 0.30, Z + 2.6)

    def bevel(z):
        b = np.interp(z, [29, 30, 30.65, 31, 32, 33, 34], [5.89, 5.20, 5.20, 5.08, 4.63, 3.84, 3.25])
        return land(X + b, 27, Y - 4.9, Y + 4.95)

    m -= loft(bevel, [29, 30, 32, 33, 34, 36.5])

    tine = loft(blade, [H0 - 0.08, H0, -5, -4, -3, -2, -1.25, -1, TIP])
    m += (tine + tine.mirror((0, 1, 0))).translate(origin)
    # Clip the lower outboard corner of the spring root to clear the foot.
    m -= g.prism(g.section([(23.70, -4.9), (27, -4.9), (27, -3.0), (24.76, -3.0)]), 27.3, 37)
    return g.weld(m)


# Keep the root wide and taper both faces along the tilted insertion path.
def blade(z):
    x = np.interp(z, [H0, -5, -4, -3, -2, -1, TIP], [4.45, 3.51, 2.68, 1.82, 0.91, -0.06, -0.69])
    t = np.interp(z, [H0, -5, -4, -3, -2, -1, TIP], [0.95, 1.16, 1.29, 1.30, 1.27, 1.08, 0.91])
    w = np.interp(z, [H0, -3, TIP], [3.16, 2.84, 2.18])
    a = np.interp(z, [H0, -1.25, TIP], [1.02, 1.42, 1.330])
    c = np.interp(z, [-1, TIP], [0.15, 0.38])
    return g.section(
        [(x, a + 0.12), (x + 0.24, a), (x + t - c, a), (x + t, a + c * 0.48), (x + t, w), (x, w)]
    )
