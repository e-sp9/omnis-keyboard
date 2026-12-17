"""B8. All dimensions in mm. z=0 on the new underside, x before mirroring."""

from math import cos, radians, sin

import numpy as np
from manifold3d import Manifold as M

from omnis_a import assembly, fasteners, fixtures, pcb, shell
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P

REV = "B8"
X, Y = 34.65, -1.35
AX, AY = P.aa_xy
ADD = 8.4
R = 33.1
SEAM = 0.40
PLANE = 3.6
BACK = 13.8
ANGLES = (-80.0, 40.0, 160.0)
STOP = 40.0
H = 0.6
SHOULDER = 5.0
TOP = 6.6
PRESS = 1.2
SLOPE = 0.19
N = 360
B = g.box


def drum(x, y, r, z, h):
    return M.cylinder(h - z, r, r, N).translate((x, y, z))


def arc(ri, ro, start, end, lo, hi):
    a = np.deg2rad(np.linspace(start, end, round((end - start) * 2) + 1))
    u = np.stack([np.cos(a), np.sin(a)], axis=1)
    return g.prism(g.section(np.vstack((u * ro, u[::-1] * ri))), lo, hi)


def around(obj):
    return g.union_all(obj.rotate((0, 0, a)) for a in ANGLES)


def place(obj, side, t=0, d=0):
    obj = obj.rotate((0, 0, t))
    if side == "right":
        obj = obj.mirror((0, 1, 0))
    return obj.translate((X, Y, d))


def mirror(obj, side):
    return obj if side == "left" else obj.mirror((1, 0, 0))


def cam():
    # Extrude a polar wedge on the leg. Only the arch and the end stops bridge.
    from manifold3d import Mesh

    v, f = [], []
    for a in np.linspace(4, 5 + 4.2 / SLOPE, 65):
        j = len(v)
        u = radians(a)
        for r, z in [
            (23.6, 2.2),
            (25.2, 2.2),
            (25.2, TOP - (max(a, 5) - 5) * SLOPE),
            (23.6, TOP - (max(a, 5) - 5) * SLOPE),
        ]:
            v.append([r * cos(u), r * sin(u), z])
        if j:
            for k in range(4):
                b = j + k
                c = j + (k + 1) % 4
                f.extend([(b - 4, b, c), (b - 4, c, c - 4)])
    f.extend([(0, 1, 2), (2, 3, 0), (j + 2, j + 1, j), (j, j + 3, j + 2)])
    return M(Mesh(np.array(v, np.float32), np.array(f, np.uint32)))


def disk():
    arch = (
        arc(23.6, 25.2, -5, 5, 2.2, TOP)
        + arc(30.0, 31.6, -5, 5, 2.2, TOP)
        + arc(23.6, 31.6, -5, 5, SHOULDER, TOP)
        + cam()
    )
    stop = arc(30.0, 31.6, -5, 5, 6.5, 7.4).rotate((0, 0, ANGLES[2]))
    point = drum(8, 0, 1.2, 2.2, 4.0).rotate((0, 0, -20))
    return g.weld(drum(0, 0, R - SEAM, H, 2.4) + around(arch) + stop + point)


def drive(t):
    return min(PRESS, PLANE - TOP + (STOP - t) * SLOPE)


def cutout():
    pocket = arc(23.05, 32.15, -6.2, 45, 2, 8.2)
    land = arc(25.75, 29.45, -7, 8.6, 3.4, SHOULDER) + arc(25.75, 29.45, 6.2, 8.6, 3.4, 5.6)
    return around(pocket - land) + arc(23.05, 32.15, -6.2, 45, 8, 9.0).rotate((0, 0, ANGLES[2]))


def flexure(slot=False):
    # Beam lies flat on the build plate and bends into its own clearance pocket.
    if slot:
        return B(5.55, 29, -4.8, 4.8, 3.2, 8.0)
    return B(6, 30, -4.2, 4.2, 3.6, 4.8)


def ring(side):
    lay = assembly.layout(P, side)
    m = g.prism(shell.foot_outline(P, lay), 0, PLANE) - drum(X, Y, R, -1, 5)
    for x, y in P.base_screws:
        m += drum(x, y, 3.45, 3.4, ADD + 4.2)
        m -= drum(x, y, P.m2_head_d / 2, -1, ADD + 0.1)
    return g.weld(m - fasteners.bottom_holes(P).translate((0, 0, ADD)) - shell.pad_pockets(P, lay))


def tray(side, cut=True, length=57, height=14):
    lay = assembly.layout(P, side)
    m = (assembly.foot_world(P, side) + shell.pad_pockets(P, lay)).translate((0, 0, ADD))
    m += g.prism(shell.foot_outline(P, lay), PLANE, ADD + 0.01)
    for x, y in P.base_screws:
        z = ADD + 4.2
        m -= drum(x, y, 3.85, 2, z)
        m -= drum(x, y, 3.85, z - 0.2, z + 0.2) ^ B(x - 4, x + 4, y - 1.15, y + 1.15, z - 0.2, z + 0.2)
        m -= B(x - 1.15, x + 1.15, y - 1.15, y + 1.15, z - 0.2, z + 0.4)
    # Rebuild the battery well from the open side, with local terminal wells.
    m -= B(AX - 9.50, AX + 9.50, AY - 29.75, AY + 29.75, ADD + BACK - height - 0.4, ADD + 7.3)
    m -= B(AX - 9.50, AX + 9.50, AY - 29.75, AY + 29.75, ADD + 7.2, ADD + BACK + 2)
    for sign in (-1, 1):
        a, b = sorted((AY + sign * 27, AY + sign * 32.5))
        m -= B(AX - 3.5, AX + 3.5, a, b, ADD - 0.8, ADD + BACK + 2)
    # K1: straight clearance to the inner ends. Widen the grip zone separately.
    m -= B(AX - 7.95, AX + 7.95, AY - length / 2 + 1.05, AY + length / 2 - 1.05, 2, ADD + 1)
    # Sweep the heel of the negative end between the two end seats.
    m -= B(AX - 5.95, AX + 5.95, AY - 29.20, AY - 25, 2, ADD + 1)
    # Close the old open socket relief underneath the silver locating face.
    m += B(7, 15, -16, 16, ADD - 0.4, ADD + 5.4)
    m -= B(AX - 10.35, AX + 9.5, AY - 11.6, AY + 11.6, 2, ADD + BACK + 2)
    m += guides()
    for sign in (-1, 1):
        # Match only the end stops to the measured housing.
        a, b = sorted((AY + sign * (length / 2 + 0.68), AY + sign * 29.8))
        for x in [AX - 7.0, AX + 5.0]:
            m += B(x, x + 2, a, b, ADD + BACK - height - 0.6, ADD + 5.45)
    if cut:
        m -= place(cutout() + flexure(True), side)
        m += place(flexure(), side)
    return g.weld(m)


def cell(dia=14.5, length=50.5, band=0.05):
    z = ADD + BACK - 1.4 - dia / 2 - band
    y = AY + 28.5 - 2 - 2

    def barrel(r, l, at):
        return M.cylinder(l, r, r, 96).rotate((-90, 0, 0)).translate((AX, at, z))

    return barrel(dia / 2, length - 1, y - length) + barrel(2.75, 1, y - 1)


def box(w=17, l=57, h=14, wall=1):
    z = ADD + BACK
    x, y = w / 2, l / 2
    m = B(-x, x, -y, y, z - 1.4, z)
    for i in (-1, 1):
        a, b = sorted((i * y, i * (y - 2)))
        m += B(-x, x, a, b, z - h, z)
        a, b = sorted((i * x, i * (x - wall)))
        m += B(a, b, -y, y, z - 8.1, z) + B(a, b, -9, 9, z - 13, z)
        a, b = sorted((i * 5.2, i * x))
        m += B(a, b, -9, 9, z - 13, z - 12)
    return m.translate((AX, AY, 0))


def lugs(l=57, reach=2.5):
    return g.union_all(
        B(
            AX - 3,
            AX + 3,
            *sorted([AY + i * l / 2, AY + i * (l / 2 + reach)]),
            ADD + BACK - 11.5,
            ADD + BACK - 1.9,
        )
        for i in (-1, 1)
    )


def zone(side):
    u, v = pcb.snapshot(side)["antenna_origin"]
    z = fixtures.main_datum(P) - P.pcb_t
    return shell.to_world(
        P, assembly.layout(P, side), B(u - 4, u + 4, v - 7.9, v - 4.4, z - 2.5, z + P.pcb_t)
    ).translate((0, 0, ADD))


def retainer():
    # Broad backplate with staggered tongues. Install before the upper case.
    z = ADD + BACK
    return (
        B(16.4, 32.4, -29.0, 25.0, z, z + 1.4)
        + B(17.0, 19.8, -33.4, -28.0, z, z + 1.4)
        + B(29.45, 31.05, 24.0, 30.6, z, z + 1.4)
    )


def guides():
    z = ADD + BACK
    posts = B(15.5, 21.1, -34.6, -31.1, ADD + 5.25, z + 3.0)
    posts += B(28.25, 32.25, 28.4, 32.5, ADD - 0.3, z + 3.0)
    posts -= B(16.6, 20.2, -35, -31, z - 0.05, z + 1.8)
    posts -= B(29.15, 31.35, 28.3, 33, z - 0.05, z + 1.8)
    return posts


def sling():
    """Trial closed loops and doubled pull tab. Includes a lap and bend allowance."""
    z = ADD + BACK - 1.4 - 7.25 - 0.05
    loops = []
    for i in [-1, 1]:
        y = AY + 16 * i
        shell = M.cylinder(3.5, 7.3, 7.3, 192) - M.cylinder(4, 7.25, 7.25, 192)
        loops.append(shell.rotate((-90, 0, 0)).translate((AX, y - 1.75, z)))
        loops.append(B(AX - 0.85, AX + 0.85, y - 1.75, y + 1.75, z - 7.4, z - 7.25))
    tab = B(AX - 0.05, AX + 0.05, AY - 17.75, AY + 17.75, z - 8.65, z - 7.35)
    return g.union_all(loops) + tab + B(AX - 0.3, AX + 0.3, AY - 8, AY + 8, z - 8.75, z - 8.35)
