"""B9, coordinates before mirroring. Exterior plane z=0, viewed from below."""

import itertools
from math import cos, radians, sin

import numpy as np
from manifold3d import Manifold as M

from omnis_a import assembly, fasteners, fixtures, pcb, shell
from omnis_a import geom as g

from ..model import AX, AY, BACK, SEAM, B, H, P, R, X, Y, arc, drum, place
from ..model import mirror as mirror  # noqa: PLC0414 - shared handedness transform

REV = "B9"
ADD = 6.4
PLANE = 3.4
ANGLES = (73.2, 174.4, -84.2)
STOP = 11.2
HALF = 3.6
SHOULDER = 4.8
TOP = 6.4
PRESS = 1.0
LAND = (25.02, 30.18)
SPRINGS = ((1, 0.8), (-1, 0.8))
RAD = 26.7
DELTA = 4.4
BEAM = 2.2
ROOT = 31.0


def radial(a, r=RAD):
    return np.array([cos(radians(a)), sin(radians(a))]) * r


def arch():
    return (
        arc(23.5, 24.6, -HALF, HALF, 2.2, TOP)
        + arc(30.6, 31.7, -HALF, HALF, 2.2, TOP)
        + arc(23.5, 31.7, -HALF, HALF, SHOULDER, TOP)
    )


AUX = -48.8


def auxiliary():
    return (
        arc(26.9, 27.95, -HALF, HALF, 2.2, TOP)
        + arc(30.65, 31.7, -HALF, HALF, 2.2, TOP)
        + arc(26.9, 31.7, -HALF, HALF, SHOULDER, TOP)
    ).rotate((0, 0, AUX))


def disk():
    tabs = g.union_all(arch().rotate((0, 0, a)) for a in ANGLES)
    posts = arc(26, 27.6, 142.2, 155.4, 2.2, PLANE + DELTA) + arc(
        26, 27.6, -166.6, -153.4, 2.2, PLANE + DELTA
    )
    skin = drum(0, 0, R - SEAM, H, 2.4)
    for theta in (140, 181.0):
        skin -= arc(30.4, 33, theta, theta + 27, 2.2, 2.6)
    skid = arc(15, 17, -18.6, 7.4, 2.2, 3.8)
    return g.weld(skin + tabs + posts + auxiliary() + skid)


def cutout():
    pockets = []
    for i, a in enumerate(ANGLES):
        stop = STOP + HALF + (0 if i == 1 else 0.9)
        pocket = arc(23.05, 32.15, -4.6, stop, 2, 7.8)
        rail = arc(*LAND, -5.6, 6.4, 3.2, SHOULDER) + arc(*LAND, 4.6, 6.4, 3.2, 5.4)
        pockets.append((pocket - rail).rotate((0, 0, a)))
    fourth = arc(26.45, 32.15, -4.6, 15.7, 2, 7.8)
    shoulder = arc(28.4, 30.2, -5.6, 6.4, 3.2, SHOULDER) + arc(28.4, 30.2, 4.6, 6.4, 3.2, 5.4)
    return g.union_all(pockets) + (fourth - shoulder).rotate((0, 0, AUX))


def leaf(sign, t=0.8):
    pieces = [
        (-32.6, -30.4, 7, 32.2),
        (-31.6, -28.6, 29.8, 32.2),
        (-29.7, -27.5, 9.4, 32.2),
        (-29.7, -23.0, 9.4, 11.4),
    ]
    part = g.union_all(B(*p, PLANE, PLANE + t) for p in pieces)
    return part if sign > 0 else part.mirror((0, 1, 0))


def flexure(slot=False):
    if not slot:
        return g.union_all(leaf(i, t) for i, t in SPRINGS) + B(14.8, 37.5, -1.8, 1.8, PLANE, PLANE + 0.8)
    blank = B(-33.1, -27, 7.6, 32.8, 3.2, 10.8) + B(-32, -21.9, 8.4, 12, 3.2, 10.8)
    relief = arc(25.45, 28.15, 140.9, 167.9, 3.2, 10.8)
    pocket = blank + relief
    for y, z in [(12.4, 10.4), (15.8, 9.8), (19.6, 9.0), (23.2, 8.2), (26.6, 7.8), (30.0, 7.4)]:
        pocket -= B(-34, -18, y, 36, z, 12)
    relief = arc(14.45, 17.55, -20.6, 20.6, 3.2, 6.2)
    opposite = B(14.25, 37, -2.35, 2.35, 3.2, 6.2)
    for x, z in [(19, 5.8), (22.5, 5.6), (26, 5.4), (30, 5.0), (34, 4.8)]:
        opposite -= B(x, 38, -3, 3, z, 6.4)
    return pocket + pocket.mirror((0, 1, 0)) + opposite + relief


def ring(side):
    lay = assembly.layout(P, side)
    m = g.prism(shell.foot_outline(P, lay), 0, PLANE) - drum(X, Y, R, -1, 5)
    for x, y in P.base_screws:
        m += drum(x, y, 3.45, PLANE - 0.2, ADD + 4.2)
        m -= drum(x, y, P.m2_head_d / 2, -1, ADD + 0.1)
    # Folded shank travels toward the frame before its free toe rises.
    trough = B(-33.1, -26.9, 7.2, 32.8, 1.8, 3.6)
    m -= place(trough + trough.mirror((0, 1, 0)), side)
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
    m -= B(AX - 11.8, AX + 9.75, AY - 11.6, AY + 11.6, 2, ADD + 7)
    m -= g.loft(g.rect(AX - 1.025, AY, 21.55, 23.2), ADD + 6.95, g.rect(AX, AY, 19.1, 23.2), ADD + 10.0)
    m -= B(AX - 9.55, AX + 9.55, AY - 11.6, AY + 11.6, ADD + 9.9, ADD + BACK + 2)
    # Two tunnels for the belt, plus the shallow well under the free end.
    for sign in [-1, 1]:
        y = AY + sign * 16
        # Run around a transverse guide on the exposed side. An anchor
        # behind the holder on its own cannot pull through the clip.
        m -= B(32.3, 34.43, y - 2.45, y + 2.45, 2, 4.4)
        m -= B(33.55, 34.43, y - 2.45, y + 2.45, 4, ADD + BACK + 2)
        m -= B(AX + 8.35, AX + 9.5, y - 2.65, y + 2.65, ADD + 2, ADD + BACK + 2)
    m -= B(33.8, 43.2, AY - 4.0, AY + 4.0, 2, 5.8)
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
    z = ADD + BACK - 1.4 - dia / 2 - band - 0.01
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
    plate = (
        B(16.4, 32.4, -29.0, 25.0, z, z + 1.4)
        + B(17.0, 19.8, -33.4, -28.0, z, z + 1.4)
        + B(29.45, 31.05, 24.0, 30.6, z, z + 1.4)
    )

    for sign in [-1, 1]:
        y = AY + sign * 16
        plate += B(31.5, 33.6, y - 4.2, y + 4.2, z, z + 1.4)
        plate -= B(29.3, 31.9, y - 4.2, y + 4.2, z - 0.2, z + 0.4)
        plate -= B(30, 31.1, y - 2.3, y + 2.3, z - 0.2, z + 1.6)
    return plate


def guides():
    z = ADD + BACK
    posts = B(15.5, 21.1, -34.6, -31.1, ADD + 5.25, z + 3.0)
    posts += B(28.25, 32.25, 28.4, 32.5, ADD - 0.3, z + 3.0)
    posts -= B(16.6, 20.2, -35, -31, z - 0.05, z + 1.8)
    posts -= B(29.15, 31.35, 28.3, 33, z - 0.05, z + 1.8)
    return posts


def band_profile(points, width, y):
    # Dimensioned envelope of folded 0.05 film. Round corners for continuous overlap.
    def bead(x, z):
        return M.cylinder(width, 0.025, 0.025, 16).rotate((-90, 0, 0)).translate((x, y - width / 2, z))

    ends = [bead(*p) for p in points]
    return g.union_all(M.batch_hull([a, b]) for a, b in itertools.pairwise(ends))


def sling(raise_mm=0, unfold=0):
    """Unroll about the fold on the free side, then draw two lengths for one lift.
    No fixed-length solution is assumed past the height of the two guides."""
    z = ADD + BACK
    h = z - 8.71
    d = raise_mm
    result = []
    flaps = []
    for sign in [-1, 1]:
        y = AY + 16 * sign
        anchor = [(30.6, z + 0.1), (30.6, z + 1.5), (33.96, z + 1.5), (33.96, 4.12), (32.01, 4.12)]
        path = [(AX + 7.28 * cos(a), h - d + 7.28 * sin(a)) for a in np.linspace(0, np.pi, 49)]
        path += [(AX - 7.28, h - 7.4 - 2 * d)]
        result.append(B(29.55, 31.65, y - 3.9, y + 3.9, z + 0.06, z + 0.115))
        result.append(band_profile(anchor + path, 3.6, y))
        flaps.append(B(AX - 7.28, 31.6, y - 1.8, y + 1.8, h - 7.425, h - 7.375))
    web = B(27.6, 31.6, AY - 17.8, AY + 17.8, h - 7.425, h - 7.375)
    tongue = B(31.5, 41.8, AY - 3.4, AY + 3.4, h - 7.425, h - 7.375) + B(
        37, 41.8, AY - 3.4, AY + 3.4, h - 7.475, h - 7.415
    )
    hinge = np.array([AX - 7.28, AY, h - 7.4])
    free = (
        (g.union_all(flaps) + web + tongue)
        .translate(-hinge)
        .rotate((0, unfold, 0))
        .translate(hinge - [0, 0, 2 * d])
    )
    return g.union_all(result) + free
