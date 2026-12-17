"""B11. Z increases into the keyboard. Handedness is applied after local motion."""

from dataclasses import replace
from math import cos, sin

import numpy as np
from manifold3d import Manifold as M
from omnis_a import assembly, fixtures, pcb, shell
from omnis_a import geom as g

from ..flat.model import band_profile
from ..model import B, P, X, Y, arc, drum, mirror, place

__all__ = ["mirror"]

# Keep the same weights. Move the first two bays as complete stacks.
WEIGHTS = replace(
    P, weight_cells=((43.35, 9.4, True, 8), (60.8, 13.1, False, 8), *P.weight_cells[2:])
)
REV = "B11"
ADD, PLANE, H, SKIN = 6.0, 2.6, 0.8, 2.0
LIP = 0.2
R, SEAM = 33.1, 0.56
BACK, AX, AY = 13.3, 24.45, -1.35
STOP, HALF, EXIT, TILT = 16.0, 4.2, 11.8, 13.0
SHOULDER, TOP = 4.2, 5.2
# centre, inner/outer radius, rail clearance
TRACKS = (
    (74.0, 19.5, 25.5, 0.80),
    (-84.0, 19.5, 25.5, 0.80),
    (148.0, 26.25, 32.1, 0.75),
    (-161.5, 26.25, 32.1, 0.75),
    (15.0, 16.8, 22.6, 0.85),
    (-33.0, 16.8, 22.6, 0.80),
)
LEG = 1.1
PIVOT = 15.99
UNLOCK, RELEASE = 4.5, 28.0


def lever(angle, dx=0):
    # Once the shoe unloads, the inside face of the skin rides the outer
    # edge of the bearing. Solve the tilted plane at the fixed X datum.
    a = np.deg2rad(angle)
    return min(0.0, (PLANE - SKIN) / np.cos(a) - (22.7 - dx - PIVOT) * np.tan(a))


LIFT = lever(TILT)
PIN, PR, CAM, SLOPE, WIDTH, ROOT = 30.55, 1.3, 31.14, 0.34, 1.10, 19.0
BEAM = 2.4


def rotate(s, a):
    return s.rotate((0, 0, a))


def arch(ri, ro):
    def sector(a, b, z):
        return arc(a, b, -HALF, HALF, z, TOP)

    h = min(HALF - 0.36, np.rad2deg(2.30 / (ri + ro)))
    return (
        sector(ri, ri + LEG, 1.8)
        + sector(ro - LEG, ro, 1.8)
        + arc(ri + 0.3, ro - 0.3, -h, h, SHOULDER, TOP)
    )


def disk():
    m = drum(0, 0, R - SEAM, H, SKIN)
    for a, ri, ro, _ in TRACKS:
        m += rotate(arch(ri, ro), a)
    for s in [-1, 1]:
        m += rotate(drum(0, PIN * s, PR, 1.8, 3.6), -STOP / 2)
        m += rotate(arc(11, 15.99, s * 17 - 6, s * 17 + 6, 1.8, PLANE), -STOP)
    m += arc(22.6, 24.6, 166, 178, 1.8, PLANE)
    # Broad, relieved stiffeners over the shallow regions of the stator.
    for lo, hi in [(46, 135), (-149, -87)]:
        m += arc(26.7, 32, lo, hi, 1.9, 2.3)

    m += rotate(arc(27.7, 31.6, -11, 11, 1.9, 3.0), -8)
    return g.weld(m)


def channel(i):
    a, ri, ro, c = TRACKS[i]
    start = -HALF - (0 if i == 2 else 2.5)
    end = (STOP if i == 3 else (RELEASE + 0.12 if i == 5 else RELEASE + 5)) + HALF
    pocket = arc(ri - c, ro + c, start, end, 2, 6.3)
    if i >= 4:
        pocket += arc(ri - c - 0.42, ro + c, 19.5, end, 2, 6.3)
    until = (24 if i >= 4 else EXIT) - HALF
    rail = arc(ri + LEG + c, ro - LEG - c, start - 1, until, 2.2, 3.8)
    return rotate(pocket - rail, a)


def both(p):
    return p + p.mirror((0, 1, 0))


def leaf():
    points = [
        (-5, CAM + 5 * SLOPE),
        (0, CAM),
        (5, CAM + 5 * SLOPE),
        (ROOT + 1, CAM + 5 * SLOPE),
        (ROOT + 1, CAM + 5 * SLOPE + WIDTH),
        (-5, CAM + 5 * SLOPE + WIDTH),
    ]
    return g.prism(g.section(points), PLANE, PLANE + BEAM)


def track():
    cut = g.union_all(channel(i) for i in range(len(TRACKS)))
    pinhole = B(-13.9, ROOT, 28.52, 36.1, 2, 6.3) + B(0, ROOT, 26.9, 36.1, 2, 6.3)
    turn = drum(0, 0, 33.65, 2, 6.3) ^ B(22.7, 35, -36, 36, 2, 7) - drum(
        0, 0, 22.65, 1, 8
    )
    return cut + both(pinhole) + turn


def outer(side, z, h):
    return g.prism(shell.foot_outline(P, assembly.layout(P, side)), z, h)


def open_seat(
    frame,
    x,
    y,
    z=8.6,
    plane=PLANE,
    head=2.20,
    seat=1.69,
    neck=2.81,
    shaft=1.23,
    top=2.25,
):
    def cyl(r, a, b, r2=None, n=360):
        return M.cylinder(b - a, r, r if r2 is None else r2, n).translate((x, y, a))

    # Keep the exposed 4.50 opening. Two broad perimeter roads land on
    # the last 0.4 mm of the head bore. No roof across the through-hole.
    frame += cyl(3.30 if y < 0 else 3.45, plane - 0.2, z)
    frame += cyl(neck, z, z + 0.2, n=96)
    frame += cyl(neck, z + 0.2, z + 1.2, top, 96)
    frame -= cyl(2.25, -1, z - 0.4)
    frame -= cyl(head, z - 0.5, z, n=120)
    frame -= cyl(seat, z - 0.1, z + 0.2, n=120)
    frame -= cyl((seat + shaft) / 2, z + 0.1, z + 0.4, n=120)
    return frame - cyl(shaft, z + 0.3, z + 1.6, n=120)


def ring(side):
    lay = assembly.layout(P, side)
    m = outer(side, -LIP, PLANE) - drum(X, Y, R, -1, 5)
    for x, y in P.base_screws:
        z = ADD + P.m2_head_depth
        m = open_seat(m, x, y, z, PLANE)
    return g.weld(m - shell.pad_pockets(P, lay).translate((0, 0, -LIP)))


def post_clearance():
    return g.union_all(drum(x, y, 3.85, 2, ADD + 3.8) for x, y in P.base_screws)


def aperture(length):
    # Battery envelope and the two low-wall ribbon guides.
    m = B(AX - 7.97, AX + 7.97, AY - length / 2 + 1.25, AY + length / 2 - 1.25, 1, 22)
    m += B(AX - 11.8, AX + 11.8, AY - 10.8, AY + 10.8, 1, 22)
    for s in [-1, 1]:
        y = AY + s * 14
        m += B(14.65, 34.92, y - 2.5, y + 2.5, 1, 22)
    return m


def stator(side, length=57, height=14, width=17):
    z = ADD + BACK - height - 0.12
    m = outer(side, PLANE, ADD) - post_clearance() - place(track(), side)
    m += place(both(leaf()), side)
    m -= B(31.75, 35.75, 19.4, 20.6, 2, 7) + B(33.15, 34.35, 18, 22, 2, 7)
    m -= B(28.73, 30.1, 34.6, 35.8, 2, 7)
    m -= aperture(length)
    # The shallow ledge on each side catches the ends of the folded film.

    m -= B(33.55, 34.92, AY + 10.6, AY + 16.8, 2.1, 6.1)
    m -= B(33.55, 34.92, AY - 16.8, AY - 10.6, 2.1, 6.1)
    m -= B(14.65, 17, AY - 17.8, AY + 17.8, 2, 7)
    m -= B(
        AX - width / 2 - 0.32,
        AX + width / 2 + 0.32,
        AY - length / 2 - 0.32,
        AY + length / 2 + 0.32,
        z,
        8,
    )
    for s in [-1, 1]:
        a, b = sorted((AY + s * (length / 2 - 1.25), AY + s * 30))
        m -= B(AX - 5.6, AX + 5.6, a, b, z, 7)
    # Bearing shelves under both edges of the film. The rim-side
    # uprights grow into the recess from the outer wall at 45 degrees.
    for i in [-1, 1]:
        a, b = sorted((AY + i * 16.25, AY + i * 20))
        m += (
            B(14.45, 16.48, a, b, 3.95, ADD)
            + g.loft(
                g.rect(15.465, AY + i * 18.8, 2.03, 2.4),
                PLANE,
                g.rect(15.465, AY + i * 18.125, 2.03, 3.75),
                3.95,
            )
        ) - B(AX - width / 2 - 0.32, AX, a, b, z, 8)
        a, b = sorted((AY + i * 17.6, AY + i * 20))
        m += B(14.45, 16.48, a, b, PLANE, ADD) - B(
            AX - width / 2 - 0.32, AX, a, b, z, 8
        )
    # Discard isolated chips on the inside of the track where it breaks into the well.
    m = max(m.decompose(), key=lambda p: p.volume())
    return g.weld(m)


def socket_radius(side, y):
    return 3.85 if y >= 0 else (3.60 if side == "right" else 3.70)


def tray(side, length=57, height=14, width=17):
    lay = assembly.layout(P, side)
    m = (assembly.foot_world(WEIGHTS, side) + shell.pad_pockets(P, lay)).translate(
        (0, 0, ADD)
    )
    m ^= B(-1, 125, -70, 70, ADD, 90)
    for x, y in P.base_screws:
        m += drum(x, y, 4.55, ADD, ADD + 5.55)
        bore = socket_radius(side, y)
        m -= drum(x, y, bore, ADD - 0.2, ADD + 2.8)
        m -= M.cylinder(2.6, bore, 1.25, 96).translate((x, y, ADD + 2.8))
        m -= drum(x, y, 1.25, ADD + 5.39, ADD + 5.65)
    # Replace the legacy taped cradle within the same envelope.
    m += B(12.4, 36.8, -31.15, 28.25, ADD, ADD + 5.6)
    m -= B(
        AX - width / 2 - 0.32,
        AX + width / 2 + 0.32,
        AY - length / 2 - 0.32,
        AY + length / 2 + 0.32,
        ADD - 1,
        ADD + 16,
    )
    for s in [-1, 1]:
        a, b = sorted((AY + s * 26.8, -32.42 - (length - 57) / 2 if s < 0 else 31.9))
        m -= B(AX - 3.85, AX + 3.85, a, b, ADD + 0.65, ADD + 16)
        y = AY + s * 14
        m -= B(AX + 7, 34.92, y - 2.5, y + 2.5, ADD - 1, ADD + 16)
    m -= B(AX - 11.8, AX + 11.8, AY - 10.8, AY + 10.8, ADD - 1, ADD + 16)
    # A shallow recess in the stator closes against a continuous printed floor.
    fence = AX - width / 2 - 0.32
    m += B(1.25, AX - 11.8, AY - 11, AY + 11, ADD, ADD + 2.0)
    m += B(11.55, AX - 11.8, AY - 11, AY + 11, ADD, ADD + 9.6)
    m += g.loft(
        g.rect((11.55 + AX - 11.8) / 2, AY, AX - 11.8 - 11.55, 22),
        ADD + 5.8,
        g.rect((11.55 + fence) / 2, AY, fence - 11.55, 22),
        ADD + 9.25,
    )
    m += B(11.55, fence, AY - 11, AY + 11, ADD + 9.25, ADD + 11.3)
    for sign in [-1, 1]:
        lo, hi = sorted((AY + sign * 10.7, AY + sign * 26))
        m += B(11.9, fence, lo, hi, ADD, ADD + 10.75)
        m += B(10.4, 12.1, lo, hi, ADD, ADD + 7.0)
    # Do not cross the swept clip or the shifted weight pocket.
    m += B(36.25, 37.2, AY - 11, AY + 11, ADD, ADD + 12.8)
    for sign in (-1, 1):
        a, b = sorted((AY + sign * 10.8, AY + sign * 25))
        m += B(34.92, 37.2, a, b, ADD, ADD + 12.8)
    m -= B(12.4, 34.2, -38, 37, ADD + 5.6, ADD + 18) ^ (
        B(12, 34.2, -38, -30.6, 6, 26) + B(12, 34.2, 27.6, 36, 6, 26)
    )
    m -= B(11, 17, AY - 11, AY + 11, ADD + 11.3, ADD + 16)
    m -= B(16.25, 33.6, -32.42, -29.80, 6.70, 23)
    m -= B(20.10, 28.80, 27.25, 34.30, 17.35, 19.65)
    m -= B(AX - 3.65, AX + 3.65, AY - length / 2 - 2.86, AY - length / 2, 7.45, 21)
    m += g.loft(
        g.rect(36.725, AY, 0.95, 21.6), 11.85, g.rect(35.45, AY, 3.5, 21.6), 14.50
    )
    m += B(33.7, 37.2, AY - 10.8, AY + 10.8, 14.50, 18.9)
    m += guides()
    m -= B(20.1, 29, 26.95, 34.3, 17.25, 19.75)
    # Stock weight floor starts at +1.40. Leave the pocket open above it.
    m -= B(37.20, 49.50, -0.45, 19.25, ADD + 1.4, ADD + 36)

    if side == "right":
        # Close the small wedge between the two weight walls where
        # the sloping shell first separates from the standing wall.
        m += B(50.3, 52.3, 5.7, 7.8, ADD, ADD + 7)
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
        P,
        assembly.layout(P, side),
        B(u - 4, u + 4, v - 7.9, v - 4.4, z - 2.5, z + P.pcb_t),
    ).translate((0, 0, ADD))


def retainer():
    z = ADD + BACK
    m = (
        B(15.65, 32.55, -26.75, 24.5, z, z + 1.4)
        + B(29, 35.9, AY - 22, AY + 24.8, z, z + 1.4)
        + B(15.35, 17.45, -35.05, -26, z, z + 1.4)
        + B(16.15, 18.25, 24, 30.6, z, z + 1.4)
    )
    for s in [-1, 1]:
        y = AY + 14 * s
        m += B(28, 33.9, y - 4, y + 4, z, z + 1.4)
        m -= B(33.9, 36, y - 2.4, y + 2.4, z - 0.2, z + 1.6)
        m -= B(31, 32, y - 2.4, y + 2.4, z - 0.2, z + 1.6)
    for sign in [-1, 1]:
        y = AY + 14 * sign
        m -= B(30.3, 32.85, y - 3.5, y + 3.5, z - 0.1, z + 0.35)
    return m


def guides():
    z = ADD + BACK
    m = B(14.15, 18.9, -36.10, -32.80, ADD, z + 4.05)
    m += B(14.95, 19.7, 28.98, 31.48, ADD, z + 4.05)
    m -= B(15, 17.8, -37, -31, z - 0.05, z + 1.8)
    m -= B(15.8, 18.6, 28, 33, z - 0.05, z + 1.8)
    for x, y in [(16.4, -34.45), (17.2, 30.4)]:
        m -= g.loft(g.rect(x, y, 2.8, 5), z + 1.79, g.rect(x, y, 0.04, 5), z + 3.55)
    return m


def sling(d=0, angle=0):
    z = ADD + BACK
    h = z - 8.71
    start = h - 7.5
    parts = []
    for sign in [-1, 1]:
        y = AY + 14 * sign
        end = [
            (31.5, z + 0.1),
            (31.5, z + 1.55),
            (34.35, z + 1.55),
            (34.35, 4.6),
            (AX + 7.28, 4.6),
        ]
        path = [
            (AX + 7.28 * cos(a), h - d + 7.28 * sin(a))
            for a in np.linspace(0, np.pi, 49)
        ]
        path += [(AX - 7.28, start - 2 * d)]
        parts.append(B(30.5, 32.6, y - 3.2, y + 3.2, z + 0.08, z + 0.135))
        parts.append(band_profile(end + path, 3.5, y))
    x = AX - 7.28
    bridge = B(x - 0.02, x + 3.6, AY - 15.75, AY + 15.75, start - 0.025, start + 0.025)
    tip = B(15.25, x + 4.02, AY - 16.85, AY + 16.85, start - 0.025, start + 0.025)
    bridge += B(x + 3, 23.55, AY - 10, AY + 10, start - 0.025, start + 0.025)
    return (
        g.union_all(parts)
        + bridge.translate((0, 0, -2 * d))
        + tip.translate((-x, 0, -start))
        .rotate((0, -angle, 0))
        .translate((x, 0, start - 2 * d))
    )
