"""B10. Z increases into the keyboard. Handedness is applied after local motion."""

from math import cos, sin

import numpy as np
from manifold3d import Manifold as M

from omnis_a import assembly, fixtures, pcb, shell
from omnis_a import geom as g

from ..flat.model import band_profile
from ..model import B, P, X, Y, arc, drum, mirror, place

__all__ = ["mirror"]

REV = "B10"
ADD, PLANE, H, SKIN = 6.0, 2.4, 0.8, 2.0
LIP = 0.2
R, SEAM = 33.1, 0.44
BACK, AX, AY = 13.3, 22.35, -1.35
STOP, HALF, EXIT, TILT = 16.0, 4.2, 11.8, 13.0
SHOULDER, TOP = 4.2, 5.4
# centre, inner/outer radius, rail clearance
TRACKS = (
    (60.0, 19.8, 26.2, 0.62),
    (-80.0, 19.8, 26.2, 0.62),
    (145.5, 26.25, 32.1, 0.51),
    (-156.5, 26.25, 32.1, 0.51),
    (-10.0, 14.25, 20.45, 0.56),
)
LEG = 1.1
PIVOT = 18.6
PIN, PR, CAM, SLOPE, WIDTH, ROOT = 30.55, 1.3, 30.70, 0.31, 1.18, 19.0
BEAM = 2.4


def rotate(s, a):
    return s.rotate((0, 0, a))


def arch(ri, ro):
    def sector(a, b, z):
        return arc(a, b, -HALF, HALF, z, TOP)

    return (
        sector(ri, ri + LEG, 1.8)
        + sector(ro - LEG, ro, 1.8)
        + arc(ri, ro, -HALF + 0.36, HALF - 0.36, SHOULDER, TOP)
    )


def disk():
    m = drum(0, 0, R - SEAM, H, SKIN)
    for a, ri, ro, _ in TRACKS:
        m += rotate(arch(ri, ro), a)
    for s in [-1, 1]:
        m += rotate(drum(0, PIN * s, PR, 1.8, 4.8), -STOP / 2)
        m += rotate(
            B(PIVOT - 3, PIVOT, *sorted((s * 12.4, s * 15.2)), 1.8, PLANE), -STOP
        )
    m += rotate(arc(24.2, 29, -15, 15, 1.9, 3.0), -8)
    m += arc(30.45, 32.35, 152, 197, 1.8, PLANE)
    # Support the long spans around the two moving shoes. A rib wholly
    # inside the swept opening cannot scrape the fixed bearing pads.
    m += rotate(arc(23, 30.2, -16, 16, 1.9, 2.95), -8)
    return g.weld(m)


def channel(i):
    a, ri, ro, c = TRACKS[i]
    start = -HALF - (0 if i == 2 else 1.3)
    end = STOP + HALF + (0 if i == 1 else 2.4)
    pocket = arc(ri - c, ro + c, start, end, 2, 6.3)
    rail = arc(ri + LEG + c, ro - LEG - c, start - 1, EXIT - HALF, 2.2, 3.8)
    if i == 4:
        pocket += B(19, 22, -5, 4, 2, 6.3)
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
    pinhole = B(-5.87, ROOT, 28.5, 36.1, 2, 6.3)
    turn = drum(0, 0, 33.65, 2, 6.3) ^ B(20.28, 35, -36, 36, 2, 7)
    return cut + both(pinhole) + turn


def outer(side, z, h):
    return g.prism(shell.foot_outline(P, assembly.layout(P, side)), z, h)


def ring(side):
    lay = assembly.layout(P, side)
    m = outer(side, -LIP, PLANE) - drum(X, Y, R, -1, 5)
    for x, y in P.base_screws:
        z = ADD + P.m2_head_depth
        m += drum(x, y, 3.45, PLANE - 0.2, z)
        m += M.cylinder(1.2, 3.45, 2.25, 96).translate((x, y, z))
        m -= drum(x, y, P.m2_head_d / 2, -1, z)
        # Two nested pairs of short chords; preserve the 2.30 mm shaft bore.
        for i, (w, h) in enumerate(
            [(2.5, 1.70), (1.70, 1.70), (1.70, 1.35), (1.35, 1.35), (1.15, 1.15)]
        ):
            m -= drum(x, y, P.m2_head_d / 2, z - 0.1, z + 0.2 * (i + 1)) ^ B(
                x - w, x + w, y - h, y + h, z - 0.15, z + 1
            )
        m -= drum(x, y, P.m2_clear_d / 2, z - 0.1, z + 1.6)
    return g.weld(m - shell.pad_pockets(P, lay).translate((0, 0, -LIP)))


def post_clearance():
    return g.union_all(drum(x, y, 3.85, 2, ADD + 3.8) for x, y in P.base_screws)


def aperture(length):
    # Battery envelope and the two low-wall ribbon guides.
    m = B(AX - 7.97, AX + 7.97, AY - length / 2 + 1.25, AY + length / 2 - 1.25, 1, 22)
    m += B(AX - 11.8, AX + 11.8, AY - 10.8, AY + 10.8, 1, 22)
    m += B(1.85, AX, AY - 6.8, AY + 6.8, 1, 22) + B(
        5.2, AX, AY - 8.35, AY + 8.35, 1, 22
    )
    for s in [-1, 1]:
        y = AY + s * 14
        m += B(12.9, 32.7, y - 2.5, y + 2.5, 1, 22)
    return m


def stator(side, length=57, height=14, width=17):
    z = ADD + BACK - height - 0.12
    m = outer(side, PLANE, ADD) - post_clearance() - place(track(), side)
    m += place(both(leaf()), side)
    m -= B(31.75, 35.75, 19.4, 20.6, 2, 7) + B(33.15, 34.35, 18, 22, 2, 7)
    m -= B(28.73, 30.1, 34.6, 35.8, 2, 7)
    m -= aperture(length)
    # The shallow ledge on each side catches the ends of the folded film.

    m -= B(31.55, 34.4, AY + 10.6, AY + 16.8, 2.1, 6.1)
    m -= B(31.55, 34.4, AY - 16.8, AY - 10.6, 2.1, 6.1)
    m -= B(9.4, 16, AY - 10.9, AY + 10.9, 2, 7)
    m -= B(1.85, 12, AY - 8.35, AY + 8.35, 3.8, 6.2)
    m -= B(10.65, 17, AY - 17.8, AY + 17.8, 2, 7) + B(
        11.4, 17, AY - 19.4, AY + 19.4, 2, 7
    )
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
    # Discard isolated chips on the inside of the track where it breaks into the well.
    m = max(m.decompose(), key=lambda p: p.volume())
    return g.weld(m)


def tray(side, length=57, height=14, width=17):
    lay = assembly.layout(P, side)
    m = (assembly.foot_world(P, side) + shell.pad_pockets(P, lay)).translate(
        (0, 0, ADD)
    )
    m ^= B(-1, 125, -70, 70, ADD, 90)
    for x, y in P.base_screws:
        m += drum(x, y, 4.55, ADD, ADD + 5.55)
        if y < 0:
            z = ADD + 3.8
            m -= drum(x, y, 3.85, ADD - 0.2, z)
            for i, (w, h) in enumerate(
                [(4, 1.48), (1.48, 1.48), (1.48, 1.25), (1.25, 1.25)]
            ):
                m -= drum(x, y, 3.85, z - 0.1, z + 0.2 * (i + 1)) ^ B(
                    x - w, x + w, y - h, y + h, z - 0.2, z + 1
                )
            m -= drum(x, y, 1.25, z + 0.79, ADD + 5.65)
            continue
        m -= drum(x, y, 3.85, ADD - 0.2, ADD + 2.8)
        m -= M.cylinder(2.6, 3.85, 1.25, 96).translate((x, y, ADD + 2.8))
        m -= drum(x, y, 1.25, ADD + 5.39, ADD + 5.65)
    # Replace the legacy taped cradle within the same envelope.
    m += B(12.4, 34.15, -31.15, 28.25, ADD, ADD + 5.6)
    m -= B(
        AX - width / 2 - 0.32,
        AX + width / 2 + 0.32,
        AY - length / 2 - 0.32,
        AY + length / 2 + 0.32,
        ADD - 1,
        ADD + 16,
    )
    for s in [-1, 1]:
        a, b = sorted((AY + s * 26.8, AY + s * 32.25))
        m -= B(AX - 3.85, AX + 3.85, a, b, ADD + 1.05, ADD + 16)
        y = AY + s * 14
        m -= B(AX + 7, 32.7, y - 2.5, y + 2.5, ADD - 1, ADD + 16)
    m -= B(AX - 11.8, AX + 11.8, AY - 10.8, AY + 10.8, ADD - 1, ADD + 16)
    m -= B(1.85, AX, AY - 8.5, AY + 8.5, ADD - 1, ADD + 8.3)
    for sign in (-1, 1):
        y = AY + 14 * sign
        m += B(30.2, 31.5, y - 3.1, y + 3.1, ADD, ADD + 4.25)
    # Close the finger recess on the PCB side. Corbel in from both Y walls,
    # then extend over the clip only after its full deflection envelope.
    fence = AX - width / 2 - 0.32
    shelf = B(1.25, 10.55, AY - 10.95, AY + 10.95, ADD, ADD + 7.15)
    shelf -= B(1.85, 11, AY - 8.5, AY + 8.5, ADD - 1, ADD + 1.5)
    shelf -= g.loft(
        g.rect(6.5, AY, 9.3, 17), ADD + 1.49, g.rect(6.5, AY, 9.3, 7.65), ADD + 6.18
    )
    shelf -= B(1.85, 11.15, AY - 3.825, AY + 3.825, ADD + 6.17, ADD + 6.4)
    shelf += g.loft(
        g.rect(1.55, AY, 0.60, 21.9),
        ADD + 0.95,
        g.rect(4.275, AY, 6.05, 21.9),
        ADD + 6.4,
    )
    shelf += g.loft(
        g.rect(9.4, AY, 2.3, 21.9),
        ADD + 6.8,
        g.rect((8.25 + fence) / 2, AY, fence - 8.25, 21.9),
        ADD + 9.7,
    )
    shelf += B(8.25, fence, AY - 10.95, AY + 10.95, ADD + 9.7, ADD + 10.75)
    shelf -= B(0, 10.1, -19, 19, ADD + 7.15, ADD + 11)
    shelf -= B(0, 11.45, -19, 19, ADD + 9.55, ADD + 11)
    m += shelf
    for sign in [-1, 1]:
        lo, hi = sorted((AY + sign * 10.7, AY + sign * 26))
        m += B(11.9, fence, lo, hi, ADD, ADD + 10.75)
        m += B(10.4, 12.1, lo, hi, ADD, ADD + 7.0)
    # Corbel out from the weight divider after the maximum clip excursion.
    # Leave the strap channels open beside this roof.
    m += B(34.07, 35.15, AY - 11, AY + 11, ADD, ADD + 6.0)
    m += g.loft(
        g.rect(34.61, AY, 1.08, 22), ADD + 6.0, g.rect(33.375, AY, 3.55, 22), ADD + 8.65
    )
    m += B(31.60, 33.9, AY - 11, AY + 11, ADD + 8.65, ADD + 13)
    for sign in (-1, 1):
        a, b = sorted((AY + sign * 10.8, AY + sign * 24))
        m += B(32.75, 33.9, a, b, ADD + 5.45, ADD + 13)
    m += guides()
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
        B(15.0, 30.45, -28.15, 25, z, z + 1.4)
        + B(29, 33.8, AY - 24.8, AY + 24.8, z, z + 1.4)
        + B(15.35, 17.45, -33.4, -28, z, z + 1.4)
        + B(28.35, 30.45, 24, 30.6, z, z + 1.4)
    )
    for s in [-1, 1]:
        y = AY + 14 * s
        m += B(28, 31.8, y - 4, y + 4, z, z + 1.4)
        m -= B(31.8, 34, y - 2.4, y + 2.4, z - 0.2, z + 1.6)
        m -= B(28.9, 29.9, y - 2.4, y + 2.4, z - 0.2, z + 1.6)
    for sign in [-1, 1]:
        y = AY + 14 * sign
        m -= B(28.2, 30.75, y - 3.5, y + 3.5, z - 0.1, z + 0.35)
    return m


def guides():
    z = ADD + BACK
    m = B(13.9, 18.9, -34.45, -31.15, ADD, z + 3.65)
    m += B(26.9, 31.9, 28.45, 32.35, ADD, z + 3.65)
    m -= B(15, 17.8, -35, -31, z - 0.05, z + 1.8)
    m -= B(28, 30.8, 28, 33, z - 0.05, z + 1.8)
    for x, y in [(16.4, -32.8), (29.4, 30.4)]:
        m -= g.loft(g.rect(x, y, 2.8, 5), z + 1.79, g.rect(x, y, 0.04, 5), z + 3.2)
    return m


def sling(d=0, angle=0):
    z = ADD + BACK
    h = z - 8.71
    start = h - 7.5
    parts = []
    for sign in [-1, 1]:
        y = AY + 14 * sign
        end = [
            (29.4, z + 0.1),
            (29.4, z + 1.55),
            (32.25, z + 1.55),
            (32.25, 4.6),
            (AX + 7.28, 4.6),
        ]
        path = [
            (AX + 7.28 * cos(a), h - d + 7.28 * sin(a))
            for a in np.linspace(0, np.pi, 49)
        ]
        path += [(AX - 7.28, start - 2 * d)]
        parts.append(B(28.4, 30.5, y - 3.2, y + 3.2, z + 0.08, z + 0.135))
        parts.append(band_profile(end + path, 3.5, y))
    x = AX - 7.28
    bridge = B(x - 0.02, x + 3.6, AY - 15.75, AY + 15.75, start - 0.025, start + 0.025)
    tip = B(13.0, x + 0.02, AY - 10, AY + 10, start - 0.025, start + 0.025)
    bridge += B(x + 3, 23.55, AY - 10, AY + 10, start - 0.025, start + 0.025)
    return (
        g.union_all(parts)
        + bridge.translate((0, 0, -2 * d))
        + tip.translate((-x, 0, -start))
        .rotate((0, -angle, 0))
        .translate((x, 0, start - 2 * d))
    )
