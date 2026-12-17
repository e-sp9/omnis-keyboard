"""#46. All part functions use the assembled frame (before right reflection)."""

from functools import lru_cache

import numpy as np
from manifold3d import CrossSection as CS

from omnis_a import assembly, shell
from omnis_a import geom as g
from omnis_a.params import DEFAULT as p
from omnis_a.params import TURN as t

from .study import disk

X, Y = p.aa_xy
A = t.axis
B = g.box
P = g.prism


def circle(radius, x=A, y=0):
    return CS.circle(radius, 96).translate((x, y))


def arc(inner, outer, lo, hi):
    a = np.radians(np.linspace(lo, hi, int(hi - lo) + 1))
    return g.section(
        [
            (A + r * np.cos(i), r * np.sin(i))
            for r, angles in ((outer, a), (inner, a[::-1]))
            for i in angles
        ]
    )


def spin(m, angle):
    return m.translate((-A, 0, 0)).rotate((0, 0, angle)).translate((A, 0, 0))


def key(gap=0):
    return circle(2.75 + gap) ^ g.rect(A, 0, 4.2 + 2 * gap, 8)


def knob():
    # A broad thumb dish with two opposing bearing surfaces.
    s = P(disk(t.radius, t.chord, 0).translate((A, 0)), 0.2, 1.8)
    hollow = (circle(3.25, A - 1.82, 1.85) + circle(1.85, A - 1.1, -3.22)).hull()
    s -= g.loft(hollow, 0.18, g.grow(hollow, -1.02), 1.2)
    s += P(key(), 1.7, 6.0)
    s += P(circle(1.9), 5.9, 7.6)
    notch = P(circle(1.42, A + 7.6), 0.6, 3)
    return spin(s, -t.sweep) - spin(notch, 70) - spin(notch, -2)


def cam():
    # Print on the back. Flat thrust washer, angular stops, central detent hump.
    m = P(circle(4.25) + arc(3.8, 6.55, 178, 194), 4, 6)
    # Ramp in the trailing part of a 7.4 mm sector. In its own frame
    # y is tangent to the pitch circle. Its low-Z end lifts the cover.
    wing = P(arc(4, 7.4, -46, -26), 1.95, 6)
    wedge = P(
        g.section([(-5, -2), (0.5, -2), (0.5, 4.6), (-5, -1.45)]), A + 3, A + 9
    ).rotate((90, 0, 90))
    wing -= spin(wedge, -26)
    guard = P(arc(3.9, 8.1, -58, 66), 4.05, 6) ^ B(0, 16.25, -11, 11, 0, 7)
    return spin(m + wing + guard - P(key(0.20), 1, 7), -t.sweep)


def stakes(r, z0, z1):
    return g.union_all(
        P(circle(r, x, y), z0, z1) for y in (-12.4, 12.4) for x in (4.6, 11.2)
    )


def saddle():
    # Flat bearing carrier. Its window keeps the lift ramp clear of the journal.
    plate = B(1.95, 13.85, -14.6, 14.6, 2.1, 3.7)
    plate -= P(circle(3.08) + arc(3.94, 7.95, -123, -21), 1, 4)
    plate -= stakes(1.35, 1, 4)
    plate += P(arc(4.8, 6.9, 82, 106), 3.6, 6.25)
    plate += P(arc(4.8, 6.9, 194, 219), 3.6, 6.25)

    return plate


def lid():
    m = B(t.lid_left, t.lid_right, -t.lid_end, t.lid_end, 0.2, t.lid_back)
    m -= P(circle(7.7), -0.1, 2.15)
    for y in (-19, 19):
        m += B(34, 36.65, y - 6, y + 6, 1.95, t.lid_back)
    return m


def lift(m, degrees, dx=0, dz=0):
    return (
        m.translate((-t.pivot, 0, -2))
        .rotate((0, -degrees, 0))
        .translate((t.pivot + dx, 0, 2 + dz))
    )


def frame(m):
    return m.translate((0, -Y, t.extra))


def bed(m, name, side):
    if name in ("lid", "cam"):
        m = m.rotate((180, 0, 0))
    if side == "right":
        m = m.mirror((1, 0, 0))
    return m.translate((0, 0, -m.bounding_box()[2]))


def pocket(m):
    # Access from outside. The far two ledges take pull directly.
    m -= B(13.95, 35.07, -28.65, 28.65, -1, 3.6)
    for y in (-19, 19):
        notch = g.section([(33.9, 1.6), (37.12, 1.6), (37.12, 4.15), (33.9, 7.5)])
        m -= P(notch, -y - 6.6, -y + 6.6).rotate((90, 0, 0))
    for outline in (
        [(13.9, 3.5), (15.4, 3.5), (15.4, 4.55), (14.70, 3.6), (13.9, 3.6)],
        [(34, 3.5), (35.1, 3.5), (35.1, 3.6), (34.35, 3.6), (34, 4.15)],
    ):
        m -= P(g.section(outline), -28.65, 28.65).rotate((90, 0, 0))
    m -= P(circle(7.65), -1, 2.1)
    m -= B(1.6, 14.15, -15, 15, 2.1, 14)
    # The spring is trapped under the saddle, behind a continuous exterior skin.
    m -= B(2.2, 13.55, 6.1, 10.45, 0.8, 2.2)
    m -= B(2.2, 6.95, 9.5, 14.9, 0.8, 2.2)
    m += stakes(1.0, 0.72, 5.45)
    return m


def spring():
    root = B(2.56, 6.56, 9.8, 14.50, 0.8, 2)
    root += B(2.56, 4.0, 7.72, 10.1, 0.8, 2)
    spring = root + B(3.8, 12.0, 7.72, 8.98, 0.8, 2)
    spring += P(circle(1.04, 12.0, 7.51), 0.8, 2)
    return spring - stakes(1.35, 0.5, 2.3)


@lru_cache(None)
def host(side, measured_low=8.1):
    lay = assembly.layout(p, side)
    foot = assembly.foot_world(p, side)
    # Extend the skirt without changing any mating datum or screw bearing plane.
    skin = P(shell.foot_outline(p, lay), -t.extra, 0.62)
    skin -= g.union_all(
        P(circle(p.m2_head_d / 2, x, y), -8, 1) for x, y in p.base_screws
    )
    skin -= shell.pad_pockets(p, lay).translate((0, 0, -t.extra))
    m = frame(foot + skin)
    m -= B(15.2, 34.25, -29.75, 29.75, 3.4, 15.35)
    m -= B(14.0, 34.38, -10.2, 10.2, 3.4, 15.35)
    m -= B(
        X - t.jaw_half_width,
        X + t.jaw_half_width,
        -t.jaw_half_length,
        t.jaw_half_length,
        6.8,
        15.35,
    )
    # Clear the insulated terminal tails to the existing strain reliefs.
    for sign in (-1, 1):
        reach = 32.2 if sign < 0 else 33.35
        lo, hi = sorted((sign * 28, sign * reach))
        m -= B(20, 29.35, lo, hi, 4.85, 14)
    # Insulated brass lugs point down the end faces. Clear the solder
    # joints before the leads turn upwards into the original clip locations.
    m -= B(19.65, 29.1, 29.5, 31.95, 5.1, 19)
    m -= B(20.4, 30.0, -31.95, -29.5, 5.1, 19)
    for outline, lo, hi in [
        (
            [(17.1, 9.65), (22.8, 9.65), (22.8, 15.4), (19.75, 15.4), (17.1, 12.65)],
            29.55,
            34.1,
        ),
        (
            [(27.8, 9.65), (31.75, 9.65), (31.75, 12.6), (29.95, 14.5), (27.8, 14.5)],
            -34.1,
            -29.55,
        ),
    ]:
        m -= P(g.section(outline), -hi, -lo).rotate((90, 0, 0))
    m = pocket(m)
    seat = t.extra + t.holder_back - measured_low
    for y in (-22.6, 24.05):
        for right in (False, True):
            # 45° buttress beneath the low side wall. Avoid the high jaws.
            x = 34.25 if right else 15.2
            toward = -1 if right else 1
            edge = x + 1.55 * toward
            outside = x - 3.0 * toward
            web = g.section(
                [
                    (outside, 7.6),
                    (x, 7.6),
                    (edge, 9.98),
                    (edge, seat),
                    (x, seat),
                    (x, 18),
                    (outside, 18),
                ][::toward]
            )
            post = P(web, -y - 1.55, -y + 1.55).rotate((90, 0, 0))
            u = (outside + x) / 2
            eye = g.section(
                [
                    (u - 0.46, 14.65),
                    (u + 0.46, 14.65),
                    (u + 0.46, 15.55),
                    (u, 16.01),
                    (u - 0.46, 15.55),
                ]
            )
            if y > 0:
                post -= B(15.2, 34.25, 25.08, 26, 6, 14)
            m += post
            m -= P(eye, -y - 3.3, -y + 3.3).rotate((90, 0, 0))
    return g.weld(m)


def pieces(side):
    return {
        "foot": host(side),
        "lid": lid(),
        "knob": knob(),
        "cam": cam(),
        "saddle": saddle(),
        "spring": spring(),
    }
