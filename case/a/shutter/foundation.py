"""Shared dimensions and reference solids adapted from d8025fca, before X reflection."""

from dataclasses import replace

import numpy as np
from manifold3d import Manifold as M
from omnis_a import analysis, assembly, fixtures, pcb, shell
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P

WEIGHTS = replace(P, weight_cells=((43.35, 9.4, True, 8), (60.8, 13.1, False, 8), *P.weight_cells[2:]))
ADD, PLANE, LIP = 6.0, 2.4, 0.2
BACK, AX, AY = 13.3, 24.45, -1.35
B = g.box
N = 360


def drum(x, y, r, z, h):
    return M.cylinder(h - z, r, r, N).translate((x, y, z))


def mirror(obj, side):
    return obj if side == "left" else obj.mirror((1, 0, 0))


def outer(side, z, h):
    return g.prism(shell.foot_outline(P, assembly.layout(P, side)), z, h)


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


def tray(side, length=57, height=14, width=17):
    lay = assembly.layout(P, side)
    m = (assembly.foot_world(WEIGHTS, side) + shell.pad_pockets(P, lay)).translate((0, 0, ADD))
    m ^= B(-1, 125, -70, 70, ADD, 90)
    for x, y in P.base_screws:
        m += drum(x, y, 4.55, ADD, ADD + 5.55)
        bore = 3.85 if y >= 0 else 3.77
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
    m += g.loft(g.rect(36.725, AY, 0.95, 21.6), 11.85, g.rect(35.45, AY, 3.5, 21.6), 14.50)
    m += B(33.7, 37.2, AY - 10.8, AY + 10.8, 14.50, 18.9)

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


def volume(a, b):
    return abs((a ^ b).volume())


def socket_radius(side, y):
    return 3.85 if y >= 0 else 3.77


def opened(w=17, gap=2.05, length=57, h=14):
    body = box(w, length, h)
    z = ADD + BACK
    for sign in [-1, 1]:
        piece = body ^ B(*sorted([AX, AX + 12 * sign]), AY - 9, AY + 9, z - 14, z - 8.1)
        body = body - piece + piece.translate((sign * gap, 0, 0))
    return body


def metal(side):
    lay = assembly.layout(P, side)
    bays = shell.weight_bays(WEIGHTS, lay)
    return [
        analysis.weight_box(P, b, 1, ADD + 1.4, ADD + 1.4 + q[3] * P.weight_t)
        for b, q in zip(bays, P.cells(side))
    ]


def screw(side, st, fr, tr):
    base = assembly.half(P, side, knurl=False)["base"].translate((0, 0, ADD))
    rows = []
    for x, y in P.base_screws:
        z = ADD + P.m2_head_depth
        bore = drum(x, y, 1, z - 0.02, ADD + P.foot_h)
        head = drum(x, y, 2, z - 2, z)
        diag = drum(x, y, 2, z - 2, z + 0.02)
        area = drum(x, y, 8, 0, 1).slice(0.5)
        contacts = []
        for lower, upper, h in [
            (fr, st, PLANE),
            (st, tr, ADD),
            (tr, base, ADD + P.foot_h),
        ]:
            contacts.append(area ^ lower.slice(h - 0.001) ^ upper.slice(h + 0.001))
        seats = fr.slice(z + 0.001) ^ drum(x, y, 1.9, 0, 1).slice(0.5)
        eccentric = [
            (fr.slice(z + 0.001) ^ drum(x + shift, y, 1.9, 0, 1).slice(0.5)).area()
            for shift in [0.1, 0.2, 0.3]
        ]
        rows.append(
            {
                "x": x,
                "stack_mm2": [c.area() for c in contacts],
                "projected_mm2": (contacts[0] ^ contacts[1] ^ contacts[2]).area(),
                "eccentric38": eccentric,
                "seat38_mm2": seats.area(),
                # M2 minimum bearing diameter from JIS B 1176:2014.
                "dw348": [[r, np.pi * max(0, 1.74**2 - r**2)] for r in (1.69, 1.79)],
                # Flat part of a rounded 3.80 head and a rounded seat.
                # Radius 1.79 + 0.01 radial print allowance at the bore.
                "flat_contact_mm2": [
                    [
                        dx,
                        r,
                        (drum(x + dx, y, 1.80, 0, 1) - drum(x, y, r, 0, 1)).volume(),
                    ]
                    for dx in (0, 0.15)
                    for r in (1.69, 1.79, 1.80, 1.82, 1.83)
                ],
                "post_end_clearance": socket_radius(side, y)
                - (socket_radius(side, y) - 1.25) / 2.6
                - 2.25,
                "engagement": 6 - (ADD + P.foot_h - z),
                "y": y,
                "shaft": [volume(o, bore) for o in (st, fr, tr)],
                "head": volume(head, fr),
                "head38": volume(drum(x, y, 1.9, z - 2, z + 0.02), fr) / 0.02,
                "seat_area": volume(diag, fr) / 0.02,
                "head_depth": z + LIP - 2,
            }
        )
    return rows
