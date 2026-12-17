"""Retainer insertion, anchor slots, bridge contacts, screw path and holder stops."""

import numpy as np

from . import model as m
from .audit import fixed, volume, write
from .hands import opened


def screw(side, st, fr, tr):
    base = m.assembly.half(m.P, side, knurl=False)["base"].translate((0, 0, m.ADD))
    rows = []
    for x, y in m.P.base_screws:
        z = m.ADD + m.P.m2_head_depth
        bore = m.drum(x, y, 1, z - 0.02, m.ADD + m.P.foot_h)
        head = m.drum(x, y, 2, z - 2, z)
        diag = m.drum(x, y, 2, z - 2, z + 0.02)
        area = m.drum(x, y, 8, 0, 1).slice(0.5)
        contacts = []
        for lower, upper, h in [
            (fr, st, m.PLANE),
            (st, tr, m.ADD),
            (tr, base, m.ADD + m.P.foot_h),
        ]:
            contacts.append(area ^ lower.slice(h - 0.001) ^ upper.slice(h + 0.001))
        seats = fr.slice(z + 0.001) ^ m.drum(x, y, 1.9, 0, 1).slice(0.5)
        eccentric = [
            (fr.slice(z + 0.001) ^ m.drum(x + shift, y, 1.9, 0, 1).slice(0.5)).area()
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
                        (
                            m.drum(x + dx, y, 1.80, 0, 1) - m.drum(x, y, r, 0, 1)
                        ).volume(),
                    ]
                    for dx in (0, 0.15)
                    for r in (1.69, 1.79, 1.80, 1.82, 1.83)
                ],
                "post_end_clearance": m.socket_radius(side, y)
                - (m.socket_radius(side, y) - 1.25) / 2.6
                - 2.25,
                "engagement": 6 - (m.ADD + m.P.foot_h - z),
                "y": y,
                "shaft": [volume(o, bore) for o in (st, fr, tr)],
                "head": volume(head, fr),
                "head38": volume(m.drum(x, y, 1.9, z - 2, z + 0.02), fr) / 0.02,
                "seat_area": volume(diag, fr) / 0.02,
                "head_depth": z + m.LIP - 2,
            }
        )
    return rows


def fit(side):
    st, fr, tr, _, pl = fixed(side)
    mount = st + tr
    z = m.ADD + m.BACK
    fixed_objects = [mount, m.box() + m.lugs(), m.sling()]
    # A tongue can first slide along the rear of the open carrier. Pitch up
    # the opposite end for the entry, lower it and withdraw by 2.5 mm.
    base = np.array([0.0, -31.15, z])
    route = []
    for off, angle, rise in [
        *[(a, 4, 0.33) for a in np.linspace(2.75, -2.5, 22)],
        *[(-2.5, a, 0.33 * a / 4) for a in np.linspace(4, 0, 17)],
        *[(a, 0, 0) for a in np.linspace(-2.5, 0, 11)],
    ]:
        v = np.array([0, off, 0])
        o = pl.translate(v - base).rotate((angle, 0, 0)).translate(base + [0, 0, rise])
        route.append([off, angle, rise, *[volume(o, k) for k in fixed_objects]])
    # A detached band is indivisible. Check how far the T-end would cut
    # into the plate if pulled through the hole without folding.
    band = m.sling()
    bandtest = [
        [d, volume(band.translate((0, 0, d)), pl)]
        for d in [0, 0.15, 0.3, 0.5, 0.85, 1, 1.35, 1.5]
    ]
    extended = []
    for d in [0, 0.25, 0.5]:
        for x in [-d, d]:
            raised = opened(17, 2.35).translate((x, d, 0))
            extended.append([x, d, volume(raised, mount), volume(raised, m.sling())])
    return {
        "screw": screw(side, st, fr, tr),
        "route": route,
        "anchor": bandtest,
        "clip": extended,
    }


if __name__ == "__main__":
    data = {s: fit(s) for s in m.assembly.SIDES}
    for s, q in data.items():
        print(
            s, q["screw"][0], np.array(q["route"]).max(axis=0), q["anchor"], q["clip"]
        )
    write("fit", data)
