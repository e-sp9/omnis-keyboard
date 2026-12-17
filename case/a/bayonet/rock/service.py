"""K1–K5. Distinguish holder fit from interference with the enclosure."""

from itertools import product

import numpy as np
from omnis_a import analysis, battery

from . import model as m
from .audit import fixed, volume, write
from .hands import opened
from .model import ADD, AX, AY, BACK, B, P


def housing(side, w, l, h):
    if (w, l, h) == (17, 57, 14):
        return fixed(side)[:3]
    return m.stator(side, l, h, w), fixed(side)[1], m.tray(side, l, h, w)


def metal(side):
    lay = m.assembly.layout(P, side)
    bays = m.shell.weight_bays(m.WEIGHTS, lay)
    return [
        analysis.weight_box(P, b, 1, ADD + 1.4, ADD + 1.4 + q[3] * P.weight_t)
        for b, q in zip(bays, P.cells(side))
    ]


def u5(side):
    z = ADD + BACK
    zone = m.zone(side)
    result = []
    for a in [0, 0.5, 1, 1.5, 2, 3]:
        q = np.sin(np.deg2rad(a))
        pieces = [
            B(-9.45, 9.45, -29.7, 29.7, -14.5, 0),
            B(-3.7, 3.7, -32.2, 32.2, -11.5, -1.9),
        ]
        body = [p.rotate((-a, 0, 0)).translate((AX, AY, z + 0.65)) for p in pieces]
        body.append(
            B(
                AX - 9.45,
                AX + 9.45,
                AY - 29.7 - 14.5 * q,
                AY + 29.7 + 14.5 * q,
                z - 15.15 - 29.7 * q,
                z + 0.65 + 29.7 * q,
            )
        )
        result.append([a, *[zone.min_gap(p, 20) for p in body]])
    return result


def sweep(side):
    seat, fr, tr, _, plate = fixed(side)
    fixture = tr + fr + seat
    cropped = fixture ^ B(0, 46, -37, 34, -1, 23)
    h = m.assembly.half(P, side, knurl=False)
    pack = m.box() + m.lugs() + m.sling()
    mounted = fixture + plate + pack
    checks = {}
    for n, item in h.items():
        if n in ("foot", "battery"):
            continue
        o = item.translate((0, 0, ADD))
        checks[n] = [
            volume(mounted, o),
            pack.min_gap(o, 10),
            plate.min_gap(o, 10),
            tr.min_gap(o, 10),
        ]
    result = {
        "hardware": checks,
        "U5": u5(side),
        "weights": [],
        "variants": [],
        "leads": [],
        "spread": [],
        "band": [],
        "service": [],
        "insert": [],
        "follow": [],
    }
    for block in metal(side):
        result["weights"].append(
            [
                volume(mounted, block),
                block.min_gap(seat, 5),
                block.min_gap(m.lugs() + m.box(), 5),
            ]
        )
    for neg, lift in product([False, True], [0, 48]):
        wire, path, L, r = battery.lead(P, m.assembly.layout(P, side), lift, neg)
        cable = wire.translate((0, 0, ADD))
        result["leads"].append(
            [
                neg,
                lift,
                path[0].tolist(),
                L,
                r,
                volume(cable, mounted),
                cable.min_gap(m.lugs(), 5),
            ]
        )
    for w, l, hgt in [(17, 57, 14), *product([16.5, 17.5], [56, 58], [13.5, 14.5])]:
        s, f, t = housing(side, w, l, hgt)
        stat = (s + f + t) ^ B(0, 41, -38, 36, 0, 22)
        box = m.box(w, l, hgt)
        b = box + m.lugs(l)
        clip = opened(w, 2.35, l, hgt)
        region = B(
            AX - 11.1, AX + 11.1, AY - 10, AY + 10, ADD + BACK - 13, ADD + BACK - 8.1
        )
        column = B(
            AX - 7.75, AX + 7.75, AY - l / 2 + 1.3, AY + l / 2 - 1.3, -1, ADD + 1.5
        )
        offsets = list(product([-0.5, 0, 0.5], repeat=3))
        corners = []
        for u, v in product([-1, 1], repeat=2):
            a, b0 = sorted([AX + u * 5.6, AX + u * w / 2])
            c, d = sorted([AY + v * (l / 2 - 2), AY + v * l / 2])
            contact = m.g.rect((a + b0) / 2, (c + d) / 2, b0 - a, d - c)
            plane = s.slice(ADD + BACK - hgt - 0.121)
            corners.append(
                min(
                    (contact.translate((i, j)) ^ plane).area()
                    for i, j in product([-0.5, 0.5], repeat=2)
                )
            )
        result["variants"].append(
            {
                "size": [w, l, hgt],
                "fit": volume(b, stat),
                "gauge": volume(b, cropped),
                "shift": max(volume(b.translate(k), stat + plate) for k in offsets),
                "play": [
                    volume(b.translate((x, y, z)), stat)
                    for x, y, z in [(0.33, 0, 0), (0, 0.33, 0), (0, 0, -0.13)]
                ],
                "corners": corners,
                "spread": volume(stat, clip),
                "K2": max(volume(stat, region.translate(k)) for k in offsets),
                "K1": [volume(column, j) for j in [f, s, t]],
                "lug": [
                    m.lugs(l).min_gap(stat, 4),
                    max(volume(m.lugs(l).translate(k), stat) for k in offsets),
                ],
                "components": [len(s.decompose()), len(t.decompose())],
            }
        )
    for g in [0, 1.25, 2.05, 2.35]:
        result["spread"].append(
            [g, volume(cropped, opened(17, g)), volume(m.cell(), opened(17, g))]
        )
    # A relaxed horizontal free end, as a control for the two-leg draw.
    for d, a in [(i / 4, 0) for i in range(31)]:
        strap = m.sling(d, a)
        cell = m.cell().translate((0, 0, -d))
        result["band"].append(
            [
                d,
                a,
                volume(strap, cropped),
                volume(strap, plate),
                volume(strap, cell),
                volume(strap, opened()),
                volume(cell, opened()),
            ]
        )
    for dia, l in product((13.7, 14.5), (49.5, 50.5)):
        cell = m.cell(dia, l)
        # A vertical sweep of the full diameter including the wrap.
        z = cell.bounding_box()[5]
        y = AY + 24.5 - l
        envelope = B(AX - dia / 2 - 0.05, AX + dia / 2 + 0.05, y, y + l - 1, -4, z)
        offset = list(product([-0.5, 0.5], repeat=2))
        result["service"].append(
            [
                dia,
                l,
                volume(envelope, cropped),
                max(volume(envelope.translate((x, y, 0)), cropped) for x, y in offset),
                max(
                    volume(cell.translate((0, 0, -d)), cropped)
                    for d in np.arange(0, 20.1, 0.5)
                ),
            ]
        )
    pivot = np.array([AX, AY - 26, ADD + BACK - 8.71])
    for a in np.arange(0, 16.21, 0.2):
        o = m.cell().translate(-pivot).rotate((-float(a), 0, 0)).translate(pivot)
        result["insert"].append([float(a), volume(o, cropped), volume(o, opened())])
        # Pivot around a point on the negative face, not a fixed centre
        # of the negative terminal. Compare against the bare holder clips.
        shift = 5 * np.sin(np.deg2rad(a))
        test = o.translate((0, shift, 0))
        result["follow"].append(
            [float(a), shift, volume(test, cropped), volume(test, opened())]
        )
    return result


if __name__ == "__main__":
    d = {}
    for s in m.assembly.SIDES:
        d[s] = sweep(s)
        write("service", d)
        print(s, d[s]["variants"][0], d[s]["service"], flush=True)
