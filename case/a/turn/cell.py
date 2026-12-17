"""Inverted holder and moving cell. All dimensions not on the cited drawing are hypotheses."""

import numpy as np
from manifold3d import Manifold

from omnis_a import assembly, battery, fixtures, shell
from omnis_a import fasteners as f

from .geometry import B, P, X, Y, circle, frame, p, t

BACK = t.extra + t.holder_back
Z = BACK - t.cell_depth


def barrel(x, z, r, y0, y1):
    return P(circle(r, x, z), -y1, -y0).rotate((90, 0, 0))


def holder(
    width=17.0, length=57.0, height=14.0, end=2.0, low=8.1, high=13.0, spread=0.0
):
    b = length / 2
    w = width / 2
    shell = B(X - w, X + w, -b, b, BACK - 1.4, BACK)
    for d in (-1, 1):
        y0, y1 = sorted((d * b, d * (b - end)))
        shell += B(X - w, X + w, y0, y1, BACK - height, BACK)
        x0, x1 = sorted((X + d * w, X + d * (w - 1.12)))
        shell += B(x0, x1, -b, b, BACK - low, BACK)
        shell += B(
            x0 + spread * d, x1 + spread * d, -9, 9, BACK - high, BACK - low + 0.25
        )
    # Single reverse-insertion stop on the side opposite the + mounting hole.
    return shell + B(
        X - 4, X - 2.5, b - end - 2, b - end + 0.1, BACK - 7.4, BACK - 1.35
    )


def cell():
    return barrel(X, Z, 7.25, -25.1, 24.4) + barrel(X, Z, 2.75, 24.4, 25.4)


def tape():
    # Two thin loops, one pull tab connecting them along the cylinder.
    strip = B(X - 3, X + 3, -16, 16, Z - 7.52, Z - 7.36)
    for y in (-15, 15):
        strip += barrel(X, Z, 7.39, y - 2, y + 2) - barrel(X, Z, 7.25, y - 3, y + 3)
    return strip


def reference_lug(neg):
    # Side view of the as-received lug, before aligning or soldering.
    d = -1 if neg else 1
    lo, hi = sorted((28.5 * d, 28.95 * d))
    lo2, hi2 = sorted((29.35 * d, 30.05 * d))
    return (
        barrel(X, BACK - 8.5, 2.75, lo, hi) + barrel(X, BACK - 2.4, 1.35, lo2, hi2)
    ).hull()


def pull(m, shift=0.55, angle=0, up=0):
    pivot = np.array([0, -25.1, Z])
    shift -= max(0.0, 7.25 * np.sin(np.radians(angle)) - 0.77)
    return (
        m.translate(-pivot).rotate((-angle, 0, 0)).translate(pivot + [0, -shift, -up])
    )


def solder(neg):
    return np.array([X + 3.08, -29.81, 12.45] if neg else [X - 2.8, 30.31, 11.4])


def lug(neg):
    # The drawn lug and a sleeved rigid termination to the wire start.
    # Measure the assembled depth and verify solder support before installation.
    tail = (X, (-1 if neg else 1) * 29.85, BACK - 2.4)
    bead = Manifold.sphere(0.85, 24)
    return (
        reference_lug(neg) + (bead.translate(solder(neg)) + bead.translate(tail)).hull()
    )


def lead(side, neg, lift=0, shift=(0, 0, 0), local=False):
    lay = assembly.layout(p, side)
    start = solder(neg) + shift
    x, y, _ = f.battery_exit(p, lay, neg)
    v = np.array([x, y - Y, start[2]]) - start
    u = v / np.linalg.norm(v)
    r = p.battery_radius
    a = np.linspace(0, np.pi / 2, 49)[:, None]
    bend = start + v + r * (np.sin(a) - 1) * u
    bend[:, 2] += r * (1 - np.cos(a[:, 0]))
    if local:
        return fixtures.cable_tube(
            np.vstack((start, bend, [x, y - Y, t.extra + 14.0])), p.battery_wire_d
        )
    old = battery.fixed_ends(p, lay, lift, neg)[0]
    route = battery.lead(p, lay, lift, neg)[1]
    points = np.vstack((start, bend, route[len(old) - 1 :] + [0, -Y, t.extra]))
    return fixtures.cable_tube(points, p.battery_wire_d)


def antenna(side):
    lay = assembly.layout(p, side)
    u, v = p.left_mcu_uv if side == "left" else p.mcu_uv
    z = fixtures.main_datum(p) - p.pcb_t
    return frame(
        shell.to_world(p, lay, B(u - 4, u + 4, v - 7.9, v - 4.4, z - 2.5, z + p.pcb_t))
    )


def bulk():
    # Entire box of possible placements. Corners at maximum width and height.
    return B(X - 9.25, X + 9.25, -29.5, 29.5, BACK - 15, BACK + 0.5)


def shells():
    return holder(17.5, 58, 14.5, 2.2, 8.6, 13.5, 0.55)
