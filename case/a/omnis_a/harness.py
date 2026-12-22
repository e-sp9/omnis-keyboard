"""Top-entry main and corner, side-entry USB. Routes are measured between housing exits."""

import numpy as np
from scipy.interpolate import CubicSpline

from . import fasteners, fixtures, geom, shell


OPEN = 48.0
STRAIGHT = 3.01
LENGTHS = {"left": (45.0, 94.0, 115.0), "right": (86.0, 98.0, 115.0)}


def ends(p, lay, index, lift):
    # With all plugs installed the complete upper shell lifts vertically.
    r, o = shell.frame(p, lay)
    x, y, *_ = fixtures.main_ports(p, lay.side == "left")[index]
    end = o + r @ [x, y, -p.seat_t - p.pcb_t - p.sh_mated] + [0., 0., lift]
    if index:
        frame, origin = fasteners.rear_frame(p, lay)
        u, v, _, _ = fasteners.rear_ports()[index - 1]
        start = origin + frame @ [u, v - 2.125, p.pcb_t + 1.475]
        return start, np.array([0., -1., 0.]), end, -r[:, 2]
    if lay.side == "left":
        frame, origin = shell.ball_cup_frame(p, lay)
        u, v, *_ = p.corner_fpc
        start = origin + frame @ [u, v, p.corner_datum + p.pcb_t + p.sh_mated]
        return start + [0., 0., lift], frame[:, 2], end, -r[:, 2]
    opt, centre = fixtures.optical_frame(p)
    m, t = fasteners.optical_mount(p)
    frame = opt @ m
    start = centre + opt @ t + frame @ [.63, 11.1, 1.45]
    return start, frame[:, 1], end, -r[:, 2]


def controls(p, lay, index, lift):
    from .routes import CONTROLS

    if lay.side == "left" and index == 0:
        frame, origin = shell.ball_cup_frame(p, lay)
        return np.array(CONTROLS["corner"]) @ frame.T + origin + [0, 0, lift]
    return CONTROLS[lay.side, index, lift]


def spline(endpoints, controls, straight=STRAIGHT):
    # Keep the crimp exits straight. The cubic starts *after* the straight
    # tails and uses the actual connector axes as its boundary tangents.
    start, first, end, last = endpoints
    points = np.vstack([start + first * straight, np.reshape(controls, (-1, 3)), end + last * straight])
    ticks = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    bend = CubicSpline(ticks, points, bc_type=((1, first), (1, -last)))
    return bend


def curve(endpoints, controls, samples=161, straight=STRAIGHT):
    start, first, end, last = endpoints
    bend = spline(endpoints, controls, straight)
    return np.vstack(
        [
            np.linspace(start, start + first * straight, 8, endpoint=False),
            bend(np.linspace(0, bend.x[-1], samples)),
            np.linspace(end + last * straight, end, 9)[1:],
        ]
    )


def bend_limits(p, lay, index, lift):
    """Length and minimum radius of the continuous spline between straight tails."""
    return limits(spline(ends(p, lay, index, lift), controls(p, lay, index, lift)), STRAIGHT)


def limits(bend, straight):
    from numpy.polynomial import Polynomial

    # For each cubic the radius squared is A³/B, with A=v.v, B=|v×a|².
    # Check both ends and every stationary point, including between mesh rings.
    minimum = np.inf
    length = 2 * straight
    nodes, weights = np.polynomial.legendre.leggauss(24)
    for k, span in enumerate(np.diff(bend.x)):
        v = [Polynomial(coeff[::-1]).deriv() for coeff in bend.c[:, k, :].T]
        acc = [component.deriv() for component in v]
        square = sum(t * t for t in v)
        cross = sum((v[j - 1] * acc[j] - v[j] * acc[j - 1]) ** 2 for j in range(3))
        roots = (3 * square.deriv() * cross - square * cross.deriv()).roots()
        for x in [0.0, span] + [r.real for r in roots if abs(r.imag) < 1e-6 and 0 < r.real < span]:
            minimum = min(minimum, np.sqrt(max(square(x), 0.0) ** 3 / max(cross(x), 1e-16)))
        length += span / 2 * (weights @ np.sqrt(square(span / 2 * (nodes + 1))))
    return length, minimum


def envelope(path, ends, diameter):
    tube = fixtures.cable_tube(path, diameter)
    for pt, direction in (ends[:2], ends[2:]):
        cap = geom.convex([geom.Plane.through(direction, pt)])
        tube -= cap ^ geom.Manifold.cube((2.5, 2.5, 2.5), True).translate(tuple(pt))
    return tube


# Control points are in the assembled half's coordinates, before mirroring.
# Recompute connector mouths and tangents from the board placement on every run.
DIAMETERS = (None, 1.66, 1.35)


def path(p, lay, index=0, lift=0):
    return curve(ends(p, lay, index, lift), controls(p, lay, index, lift), 401)


def tube(p, lay, index, lift=0):
    return envelope(path(p, lay, index, lift), ends(p, lay, index, lift), DIAMETERS[index] or p.wire_d)


def rear(p, lay, lift=0):
    return tube(p, lay, 1, lift) + tube(p, lay, 2, lift)
