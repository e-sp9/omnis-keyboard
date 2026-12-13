"""Side-entry connector centre lines. Routes are measured between housing exits."""

import numpy as np
from scipy.interpolate import CubicSpline

from . import fasteners, fixtures, geom, shell


def ends(p, lay, index, lift):
    # Main board rises normally during removal. For the two rear harnesses
    # the whole upper case rises vertically from the weighted foot instead.
    r, o = shell.frame(p, lay)
    x, y, _, d, h, yaw = fixtures.main_ports(p, lay.side == "left")[index]
    q = geom.rot_z(yaw)[:, 1]
    a = o + r @ (np.array([x, y, -p.seat_t - p.pcb_t - h / 2]) + q * d / 2)
    if index:
        frame, origin = fasteners.rear_frame(p, lay)
        u, v, _, _ = fasteners.rear_ports()[index - 1]
        return (
            origin + frame @ [u, v - 2.125, p.pcb_t + 1.475],
            np.array([0.0, -1.0, 0.0]),
            a + [0.0, 0.0, lift],
            r @ q,
        )
    if lay.side == "left":
        frame, origin = shell.ball_cup_frame(p, lay)
        u, v, _, d, h = p.corner_fpc
        b = origin + frame @ [u, v + d / 2, p.corner_datum + p.pcb_t + h / 2]
    else:
        opt, centre = fixtures.optical_frame(p)
        m, t = fasteners.optical_mount(p)
        frame = opt @ m
        b = centre + opt @ t + frame @ [p.sensor_port_x, p.sensor_wh[1] / 2, p.sensor_connector[2] / 2]
    if lift == "rear":
        return b, frame[:, 1], a + [0.0, 0.0, 12.0], r @ q
    return b, frame[:, 1], a + lift * r[:, 2], r @ q


def curve(endpoints, controls, samples=121):
    start, first, end, last = endpoints
    points = np.vstack([start, np.reshape(controls, (-1, 3)), end])
    ticks = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    return CubicSpline(ticks, points, bc_type=((1, first), (1, -last)))(np.linspace(0, ticks[-1], samples))


def envelope(path, ends, diameter):
    tube = fixtures.cable_tube(path, diameter)
    for pt, direction in (ends[:2], ends[2:]):
        cap = geom.convex([geom.Plane.through(direction, pt)])
        tube -= cap ^ geom.Manifold.cube((2.5, 2.5, 2.5), True).translate(tuple(pt))
    return tube


# Control points are in the assembled half's coordinates, before mirroring.
# Recompute connector mouths and tangents from the board placement on every run.
DIAMETERS = (None, 1.6, 1.35)


def path(p, lay, index=0, lift=0):
    from .routes import CONTROLS

    return curve(ends(p, lay, index, lift), CONTROLS[lay.side, index, lift])


def tube(p, lay, index, lift=0):
    return envelope(path(p, lay, index, lift), ends(p, lay, index, lift), DIAMETERS[index] or p.wire_d)


def rear(p, lay, lift=0):
    return tube(p, lay, 1, lift) + tube(p, lay, 2, lift)
