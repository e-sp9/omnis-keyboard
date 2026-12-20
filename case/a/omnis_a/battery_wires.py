"""Insulated battery leads. The two tails are soldered to J1 after fitting the receiver."""

import numpy as np
from scipy.interpolate import CubicSpline

from . import fixtures as f
from . import harness as h
from . import shell
from .battery import contacts


def tail(p, lay, negative):
    r = p.battery_radius
    theta = np.linspace(0, np.pi / 2, 49)[:, None]
    rot, centre = shell.frame(p, lay)
    w = f.main_datum(p) - p.pcb_t - p.battery_wire_d / 2
    pad = centre + rot @ [*p.battery_pads[int(negative)], w]
    angle = np.radians(p.negative_pad_angle if negative else p.battery_pad_angle)
    direction = rot @ [-np.sin(angle), -np.cos(angle), 0]
    return np.vstack(
        [
            pad,
            pad
            + (p.pad_straights[int(negative)] + r * np.sin(theta)) * direction
            - r * (1 - np.cos(theta)) * rot[:, 2],
        ]
    )


def tube(points, d=1.70):
    pts = np.array(points)
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    spl = CubicSpline(t, pts, bc_type="natural")
    return f.cable_tube(spl(np.linspace(0, t[-1], 150)), d), h.limits(spl, 0)


def leads(p, lay):
    for k, neg, r in [
        (
            "fuse_in",
            0,
            [
                [12.3, 30.4, 9.3],
                [12.979, 33.092, 9.06],
                [14.855, 34.518, 8.698],
                [17.4, 34.5, 8.3],
            ],
        ),
        (
            "fuse_out",
            0,
            [
                [18.0, 37.3, 8.35],
                [18.999, 37.297, 12.001],
                [23.007, 36.009, 17.002],
                [24.468, 30.986, 22.182],
                [25.776, 24.035, 23.441],
                [30.306, 12.76, 23.347],
                [31.394, -0.719, 23.402],
                [29.982, -11.093, 24.235],
                [27.055, -11.48, 21.47],
                [26.165, -9.214, 19.555],
                [25.477, -0.772, 22.637],
            ],
        ),
        (
            "minus_out",
            1,
            [
                [12.3, -26.9, 9.3],
                [13.175, -29.621, 9.208],
                [15.838, -31.306, 9.217],
                [23.017, -30.847, 9.554],
                [28.007, -30.433, 12.996],
                [29.939, -30.031, 19.53],
                [31.367, -26.625, 24.787],
                [30.92, -21.236, 24.861],
                [31.96, -9.904, 29.014],
                [29.374, 2.629, 27.316],
                [29.95, 17.612, 30.901],
                [30.98, 16.045, 33.83],
                [29.952, 1.626, 29.794],
            ],
        ),
    ]:
        if k == "fuse_in":
            q, lim = tube(r, 1.2)
            yield k, q - contacts()["plus"], lim
            continue
        main = tail(p, lay, bool(neg))
        q, lim = tube(r + [main[-1]])
        yield k, (q - contacts()["minus"]) + f.cable_tube(main[::-1], 1.70), lim
