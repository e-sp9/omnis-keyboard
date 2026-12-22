"""Insulated battery leads. The two tails are soldered to J1 after fitting the receiver."""

import numpy as np
from scipy.interpolate import CubicSpline

from . import fixtures as f
from . import harness as h
from . import shell
from .battery import contacts, lug_xy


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


def curve(points, end="natural"):
    pts = np.array(points)
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    spl = CubicSpline(t, pts, bc_type=("natural", end))
    return spl(np.linspace(0, t[-1], 150)), h.limits(spl, 0)


def leads(p, lay):
    left = lay.side == "left"
    for k, neg, r in [
        (
            "fuse_in",
            0,
            [
                [12.3, 30.4, 9.3],
                [12.979, 33.092, 9.06],
                [14.855, 34.518 if left else 35.6, 8.698],
                [*lug_xy(lay.side, "J1"), 8.3],
            ],
        ),
        (
            "fuse_out",
            0,
            [
                [*lug_xy(lay.side, "J2"), 8.35],
                # Turn towards the palm before crossing the production J3 top-entry plug.
                [22.3, 37.4 if left else 34.35, 12.001],
                [24.0, 31.9, 17.8 if left else 18.5],
                [25.0, 28.4, 22.182],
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
            ],
        ),
    ]:
        if k == "fuse_in":
            path, lim = curve(r)
            yield k, f.cable_tube(path, 1.2) - contacts()["plus"], lim
            continue
        main = tail(p, lay, bool(neg))
        # Meet the quarter circle at its exact tangent. Include the arc
        # and the pad straight when reporting the complete wire length.
        normal = shell.frame(p, lay)[0][:, 2]
        if neg:
            # Route the return between left SK7 and the receiver roof. Both
            # halves share this bend. Follow J1 on the back of the board so
            # thickness variation cannot tighten the bend at the pad.
            loop = np.array([
                [30.296, 17.8147, 30.5916],
                [31.0045, 16.8548, 32.9554],
                [31.9173, 4.6729, 29.5554],
                [31.8826, 3.8796, 29.2613],
                [30.6548, 1.5452, 29.3271],
            ])
            r.extend(loop - (p.pcb_t - 1.60) * normal)
        path, (length, radius) = curve(r + [main[-1]], (1, normal))
        length += p.pad_straights[neg] + np.pi * p.battery_radius / 2
        wire = f.cable_tube(np.vstack((path, main[-2::-1])), p.battery_wire_d)
        if neg:
            wire -= contacts()["minus"]
        yield k, wire, (length, min(radius, p.battery_radius))
