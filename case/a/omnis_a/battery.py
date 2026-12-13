"""Insulated VBAT wire from batt_lug J2 to the B-side of main J1."""

import numpy as np

from . import fasteners, fixtures, harness, shell


def fixed_ends(p, lay, lift):
    x, y, sign = fasteners.battery_exit(p, lay)
    r = p.battery_radius
    theta = np.linspace(0, np.pi / 2, 49)
    z = p.aa_floor + p.aa_lug[2] + p.battery_wire_d / 2
    arc = np.column_stack((x + sign * r * (np.sin(theta) - 1),
                           np.full_like(theta, y), z + r * (1 - np.cos(theta))))
    lug = np.vstack([[p.aa_xy[0] + sign * p.lug_wire_xy[0], y, z], arc,
                     [x, y, p.battery_clips[-1][1]]])

    # Leave the solder joint diagonally to clear SK7. The jacket passes
    # through the bonding stripe on B.Cu before turning away from the PCB.
    rot, centre = shell.frame(p, lay)
    w = fixtures.main_datum(p) - p.pcb_t - p.battery_wire_d / 2
    pad = centre + rot @ [*p.battery_pads[0], w] + [0, 0, lift]
    angle = np.radians(p.battery_pad_angle)
    direction = rot @ [-np.sin(angle), -np.cos(angle), 0]
    main = np.vstack([pad, pad + (2 + r * np.sin(theta[:, None])) * direction
                      - r * (1 - np.cos(theta[:, None])) * rot[:, 2]])
    return lug, main, (lug[-1], np.array([0., 0., 1.]), main[-1], -rot[:, 2])


def lead(p, lay, lift):
    lug, main, ends = fixed_ends(p, lay, lift)
    straight = .8 if lay.side == "right" and not lift else harness.STRAIGHT
    controls = POINTS[lay.side, lift]
    loop = harness.curve(ends, controls, straight=straight)
    length, radius = harness.limits(harness.spline(ends, controls, straight), straight)
    path = np.vstack((lug[:-1], loop, main[-2::-1]))
    return fixtures.cable_tube(path, p.battery_wire_d), path, length, min(radius, p.battery_radius)


# Waypoints of the 84 mm free span, before the right-hand reflection.
POINTS = {
    ("left", 0): (
        (30.39421, 30.244194, 20.685825),
        (30.307433, 23.964362, 22.67805),
        (31.743245, 9.974008, 23.775814),
        (32.201009, -9.915998, 22.111238),
        (29.345117, -16.686295, 21.753618),
        (25.89788, -16.668465, 20.896268),
        (23.739531, -9.926573, 19.350984),
        (25.591887, -6.158242, 17.999617),
        (28.113983, -1.815556, 20.104149),
    ),
    ("left", 48): (
        (32.884151, 33.223523, 24.791003),
        (33.209872, 28.445716, 28.717751),
        (36.656316, 23.326734, 37.087244),
        (34.882995, 12.05533, 48.042802),
        (34.635334, 1.008883, 58.25461),
        (30.961668, -4.965927, 62.42049),
        (31.953077, -4.914569, 66.4324),
        (29.619702, -1.302296, 69.434183),
    ),
    ("right", 0): (
        (20.855707, 31.398311, 18.26329),
        (24.580476, 28.246727, 19.551804),
        (26.82805, 22.23535, 20.985557),
        (31.223245, 9.734177, 23.682907),
        (32.159502, -9.960124, 22.092368),
        (29.604838, -16.999495, 21.815418),
        (25.666831, -16.919802, 20.912354),
        (23.658314, -10.100168, 19.294038),
        (24.804427, -5.604084, 19.005721),
        (26.6759, -2.663936, 20.701721),
    ),
    ("right", 48): (
        (20.053432, 31.133302, 23.324015),
        (31.390971, 28.501271, 29.428762),
        (35.397977, 22.834872, 36.939187),
        (34.971236, 11.957215, 47.951296),
        (33.741283, 1.108272, 58.06948),
        (31.894003, -3.194879, 63.250002),
        (30.807131, -3.453163, 65.795088),
        (28.815732, -1.856399, 68.695308),
    ),
}
