"""Separate insulated leads from batt_lug J2 and the negative tab to J1."""

import numpy as np

from . import fasteners, fixtures, harness, shell


def fixed_ends(p, lay, lift, negative=False):
    x, y, sign = fasteners.battery_exit(p, lay, negative)
    r = p.battery_radius
    theta = np.linspace(0, np.pi / 2, 49)[:, None]
    cx, cy = p.aa_xy
    if negative:
        reach, height = p.minus_exit
        contact = np.array([cx + p.minus_tab[0]/2 + p.minus_terminal_bond, cy - p.aa_size[1]/2 - reach, p.aa_floor + height])
    else:
        dx, dy = p.lug_wire_xy
        contact = np.array([cx + sign*dx, cy + p.aa_size[1]/2 + p.lug_setback + dy,
                            p.aa_floor + p.aa_lug[2] + p.battery_wire_d/2])
    end = np.array([x, y, contact[2]])
    incoming = end - contact
    if np.linalg.norm(incoming) < r:
        raise ValueError("ラグから固定溝までの距離が曲げ半径より短い")
    arc = end + r * (np.sin(theta)-1) * incoming / np.linalg.norm(incoming)
    arc[:, 2] += r * (1-np.cos(theta[:, 0]))
    lug = np.vstack([contact, arc, [x, y, p.battery_clips[-1][1]]])

    # Solder tails fan out across the silk bonding stripe, clear of SK7.
    rot, centre = shell.frame(p, lay)
    w = fixtures.main_datum(p) - p.pcb_t - p.battery_wire_d / 2
    pad = centre + rot @ [*p.battery_pads[int(negative)], w] + [0, 0, lift]
    angle = np.radians(p.negative_pad_angle if negative else p.battery_pad_angle)
    direction = rot @ [-np.sin(angle), -np.cos(angle), 0]
    main = np.vstack([pad, pad + (p.pad_straights[int(negative)] + r * np.sin(theta)) * direction
                      - r * (1 - np.cos(theta)) * rot[:, 2]])
    return lug, main, (lug[-1], np.array([0., 0., 1.]), main[-1], -rot[:, 2])


def lead(p, lay, lift, negative=False):
    lug, main, ends = fixed_ends(p, lay, lift, negative)
    straight = 1.2 if negative else (.8 if lay.side == "right" and not lift else harness.STRAIGHT)
    controls = (NEGATIVE if negative else POINTS)[lay.side, lift]
    loop = harness.curve(ends, controls, straight=straight)
    length, radius = harness.limits(harness.spline(ends, controls, straight), straight)
    path = np.vstack((lug[:-1], loop, main[-2::-1]))
    wire = fixtures.cable_tube(path, p.battery_wire_d)
    if negative:
        # Bare end abuts the tab. The insulated jacket starts on the far
        # side of the short solder joint and has its own tangent.
        stem = fasteners.shaft(.60, -p.minus_terminal_bond, .25).rotate((0, 90, 0))
        wire += stem.translate(lug[0])
    return wire, path, length, min(radius, p.battery_radius)


# Waypoints of the 84 mm free span, before the right-hand reflection.
POINTS = {
    ("left", 0): (
        (30.397008, 30.282992, 20.719836),
        (30.319429, 23.965105, 22.688566),
        (31.697682, 9.969011, 23.784027),
        (32.141457, -9.899358, 22.108522),
        (29.403033, -16.751036, 21.758834),
        (25.867194, -16.721201, 20.896349),
        (23.665446, -9.892679, 19.379905),
        (25.704517, -6.25169, 17.881669),
        (28.096454, -1.699376, 19.960658),
    ),
    ("left", 48): (
        (32.646274, 32.746012, 24.683744),
        (33.436033, 28.680994, 29.009299),
        (36.658928, 23.295343, 37.076254),
        (34.886257, 12.063572, 48.051224),
        (34.63083, 1.018781, 58.235228),
        (31.059338, -5.115375, 62.344096),
        (31.883624, -4.918945, 66.416917),
        (29.686813, -1.18547, 69.069233),
    ),
    ("right", 0): (
        (21.038083, 31.245609, 18.218783),
        (24.681124, 28.330758, 19.772153),
        (26.824422, 22.225588, 20.948548),
        (31.236038, 9.742237, 23.727066),
        (32.172266, -9.952852, 22.081197),
        (29.6941, -17.131576, 21.837983),
        (25.583391, -17.044432, 20.913961),
        (23.550612, -10.084922, 19.300129),
        (24.921074, -5.665281, 18.859651),
        (26.698466, -2.547084, 20.58222),
    ),
    ("right", 48): (
        (20.054989, 31.132987, 23.323148),
        (31.390194, 28.500655, 29.429284),
        (35.397237, 22.834674, 36.939108),
        (34.971153, 11.957198, 47.95127),
        (33.741659, 1.107904, 58.069078),
        (31.883319, -3.175353, 63.254397),
        (30.823792, -3.516165, 65.821683),
        (28.87052, -1.650077, 68.498685),
    ),
}

NEGATIVE = {
    ("left", 0): (
        (32.831822, -32.663134, 19.540741),
        (33.555889, -27.074977, 22.287295),
        (41.020446, -19.786844, 21.902702),
        (46.54824, -14.719679, 22.429312),
        (43.688627, -5.952266, 21.538354),
        (34.558034, -5.059309, 27.174805),
        (30.741749, 9.645278, 30.236164),
        (32.047334, 9.314316, 26.948722),
        (32.420432, 7.348748, 25.690731),
        (32.373543, 3.65381, 26.525279),
    ),
    ("left", 48): (
        (32.01324, -31.930007, 23.973448),
        (33.963698, -26.921094, 34.953686),
        (35.059114, -18.045334, 46.021908),
        (37.972873, -10.894409, 56.908666),
        (39.944734, -0.045574, 65.081747),
        (39.754999, 4.668332, 70.961142),
        (36.967455, 3.887221, 73.828419),
        (33.006901, 1.183102, 75.153579),
    ),
    ("right", 0): (
        (32.949886, -32.492644, 19.403543),
        (33.401095, -26.848487, 21.856767),
        (40.830965, -19.779744, 22.418964),
        (44.954575, -14.432073, 22.006731),
        (41.329937, -9.831311, 20.949352),
        (33.750878, -6.326391, 27.441068),
        (30.94582, 11.16455, 31.125315),
        (31.776665, 9.76578, 26.576992),
        (32.41897, 7.23929, 25.773703),
        (32.273186, 3.404751, 26.207385),
    ),
    ("right", 48): (
        (34.276464, -32.625685, 22.577959),
        (30.229583, -31.604393, 31.687835),
        (35.544059, -18.477677, 45.428887),
        (37.281666, -10.552545, 56.543583),
        (39.173957, -0.557184, 65.687042),
        (38.117526, 2.65633, 70.65432),
        (36.437255, 2.845463, 73.009408),
        (32.969894, 1.483153, 75.293468),
    ),
}
