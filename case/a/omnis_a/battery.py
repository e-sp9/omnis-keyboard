"""Separate insulated leads from batt_lug J2 and the negative tab to J1."""

import numpy as np

from . import fasteners, fixtures, harness, shell


def laces(p, lay, negative):
    """Swept Ø0.50 cord with a 1 mm knot on the side facing away from the cell."""
    from . import geom as g

    x, y, sign = fasteners.battery_exit(p, lay, negative)
    sense = -1 if negative else 1
    u, v = -p.battery_wire_d/2-.26, p.tie_depth+.28
    eye = p.tie_eye if negative else p.tie_eye-.2
    points = [(u, v), (eye, v), (eye, -v), (u, -v)]
    # Circumscribed prisms enclose the strands, including the bends.
    segments = []
    for a, b in zip(points, points[1:]+points[:1]):
        lo, hi = np.minimum(a,b)-.25, np.maximum(a,b)+.25
        segments.append(g.box(lo[0],hi[0],lo[1],hi[1],-.25,.25))
    knot = g.box(.25,1.25,*sorted((sense*(v-.25),sense*(v+.75))),-.5,.5)
    ring = g.union_all(segments) + knot
    if sign < 0:
        ring = ring.mirror((1,0,0))
    return [ring.translate((x, y, (a+b)/2-.10)) for a,b in p.battery_clips]


def fixed_ends(p, lay, lift, negative=False):
    x, y, sign = fasteners.battery_exit(p, lay, negative)
    r = p.battery_radius
    theta = np.linspace(0, np.pi / 2, 49)[:, None]
    cx, cy = p.aa_xy
    if negative:
        reach, height = p.minus_exit
        contact = np.array([cx + p.minus_tab[0]/2 + p.minus_terminal_bond, cy - p.aa_size[1]/2 - reach, p.aa_floor + p.aa_height - height])
    else:
        dx, dy = p.lug_wire_xy
        contact = np.array([cx + dx, cy + p.aa_size[1]/2 + p.lug_setback + dy,
                            6.0])
    end = np.array([x, y, contact[2]])
    incoming = end - contact
    if np.linalg.norm(incoming) < r:
        raise ValueError("ラグから固定溝までの距離が曲げ半径より短い")
    arc = end + r * (np.sin(theta)-1) * incoming / np.linalg.norm(incoming)
    arc[:, 2] += r * (1-np.cos(theta[:, 0]))
    if negative:
        start = [contact]
    else:
        top = p.aa_floor+p.aa_height-p.aa_lug[2]
        elbow = contact + r*(1-np.cos(theta))*incoming/np.linalg.norm(incoming)
        elbow[:,2] += r*(1-np.sin(theta[:,0]))
        start = np.vstack([contact+[0,0,top-.10-contact[2]],elbow])
    lug = np.vstack([start, arc, [x, y, p.battery_clips[-1][1]]])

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
    straight = 1.2 if negative else (.8 if not lift else harness.STRAIGHT)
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
    else:
        # Bare end enters the inverted lug from below. Keep the insulated
        # bend away from the PCB edge even on the shorter right-hand run.
        wire += fasteners.shaft(.60, 0., .10).translate(lug[0])
    return wire, path, length, min(radius, p.battery_radius)


# Waypoints of the 84 mm free span, before the right-hand reflection.
POINTS = {
    ("left", 0): (
        (20.838659, 31.158896, 18.522838),
        (24.533229, 28.370801, 20.327086),
        (26.804256, 22.270923, 21.319742),
        (31.174078, 9.71906, 23.638075),
        (32.074235, -9.949921, 22.102766),
        (29.566964, -16.845222, 21.793494),
        (25.728982, -16.76757, 20.909095),
        (23.696076, -10.096794, 19.334143),
        (24.957896, -5.705072, 18.978067),
        (26.603628, -2.494307, 20.562237),
    ),
    ("left", 48): (
        (20.096425, 31.131851, 23.290377),
        (31.339638, 28.477583, 29.449009),
        (35.330051, 22.826791, 36.936647),
        (34.920496, 11.955157, 47.94887),
        (33.680458, 1.113804, 58.072755),
        (31.839717, -3.141164, 63.266097),
        (30.7925, -3.481489, 65.808925),
        (28.855974, -1.651306, 68.482772),
    ),
    ("right", 0): (
        (20.856094, 31.19027, 18.483942),
        (24.609111, 28.279006, 19.743893),
        (26.826348, 22.232487, 20.956012),
        (31.175745, 9.722915, 23.661937),
        (32.080158, -9.949182, 22.095718),
        (29.572621, -16.856637, 21.800133),
        (25.721945, -16.778786, 20.907984),
        (23.687825, -10.095717, 19.332364),
        (24.956251, -5.703363, 18.972126),
        (26.607511, -2.49739, 20.562625),
    ),
    ("right", 48): (
        (20.096425, 31.131851, 23.290377),
        (31.339638, 28.477583, 29.449009),
        (35.330051, 22.826791, 36.936647),
        (34.920496, 11.955157, 47.94887),
        (33.680458, 1.113804, 58.072755),
        (31.839717, -3.141164, 63.266097),
        (30.7925, -3.481489, 65.808925),
        (28.855974, -1.651306, 68.482772),
    ),
}

NEGATIVE = {
    ("left", 0): (
        (32.825896, -32.65331, 19.531476),
        (33.566945, -27.075722, 22.275544),
        (40.998269, -19.751684, 21.905914),
        (46.523837, -14.713522, 22.423729),
        (43.676045, -5.976352, 21.554508),
        (34.571497, -5.036536, 27.172776),
        (30.757412, 9.606161, 30.216912),
        (32.035764, 9.302335, 26.961773),
        (32.417332, 7.350572, 25.689374),
        (32.373128, 3.655615, 26.526859),
    ),
    ("left", 48): (
        (32.022438, -31.924815, 23.968834),
        (33.951763, -26.894198, 34.9386),
        (35.078421, -18.059079, 46.028216),
        (37.964027, -10.860053, 56.878864),
        (39.924738, -0.061222, 65.109169),
        (39.67348, 4.558017, 70.947879),
        (36.955681, 3.849553, 73.773086),
        (33.008699, 1.240714, 75.201192),
    ),
    ("right", 0): (
        (32.942058, -32.484067, 19.396192),
        (33.411721, -26.847052, 21.845603),
        (40.808455, -19.752713, 22.424609),
        (44.901791, -14.435697, 21.993684),
        (41.342888, -9.821469, 20.973916),
        (33.763857, -6.309125, 27.432676),
        (30.954024, 11.122746, 31.099425),
        (31.779342, 9.757546, 26.592311),
        (32.41112, 7.237707, 25.775686),
        (32.268108, 3.414258, 26.224267),
    ),
    ("right", 48): (
        (34.573893, -32.795136, 22.69025),
        (30.503852, -31.538477, 31.794967),
        (35.509229, -18.484088, 45.442018),
        (37.282886, -10.533065, 56.524276),
        (39.126174, -0.582666, 65.711574),
        (38.05688, 2.576255, 70.649482),
        (36.406722, 2.794871, 72.967155),
        (32.970792, 1.501446, 75.303906),
    ),
}
