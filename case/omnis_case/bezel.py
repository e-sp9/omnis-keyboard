"""Right half, pre-reflection like assembly.half(). Cup +Z goes INTO the case."""

from dataclasses import replace
from functools import cache

import numpy as np
from manifold3d import Manifold as M

from . import assembly, fixtures, parts, shell, geom as g
from .params import (
    DEFAULT as p,
    TURN,
    START,
    SHOULDER,
    ENTRY,
    STOP,
    PRINT_STOP,
    RACK,
    ARM_LENGTH,
    SHOE,
    CAM,
    WELL,
    RIM,
    STAND_ANGLE,
    STAND_Y,
    FLANGE,
    BEVEL_Z,
    FLANGE_FACES,
    WINDOW_HW,
    WINDOW_KNEE,
    WINDOW_TOP_HALF,
    SEAT_R,
    LOWER_SEAT_Z,
    REAR_SEAT_Z,
    DEPTH,
    BORE,
    OD,
    TIP,
    LAND,
    RAIL,
    CLEAR,
    ROOT,
    FOLLOWER,
    BEAM_R,
    BEAM_W,
    BEAM_H,
    CONTACT_R,
    LEDGE,
    PRELOAD,
    HEIGHT,
    BEVEL,
    LIP_BEVEL,
    REVEAL,
    LAP,
    LIP_R,
    LIP_Y,
)

LAY = assembly.layout(p, "right")
# Reserve three nominal 0.42 mm extrusion widths at the thinnest roof corner.
FRAME_ROADS = 3
FRAME_MIN = FRAME_ROADS * 0.42
R, O = shell.ball_cup_frame(p, LAY)
C = np.array([0, 0, parts.ball_cup_centre_z(p)])
OPT = fixtures.optical_frame(p)[0]
AX = R.T @ OPT


def seat_directions(lower=LOWER_SEAT_Z, rear=REAR_SEAT_Z):
    # The centre velocity for a unit change of ball radius must project
    # to -1 on each support and on the lens axis. Solve for the ordinate.
    f = np.arcsin((lower - C[2]) / 29)
    u = np.array([0., -np.cos(f), np.sin(f)])
    vy, vz = np.linalg.solve([u[1:], AX[1:, 1]], [-1, -1])
    z = (rear - C[2]) / 29
    y = (-1 - vz * z) / vy
    x = np.sqrt(1 - y*y - z*z)
    return np.array([u, [x, y, z], [-x, y, z]])


SEATS = seat_directions()
BACK = parts.ball_cup_back_z(p)
# A local cut only. Preserve hull, deck, original foot interface and rib positions.
WINDOW = replace(
    p,
    ball_win_hw=WINDOW_HW,
    ball_win_knee=WINDOW_KNEE,
    ball_win_slope=0.98,
    ball_win_top_half=WINDOW_TOP_HALF,
)
N = 192
box, prism, union = g.box, g.prism, g.union_all


def world(m):
    return g.move(m, R, O)


def local(m):
    return g.move(m, R.T, -R.T @ O)


def optical(m):
    return g.move(m, AX, C)


def xyz(a, r, z=0):
    return g.rot_z(a) @ [r, 0, z]


def cyl(r, z, end, xy=(0, 0), n=N):
    return M.cylinder(end - z, r, r, n).translate((*xy, z))


def arc(r0, r1, a, b, z, end):
    return M.revolve(
        g.section([(r0, z), (r1, z), (r1, end), (r0, end)]),
        max(5, int(np.ceil((b - a) / 1.5))),
        b - a,
    ).rotate((0, 0, a))


def revolve(poly):
    return M.revolve(g.section(poly), N)


def aperture():
    return parts.ball_arch_section(WINDOW) ^ g.rect(0, 5.578, 80, 70)


def window_cuts(params, lay):
    frame = shell.ball_cup_frame(params, lay)
    # Keep a horizontal soffit at the height of the existing bridge.
    roof = g.convex([g.Plane((0, 0, 1), shell.channel_ceiling(params, lay))])
    # Follow the channel until the existing internal slope clears the
    # enlarged opening. A blind stop in the first 8 mm starts an air island.
    soffit = box(-WINDOW_TOP_HALF, WINDOW_TOP_HALF, 33, 35, -1, 2.1)
    cutter = g.move(prism(aperture(), -1, 17.5) + soffit, *frame) ^ roof
    # Continue the right gable into the channel at the blind end.
    # Otherwise a detached triangular tip starts before the two sides meet.
    peak = parts.ball_arch_section(replace(WINDOW, ball_win_top_half=0.05))
    end = peak ^ g.rect(6, 37, 12, 6.40)
    cutter += g.move(prism(end, 15.8, 27), *frame) ^ roof
    bevels = []
    for angle, width, r in FLANGE_FACES:
        # Extend the cutter past the inner face. Its ends clear the
        # retaining strips during the final axial approach.
        def edge(x, r=r, width=width, angle=angle):
            return g.rect(r + (x - 1) / 2, 0, 1 + x, width + 1).rotate(angle)

        bevels.append(g.loft(edge(0), BEVEL_Z, edge(1.2), BEVEL_Z + 1.2))
    return cutter, g.move(union(bevels), *frame)


@cache
def rear(*, gauge=False):
    plate_end = 7.8
    # Flatten the split line. Retain native support radius and rear datum.
    # No oblique back-loading port. Its runout used to leave a knife edge.
    cone = M.cylinder(BACK - 12.5, 30.15, 26.43, 128).translate((0, 0, 12.5))
    heel = (cone ^ box(-33, 33, -33, 2, 12.5, BACK)) + fixtures.cup_ears(p)
    if not gauge:
        # The original lower ring misses the pillars on the battery foot.
        # Extend its back and keep the two ears solid up to the spherical bowl.
        def cheek(sign):
            def section(inner):
                return g.rect(sign * (29.7 + inner) / 2, 6, 29.7 - inner, 7)
            return g.loft(section(27.7), 14, section(24.7), 21) + prism(section(24.7), 21, BACK)
        pads = union(cheek(s) for s in (-1, 1))
        heel += pads + arc(25, 29.6, 225, 315, 12.5, BACK)
    else:
        heel += arc(25, 30.1, 217, 323, 12.5, BACK)
    heel -= M.sphere(27.75, 128).translate(C)
    # Fill the previous snap slots. Keep the original rear clearance and ear planes.
    section = parts.ball_arch_section(p, p.ball_flange) ^ g.rect(0, -12.5, 72, 44)
    footprint = section ^ g.grow(aperture(), -0.19)
    neck = g.loft(footprint, DEPTH, section, 5.0) + prism(section, 4.99, 13.3)
    neck -= cyl(BORE, 0, 12.5) + parts.bowl_cutters(p)
    heel -= cyl(BORE, 0, 12.5)
    # Continue the cylindrical entrance into the spherical bowl without a ledge.
    blend = M.cylinder(1.2, BORE, 27.74, N).translate((0, 0, 12.49))
    cup = (heel + neck) - blend
    # Keep a solid cap behind the bevel in the roof of the track.
    plate = prism(g.grow(aperture(), -0.19), DEPTH, plate_end) - cyl(
        BORE, 0, plate_end + 1
    )
    # Only the integral retaining lands extend beyond the rear envelope.
    envelope = prism(g.grow(aperture(), -0.19), 0, BACK + 1)
    from .ceramic import socket
    body = ((cup + plate) ^ envelope) - M.sphere(28.06, 192).translate(C)
    from .rear_seat import arm

    body = socket(body, C, SEATS[0])
    side = arm(C, SEATS[1])
    if not gauge:
        # Four coplanar lands bear directly on the existing foot.
        end = BACK + p.cheek_gap
        pad = box(25.45, 28.9, 3.5, 8.5, 26.05, end)
        body += pad + pad.mirror((1, 0, 0))
        body += arc(26., 28.9, 245, 251, 26.1, end) + arc(26., 28.9, 289, 295, 26.1, end)
    return g.weld(body + side + side.mirror((1, 0, 0)))


def blank():
    return prism(g.grow(aperture(), -0.19), 0, DEPTH) - cyl(BORE, -1, 5)


def flange():
    parts = []
    for angle, width, radius in FLANGE_FACES:

        def strip(extra, radius=radius, width=width, angle=angle):
            x = radius + extra
            y = width / 2
            b = 0.85
            return g.section(
                [
                    (radius - 1, -y),
                    (x - b, -y),
                    (x, -y + b),
                    (x, y - b),
                    (x - b, y),
                    (radius - 1, y),
                ]
            ).rotate(angle)

        lug = g.loft(strip(-0.19), BEVEL_Z - 0.19, strip(FLANGE), BEVEL_Z + FLANGE)
        lug += prism(strip(FLANGE), BEVEL_Z + FLANGE, 5.4)
        parts.append(lug)
    return union(parts) - cyl(BORE, 0, 6)


def sector(poly, a, b, step=0.25):
    return M.revolve(g.section(poly), int(np.ceil((b - a) / step)), b - a).rotate(
        (0, 0, a)
    )


def cam_r(t):
    angle, radius = np.array(CAM).T
    i = np.clip(np.searchsorted(angle, t) - 1, 0, len(angle) - 2)
    phase = np.clip((t - angle[i]) / (angle[i + 1] - angle[i]), 0, 1)
    return radius[i] + (radius[i + 1] - radius[i]) * phase


def repeat(m):
    return union(m.rotate((0, 0, a)) for a in START)


@cache
def tracks(stop=STOP):
    # The back of every recess closes gradually towards the bore.
    def pocket(r, a, b, back):
        return sector(
            [(27.6, -1), (r, -1), (r, back), (27.6, back + 1.48 * (r - 27.6))], a, b
        )

    track = pocket(RACK, *ENTRY, 4.0)
    track += sector(
        [
            (27.6, LAND),
            (RAIL, LAND),
            (RACK, LAND + RACK - RAIL),
            (RACK, 4.0),
            (27.6, 4.0 + 1.48 * (RACK - 27.6)),
        ],
        ENTRY[1] - 0.1,
        stop,
    )
    track += pocket(WELL, ROOT, FOLLOWER[1] + 1.2, 1.9)
    track += pocket(28.425, FOLLOWER[1] + 1.0, 33.47, 1.5)
    return repeat(track)


FLANGE_COMP = (0.145, 0.145, 0.193)
FLANGE_TAPER = 0.04


@cache
def housing(stop=STOP):
    lug = flange()
    if stop == PRINT_STOP:
        # The two mating chamfers are sliced in different orientations.
        # Correct the layer staircase only on the print tool.
        def compensate(v):
            amount = np.where(v[:, 1] < -25, FLANGE_COMP[2], FLANGE_COMP[0])
            amount += FLANGE_TAPER * (v[:, 2] - 1.2)
            v[:, 2] += amount * np.clip((4 - v[:, 2]) / 1.7, 0, 1)
            return v
        lug = lug.warp_batch(compensate)
    return g.weld((blank() + rear() + lug) - tracks(stop))


@cache
def springs(travel=0.0, radial=0.0):
    # Print the entire span on PEI. Both loads are applied by the same
    # sliding shoe, against the top and inner surface of the thick toe.
    a, b = FOLLOWER
    arm = sector(
        [
            (BEAM_R, 0),
            (BEAM_R + BEAM_W, 0),
            (BEAM_R + BEAM_W, BEAM_H),
            (BEAM_R, BEAM_H),
        ],
        ROOT - 0.45,
        a + 0.1,
    )
    arm += sector(
        [
            (CONTACT_R, 0),
            (BEAM_R + BEAM_W, 0),
            (BEAM_R + BEAM_W, BEAM_H),
            (CONTACT_R, BEAM_H),
        ],
        a,
        b,
    )

    def bend(v):
        angle = np.degrees(np.arctan2(v[:, 1], v[:, 0]))
        t = np.clip((angle - ROOT) / (a - ROOT), 0, 1)
        f = t * t * (3 - t) / 2
        v[:, 2] += travel * f
        v[:, :2] *= (1 + radial * f / np.linalg.norm(v[:, :2], axis=1))[:, None]
        return v

    return repeat(arm.warp_batch(bend))


@cache
def bayonet(travel=0.0, radial=0.0, *, stop=STOP):
    from .keeper import lock
    return lock(g.weld(housing(stop) + springs(travel, radial)))


@cache
def bezel():
    height, bevel = HEIGHT, BEVEL
    outline = g.grow(aperture(), LAP)
    top = g.grow(outline, -bevel)
    start = -height + 0.2
    end = start + bevel / 0.65
    face = prism(top, -height, start) + g.loft(top, start, outline, end)
    face += prism(outline, end, -REVEAL)
    # Circular skirt below the overhanging octagon. No registration
    # feature can cross the plane of the case outside the round bore.
    face += cyl(OD, -0.4, DEPTH)
    tooth = sector(
        [
            (27.35, LAND + OD - RAIL),
            (OD, LAND + OD - RAIL),
            (TIP, LAND + TIP - RAIL),
            (TIP, DEPTH),
            (27.35, DEPTH),
        ],
        *SHOULDER,
    )

    # Seat the toe axially on insertion, before the lug enters the rail.
    shoe = arc(27, LEDGE, *SHOE, -0.32, PRELOAD)

    def lobe(v):
        angles = np.degrees(np.arctan2(v[:, 1], v[:, 0]))
        radii = np.linalg.norm(v[:, :2], axis=1)
        edge = radii > 27.5
        v[edge, :2] *= (cam_r(angles[edge]) / radii[edge])[:, None]
        return v

    shoe += sector(
        [(27, 0), (OD, 0), (OD, 1.4), (27, 1.4)], CAM[0][0], CAM[-1][0], 0.05
    ).warp_batch(lobe)
    face += repeat(tooth + shoe).rotate((0, 0, TURN))
    throat = cyl(LIP_R, -3, 0.01, (0, LIP_Y), 384)
    throat += cyl(LIP_R + LIP_BEVEL, -3, start, (0, LIP_Y), 384)
    throat += M.cylinder(0.8, LIP_R + LIP_BEVEL, LIP_R, 384).translate((0, LIP_Y, start))
    throat += revolve(
        [(24, 0), (25.54, 0), (25.54, 0.23), (26.70, 2.97), (26.70, 4), (24, 4)]
    )
    return g.weld(face - throat - cyl(24.1, -2, 5))


def radial_at(angle):
    # Angle increases from insertion (0) to the locked stop (TURN).
    return max(
        0.0, cam_r(np.clip(CAM[1][0], *(np.array(FOLLOWER) - angle))) - CONTACT_R
    )


# The midpoint between the two top faces marks the lens axis at its datum.
LENS_DATUM = C + 29.9 * AX[:, 1]
GAUGE_Z = round(LENS_DATUM[2] / 0.2) * 0.2


def jig():
    legs = []
    for x in (-12, 12):

        def pad(z, x=x):
            return g.rect(
                x, STAND_Y + z * np.tan(np.radians(STAND_ANGLE)) + 4.8, 3, 9.6
            )

        legs.append(g.loft(pad(0), 0, pad(32), 32) - cyl(BORE + 0.1, -1, 33))
    for sign in (-1, 1):

        def web(x, w, y, h, sign=sign):
            return g.rect(x * sign, y, w, h)

        foot = web(29.9, 3.4, 6.5, 11)
        knee = web(28.075, 6.65, 9.1, 11.8)
        tip = web(19.6 + sign * LENS_DATUM[0], 3.6, LENS_DATUM[1], 8.25)
        legs.append(prism(foot, 0, 18))
        legs.append(g.loft(foot, 18, knee, 27))
        legs.append(g.loft(knee, 27, tip, GAUGE_Z))
    return g.weld(union(legs))


@cache
def rim():
    return prism(g.grow(aperture(), RIM) - g.grow(aperture(), -0.4), 0, 1.2)


@cache
def trial_body(stop=STOP):
    return g.weld((blank() + rear(gauge=True) + rim() + jig()) - tracks(stop))


@cache
def trial(travel=0.0, radial=0.0, *, stop=STOP):
    return g.weld(trial_body(stop) + springs(travel, radial))


def printable():
    from .keeper import keeper, F
    # Reflect exactly once, as for the assembled right half. The stop
    # correction belongs to print tooling, never to installed geometry.
    return {
        "right_ball_keeper": keeper().translate((0,0,-F)),
        "right_ball_cup": bayonet(stop=PRINT_STOP).mirror((1, 0, 0)),
        "right_ball_bezel": bezel().translate((0, 0, HEIGHT)).mirror((1, 0, 0)),
    }
