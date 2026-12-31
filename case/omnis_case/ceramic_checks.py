"""Recover the rigid seat datums, clip profile and minimum clearance from the shipped solids."""

import numpy as np
from scipy.optimize import root
from trimesh.triangles import closest_point

from . import bezel as cad, ceramic as socket
from .roof_audit import require

RADII = (27.425, 27.5, 27.575)
LIFT = .20
RIM_MIN = .35


def clearance(solid, center, radius):
    """Exact sphere to triangle distance, including face interiors and edges."""
    mesh = solid.to_mesh()
    tris = np.asarray(mesh.vert_properties, dtype=float)[mesh.tri_verts, :3]
    points = closest_point(tris, np.broadcast_to(center, (len(tris), 3)))
    return np.linalg.norm(points - center, axis=1).min() - radius


# Local forces on one ceramic ball. No compliant contact is available to
# this solver. Frictionless reactions pass through its centre. For a rolling
# load include the actual moment arm and an inscribed Coulomb cone at each
# hard stop. Testing both endpoints covers all intermediate coefficients by
# convexity, including a static contact with no tangential reaction at all.
WEIGHT = 1.154
PRESS = 5.
SOCKET_MU = .35
BALL_MU = .35
PIN_R = .32  # Ø0.60 plus radial clearance
PIN_Z = 1.
PIN_START = 1.45
PIN_STROKE = 1.2


def check_pivot(contacts, normal, load):
    """Minimum closing moment over the full disk of tangential forces."""
    floor, left, right = 1.5 * np.asarray(contacts)
    axis = cad.g.unit(right - left)
    # Orient the axis so positive rotation moves the centre into the floor.
    if np.cross(axis, -left) @ floor < 0:
        axis = -axis
    # axis · (arm × force) = (axis × arm) · force. The worst drag is
    # opposite the projection of this lever onto the ball's tangent plane.
    lever = np.cross(axis, -1.5 * normal - left)
    closing = lever @ normal
    tangent = np.linalg.norm(lever - closing * normal)
    margin = load * (closing - BALL_MU * tangent)
    require(margin > 0, f"stop pivot at mu={BALL_MU}: {margin:.5f} N mm")


def equilibrium(contacts, normal, share, socket_mu=SOCKET_MU):
    from scipy.optimize import nnls

    n = np.asarray(contacts)
    x = np.array([1., 0., 0.])
    tangent = np.cross(n, x)
    tangent /= np.linalg.norm(tangent, axis=1)[:, None]
    phase = np.arange(32)[:, None, None] * (np.pi / 16)
    cone = -n + socket_mu * (np.cos(phase) * tangent + np.sin(phase) * np.cross(n, tangent))
    matrix = np.concatenate([cone, 1.5 * np.cross(n, cone)], axis=2).reshape(-1, 6).T
    require(share > 0 and np.linalg.matrix_rank(n) == 3, "unstable seat")
    x = cad.g.unit(x - normal * (x @ normal))
    for angle in range(0, 360, 5):
        t = np.radians(angle)
        direction = np.cos(t) * x + np.sin(t) * np.cross(normal, x)
        for load, mu in [(WEIGHT * share, 0.), (WEIGHT * share, BALL_MU),
                         ((WEIGHT + PRESS) * share, BALL_MU), (.5, .2)]:
            force = load * (normal + mu * direction)
            moment = np.cross(-1.5 * normal, force)
            # First rule out translation even if the hard stops are slippery.
            # A point force with nonzero torque can spin the ball in that limit.
            reaction = np.linalg.solve(n.T, force)
            require(reaction.min() > 0, f"stop unloads at {angle}° (mu={mu})")
            if mu:
                _, error = nnls(matrix, -np.r_[force, moment])
                require(error < 1e-8, f"stop torque at {angle}° (mu={mu})")
    for load in (WEIGHT, WEIGHT + PRESS):
        check_pivot(n, normal, load * share)


def check_load(u, contacts):
    from .shell import ball_cup_down

    loads = np.linalg.solve(cad.SEATS.T, ball_cup_down(cad.p, cad.LAY))
    index = np.argmin(np.linalg.norm(cad.SEATS - u, axis=1))
    rot, _ = socket.frame(cad.C, u)
    normal = u * [np.sign(u[0]), 1, 1] if index else rot.T @ u
    equilibrium(contacts, normal, loads[index])


def seat(cup, u):
    if abs(u[0]) > .1:
        from .rear_seat_checks import hard_stops
        return hard_stops(cup, u)
    rot, origin = socket.frame(cad.C, u)
    local = cad.g.move(cup, rot.T, -rot.T @ origin)

    def hit(start, vector, feature):
        rays = local.ray_cast(start, np.add(start, vector))
        require(bool(rays), f"missing {feature}")
        return np.array(rays[0].position), np.array(rays[0].normal)

    floor, up = hit([0, 0, 0], [0, 0, -3], "seat floor")
    require(up[2] > .9999 and abs(floor[2] + 1.5) < .0001, "seat height")
    points = [floor]
    for sign in (-1, 1):
        # The lower edge of the vertical land is the contact, not the
        # adjoining ramp. Recover it by intersecting the measured planes.
        ray = np.array([sign * socket.COSINE, socket.SINE, 0.])
        q, wall = hit([0, 0, socket.STOP_Z + .12], 3 * ray, "stop")
        r, ramp = hit([0, 0, socket.STOP_Z - .05], 3 * ray, "stop ramp")
        require(wall @ ray < -.9999 and ramp[2] < -.5, "stop shape")
        edge = np.linalg.solve([wall, ramp, np.cross(wall, ramp)], [wall @ q, ramp @ r, 0])
        require(abs(np.linalg.norm(edge) - 1.5) < .0001 and
                abs(edge[2] - socket.STOP_Z) < .0001, "stop position")
        points.append(edge)
        for z in np.linspace(-socket.LENGTH + .1, .8, 45):
            for offset in (-.65, -.45, -.2):
                y = socket.shift(z, u) + offset
                q, _ = hit([sign * 2, y, z], [sign * 3, 0, 0], "clip shank")
                require(abs(abs(q[0]) - socket.outer_edge(z)) < .002, "clip shank")
                require(not local.ray_cast(q + [sign * .01, 0, 0], q + [sign * .5, 0, 0]),
                        "clip slit closed")
        q, _ = hit([0, -.4, 0], [sign * 3, 0, 0], "clip throat")
        require(abs(abs(q[0]) - socket.THROAT) < .001, "clip throat")
    check_load(u, np.array(points) / 1.5)
    # Sweep the pin from behind the upper hemisphere past the throat.
    require(np.hypot(PIN_START - PIN_R, PIN_Z) > 1.5, "pin hits seated ball")
    tool = cad.cyl(PIN_R, PIN_Z, 10, (0, PIN_START))
    sweep = cad.M.batch_hull([tool, tool.translate((0, -PIN_STROKE, 0))])
    require((sweep ^ local).is_empty(), "blocked removal pin")
    return origin


def reactions(axes, press, up=0):
    gravity = WEIGHT * cad.shell.ball_cup_down(cad.p, cad.LAY)
    loads = np.linalg.solve(axes.T, gravity + [0, up, press])
    require(min(loads) > 0, f"seat unloads at {press} N / {up} N: {loads}")
    return loads


def focus(centers, p, radii=RADII):
    for r in radii:
        fit = root(lambda c: np.linalg.norm(centers - c, axis=1) - r - 1.5, cad.C)
        require(np.max(abs(fit.fun)) < 1e-7, "three point contact")
        dx, dy, dz = cad.AX.T @ (fit.x - cad.C)
        lens = 29.9 - dy - np.sqrt(r * r - dx * dx - dz * dz)
        pcb = lens + p.lens_height + p.pcb_t
        require(abs(lens - 2.4) < .0005 and abs(pcb - 7.4) < .0005, f"focus {lens} / {pcb}")
        axes = (centers - fit.x) / (r + 1.5)
        for press in (0., PRESS):
            for up in (0., .5):
                reactions(axes, press, up)
        yield r, fit.x, lens, pcb


def inspect(cup, face, p):
    centers = np.array([seat(cup, u) for u in cad.SEATS])
    rows = []
    for r, position, lens, pcb in focus(centers, p):
        rim = clearance(cup, position, r)
        require(rim >= RIM_MIN, f"rim clearance {rim}")
        locked = clearance(face, position - [0, 0, LIFT], r)
        require(locked > .25, f"locked clearance {locked}")
        rows.append([2 * r, lens, pcb, rim, locked])
    return centers, rows
