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


def seat(cup, u):
    rot, origin = socket.frame(cad.C, u)
    local = cad.g.move(cup, rot.T, -rot.T @ origin)

    def hit(start, vector, feature):
        rays = local.ray_cast(start, np.add(start, vector))
        require(bool(rays), f"missing {feature}")
        return np.array(rays[0].position), np.array(rays[0].normal)

    # Intersect the three measured tangent planes offset by the ceramic radius.
    a = socket.V_ANGLE
    normals, offsets = [], []
    for v in ([0, 0, -1], [np.sin(a), np.cos(a), 0], [-np.sin(a), np.cos(a), 0]):
        q, n = hit([0, 0, 0], np.multiply(v, 3), "seat")
        require(n @ v < -.9999, "seat normal")
        normals.append(n)
        offsets.append(n @ q + 1.5)
    center = np.linalg.solve(normals, offsets)
    require(np.linalg.norm(center) < .0001, f"seat height or V error {center}")

    # Check the shank and its free slit on both sides, the lead-in and the
    # undercut. A loose stub at the crest alone cannot pass this check.
    for sign in (-1, 1):
        for z in np.linspace(-socket.LENGTH + .15, .25, 40):
            y = socket.shift(z, u)
            start = np.array([sign * 2.3, y, z])
            q, n = hit(start, [sign * 2, 0, 0], "clip shank")
            require(n[0] * sign > .99 and 2.8 < abs(q[0]) < 3.05, "clip shank")
            require(not local.ray_cast(q + [sign * .01, 0, 0], q + [sign * .5, 0, 0]),
                    "clip slit closed")
        angle = socket.CLIP_ANGLE
        direction = np.array([sign * np.cos(angle), -np.sin(angle), 0])
        for z, lo, hi in [(-.2, 1.51, 1.58), (socket.CREST, 1.405, 1.435), (.95, 1.59, 1.72)]:
            q, _ = hit([0, 0, z], direction * 3, "clip")
            require(lo < direction @ q < hi, f"clip profile at {z}")
    return origin + rot @ center


def focus(centers, p):
    for r in RADII:
        fit = root(lambda c: np.linalg.norm(centers - c, axis=1) - r - 1.5, cad.C)
        require(np.max(abs(fit.fun)) < 1e-7, "three point contact")
        dx, dy, dz = cad.AX.T @ (fit.x - cad.C)
        lens = 29.9 - dy - np.sqrt(r * r - dx * dx - dz * dz)
        pcb = lens + p.lens_height + p.pcb_t
        require(abs(lens - 2.4) < .0005 and abs(pcb - 7.4) < .0005, f"focus {lens} / {pcb}")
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
