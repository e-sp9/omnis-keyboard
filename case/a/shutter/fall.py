"""Negative control with the original 0.80 tooth, then the actual push model."""

from math import cos, pi, sin

import numpy as np
import trimesh
from shapely.affinity import translate
from shapely.geometry import Point

from actual import loaded
from iris import pose, prism, vol
from make import OUT
from motion import shp
from mount import fixed
from shape_base import W, a, turn, x, y
from support import load


def fall(side, end, dt):
    # weakest axial corner, door held to stator by 0.1 g component. frictionless, conservative.
    st, fr, tr, c, p = fixed(side)
    obs = shp(fr.slice(1.2)).buffer(-0.15)
    obs = (obs - Point(x, y).buffer(2.8)) | Point(x, y).buffer(2.30, quad_segs=90)
    q = shp(c.slice(1.32)).simplify(0.0005).buffer(-0.15)
    # lip has .05 axial clearance. rotating cap of thickness 1.
    mesh = prism(q, 0, 1).to_mesh()
    mesh = trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts)
    r = mesh.center_mass[:2] - [x, y]
    J = mesh.moment_inertia[2, 2] / mesh.volume

    def rot(t):
        return np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]])

    def cross(u, v):
        return u[0] * v[1] - u[1] * v[0]

    sign = 1 if end == 0 else -1
    gravity = (
        rot(np.radians(end)) @ np.array([cos(pi / 4), sin(pi / 4)]) * sign * np.sqrt(0.99) * 9806.65
    )
    theta = np.radians(end)
    omega = 0
    com = rot(theta) @ r
    v = np.zeros(2)
    rows = []
    for j in range(int(0.08 / dt)):
        u = rot(theta) @ r
        d = com - u
        t = np.degrees(theta)
        if j % round(0.0002 / dt) == 0 or abs(t - end) > 6:
            z = translate(turn(q, t), *d)
            rows.append(
                [
                    j * dt,
                    t,
                    *d,
                    np.linalg.norm(d),
                    omega,
                    (z & obs).area,
                    ((W.buffer(0.15) - z) if not end else (W.buffer(0.15) & z)).area,
                ]
            )
        if abs(t - end) > 6:
            break
        v += dt * gravity
        com += dt * v
        theta += dt * omega
        u = rot(theta) @ r
        d = com - u
        if np.linalg.norm(d) > 0.706:
            n = d / np.linalg.norm(d)
            com -= n * (np.linalg.norm(d) - 0.706)
            # remove outward velocity at bore
            l = cross(u, n)
            impulse = max(0, n @ v + l * omega) / (1 + l * l / J)
            v -= n * impulse
            omega -= l * impulse / J
    print(
        "drop",
        side,
        end,
        dt,
        "time/end",
        rows[-1][:2],
        "max hard / W",
        np.max(rows, 0)[-2:],
        flush=True,
    )
    np.savetxt(
        OUT / f"{side}-drop-{end}-{dt}.csv",
        rows,
        delimiter=",",
        header="time,deg,dx,dy,offset,omega,hard,window",
    )


def release(side):
    st, fr, tr, c, p = fixed(side)
    for end, sgn in [(0, 1), (a, -1)]:
        out = []
        for t in np.r_[end, end + sgn * 0.5]:
            for nz in [0.02, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 1, 1.5, 2, 3, 4, 5]:
                sol = load(side, t, nz, 0, 0.2)
                c0, c1 = loaded(side, sol)
                out.append(
                    [
                        t,
                        nz,
                        sol["lower"],
                        sol["deflect"],
                        vol(pose(c1, t), fr),
                        vol(pose(c1, t), st),
                        vol(c0, c1),
                    ]
                )
        print(
            "push",
            side,
            end,
            "min Z force to disengage",
            next(v for v in out if v[2] > 0),
            "max overlaps",
            np.max(out, axis=0)[-3:],
        )
        np.savetxt(
            OUT / f"{side}-release-{end}.csv", out, delimiter=",", header="t,F,low,d,wall,seat,self"
        )


if __name__ == "__main__":
    for side in ["left", "right"]:
        for end in [0, a]:
            for dt in [0.0001, 0.000025]:
                fall(side, end, dt)
        release(side)
