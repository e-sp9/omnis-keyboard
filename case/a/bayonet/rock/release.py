"""Does a frictionless lid have a path under gravity after the first stop?"""

import numpy as np
from omnis_a import analysis
from shapely import MultiPoint, Point

from . import model as m
from .audit import fixed, pose, slot, volume, write
from .gates import trial


def gravity(name):
    side = "left" if name == "roundtrip" else name
    st, fr, tr, cap = trial() if name == "roundtrip" else fixed(side)[:4]
    track = st - m.place(slot(), side)
    obstacle = [track, fr]
    if tr is not None:
        obstacle.extend([tr, m.sling() + m.box() + m.cell()])

    def at(t, d=0, a=0):
        return m.place(pose(cap, t, d, a), side)

    stat = []
    for t in sorted({*np.arange(0.0, 16.01, 0.25), 11.43, 11.45}):
        q = at(t)
        land = track.slice(3.799) ^ q.slice(4.201)
        faces = [p for p in land.decompose() if p.area() > 0.0001]
        hull = MultiPoint(
            np.vstack([p for r in faces for p in r.to_polygons()])
        ).convex_hull
        centre = Point(analysis.centroid(q)[0][:2])
        pads = track.slice(2.601) ^ q.slice(2.599)
        support = MultiPoint(np.vstack(pads.to_polygons())).convex_hull
        stat.append(
            [
                t,
                len(faces),
                min(q.area() for q in faces),
                hull.boundary.distance(centre) * (1 if hull.contains(centre) else -1),
                support.boundary.distance(centre)
                * (1 if support.contains(centre) else -1),
            ]
        )
    # Set the axial float to near contact on the two rails. Include a
    # constant-angle sweep to distinguish rocking alone from full escape.
    rows = []
    for t, a in [(16, a) for a in np.arange(0, 6.1, 0.25)] + [
        (t, 4.5) for t in np.arange(16.25, 28.01, 0.25)
    ]:
        q = at(t, -0.40 + 0.025 * a, a)
        rows.append(
            [
                float(t),
                float(a),
                float(analysis.centroid(q)[0][2]),
                *[volume(q, o) for o in obstacle],
            ]
        )
    # Flat pull at closed position on each mesh, after removing a single
    # actual shoulder. Compare both pressure-side rails removed.
    damage = []
    for i in [*range(6), None]:
        part = cap
        for j in [i] if i is not None else [4, 5]:
            t, ri, ro, _ = m.TRACKS[j]
            part -= m.rotate(m.arc(ri - 0.1, ro + 0.1, -5, 5, m.SKIN, 6), t)
        damage.append(
            [i, *[volume(m.place(part, side, t, -1), track) for t in (0, 8, 12, 16)]]
        )
    return {"balance": stat, "free": rows, "damage": damage}


if __name__ == "__main__":
    report = {}
    for n in [*m.assembly.SIDES, "roundtrip"]:
        d = gravity(n)
        report[n] = d
        print(
            n,
            next(r for r in d["balance"] if r[3] < 0),
            next((r for r in d["free"] if max(r[3:]) > 1e-5), None),
            max(max(r[3:]) for r in d["free"] if r[1] <= 4.5),
        )
    write("release", report)
