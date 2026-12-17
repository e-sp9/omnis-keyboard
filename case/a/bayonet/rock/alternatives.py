"""A small bearing radius, closing contact, constant-length film and pressure limits."""

import json

import numpy as np

from . import model as m
from .audit import fixed, pose, volume, write
from .contact import press, profile, spring
from .hands import tab
from .produce import OUT


def proposal(side):
    st, _, _, cap, _ = fixed(side)
    route = m.M.batch_hull([tab(5, 7.98, -8), tab(5, 7.98)]) + m.M.batch_hull(
        [tab(5, 7.98), tab()]
    )
    result = []
    for x in [12, 13, 14]:
        for axis in [40, 42, 43]:
            pads = np.array([[x, 0], [axis, -12], [axis, 12]]) - [m.X, 0]
            forces = np.linalg.solve(np.vstack((pads.T, np.ones(3))), [0, 0, 5.075])
            rad = np.linalg.norm(pads, axis=1) @ forces / 5.075
            foot = m.drum(x, m.Y, 1.5, m.PLANE, m.ADD)
            touches = [
                (
                    m.drum(u + m.X, v + m.Y, 1.5, 2, 3).slice(2.41) ^ st.slice(2.41)
                ).area()
                for u, v in pads
            ]
            result.append(
                [x, axis, rad, volume(foot, route), volume(foot, m.sling()), *touches]
            )
    actual = []
    for a in [0, 4, 8, 12, 16]:
        skin = m.place(pose(cap, a), side)
        area = skin.slice(2.399) ^ st.slice(2.401)
        patches = [q for q in area.decompose() if q.area() > 0.25]
        f, rad = press(a, 48)
        actual.append([a, rad, max(f) / min(p.area() for p in patches), area.area()])
    return {"proposed": result, "actual": actual}


def tape():
    records = []
    for dia in [13.7, 14.5]:
        # A semicircle and the two straight legs touch the circle at the
        # same height. A fixed exit at Z4.60 cannot maintain that topology
        # once the moving tangent crosses it.
        for d in [0, 1, 3, 5, 5.99, 6, 7.5]:
            z = m.ADD + m.BACK - 1.46 - dia / 2 - d
            right = z - 4.6
            left = z - (3.09 - 2 * d)
            r = dia / 2 + 0.03
            records.append(
                [
                    dia,
                    d,
                    right,
                    left,
                    np.pi * r + abs(right) + left,
                    2 * abs(min(right, 0)),
                ]
            )
    return records


def faces(side):
    st, _, _, cap, _ = fixed(side)
    f = json.loads((OUT / "loads.json").read_text())[side][1]
    flip = 1 if side == "left" else -1
    common = m.place(cap, side).slice(4.201) ^ st.slice(3.799)
    areas = np.zeros(len(m.TRACKS))
    for face in common.decompose():
        if face.area() < 0.001:
            continue
        x, y = face.to_polygons()[0].mean(axis=0) - [m.X, m.Y]
        theta = np.arctan2(flip * y, x)
        i = np.argmax(np.cos(theta - np.deg2rad([v[0] for v in m.TRACKS])))
        areas[i] += face.area()
    return {
        "areas": areas.tolist(),
        "MPa": {
            q["case"]: (q["reactions"] / areas).tolist()
            for q in [
                f["out10"],
                f["by_case"]["out"]["desk"],
                f["by_case"]["out"]["root_stress"],
            ]
        },
    }


def cam():
    a = []
    for t in np.arange(0, 16.01, 0.25):
        for sign in [-1, 1]:
            q = profile(t, sign)
            tau, force, s, n = spring(q, 0.2, 1)
            a.append(
                [
                    float(t),
                    sign,
                    q["x"],
                    q["y"],
                    q["contact"],
                    *q["normal"],
                    q["d"],
                    n,
                    *force,
                    tau,
                    s,
                ]
            )
    return a


if __name__ == "__main__":
    record = {s: proposal(s) for s in m.assembly.SIDES}
    write(
        "alternatives",
        {
            **record,
            "wrap": tape(),
            "faces": {s: faces(s) for s in m.assembly.SIDES},
            "cam": cam(),
        },
    )
    print(record["left"], tape()[:2])
