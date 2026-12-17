"""Run the printed parts, forward and backward. Keep detent contacts separate."""

import json
from functools import lru_cache

import numpy as np
from check import load_manifold

from ..audit import volume
from . import model as m
from .contact import profile
from .produce import OUT, STL, stamp


@lru_cache(None)
def solid(name):
    mesh, o = load_manifold(STL / (name + ".stl"))
    assert mesh.is_watertight and mesh.is_winding_consistent and o.volume() > 0
    assert mesh.body_count == {"roundtrip": 3, "coupon": 2}.get(name, 1)
    return o


@lru_cache(None)
def fixed(side):
    def get(part, z):
        return m.mirror(solid(side + "_" + part), side).translate((0, 0, z))

    frame, carrier = get("frame", -m.LIP), get("carrier", m.ADD)
    return (
        get("stator", m.PLANE),
        frame,
        carrier,
        solid("cap").translate((0, 0, m.H)),
        solid("retainer").rotate((180, 0, 0)).translate((0, 0, m.ADD + m.BACK + 1.4)),
    )


def pose(obj, t, d=0, a=0):
    v = np.array([m.PIVOT, 0, m.PLANE])
    if a:
        # The loaded shoe is an arc. Follow the point farthest along X,
        # including the change in contact as the disk turns under the finger.
        v[0] *= np.cos(np.deg2rad(max(0, 11 - abs(t - m.STOP))))
    return m.rotate(obj, t).translate(-v).rotate((0, -a, 0)).translate(v + [0, 0, d])


def flex(t, sign):
    p = profile(t, sign)
    x = np.linspace(-5, m.ROOT, 97)
    length = m.ROOT - p["contact"]
    l = m.ROOT - x
    v = np.minimum(l, length)
    shift = p["d"] * v * v * (3 * np.maximum(l, length) - v) / (2 * length**3)
    y = m.CAM + m.SLOPE * np.minimum(abs(x), 5) + shift
    top = m.CAM + m.SLOPE * 5 + m.WIDTH + shift
    return m.g.prism(
        m.g.section(
            np.vstack((np.c_[x, y * sign], np.c_[x, top * sign][::-1]))[::sign]
        ),
        m.PLANE,
        m.PLANE + m.BEAM,
    )


def slot():
    return m.both(m.B(-5.1, m.ROOT, 30, 35, 2.3, 5.1))


def path():
    return (
        [(t, 0, 0) for t in np.linspace(0, m.STOP, 161)]
        + [(m.STOP, 0, a) for a in np.linspace(0.1, m.UNLOCK, 45)]
        + [(t, 0, m.UNLOCK) for t in np.linspace(16.1, m.RELEASE, 120)]
        + [(m.RELEASE, m.lever(a), a) for a in np.linspace(m.UNLOCK, m.TILT, 101)[1:]]
        + [(m.RELEASE, d, m.TILT) for d in np.linspace(m.LIFT - 0.1, -12, 100)]
    )


def track(side, trial=False):
    st, fr, tr, cap, plate = fixed(side)
    if trial:
        parts = sorted(
            solid("roundtrip").decompose(), key=lambda o: o.bounding_box()[3]
        )
        fr = parts[0].translate((76, 0, -m.LIP))
        cap = parts[1].translate((22, -79, m.H))
        st = parts[2].translate((0, 0, m.PLANE))
    keep = st - m.place(slot(), side)
    crop = m.B(0.1, 70, -39, 36, -1, 8)
    q = [keep ^ crop, fr ^ crop]
    if not trial:
        q += [tr ^ crop, (m.box() + m.lugs() + m.cell() + m.sling()) ^ crop]

    def hits(t, d, a, dx=0, dy=0):
        o = m.place(pose(cap, t, d, a), side).translate((dx, dy, 0))
        return [volume(o, k) for k in q]

    poses = path()
    rows = np.array([[t, d, a, *hits(t, d, a)] for t, d, a in poses])
    # Static geometry is reversible. Independently sample the return between
    # frames so that contact between two of the forward poses can be detected.
    reverse = (rows[:-1, :3] + rows[1:, :3])[::-1] / 2
    for r in reverse:
        if m.UNLOCK < r[2] < m.TILT:
            r[1] = m.lever(r[2])
    back = np.array([[*r, *hits(*r)] for r in reverse])
    out = {
        "count": [len(rows), len(back)],
        "trip": [a.max(axis=0)[3:].tolist() for a in (rows, back)],
        "worst": [rows[rows[:, i].argmax()].tolist() for i in range(3, len(q) + 3)],
        "joint": volume(st, fr),
    }
    if trial:
        return out
    out["joints"] = [volume(tr, p) for p in [st, fr, plate]]
    out["controls"] = {
        str(args): hits(*args)
        for args in [
            (0, -0.5, 0),
            (-1, 0, 0),
            (17, 0, 0),
            (136, 0, 0),
            (256, 0, 0),
            (0, 0, 3),
            (16, 0, 16),
        ]
    }
    out["drift"] = []
    for e in (0.1, 0.2, 0.3, 0.44):
        for a in np.arange(0, 360, 45):
            dx, dy = e * np.array([np.cos(np.deg2rad(a)), np.sin(np.deg2rad(a))])
            out["drift"].append(
                [
                    e,
                    float(a),
                    *[
                        max(hits(t, d, r, dx, dy))
                        for t, d, r in [
                            (0, 0, 0),
                            (8, 0, 0),
                            (16, 0, 0),
                            (16, 0, m.UNLOCK),
                            (m.RELEASE, -2, 13),
                        ]
                    ],
                ]
            )
    areas = []
    for t in [
        0,
        1,
        2,
        4,
        6,
        8,
        9,
        9.9,
        10,
        10.01,
        11.2,
        11.43,
        11.44,
        11.45,
        11.7,
        11.79,
        11.8,
        11.81,
        12,
        14,
        16,
    ]:
        o = m.place(cap, side, t)
        land = o.slice(4.201) ^ keep.slice(3.799)
        shoe = o.slice(2.599) ^ keep.slice(2.601)
        areas.append(
            [
                t,
                [e.area() for e in land.decompose() if e.area() > 0.001],
                [e.area() for e in shoe.decompose() if e.area() > 0.001],
                hits(t, -0.5, 0)[0],
            ]
        )
    out["lands"] = areas
    out["flat_pull"] = [
        [t, max(hits(t, d, 0)[0] for d in np.linspace(-0.5, -5, 19))]
        for t in [10.01, 11.2, 11.43, 11.44, 11.45, 11.79, 11.8, 11.81, 12, 14, 16]
    ]
    out["rock_early"] = [
        [float(t), *[max(hits(t, 0, a)) for a in [1, 3, 4.5, 6]]]
        for t in np.arange(8, 16.01, 0.25)
    ]
    out["bent"] = []
    for t in range(17):
        f = m.place(flex(t, -1) + flex(t, 1), side)
        o = m.place(cap, side, t)
        out["bent"].append(
            [
                t,
                volume(st, o),
                volume(f, o),
                volume(f, keep),
                volume(f, tr),
                volume(f, fr),
            ]
        )
    return out


def write(name, data):
    (OUT / (name + ".json")).write_text(
        json.dumps({"fingerprint": stamp(), **data}, indent=2, ensure_ascii=False)
    )


if __name__ == "__main__":
    for n in json.loads((OUT / "build.json").read_text()):
        solid(n)
    a = {}
    for s in ["left", "right", "roundtrip"]:
        a[s] = track("left" if s == "roundtrip" else s, s == "roundtrip")
        print(s, a[s]["worst"], flush=True)
        write("audit", a)
