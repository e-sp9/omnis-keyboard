"""Read both hands from STL. Keep failing and near-zero observations."""

import json

import numpy as np

from check import load_manifold

from ..audit import volume
from .model import (
    ADD,
    BACK,
    PLANE,
    SHOULDER,
    STOP,
    B,
    H,
    assembly,
    box,
    cell,
    flexure,
    lugs,
    mirror,
    place,
    radial,
    sling,
)
from .produce import OUT, STL, stamp
from .spring import DELTA, flex


def solid(name):
    mesh, part = load_manifold(STL / (name + ".stl"))
    assert mesh.is_watertight and mesh.is_winding_consistent and part.volume() > 0
    return part


def rigid(side):
    carrier = mirror(solid(side + "_carrier"), side).translate((0, 0, PLANE))
    frame = mirror(solid(side + "_frame"), side)
    plate = solid("retainer").rotate((180, 0, 0)).translate((0, 0, ADD + BACK + 1.4))
    # The mask is wholly inside the two reliefs, ending at the root.
    slot = flexure(True) ^ B(-34, 37, -35.0, 35.0, 3.3, 4.41)
    fixed = carrier - place(slot, side)
    cover = solid("cap").translate((0, 0, H))
    return carrier, frame, plate, slot, fixed, cover


def pose(o, t, d, a=0):
    centre = np.array([32.7, 0, 2.4])
    return o.rotate((0, 0, t)).translate(-centre).rotate((0, -a, 0)).translate(centre + [0, 0, d])


def track(side):
    tr, fr, plate, _slot, keep, cap = rigid(side)
    rest = place(cap, side)
    contact = rest.slice(SHOULDER + 0.001) ^ tr.slice(SHOULDER - 0.001)
    core = keep ^ B(0, 69, -36, 34, 3.3, 10)
    cover = fr ^ B(0, 69, -36, 34, -1, 10)
    pack = cell() + box() + sling() + lugs()
    path = [(0, d, 0) for d in np.linspace(0, 1, 11)] + [(t, 1, 0) for t in np.linspace(0.1, STOP, 112)]
    path += [(STOP, 1, a) for a in np.linspace(0.1, 5, 50)]
    path += [(STOP, d, 5) for d in np.linspace(0.9, -10, 110)]
    trials = []
    for t, d, a in path:
        o = place(pose(cap, t, d, a), side)
        trials.append([t, d, a, *[volume(o, f) for f in (core, cover, pack)]])
    spring = []
    for d in (0, 0.5, 1):
        bent = place(flex(DELTA + d), side)
        spring.append(
            {
                "press": d,
                "frame": volume(bent, fr),
                "roof": volume(bent, keep),
                "max_cover": max(volume(bent, place(cap, side, t, d)) for t in np.linspace(0, STOP, 15)),
            }
        )
    proof = {}
    for tag, t, d in [
        ("pull", 0, -0.1),
        ("back", -2, 0),
        ("turn", 2, 0),
        ("over", 12, 1),
        ("wrong120", 120, 1),
        ("wrong240", 240, 1),
    ]:
        proof[tag] = volume(place(cap, side, t, d), core)
    areas = []
    for t in (0, 1, 2, 4, 6, 8, 9, 9.9, 10, 10.1, 11.2):
        c = place(cap, side, t, 0 if t <= 1 else 0.6)
        m = SHOULDER + (0 if t <= 1 else 0.6)
        overlap = c.slice(m + 0.001) ^ tr.slice(m - 0.001)
        areas.append(
            [
                t,
                [q.area() for q in overlap.decompose() if q.area() > 1e-4],
                volume(c.translate((0, 0, -0.10)), core),
            ]
        )
    drift = {}
    for off in [0.1, 0.2, 0.3, 0.4]:
        drift[off] = []
        for a in range(0, 360, 45):
            dx, dy = radial(a, off)
            drift[off].append(
                max(
                    volume(place(pose(cap, STOP, 1, p), side).translate((dx, dy, 0)), core + cover)
                    for p in [0, 1, 3, 5]
                )
            )
    return {
        "lands": [q.area() for q in contact.decompose() if q.area() > 0.001],
        "poses": len(path),
        "maxima": [max(trials, key=lambda r: r[i]) for i in range(3, 6)],
        "stops": proof,
        "load_vs_angle": areas,
        "spring": spring,
        "drift": drift,
        "plate": volume(plate, tr),
        "joint": volume(fr, tr),
        "gap": rest.min_gap(pack, 8),
    }


if __name__ == "__main__":
    result = {"fingerprint": stamp()}
    for side in assembly.SIDES:
        result[side] = track(side)
        print(side, result[side], flush=True)
        (OUT / "audit.json").write_text(json.dumps(result, indent=2))
