"""STL motion study and negative controls. Values are retained even on failure."""

import json
from itertools import product
from math import hypot

import numpy as np

from check import load_manifold

from .model import (
    ADD,
    AX,
    AY,
    BACK,
    PLANE,
    PRESS,
    REV,
    SHOULDER,
    B,
    H,
    M,
    P,
    R,
    X,
    Y,
    assembly,
    box,
    cell,
    cos,
    drive,
    lugs,
    mirror,
    place,
    radians,
    shell,
    sin,
    sling,
    tray,
    zone,
)
from .produce import OUT, STL, stamp


def solid(name):
    mesh, obj = load_manifold(STL / (name + ".stl"))
    assert mesh.is_watertight and mesh.is_winding_consistent and obj.volume() > 0
    return obj


def volume(a, b):
    return abs((a ^ b).volume())


def xy():
    from scipy.optimize import differential_evolution

    search = {}
    for side in assembly.SIDES:
        l = assembly.layout(P, side)
        edge = shell.foot_outline(P, l).bounds()[0]
        holes = [(*q, P.pad_pocket_d / 2) for q in shell.pad_centres(P, l)]
        holes.extend((*q, P.m2_head_d / 2) for q in P.base_screws)

        def limits(x, y):
            return [x - edge] + [hypot(x - a, y - b) - r for a, b, r in holes]

        def gap(v):
            x, y = v
            return hypot(abs(x - AX) + 7.75, 27.7 + abs(y - AY)) + 0.15 + 0.84 - min(limits(x, y))

        optimum = differential_evolution(gap, [(20, 50), (-10, 10)], tol=1e-8, rng=36)
        search[side] = dict(
            best=optimum.x.tolist(),
            remaining=-optimum.fun,
            webs=[d - R for d in limits(X, Y)],
            needed=hypot(X - AX + 7.75, 27.7) + 0.15,
        )
    return search


def rigid(side):
    # Remove only the flexing portion from the rigid test. Quantify free-shape
    # interference separately. The fixed root and pocket roof are still obstacles.
    tray_stl = mirror(solid(side + "_carrier"), side).translate((0, 0, PLANE))
    frame = mirror(solid(side + "_frame"), side)
    keeper = solid("retainer").translate((0, 0, ADD + BACK))
    spring = place(B(5.8, 28.99, -4.4, 4.4, 3.58, 4.81), side)
    fixed = tray_stl - spring
    cap = solid("cap").translate((0, 0, H))
    return tray_stl, frame, keeper, spring, fixed, cap


def motion(side, data):
    m, frame, keeper, spring, fixed, cap = data
    obstacles = fixed ^ B(-2, 70, -36, 35, 3.5, 10)
    annulus = frame ^ B(-2, 70, -36, 35, -1, 10)
    at = lambda t, d: place(cap, side, t, d)
    initial = at(0, 0)
    body = cell() + sling() + box() + lugs()
    # Lower arch face and receiver intersect one epsilon on opposite sides of z=5.0.
    lands = initial.slice(SHOULDER + 0.001) ^ m.slice(SHOULDER - 0.001)
    parts = [q.area() for q in lands.decompose() if q.area() > 0.001]
    path = (
        [(0, d) for d in np.linspace(0, PRESS, 13)]
        + [(t, drive(t)) for t in np.arange(0.5, 40.01, 0.5)]
        + [(40, d) for d in np.arange(-3.2, -8.3, -0.2)]
    )
    worst = np.zeros(4)
    pose = None
    for t, d in path:
        obj = at(t, d)
        stats = [volume(obj, o) for o in [obstacles, annulus, body, m ^ spring]]
        if stats[0] > worst[0]:
            pose = [t, d]
        worst = np.maximum(worst, stats)
    trials = {}
    for key, t, d in [
        ("pull", 0, -0.1),
        ("turn", 2, 0),
        ("half", 6, 0.6),
        ("over", 41, -3.0),
        ("free", 20, -4),
        ("miss", 120, 0),
    ]:
        o = at(t, d)
        trials[key] = volume(o, obstacles)
    # Nominal axial pull and a small lateral assembly error. Test actual radial
    # and tangential play separately instead of adding a fictitious spring force.
    shifted = {}
    for delta in (0.10, 0.30, 0.40, 0.75):
        shifted[delta] = [
            volume(initial.translate((delta * cos(a), delta * sin(a), 0)), obstacles)
            for a in np.deg2rad(np.arange(0, 360, 30))
        ]
    return dict(
        poses_each_way=len(path),
        peak_rigid_frame_pack_freeSpring=worst.tolist(),
        worst_pose=pose,
        lands=parts,
        negative_controls=trials,
        shifted=shifted,
        closed_gap=initial.min_gap(body, 10),
        spring_free_overlap=volume(initial, m ^ spring),
        joint=volume(frame, m),
    )


def battery(side, data):
    m, frame, keeper, *_ = data
    hardware = assembly.half(P, side, knurl=False)
    fixed = m + frame
    housing = box() + lugs()
    pack = cell() + sling()
    k1 = B(AX - 7.75, AX + 7.75, AY - 27.7, AY + 27.7, -20, ADD + 1.5)
    subset = fixed ^ B(8, 40, -37, 35, 0, ADD + 16)
    aa = zone(side)
    o = {}
    for n, item in hardware.items():
        if n in ("foot", "battery"):
            continue
        target = item.translate((0, 0, ADD))
        o[n] = volume(m + keeper + housing, target)
    errors = []
    for l, h in product([56, 58], [13.5, 14.5]):
        custom = tray(side, length=l, height=h)
        sh = box(17.5, l, h) + lugs(l)
        errors.append(
            dict(
                length=l,
                height=h,
                default=volume(fixed, sh),
                matched=volume(custom, sh),
                free_offsets=max(
                    volume(custom, sh.translate(d)) for d in product([-0.5, 0.5], repeat=3)
                ),
                full_opening=volume(
                    custom, B(AX - 7.75, AX + 7.75, AY - l / 2 + 1.3, AY + l / 2 - 1.3, -1, 10)
                ),
            )
        )
    antenna = {}
    for angle in [0, 1, 2, 3]:
        # Bounding box around all rotations about a transverse axis through
        # the middle of the back face. Terminals evaluated separately.
        a = radians(angle)
        pad = 0.5 + 0.15 + 0.05
        worst = B(
            AX - 8.75 - pad,
            AX + 8.75 + pad,
            AY - 29 - pad - 14.5 * sin(a),
            AY + 29 + pad + 14.5 * sin(a),
            ADD + BACK - 14.5 - 0.65 - 29 * sin(a),
            ADD + BACK + 0.65 + 29 * sin(a),
        )
        tabs = B(
            AX - 3 - pad,
            AX + 3 + pad,
            AY - 31.5 - pad - 11.5 * sin(a),
            AY + 31.5 + pad + 11.5 * sin(a),
            ADD + BACK - 11.5 - 0.65 - 31.5 * sin(a),
            ADD + BACK - 1.9 + 0.65 + 31.5 * sin(a) + 1.9 * (1 - cos(a)),
        )
        antenna[angle] = [aa.min_gap(q, 30) for q in [worst, tabs]]
    peak = []
    origin = (AX, AY + 24.5 - 50.5, ADD + BACK - 1.4 - 7.25 - 0.05)
    for a in np.linspace(0, 16.2, 82):
        q = pack.translate(tuple(-x for x in origin)).rotate((-a, 0, 0)).translate(origin)
        peak.append(volume(q, subset))
    block = pack.minkowski_sum(B(-0.5, 0.5, -0.5, 0.5, -30, 0.5))
    probe = M.sphere(6, 64)
    f = probe.translate((AX - 6.05, AY, 5.0)) + probe.translate((AX + 6.05, AY, 5.0))
    return dict(
        overlap=o,
        housing=volume(fixed, housing),
        sleeve=volume(fixed, lugs(58)),
        sleeve_gap=fixed.min_gap(lugs(58), 10),
        cover=volume(m, keeper),
        cover_slide=volume(m, keeper.translate((0, 2.6, 0))),
        k1=volume(fixed, k1),
        variants=errors,
        antenna=antenna,
        vertical_sweep=volume(subset, block),
        insert_peak=max(peak),
        grip_collision=volume(f, subset),
        sleeve_axial_limits=[
            (fixed ^ B(AX - 3, AX + 3, *sorted([AY + i * 29.0, AY + i * 32.0]), 11.5, 21.1)).volume()
            for i in (-1, 1)
        ],
    )


if __name__ == "__main__":
    records = dict(version=REV, fingerprint=stamp(), xy=xy())
    for side in assembly.SIDES:
        data = rigid(side)
        for test in [motion, battery]:
            res = test(side, data)
            print(side, test.__name__, res, flush=True)
            records[side + "_" + test.__name__] = res
            (OUT / "audit.json").write_text(json.dumps(records, indent=2))
