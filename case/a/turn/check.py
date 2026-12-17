"""Compare production hardware and turn geometry. Run as python -m turn.check."""

import json
from functools import lru_cache
from itertools import combinations, pairwise

import numpy as np

from omnis_a import assembly, fixture_checks, pcb, workdir
from omnis_a import fasteners as f

from .build import fingerprint
from .cell import (
    BACK,
    antenna,
    bulk,
    cell,
    holder,
    lead,
    lug,
    pull,
    shells,
    tape,
)
from .geometry import (
    B,
    cam,
    frame,
    g,
    host,
    knob,
    lid,
    lift,
    p,
    pieces,
    saddle,
    spin,
    spring,
    t,
)

EPS = 1.0e-5


def overlap(a, b):
    return abs((a ^ b).volume())


@lru_cache(None)
def angles(a):
    # First zero-overlap angle at the rear pivot, with the cover resting on
    # the rotating cam. Ignore friction and axial play for this nominal path.
    drive = spin(cam(), a)
    panel = lid()
    if overlap(drive, panel) < 1e-9:
        return 0.0
    lo, hi = 0.0, 8.0
    for _ in range(22):
        test = (lo + hi) / 2
        if overlap(drive, lift(panel, test)) > 1e-9:
            lo = test
        else:
            hi = test
    return hi


def bent(delta):
    def flex(v):
        s = np.clip((v[0] - 4.0) / 8, 0, 1)
        return (v[0], v[1] + delta * s * s * (3 - s) / 2, v[2])

    return spring().warp(flex)


def motion(side):
    items = pieces(side)
    q = items["foot"] ^ B(0.6, 40, -31, 31, 0, 8)
    closed = {
        i + "-" + j: overlap(x, y) for (i, x), (j, y) in combinations(items.items(), 2)
    }
    hits = {}
    for a in np.linspace(0, 72, 145):
        rotor = spin(knob(), a)
        drive = spin(cam(), a)
        panel = lift(lid(), angles(a))
        moving = bent(min(0.42, 0.055 * a, 0.055 * (72 - a)))
        for name, x, y in [
            ("face", rotor, q),
            ("drive", drive, q),
            ("journal", rotor, saddle()),
            ("stop", drive, saddle()),
            ("beam", rotor, moving),
            ("spring wall", moving, q),
            ("catch", rotor, panel),
            ("wedge", drive, panel),
            ("cover", panel, q),
        ]:
            v = overlap(x, y)
            if v > hits.get(name, [0])[0]:
                hits[name] = (v, a)
    end = q + spin(knob(), 72) + spin(cam(), 72) + saddle()
    poses = (
        [(a, 0, 0) for a in np.linspace(angles(72), 13, 36)]
        + [(13, x, 0) for x in np.linspace(0, -2.6, 27)]
        + [(13, -2.6, z) for z in np.linspace(0, -6, 31)]
    )
    removal = max((overlap(lift(lid(), *pose), end), pose) for pose in poses)
    # Negative controls: over-travel, pulling up with the dial shut, early release.
    return {
        "static": max(closed.values()),
        "rotation": hits,
        "removal": removal,
        "open_angle": angles(72),
        "stops": [overlap(spin(cam(), a), saddle()) for a in (-2, 74)],
        "forgotten": overlap(lift(lid(), 6), knob()),
        "half": overlap(lift(lid(), 6), spin(knob(), 36)),
        "early": overlap(spin(cam(), 72), lid()),
        "lift": (t.pivot - t.lid_left) * np.sin(np.radians(angles(72))),
    }


def extraction(side):
    opening = host(side) ^ B(10, 40, -32, 32, 0, 24)
    fixed = opening + spin(cam(), 72) + spin(knob(), 72) + saddle()
    nominal = holder()
    short = holder(length=56, end=2.2)
    poses = (
        [(d, 0, 0) for d in np.linspace(0, 0.55, 12)]
        + [(0.55, a, 0) for a in np.linspace(0, 18, 73)]
        + [(0.55, 18, u) for u in np.linspace(0, 22, 89)]
    )
    result = {}
    for i, pose in enumerate(poses):
        moving = pull(cell() + tape(), *pose)
        for name, m in [("case", fixed), ("nom", nominal), ("short", short)]:
            v = overlap(moving, m)
            if v > result.get(name, [0])[0]:
                result[name] = (v, i, pose)
    return {"samples": len(poses), "peak": result}


def ties():
    # Each cord runs through two longitudinal eyes and twice across the back.
    from omnis_a.fixtures import cable_tube

    loops = []
    for y in (-22.6, 24.05):
        a, b = y - 1.95, y + 1.95
        anchor = (13.7, a, 15.1)
        data = [
            anchor,
            (13.7, b, 15.1),
            (15.98, b, BACK + 0.22),
            (33.52, b, BACK + 0.22),
            (35.75, b, 15.1),
            (35.75, a, 15.1),
            (33.52, a, BACK + 0.22),
            (15.98, a, BACK + 0.22),
            anchor,
        ]
        for u, v in pairwise(data):
            loops.append(cable_tube(np.array([u, v], float), 0.40))
    return g.union_all(loops)


def integration(side):
    lay = assembly.layout(p, side)
    h = assembly.half(p, side, knurl=False)
    base = host(side)
    stationary = {k: frame(v) for k, v in h.items() if k not in ["battery", "foot"]}
    stationary.update(
        board=frame(pcb.components(p, lay)),
        weight=frame(fixture_checks.stack_solid(p, side)),
        bolts=frame(g.union_all(j.screw() for j in f.joints(p, lay))),
    )
    rf = antenna(side)
    envelope = bulk().minkowski_sum(B(-0.15, 0.15, -0.15, 0.15, -0.1, 0.1))
    out = {
        "antenna": rf.min_gap(envelope, 30),
        "antenna_control": rf.min_gap(envelope.translate((0, 0, 0.25)), 30),
        "existing": {
            k: overlap(v, base)
            for k, v in stationary.items()
            if overlap(v, base) > 1.0e-4
        },
        "nearest": min((v.min_gap(envelope, 4), k) for k, v in stationary.items()),
        "tie_host": overlap(ties(), base),
        "tie_case": max((overlap(ties(), v), k) for k, v in stationary.items()),
        "tie_box": overlap(ties(), holder()),
        "maximum": overlap(base, shells()),
    }
    for neg in (True, False):
        tab = lug(neg).minkowski_sum(B(-0.65, 0.65, -1.15, 1.15, -0.95, 0.95))
        out["tab" + str(neg)] = {
            "host": overlap(tab, base),
            "antenna": rf.min_gap(tab, 30),
            "nearest": min((v.min_gap(tab, 10), k) for k, v in stationary.items()),
        }
    for amount in (0, 48):
        wires = [lead(side, n, amount) for n in (False, True)]
        out["wires" + str(amount)] = {
            "host": max(overlap(w, base) for w in wires),
            "cross": wires[0].min_gap(wires[1], 10),
            "box": max(overlap(w, bulk()) for w in wires),
            "sleeve": [overlap(w, lug(n)) for n, w in enumerate(wires)],
            "rf": min(w.min_gap(rf.translate((0, 0, amount)), 30) for w in wires),
        }
    return out


def main():
    report = {"fingerprint": fingerprint()}
    for side in ("left", "right"):
        report[side] = {}
        for test in (integration, motion, extraction):
            result = test(side)
            print(side, test.__name__, result, flush=True)
            report[side][test.__name__] = result
    workdir.scratch("turn-check.json").write_text(json.dumps(report, indent=1))
    print(report["fingerprint"])
    if any(report[s]["integration"]["maximum"] > EPS for s in ("left", "right")):
        raise SystemExit(
            "Standard seat rejects maximum holder. This comparison is not qualified."
        )


if __name__ == "__main__":
    main()
