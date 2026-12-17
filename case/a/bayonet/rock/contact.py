"""Quasi-static cam follower. Units N, mm, degrees. No prescribed spring motion."""

import json
from functools import lru_cache

import numpy as np

from . import model as m
from .produce import OUT, stamp


def profile(t, sign, err=0, dx=0, dy=0, cam=m.CAM, slope=m.SLOPE):
    # Upper half local axes. A pin riding a ramp touches off centre. The
    # branch at the apex uses the pin normal, not either ramp normal.
    a = np.deg2rad(t - m.STOP / 2)
    x = -sign * m.PIN * np.sin(a)
    y = m.PIN * np.cos(a)
    px = x + dx
    py = y + sign * dy + err
    u = np.linspace(-m.PR, m.PR, 1001)
    q = px + u
    top = py + np.sqrt(np.maximum(0, m.PR**2 - u**2))
    surface = cam + np.minimum(5, np.abs(q)) * slope
    gap = top - surface
    # Compliance at the apex is higher than near the root. Re-evaluate
    # contact using a unit-load displacement field from the current point.
    i = np.argmax(gap)
    ell = m.ROOT - q
    for _ in range(5):
        arm = ell[i]
        v = np.minimum(arm, ell)
        shape = v * v * (3 * np.maximum(arm, ell) - v) / (2 * arm**3)
        i = np.argmax(gap / shape)
    return {
        "x": x,
        "y": y,
        "contact": q[i],
        "d": max(0, gap[i]),
        "clear": -max(gap),
        "normal": np.array([u[i], top[i] - py]) / m.PR,
        "sign": sign,
    }


def spring(p, mu, direction, E=2750, width=m.WIDTH, depth=m.BEAM):
    L = m.ROOT - p["contact"]
    # Integrate d^2/ EI over the actual tapered nose and rectangular arm.
    a = np.linspace(p["contact"], m.ROOT, 101)
    b = width + np.maximum(0, 5 - abs(a)) * m.SLOPE
    F = p["d"] / np.trapezoid(12 * (a - a[0]) ** 2 / (E * depth * b**3), a)
    n = p["normal"]
    drag = n + mu * direction * p["sign"] * np.array([-n[1], n[0]])
    force = drag * (F / drag[1])
    r = np.array([p["x"], p["y"]]) + m.PR * n
    torque = p["sign"] * (r[0] * force[1] - r[1] * force[0])
    stress = 6 * F * L / (width**2 * depth)
    return torque, force * [1, p["sign"]], stress, F / drag[1]


@lru_cache(None)
def supports(t):
    from shapely import Polygon

    from .audit import fixed, slot

    seat, _, _, cap, _ = fixed("left")
    ledges = seat.slice(2.401) - m.place(slot(), "left").slice(2.401)
    patches = ledges ^ m.place(cap, "left", float(t)).slice(2.399)
    pairs = [
        Polygon(p.to_polygons()[0]) for p in patches.decompose() if p.area() > 0.25
    ]
    assert len(pairs) == 3
    return np.array([[p.centroid.x - m.X, p.centroid.y - m.Y] for p in pairs])


def press(t, sep, ratio=0.5, angle=0):
    theta = np.deg2rad(t - m.STOP + angle)
    xy = (ratio - 0.5) * sep * np.array([np.cos(theta), np.sin(theta)])
    pads = supports(t)
    forces = np.linalg.solve(np.vstack((pads.T, np.ones(3))), np.r_[5 * xy, 5.075])
    return forces, np.linalg.norm(pads, axis=1) @ forces / 5.075


def scan(
    mu=0.2,
    sgn=1,
    err=0,
    dx=0,
    dy=0,
    loss=False,
    E=2750,
    width=m.WIDTH,
    depth=m.BEAM,
    cam=m.CAM,
    slope=m.SLOPE,
):
    table = []
    for t in np.linspace(0, m.STOP, 321):
        ps = [
            profile(t, i, err, dx, dy, cam, slope) for i in ([1] if loss else [-1, 1])
        ]
        cs = [spring(p, mu, sgn, E, width, depth) for p in ps]
        torque = sgn * sum(k[0] for k in cs)
        lateral = np.linalg.norm(sum(k[1] for k in cs))
        guide = lateral * mu * m.R
        _, rad = press(t, 48)
        table.append(
            [
                t,
                torque,
                guide,
                rad,
                torque + guide + mu * 5.075 * rad,
                max(c[2] for c in cs),
                max(p["d"] for p in ps),
                max(c[3] for c in cs),
                lateral,
                min(p["clear"] for p in ps),
            ]
        )
    return np.array(table)


def ranges(mask, angles):
    ids = np.flatnonzero(mask)
    return [
        [angles[q[0]], angles[q[-1]]]
        for q in np.split(ids, np.where(np.diff(ids) > 1)[0] + 1)
        if len(q)
    ]


def evaluate(**kw):
    plus, minus = [scan(sgn=s, **kw) for s in [1, -1]]
    mu = kw.get("mu", 0.2)
    # At rest the two upper stops may drag on the disk under its weight.
    f, r = [v[:, 1] + v[:, 2] + 0.075 * mu * m.R for v in (plus, minus)]
    ts = plus[:, 0]
    return {
        "open": max(plus[:, 4]),
        "close": max(minus[:, 4]),
        "cam": max(plus[:, 1]),
        "escape": max(f),
        "rootMPa": max(plus[:, 5]),
        "stroke": max(plus[:, 6]),
        "normal": max(plus[:, 7]),
        "side": max(plus[:, 8]),
        "endgap": plus[[0, -1], 9].tolist(),
        "go": ranges(f < 0, ts),
        "back": ranges(r < 0, ts),
        "undecided": ranges((r >= 0) & (f >= 0), ts),
        "work": np.trapezoid(np.maximum(0, f), np.deg2rad(ts)),
    }


if __name__ == "__main__":
    test = {"fingerprint": stamp(), "mu": {}, "controls": {}, "fingers": []}
    for mu in (0, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.45):
        test["mu"][mu] = evaluate(mu=mu)
    for k, kw in {
        "steep": {"cam": 31.13, "slope": 0.42},
        "wear": {"err": -0.35},
        "tight": {"err": 0.3},
        "offset": {"dx": 0.24, "dy": 0.32},
        "broken": {"loss": True},
        "soft": {"E": 1345, "width": 1.03, "depth": 2.2, "err": -0.35},
        "hard": {"E": 2810, "width": 1.33, "depth": 2.5, "err": 0.3},
        "zero": {
            "mu": 0,
            "err": -0.35,
            "E": 1345,
            "width": 1.03,
            "depth": 2.2,
            "loss": True,
        },
        "shift": {"err": 0.30, "dy": 0.44, "dx": 0},
    }.items():
        test["controls"][k] = evaluate(**kw)
    ref = scan()
    test["reactions"] = [
        [i, supports(i).tolist(), press(i, 48)[0].tolist()] for i in range(17)
    ]
    test["trace"] = ref[::5].tolist()
    for d in [36, 48, 52]:
        for ratio in [0, 0.4, 0.5, 0.6, 1]:
            a = np.array(
                [
                    [t, min(loads), r]
                    for t in range(17)
                    for phi in [-10, 0, 10]
                    for loads, r in [press(t, d, ratio, phi)]
                ]
            )
            test["fingers"].append(
                [
                    d,
                    ratio,
                    min(a[:, 1]),
                    min(a[:, 2]),
                    max(a[:, 2]),
                    *[5 * d / 2 * u for u in [0.3, 0.45, 0.6]],
                    abs(2 * ratio - 1) * 5 * 0.45 * 0.2 * m.R,
                ]
            )
    print(test["mu"][0.2], test["controls"]["zero"])
    (OUT / "contact.json").write_text(json.dumps(test, indent=2))
