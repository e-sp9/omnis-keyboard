import sys

import numpy as np
from manifold3d import Manifold as M
from shapely import union_all

import grip
from iris import F, Q, R, disc, et, pose, root, stops, tooth, vol
from make import OUT, stamp
from motion import shp
from mount import fixed
from shape_base import O, W, a, ang, turn, x, y
from support import axis, drag
from zdrive import H, L, alpha, pack, pieces


def form(sol):
    z0, bx, by, d, p, q = sol["q"]
    dy, yaw = sol["yaw"]

    def trans(pt, arm):
        uv = (pt[:, :2] - [x, y]) @ axis
        u, v = uv.T
        z = pt[:, 2] - 1.40
        s = np.clip((u - root) / H, 0, 1) if arm else np.zeros(len(u))
        h = u - root - H * s

        # Euler-Bernoulli Hermite segment ending at the leading edge of the rigid pad
        def flex(end, sl):
            tip = end - (L - H) * sl
            return (3 - 2 * s) * s * s * tip + H * (s - 1) * s * s * sl + h * s * sl, 6 * s * (
                1 - s
            ) * tip / H + s * (3 * s - 2) * sl

        dz, du = flex(d, p)
        drift, az = flex(dy, yaw)
        uz = du + bx
        vz = q * s + by
        zz = z0 + (u - R) * bx + v * vz + dz + z * np.sqrt(1 - uz * uz - vz * vz)
        return np.c_[np.c_[u - uz * z - v * az, v + drift - vz * z] @ axis.T + [x, y], zz + 1.4]

    return trans


def loaded(side, sol):
    c, bm = pieces(side)
    op = form(sol)
    return c.warp_batch(lambda p: op(p, False)), bm.warp_batch(lambda p: op(p, True))


def hand(sol, r=7, ell=False, lift=0, edge=False):
    # center of physical ball given contact on matching slope
    T = sol["T"]
    th = np.arctan(sol["ratio"]) if not edge else np.sign(T) * alpha
    ctr = np.r_[F, -6.21] + (7.05 - r) * np.r_[et * np.sin(th), np.cos(th)] - [0, 0, lift]
    if not ell:
        model = M.batch_hull(
            [
                M.sphere(r, 88).translate(ctr),
                M.sphere(r + 2, 48).translate(ctr + np.r_[4 * np.sign(T) * et, -13]),
            ]
        )
    else:
        model = M.sphere(1, 72).scale((r + 2, r, r)).rotate((0, 0, ang)).translate(ctr)
    return model.warp_batch(lambda q: form(sol)(q, True))


def coarse(side):
    st, fr, tr, c, p = fixed(side)
    rigid = shp(c.slice(1.32)).simplify(0.0003)
    obs = shp(fr.slice(1.29))
    plain = obs - union_all([z.buffer(0.05) for z in stops()])
    rows = []
    for t in np.unique(
        np.round(
            np.r_[np.arange(0, a + 0.001, 0.05), np.arange(0, 1, 0.005), a - np.arange(0, 1, 0.005)], 6
        )
    ):
        v = turn(rigid, t)
        rows.append(
            [
                t,
                (v & obs).area,
                v.distance(plain),
                (W - v).area,
                v.distance(W),
                v.distance(O.boundary),
                turn(tooth, t).difference(Q).area,
                turn(disc(R, ang, 4.28), t).distance(Q.boundary),
            ]
        )
    print(side, "rigid", len(rows), np.max(rows, 0), np.min(rows, 0))
    np.savetxt(
        OUT / (side + "-full.csv"),
        rows,
        delimiter=",",
        header="deg,hard,gap,exposed,open,outer,blocked,rim",
    )
    print(
        "assembly",
        side,
        [
            (
                tt,
                max(vol(pose(c, tt, dz=d), fr) for d in np.arange(0, 3.1, 0.1)),
                max(vol(pose(c, tt, dz=-d), st) for d in np.arange(0, 3.1, 0.1)),
            )
            for tt in [0, a]
        ],
    )
    for r in [7, 6]:
        other = grip.finger(24.45, 2 - r, r, 2 * r + 4)
        print(
            "pinch control",
            side,
            r,
            vol(other, fr),
            [(tt, vol(other, pose(c, tt))) for tt in [a, 45, 35, 0]],
        )
    print(
        "rests",
        [
            (t, vol(pose(c, t), fr), vol(pose(c, t, dz=0.4), fr), vol(pose(c, t, dz=0.8), st))
            for t in [-0.5, -0.2, 0, 0.5, 0.65, 0.7, 1, 10, 35, 65, 70, 70.8, a, a + 0.2, a + 0.5]
        ],
    )
    print(
        "passive",
        [(t, [(s, vol(pose(c, t, dz=s), fr)) for s in [0, 0.4]]) for t in [0, 2, 35, a - 2, a]],
    )


def check(side, sgn, mu, ts):
    st, fr, tr, c, p = fixed(side)
    aa = pack(side)
    obs = [fr, st, tr, *aa]
    rows = []
    for t in ts:
        sol = drag(side, t, 5, sgn, mu)
        c0, c1 = loaded(side, sol)
        body = pose(c0, t)
        act = pose(c1, t)
        hands = [pose(hand(sol, r), t) for r in [7, 6]]
        vals = [t, sol["moment"], sol["lower"], sol["vm"], sol["deflect"], sol["err"], vol(c0, c1)]
        vals.extend(vol(body, v) + vol(act, v) for v in obs)
        for h in hands:
            vals.extend([h.min_gap(fr, 3), vol(h, fr), vol(h, act), vol(h, body), vol(h, st)])
        rows.append(vals)
    head = "deg,M,low,vm,Z,residual,self,frame,stator,carrier,handle,tape,cell,box,terminal,wire,gap7,wall7,pad7,door7,seat7,gap6,wall6,pad6,door6,seat6".split(
        ","
    )
    data = np.array(rows)
    print(
        "pressure",
        side,
        sgn,
        mu,
        len(rows),
        {
            k: [round(float(min(v)), 6), round(float(max(v)), 6), float(data[np.argmax(v), 0])]
            for k, v in zip(head, data.T)
            if max(v) > 1.0e-7
        },
        flush=True,
    )
    np.savetxt(OUT / f"{side}-physical-{sgn}-{mu}.csv", data, header=",".join(head), delimiter=",")


def wide(side):
    for mu in [0.2, 0.35]:
        for sign in [-1, 1]:
            for t in [0, 10, 20, 40, a]:
                sol = drag(side, t, 5, sign, mu)
                body, bm = loaded(side, sol)
                for r in [6, 7]:
                    l = 0
                    h = 0.8
                    for _ in range(13):
                        m = (l + h) / 2
                        if vol(hand(sol, r, True, m), bm) > 1.0e-6:
                            l = m
                        else:
                            h = m
                    g1 = pose(hand(sol, r, True, h), t)
                    print(
                        side,
                        "ellipsoid",
                        mu,
                        sign,
                        t,
                        r,
                        vol(hand(sol, r, True), bm),
                        round(h, 4),
                        round(g1.min_gap(fixed(side)[1], 3), 4),
                        vol(g1, fixed(side)[1]),
                        vol(g1, pose(body, t)),
                    )


if __name__ == "__main__":
    print(stamp())
    for side in ["left", "right"]:
        if "coarse" in sys.argv:
            coarse(side)
        if "wide" in sys.argv:
            wide(side)
        if "physical" in sys.argv:
            for s in [1, -1]:
                for mu in [0.2, 0.35]:
                    check(
                        side,
                        s,
                        mu,
                        np.unique(
                            np.round(np.r_[np.arange(0, a, 1), a, 0.65, a - 0.65, 9.527, 15.878], 5)
                        ),
                    )
