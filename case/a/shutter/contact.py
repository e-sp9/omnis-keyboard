from itertools import product

import numpy as np
from omnis_a import fasteners
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P

import foundation as b
import foundation as hands
import foundation as service
import grip
import play as lp
import saddle
import strap
from foundation import B, volume
from iris import D_Z, pose, vol
from make import OUT, stamp
from mount import fixed
from play import move, sign
from scan import X, Y, tails, terms, up
from shape_base import a


def check(side):
    s, f, t, c, p = fixed(side)
    C0 = (s + f + t + pose(c, a)) ^ B(1, 40, -40, 40, -2, 30)
    zone = b.zone(side)
    upper = b.assembly.half(P, side, knurl=False)
    brass = g.union_all(up(j.brass(P), 6) for j in fasteners.joints(P, b.assembly.layout(P, side)))
    socket, pcb, pins = [up(upper[k], 6) for k in ("sockets", "main_pcb", "switch_pins")]
    weight = g.union_all(service.metal(side))
    print(
        side,
        "U5 weights",
        zone.min_gap(weight, 40),
        "brass",
        zone.min_gap(brass, 40),
        "plate,tray",
        zone.min_gap(p, 20),
        zone.min_gap(t, 20),
    )
    q0 = np.zeros(12)
    q0[2] = 0.032
    q0[8] = 0.067
    pk, term, tail, cell, op = [
        up(v, D_Z) for v in [b.box(), terms(), tails(side), b.cell(), hands.opened()]
    ]
    handle = grip.key()
    film = strap.legs((0, 0, 0), 0)

    def shift(o, q):
        return up(move(up(o, -D_Z), q), D_Z)

    def overlap(q):
        r = shift(p, q[6:])
        h = shift(pk, q)
        return [volume(h, r), volume(h, C0), volume(r, C0)]

    def block(x, y, z0, z1):
        return B(X - x / 2, X + x / 2, Y - y / 2, Y + y / 2, z0, z1)

    tests = [
        block(15.5, 54.4, -3, 11.8),
        block(14.5, 54.4, -3, 11.8),
        block(14.6, 50.5, -3, 18.5).translate((0, -0.75, 0)),
        block(22.2, 20, 6.4, 12.3),
        block(22.2, 20, 6.9, 11.8),
    ]
    print("K", [(vol(C0, j), j.min_gap(C0, 2)) for j in tests])
    print(
        "geometry",
        [
            (label, vol(x, y), x.min_gap(y, 2))
            for label, x, y in [
                ("holder-handle", op, handle),
                ("holder-root", op, film),
                ("key-case", handle, C0),
                ("K2-key", tests[3], handle),
                ("K2-handle", tests[4], handle),
                ("film-key", film, handle),
                ("film-case", film, C0),
            ]
        ],
    )
    grid = lp.poses("LP")
    arr = []
    print("orientations", len(grid))
    for q in [np.zeros(12), *grid]:
        l, h = 0, 1
        for k in range(12):
            r = 1 if k == 0 else (l + h) / 2
            if max(overlap(q0 + (q - q0) * r)) > 1e-7:
                h = r
            else:
                l = r
                if r == 1:
                    break
        u = q0 + (q - q0) * l
        pl = shift(p, u[6:])
        body, tm, w, aa, opened = [shift(obj, u) for obj in [pk, term, tail, cell, op]]
        pads = []
        ears = []
        for i, j in product(sign, repeat=2):
            y0, y1 = (18.25, 23.75) if i < 0 else (16.55, 22.55)
            pads.append(
                (saddle.pad(i, j, 7.8, 9.05, y0, y1, 11, 12).slice(11.7) ^ body.slice(12.05)).area()
            )
            clip = (
                saddle.pad(1, j, 9.35, 11.35, 18.85, 23.15, 20, 22)
                if i == 1
                else (
                    B(15.1, 17.7, -36.1, -32.90, 20, 22)
                    if j < 0
                    else B(15.75, 18.25, 29.1, 31.48, 20, 22)
                )
            )
            ears.append((clip.slice(20.5) ^ t.slice(21.01) ^ pl.slice(20.5)).area())
        tt = [shift(j, u) for j in tests]
        arr.append(
            [
                l,
                *u,
                *overlap(u),
                *[vol(q, C0) for q in tt],
                *[q.min_gap(C0, 2) for q in tt],
                aa.bounding_box()[2],
                aa.min_gap(handle, 2),
                tm.min_gap(C0, 2),
                tm.min_gap(pl, 2),
                w.min_gap(C0, 2),
                w.min_gap(pl, 2),
                *[q.min_gap(zone, 18) for q in [body, tm, w, aa]],
                *[pl.min_gap(q, 6) for q in [socket, pcb, pins, brass]],
                vol(handle, opened),
                vol(film, opened),
                vol(film, aa),
                vol(aa, C0),
                *pads,
                *ears,
            ]
        )
    out = np.asarray(arr)
    header = "scale x y z rx ry rz px py pz prx pry prz boxPlate boxCase plateCase vK1 vK1dia vAA vK2 vK2nom K1 K1dia AA K2 K2nom tip AAkey K4 K4plate tail tailPlate U5box U5term U5tail U5AA socket pcb pins brass handleOp filmOp filmAA aaCase seat1 seat2 seat3 seat4 ceiling1 ceiling2 ceiling3 ceiling4"
    np.savetxt(OUT / (side + "-contact.csv"), out, delimiter=",", header=",".join(header.split()))
    for label, col in zip(header.split(), out.T):
        print(side, label, *np.round([min(col), max(col)], 7), sum(col > 1e-5))
    print(
        "forced U5",
        min(
            up(pk + term, dz).translate((dx, dy, 0)).min_gap(zone, 10)
            for dx, dy, dz in product([-0.5, 0, 0.5], repeat=3)
        ),
    )
    print(
        "tilt U5",
        [
            (
                th,
                min(
                    (pk + term)
                    .translate((-X, -Y, -19.9))
                    .rotate((th * i, th * j, 0))
                    .translate((X, Y, 19.9 + dz))
                    .min_gap(zone, 10)
                    for i, j in [(1, 0), (-1, 0), (0, -1), (0, 1)]
                ),
            )
            for dz in [0.1]
            for th in [0.5, 1, 1.5, 2]
        ],
    )
    for dia, length in [(13.7, 49.5), (14.5, 50.5)]:
        aa = up(b.cell(dia, length), D_Z)
        pivot = np.array([X, Y + 24.5 - length, 19.9 - 1.46 - dia / 2])
        for obs in [C0, op]:
            print(
                "AA",
                dia,
                length,
                max(vol(obs, up(aa, -h)) for h in np.arange(0, 20.01, 0.5)),
                *[
                    max(
                        vol(
                            obs,
                            aa.translate(-pivot)
                            .rotate((-k, 0, 0))
                            .translate(pivot + [0, z * np.sin(np.deg2rad(k)), 0]),
                        )
                        for k in np.arange(0, 16.21, 0.2)
                    )
                    for z in [0, 5]
                ],
            )
    for ang in [0, 15, 30, 45, 60, 68, 70, 71, 71.45]:
        print("partial", ang, vol(pose(c, ang), tests[0]))


if __name__ == "__main__":
    print(stamp())
    for side in ["right", "left"]:
        check(side)
