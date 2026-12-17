import numpy as np
from manifold3d import CrossSection as C
from omnis_a import geom as g

import foundation as b
import grip
import leads
import strap
from foundation import B
from iris import D_Z, vol
from make import OUT, stamp
from mount import fixed
from play import sign
from scan import X, Y, tails, terms, up


def test(side):
    st, fr, tr, cap, p = fixed(side)
    body, term, lead = [up(o, D_Z) for o in (b.box(), terms(), tails(side))]
    for path in leads.tails(side):
        x, y, z = path[-1]
        lead += b.drum(x, y, 0.85, z + D_Z, 60)
    moving = g.union_all([body, term, lead, p])
    sub = tr ^ B(10, 40, -39, 39, 5.8, 62)
    bearing = g.union_all(
        B(15.23, 16.62, *grip.yr(10.50, 11.91, t), 6, 10.55)
        - grip.axle(grip.A, grip.P - 0.16, 1.115, 10.1, 12.02, t)
        for t in sign
    )
    print(
        side,
        "base overlaps",
        vol(p, body),
        vol(p, lead),
        vol(p, term),
        "X15.23 projected bearing",
        [
            (sub.slice(z) ^ C.square((1.62, 1.41)).translate((13.6, Y + 10.50))).area()
            for z in [6.01, 6.4, 6.8, 7.2, 10.5]
        ],
    )
    zlist = np.arange(0, 20.01, 0.25)
    root = strap.legs((0, 0, 0), 0) ^ B(31.7, 38, -20, 20, 4, 10.3)
    rows = []
    for z in zlist:
        k = up(moving, -z)
        rows.append(
            [
                z,
                vol(k, sub),
                vol(k, bearing),
                vol(k, st),
                vol(k, grip.key()),
                vol(up(st + root + grip.key(), -z), tr + moving),
                vol(up(root, -z), tr + moving),
            ]
        )
    print(side, "insertion max", np.max(rows, 0), "positive t", np.argmax(rows, 0) * 0.25)
    np.savetxt(
        OUT / (side + "-insert.csv"),
        rows,
        delimiter=",",
        header="z,insert,originalPivotOnly,stackVsPack,keyVsPack,stackWithRootPlusKey,rootVsPackOrTray",
    )
    print(
        "reverse",
        max(
            vol(up(p.translate((-X, -Y, 0)).rotate((0, 0, 180)).translate((X, Y, 0)), -z), sub)
            for z in zlist
        ),
    )
    for t in sign:
        head = strap.head
        seq = (
            [head(t, 34.26, z, 60) for z in np.linspace(-2, 10.2, 62)]
            + [head(t, 34.26, 10.2, a) for a in np.linspace(60, 0, 31)]
            + [head(t, x, 10.2) for x in np.linspace(34.26, 36.60, 25)]
            + [head(t, 36.6, z) for z in np.linspace(10.2, 5.91, 44)]
        )
        print(
            "entry",
            side,
            t,
            max(vol(q, st) for q in seq),
            min(q.min_gap(st, 1) for q in seq),
            [(z, vol(head(t, 36.2, 5.91 + z), st)) for z in [0, 0.25, 0.5, 0.75, 0.95]],
        )


if __name__ == "__main__":
    print(stamp())
    for s in ["right", "left"]:
        test(s)
