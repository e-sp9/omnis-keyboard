from itertools import product

import numpy as np
from omnis_a import geom as g

import leads
import saddle
from foundation import B
from iris import D_Z, bridge, pose, vol
from make import OUT
from mount import fixed
from play import move, sign
from scan import d_shape, m, terms, up
from shape_base import a


def test(side):
    st, fr, tr, cap, p = fixed(side)
    case = (st + fr + tr + pose(cap, a)) ^ B(8, 40, -39, 38, -2, 25)
    zone = m.zone(side)
    qs = np.loadtxt(OUT / (side + "-contact.csv"), delimiter=",")[:, 1:13]

    def sh(o, u):
        return up(move(up(o, -D_Z), u), D_Z)

    result = []
    variants = [
        *product([16.5, 17.5], [56, 58], [13.5, 14.5], [8.1]),
        (16.8, 56.8, 14, 8.1),
        (17, 57, 14, 8.1),
        (17, 57.05, 14, 8.1),
        (17, 57.10, 14, 8.1),
        (17, 57.20, 14, 8.1),
        (17, 57, 14, 7.9),
        (17, 57, 14, 8.3),
        (17, 57, 14, 7.6),
        (17, 57, 14, 8.6),
        (17.5, 57, 14, 8.1),
        (16.5, 57, 14, 8.1),
    ]
    for w, l, h, low in variants:
        dh = low - 8.1
        pl = bridge(0.6, w, l, dh)
        pk = d_shape(w, l, h)
        for s in sign:
            for t in sign:
                pk -= saddle.pad(s, t, w / 2 - 1.01, w / 2 + 0.01, 9, l / 2 - 2, 10, 12.4)
                pk += saddle.pad(s, t, w / 2 - 1, w / 2, 9, l / 2 - 2, 19.3 - low, 12.5)
        pk = up(pk, 0.6 + dh)
        tm = up(terms(l), 0.6 + dh)
        lead = g.union_all(
            m.fixtures.cable_tube(v, 1.70).translate((0, j * (l - 57) / 2, 0.6 + dh))
            for j, v in zip([1, -1], leads.tails(side))
        )
        hits = []
        for u in qs:
            obj = sh(pk, u)
            r = sh(pl, u[6:])
            e = sh(tm, u)
            v = sh(lead, u)
            hits.append(
                [
                    vol(obj, case),
                    vol(obj, r),
                    vol(r, case),
                    vol(e, case),
                    vol(v, r),
                    e.min_gap(case, 2),
                    e.min_gap(zone, 14),
                    v.min_gap(case, 2),
                    v.min_gap(r, 2),
                    e.min_gap(r, 2),
                ]
            )
        vals = [
            w,
            l,
            h,
            low,
            19.9 + dh,
            1 - dh,
            vol(pk, case),
            vol(pk, p),
            vol(pk, pl),
            vol(pl, tr),
            vol(tm, case),
            *np.max(hits, 0)[:5],
            *np.min(hits, 0)[5:],
        ]
        result.append(vals)
        print(side, np.round(vals, 5))
    np.savetxt(
        OUT / (side + "-sizes.csv"),
        result,
        delimiter=",",
        fmt="%.7f",
        header="width,length,end,low,back,depth,body0,stock0,fit0,guide0,term0,bodyVol,plateVol,guideVol,termVol,wirePlateVol,K4,U5,wireCase,wirePlate,termPlate",
    )


if __name__ == "__main__":
    for side in ["right", "left"]:
        test(side)
