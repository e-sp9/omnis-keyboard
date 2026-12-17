import os
from math import pi

import numpy as np
from omnis_a import geom as g
from scipy.optimize import brentq
from shapely.geometry import LineString
from shapely.geometry.polygon import orient

import foundation as hands
import foundation as m
import iris as i
from checkpath import catch, obstacles
from foundation import AX as X
from foundation import AY as Y
from foundation import volume as V
from grip import band, pose, vec
from strap import L, arc, at, head, move, route, tang
from touch import turnhands

# The film clears the R0.5 guide and runs from the edge of the root opening.
G = np.array([34.85, 5.91])


def after(h, shift=0, d=14.5, z=-25, dx=3.78):
    a = 90
    p = (a, dx, z)
    q = vec(a, 14.88, 3.46, dx, z)
    rq = 0.64
    C = np.array([X + shift, 18.44 - d / 2 - h])
    r = d / 2 + 0.028
    t, beta = tang(C, G, r)
    al = t + beta
    t, beta = tang(C, q, r + rq)
    be = (t - beta) % (2 * pi)
    if al < pi / 2:
        return (*route(*p, h, d, X + shift), False)
    vl = 1.05
    release = al >= be
    if release:
        t, beta = tang(q, G, rq)
        be = t + beta
        pt = q + rq * at(be - pi)
        middle = np.array([pt])
        vl += np.linalg.norm(G - pt)
    else:
        middle = arc(C, r, al, be, 110)
        vl += (
            np.linalg.norm(middle[0] - G)
            + r * (be - al)
            + np.linalg.norm(q + rq * at(be - pi) - middle[-1])
        )
    end = arc(q, rq, be - pi, -pi, 56)
    pts = np.vstack(([35.9, 5.91], G, middle, end))
    return vl + rq * be, pts, al, be, release


def state(h, shift=0, d=14.5):
    z = brentq(lambda z: after(h, shift, d, z)[0] - L, -42, -7)
    l, pts, al, be, free = after(h, shift, d, z)
    return (90, 3.78, z), pts, free


def full(p, pts):
    section = orient(LineString(pts).buffer(0.025, quad_segs=4), 1)
    piece = i.prism(section, 0, 3.5).rotate((90, 0, 0))
    parts = [piece.translate((0, Y + 14 * t + 1.75, 0)) for t in [-1, 1]]
    return g.union_all([*parts, head(1), head(-1), move(band(13.45, 14.89, 15.75, 2.795, 2.845), p)])


def carry(h, shift=0, d=14.5, r=7, w=18, side="left"):
    p, pts, free = state(h, shift, d)
    k = pose(*p)
    o = full(p, pts)
    c = m.cell(d, 50.5 if d > 14 else 49.5).translate((shift, 0, 0.60 - h))
    fs = [turnhands(p, r, w)[1]]
    angles = (np.interp(h, [12.35, 17], [12, 0]), np.interp(h, [12.35, 19], [28, 0]))
    fs.extend(j.translate((shift, 0, 0)) for j in catch(h, side, r, w, d / 2, ang=angles))
    return k, o, c, fs, free, p


def verify(side, d, r=7, w=18):
    case = obstacles(side) + hands.opened().translate((0, 0, 0.60))
    results = []
    for h, shift in [(h, 0) for h in np.linspace(12.35, 21, 38)] + [
        (21, s) for s in np.arange(0.25, 21, 0.25)
    ]:
        k, o, c, fs, free, p = carry(h, shift, d, r, w, side)
        results.append(
            [
                h,
                shift,
                p[-1],
                free,
                V(k, o),
                V(k, c),
                V(c, o),
                *[V(v, case) for v in (k, o, c)],
                *[max(V(f, u) for f in fs) for u in (case, k, o, c)],
                max(V(fs[0], f) for f in fs[1:]),
            ]
        )
    arr = np.array(results)
    print(side, d, r, "max", np.round(arr.max(axis=0), 4))
    print("first clear", next((j[:4] for j in results if j[3]), None))
    np.savetxt(
        i.Path(os.environ["OMNIS_SCRATCH"]) / f"carry-{side}-{d}-{r}.csv",
        arr,
        delimiter=",",
        header="h,shift,dz,release,kFilm,kCell,cFilm,kCase,fCase,cCase,padCase,padKey,padFilm,padCell,padPad",
    )


if __name__ == "__main__":
    for s in ("left", "right"):
        for d in (14.5, 13.7):
            verify(s, d)
