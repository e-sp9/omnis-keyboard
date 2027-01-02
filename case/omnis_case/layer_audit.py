"""Bridge endpoints and single-line walls in component G-code."""

from collections import Counter

import numpy as np
import shapely as sh
from scipy.spatial import cKDTree


def wall_samples(body, points, normals, z):
    """Measure the STL across each suspect road, and retain wedge angles.
    Do not call the last layer at a sloping edge a parallel wall.
    """
    for q, u in zip(points, normals, strict=True):
        ends = [np.r_[q + sign * u * 4, z] for sign in (-1, 1)]
        hits = body.ray_cast(*ends)
        d = [(h.position[:2] - q) @ u for h in hits]
        lo = max((v for v in d if v < 0), default=-4)
        hi = min((v for v in d if v > 0), default=4)
        if hi - lo < 0.85:
            a, b = hits[d.index(lo)], hits[d.index(hi)]
            angle = np.degrees(
                np.arccos(np.clip(-np.array(a.normal) @ b.normal, -1, 1))
            )
            yield float(angle)


def braced(body, point, normal, z):
    """Distinguish a short rib between cheeks or a low boss on a foot
    from a free-standing wall. Probe through the STL perpendicular to
    the road. A remote solid across a slot cannot serve as a brace.
    """
    q=np.r_[point,z]
    n=np.r_[normal,0.]
    if len(body.ray_cast(q, q+200*n)) % 2 == 0:
        return False
    tangent=np.cross(n,[0,0,1])
    down=np.array([0.,0.,-1.])
    def reach(along):
        for distance in np.arange(.05,1.71,.05):
            v=q+along*distance
            if body.ray_cast(q,v):
                break
            hits=body.ray_cast(v-2*n,v+2*n)
            edges=[(h.position-v)@n for h in hits]
            if min((d for d in edges if d>0), default=2)-max((d for d in edges if d<0),default=-2)>=.85:
                return distance
        return np.inf
    # Up to one full wall thickness above a broad root, or a web
    # spanning up to two thicknesses between a pair of thick cheeks.
    if reach(down)<=.85:
        return True
    for angle in np.deg2rad(np.arange(-90,90,5)):
        axis=tangent*np.cos(angle)+down*np.sin(angle)
        if reach(axis)+reach(-axis)<=1.70+1e-8:
            return True
    return False


def roads(ls, body=None):
    prev = None
    single = []
    bad = []
    nbridges = 0
    later = 0
    ntests = 0
    for index, (z, ll) in enumerate(sorted(ls.items())):
        u, v, w, kind = zip(*ll)
        u, v, w, kind = map(np.asarray, (u, v, w, kind))
        d = v - u
        l = np.linalg.norm(d, axis=1)
        seg = sh.linestrings(np.stack((u, v), 1))
        tree = sh.STRtree(seg)
        # Physical bead contact at the ends of continuous bridge paths.
        bi = np.where(np.isin(kind, ["Bridge", "Internal Bridge"]))[0]
        runs = (
            np.split(
                bi,
                np.where(
                    (np.diff(bi) != 1)
                    | (np.linalg.norm(u[bi[1:]] - v[bi[:-1]], axis=1) > 0.01)
                )[0]
                + 1,
            )
            if len(bi)
            else []
        )
        distance = l.cumsum()
        for ii in runs:
            nbridges += 1
            for i, p0, end in ((ii[0], u[ii[0]], False), (ii[-1], v[ii[-1]], True)):
                point = sh.Point(p0)

                def hit(t, a, b, prior):
                    idx = t.query(point, predicate="dwithin", distance=1)
                    if prior:
                        # A continuous zigzag can return onto an earlier leg.
                        # Never accept the end of the line itself as its anchor.
                        earlier = idx < ii[0]
                        if end:
                            earlier |= distance[idx] < distance[i] - 2 * w[i]
                        idx = idx[earlier]
                    return any(sh.distance(a[idx], point) <= (b[idx] + w[i]) / 2)

                if not (prev and hit(*prev, False)) and not hit(tree, seg, w, True):
                    # Distinguish landing during the move from a tie-in
                    # completed later on this layer. Island checks separately
                    # require contact through the layer below.
                    idx = tree.query(point, predicate="dwithin", distance=1)
                    idx = idx[idx > ii[-1]]
                    if any(sh.distance(seg[idx], point) <= (w[idx] + w[i]) / 2):
                        later += 1
                    else:
                        bad.append((z, *p0))
        prev = tree, seg, w
        # Sample the outer boundary at 0.22 mm. A true solitary extrusion
        # has no neighbouring bead on either normal. Exclude end caps by
        # requiring at least 0.22 mm of contiguous single road.
        idx = np.flatnonzero(
            np.isin(kind, ["Outer wall", "Overhang wall"]) & (l > 0.01)
        )
        if not len(idx):
            continue
        count = np.ceil(l[idx] / 0.22).astype(int)
        j = np.repeat(idx, count)
        point = (
            u[j]
            + d[j]
            * (
                (np.arange(len(j)) + 0.5 - np.repeat(count.cumsum() - count, count))
                / np.repeat(count, count)
            )[:, None]
        )
        normal = (d[j] / l[j, None])[:, ::-1] * [1, -1]
        flags = np.zeros(len(j), dtype=bool)
        for sign in [-1, 1]:
            pq = sh.points(point + 0.46 * sign * normal)
            k, h = tree.query(pq, predicate="dwithin", distance=0.257)
            ok = (j[k] != h) & (sh.distance(pq[k], seg[h]) <= w[h] / 2 + 0.045)
            flags[k[ok]] = True
        # At a corner and around a hole the opposite outline may be
        # farther than one normal bead pitch. Probe both sides to the
        # minimum two-road wall thickness, excluding parallel continuations.
        for sign in [-1, 1]:
            missing = np.flatnonzero(~flags)
            if not len(missing):
                break
            pq = sh.points(point[missing] + 0.72 * sign * normal[missing])
            k, h = tree.query(pq, predicate="dwithin", distance=0.30)
            ok = (j[missing[k]] != h) & (sh.distance(pq[k], seg[h]) <= w[h] / 2 + 0.045)
            flags[missing[k[ok]]] = True
        # A second perimeter can overlap the first on a converging pair
        # of curves (Classic). Require a transverse crossing of the normal
        # by a distinct bead, not the adjacent segment of the same outline.
        missing = np.flatnonzero(~flags)
        if len(missing):
            q = point[missing]
            n = normal[missing]
            probes = sh.linestrings(np.stack([q - 0.30 * n, q + 0.30 * n], 1))
            k, h = tree.query(probes, predicate="intersects")
            ok = (j[missing[k]] != h) & (
                np.abs(np.sum(n[k] * d[h], axis=1)) < 0.6 * l[h]
            )
            flags[missing[k[ok]]] = True
        ntests += len(j)
        cand = np.where(~flags)[0]
        if len(cand):
            runs = np.split(
                cand,
                np.where(np.linalg.norm(np.diff(point[cand], axis=0), axis=1) > 0.285)[
                    0
                ]
                + 1,
            )
            for r in runs:
                if len(r) < 2:
                    continue
                if np.linalg.norm(point[r[-1]] - point[r[0]]) >= 0.22:
                    single.extend((index, *point[k], *normal[k]) for k in r)
    persistent = []
    if single:
        zz, xx, yy, *_ = np.array(single).T
        levels = [0] + sorted(ls)
        tree = cKDTree(np.c_[xx, yy, zz * 4])
        for z, x, y, nx, ny in single:
            if all(tree.query((x, y, z * 4 + offset))[0] < 0.3 for offset in (-4, 4)):
                if body is None or any(angle <= 15 for angle in wall_samples(
                    body, [np.array([x, y])], [np.array([nx, ny])], (levels[z] + levels[z + 1]) / 2
                )):
                    if body is None or not braced(body, [x,y], [nx,ny], (levels[z]+levels[z+1])/2):
                        persistent.append((z, x, y))
    return dict(
        bridge_runs=nbridges,
        tied_later=later,
        unanchored_ends=len(bad),
        bridge_examples=np.round(bad[:5], 3).tolist(),
        wall_samples=ntests,
        single_3layers_samples=len(persistent),
        single_examples=np.round(persistent[:10], 3).tolist(),
        single_zones=Counter(
            str(tuple(map(int, np.round([x, y])))) for z, x, y in persistent
        ).most_common(12),
    )
