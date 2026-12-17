"""1 mm straight probe. Verify candidate intersections with actual triangulated geometry."""

import numpy as np
import shapely as sh
from manifold3d import Manifold as M
from omnis_a import fasteners
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P
from shapely.geometry import box

import foundation as b
import foundation as service
from foundation import volume
from iris import pose
from motion import shp
from mount import fixed
from scan import d_shape, m, terms, up
from shape_base import a
from wire import pair_at


def sections(block):
    # A disk of radius .49 is contained in the polygonal .50 mm shaft.
    result = []
    for h in np.arange(0.01, 29, 0.48):
        s = block.slice(h).offset(0.49)
        if not s.is_empty():
            q = sh.symmetric_difference_all([sh.Polygon(p) for p in s.to_polygons() if len(p) >= 3])
            sh.prepare(q)
            result.append((h, q))
    return result


def rays(goal, block, levels, holes):
    mesh = goal.to_mesh()
    p = np.array(mesh.vert_properties[:, :3], dtype=float)
    p = np.vstack([p, p[mesh.tri_verts].mean(axis=1)])
    p = p[(p[:, 2] < 29) & (p[:, 2] > 1) & (p[:, 0] < 112)]
    p = np.unique(p, axis=0)
    if not len(p):
        return {"rays": 0}
    rng = np.random.default_rng(672)
    p = p[rng.choice(len(p), min(1800, len(p)), replace=False)]
    d = np.deg2rad(np.arange(0, 360, 15))
    slopes = np.vstack(
        [
            np.zeros(2),
            *[np.c_[np.cos(d), np.sin(d)] * t for t in [0.25, 0.5, 0.75, 1, 1.5, 2, 3, 4]],
        ]
    )
    target = np.repeat(p, len(slopes), axis=0)
    slope = np.tile(slopes, (len(p), 1))
    start = target[:, :2] - slope * target[:, 2:3]
    select = sh.contains_xy(holes, *start.T)
    ids = np.flatnonzero(select)
    for z, polygon in levels:
        active = ids[target[ids, 2] > z]
        xy = start[active] + z * slope[active]
        select[active[sh.contains_xy(polygon, *xy.T)]] = False
        ids = np.flatnonzero(select)
        if not len(ids):
            break
    # Confirm positives in 3D, including a control that actually hits the metal.
    examples = []
    n = 0
    for i in ids:
        a, b = np.r_[start[i] - slope[i] * 2, -2.0], target[i]
        rod = m.M.batch_hull([m.M.sphere(0.5, 32).translate(q) for q in (a, b)])
        n += 1
        if volume(rod, block) < 1e-7 and volume(rod, goal) > 1e-6:
            examples.append([a.tolist(), b.tolist(), volume(rod, goal)])
            if len(examples) == 3:
                break
    return {"rays": len(target), "candidates": len(ids), "tested": n, "hits": examples}


def run(side):
    st, fr, tr, c, p = fixed(side)
    box1 = up(d_shape(), 0.60)
    base = (
        st
        + fr
        + tr
        + p
        + box1
        + g.union_all(
            b.drum(i, j, 1.9, 6.6, 8.6) + b.drum(i, j, 1, 8.6, 14.6) for i, j in P.base_screws
        )
    )
    half = m.assembly.half(P, side, knurl=False)
    cable = g.union_all(pair_at(side, np.r_[0, 0, 0.60, 0, 0, 0], 0)[0])
    targets = {
        "lug": up(terms(), 0.60),
        "leads": cable,
        "weights": g.union_all(service.metal(side)),
        "brass": g.union_all(
            up(j.brass(P), 6) for j in fasteners.joints(P, m.assembly.layout(P, side))
        ),
    }
    for t in [0, a / 4, a / 2, 3 * a / 4, a, None, "rear"]:

        def orient(obj):
            return (
                obj.translate((0, -44.05, 0)).rotate((-90, 0, 0))
                if t == "rear"
                else obj.translate((0, 0, 0.2))
            )

        if t == "rear":
            from omnis_a import rear

            slider = g.move(
                rear.slider().translate((P.switch_x, 0, 0)),
                *fasteners.rear_frame(P, m.assembly.layout(P, side)),
            )
            block = orient(base + up(half["base"] + half["rear_pcb"] + slider, 6))
            holes = box(39, 9, 73, 24)
        else:
            if t is None:
                block = orient(base)
            elif t in (0, a):
                block = orient(base + pose(c, t))
            else:
                from actual import drag, loaded

                fixed_leaf, flex_leaf = loaded(side, drag(side, t, 5, 1, 0.35))
                block = orient(base + pose(fixed_leaf + flex_leaf, t))
            holes = shp(b.outer(side, 0, 1).slice(0.5)) - shp(fr.slice(0.01))
        layers = sections(block)
        for name, target in targets.items():
            result = rays(orient(target), block, layers, holes.buffer(0.02))
            print(side, t, name, "empty", result, flush=True)
            if result.get("hits") and t != "rear":
                full = block + orient(up(m.cell(), 0.6))
                print(
                    side,
                    t,
                    name,
                    "occupied",
                    rays(orient(target), full, sections(full), holes.buffer(0.02)),
                    flush=True,
                )
    # Removing the backing must expose a weight to the probe.
    print(side, "control", rays(targets["weights"], M(), [], box(-120, -120, 120, 120)))


if __name__ == "__main__":
    for side in ("left", "right"):
        run(side)
