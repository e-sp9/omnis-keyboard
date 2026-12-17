"""Compare exported black parts and the populated reference at the same desk plane."""

import numpy as np
from shapely.geometry import box

from foundation import ADD, LIP, WEIGHTS, P, assembly, shell
from iris import Q, a, ease, pose
from motion import shp
from mount import fixed
from shape_base import AY, W


def report(side):
    st, fr, tr, c, p = fixed(side)
    h = assembly.half(P, side, look=True)
    old = h.pop("foot")
    h.pop("battery")

    # Minkowski extent, independently of which part provides each extreme.
    def limits(items):
        v = np.asarray([j.bounding_box() for j in items])
        return np.r_[v[:, :3].min(0), v[:, 3:].max(0)]

    old_extent = limits([*h.values(), old])
    black = limits([st, fr, tr, c, p])
    upper = [obj.translate((0, 0, ADD)) for obj in h.values()]
    fresh = limits([*upper, st, fr, tr, c, p])
    assert np.allclose(old_extent[[0, 1, 3, 4]], fresh[[0, 1, 3, 4]], atol=0.00002)
    assert np.allclose(np.array(old.bounding_box())[[0, 1, 3, 4]], black[[0, 1, 3, 4]], atol=0.00002)
    print(side, "extent", old_extent, fresh, "black", black)
    for name, obj in h.items():
        if name in ["base", "plate", "ball", "caps"]:
            z = obj.bounding_box()[-1]
            print(name, "desk", z + P.pad_lift, z + P.pad_lift + ADD + LIP, "body", z, z + ADD + LIP)
    feet = shell.pad_centres(P, assembly.layout(P, side))
    print(
        "contacts", len(feet), "load plane", P.pad_lift, "weights", P.cells(side), WEIGHTS.cells(side)
    )
    # At the outside face only these two working openings, six seats and three bores exist.
    outline = shp(shell.foot_outline(P, assembly.layout(P, side)))
    from shapely import union_all
    from shapely.geometry import Point

    openings = outline - shp(fr.slice(-0.05))
    valid = union_all(
        [
            W,
            Q,
            *(Point(*v).buffer(4.32) for v in feet),
            *(Point(*v).buffer(2.26) for v in P.base_screws),
        ]
    )
    print("outside entrance bevel mm2", (openings - valid.buffer(0.01)).area)
    valid |= shp(ease().slice(-.05))
    print("outer unexplained mm2", (openings - valid.buffer(0.01)).area)
    # Check the moving opening against the stack, from below, not an opaque paint layer.
    for t in (0, a):
        void = Q
        for z in np.arange(2.51, 7.4, 0.2):
            void -= shp(st.slice(z))
            void -= shp(tr.slice(z))
        void -= shp(pose(c, t).slice(1.3))
        print("slot projected void", t, void.area)
    for sign in [-1, 1]:
        yc = AY + sign * 21.35
        mark = box(12.85, yc - 0.46, 15.65, yc + 0.46)
        if sign > 0:
            mark |= box(13.79, yc - 1.4, 14.71, yc + 1.4)
        visible = (mark & W) - shp(pose(c, a).slice(1.3))
        print("polarity", sign, mark.area, visible.area, (visible & shp(st.slice(2.5))).area)


if __name__ == "__main__":
    for s in ("left", "right"):
        report(s)
