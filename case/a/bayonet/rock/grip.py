"""Approach to the two shelves and pinch limit of the existing 0.05 mm tab."""

from . import model as m
from .audit import fixed, volume, write
from .hands import pads, pinch


def inspect(side):
    st, fr, tr, _, _ = fixed(side)
    fr += pads(side).translate((0, 0, -m.LIP))
    parts = [st, fr, tr, m.box(), m.cell()]
    results = []
    for w in [16, 18]:
        for r in (6, 7):
            for x in (19.6, 20.6, 21.6):
                tips, _, _, _ = pinch(r, w, x, step=0)
                # Translate the whole tip along the slant. Each ellipsoid
                # sweeps its own convex hull, with no web between fingers.
                route = m.g.union_all(
                    m.M.batch_hull([a, a.translate((6, 0, -12))])
                    for a in tips.decompose()
                )
                _, _, span, height = pinch(r, w, x, step=1.0)
                # Keep 0.45 crown radius. The film cannot be pinched
                # on the vertical legs without further local deformation.
                results.append(
                    [
                        w,
                        r,
                        x,
                        *[volume(route, o) for o in parts],
                        2 * (span - r),
                        2 * (span - r) - 0.10,
                        height,
                    ]
                )
    return results


if __name__ == "__main__":
    write("grip", {s: inspect(s) for s in m.assembly.SIDES})
