from functools import lru_cache

from check import load_manifold
from manifold3d import CrossSection as C
from omnis_a import geom as g
from omnis_a import pad_checks
from omnis_a.params import DEFAULT as P

import foundation as b
import foundation as service
from foundation import mirror
from iris import TOP, vol
from make import STL, stamp


@lru_cache(None)
def read(n):
    mesh, o = load_manifold(STL / (n + ".stl"))
    assert mesh.is_volume and mesh.body_count == (2 if n == "trial" else 1)
    return o


@lru_cache(None)
def fixed(side):
    def piece(n, z):
        return mirror(read(side + "_" + n), side).translate((0, 0, z))

    return (
        piece("stator", 2.4),
        piece("frame", -0.2),
        piece("carrier", 6),
        piece("door", -2).rotate((180, 0, 0)),
        read("retainer").rotate((180, 0, 0)).translate((0, 0, TOP)),
    )


class Rep:
    def add(self, v):
        pass

    def table(self, labels, rows):
        print("pads", rows)

    def expect(self, result, what):
        if not result:
            print("FAILED", what)


def inspect(side):
    st, fr, tr, cap, p = fixed(side)
    o = st + fr + tr
    lay = b.assembly.layout(P, side)
    pad_checks.inspect(Rep(), P, lay, o.translate((0, 0, 0.2)))
    for c in b.shell.pad_centres(P, lay):
        ds = C.circle(4.3, 96).translate(c)
        ann = C.circle(6.8, 96).translate(c) - ds
        print(
            "seat",
            c,
            "roof missing",
            (g.prism(ds, 0.4, 2.9) - o).volume(),
            "ring",
            (g.prism(ann, -0.2, 0.4) - fr).volume(),
            "roof at interface",
            (ds - (fr.slice(2.3999) ^ st.slice(2.4001))).area(),
        )
    for i, j in P.base_screws:
        print(
            "screw",
            i,
            j,
            "tool",
            vol(b.drum(i, j, 1.75, -110, 6.6), o + cap),
            "contact",
            (fr.slice(8.601) ^ C.circle(1.74, 144).translate((i, j))).area(),
        )
    print("screw", service.screw(side, st, fr, tr))
    print("interfaces", [vol(l, h) for l, h in [(fr, tr), (st, tr), (fr, st), (tr, p), (st, p)]])
    print(
        "metal",
        [
            (vol(o + p, m), m.bounding_box()[2], (m.translate((0, 0, -1.4)) ^ tr).volume() / 1.4)
            for m in service.metal(side)
        ],
    )
    print(
        "weights floors",
        [(g.prism(m.slice(7.5), 6.0001, 7.3999) - tr).volume() for m in service.metal(side)],
    )

    h = b.assembly.half(P, side, knurl=False)
    for k, m in h.items():
        if k not in ["foot", "battery"]:
            v = m.translate((0, 0, 6))
            print("upper", k, vol(v, tr), vol(v, st), vol(v, fr), vol(v, p), tr.min_gap(v, 5))


if __name__ == "__main__":
    print(stamp())
    for side in ["left", "right"]:
        inspect(side)
