"""Counterexamples only. Raw experimental meshes stay in the external scratch directory."""

from build import write_stl
from omnis_a import geom

import strap
from foundation import AY, B
from iris import vol
from make import STL
from mount import read
from projects import build_project, inspect_project

if __name__ == "__main__":
    for n in ["left_stator", "left_carrier"]:
        m = read(n)
        name = "across_" + n
        write_stl(m.rotate((0, 0, 90)), STL / (name + ".stl"))
        rec = inspect_project(name, build_project(name))
        print("rotated", name, rec["walls"], flush=True)
    for margin in (0.29, 0.48):
        m = read("left_stator")
        for hand in [-1, 1]:
            y = AY + 14 * hand
            for d in [-1, 1]:
                u = y + 2.35 * d
                lo, hi = sorted((u - d * margin, u + 0.5 * d))
                m += B(32.32, 33.56, lo, hi, 0, 4.09)
        n = "shoulder" + str(margin)
        print("tape", margin, vol(m.translate((0, 0, 2.4)), strap.legs((0, 0, 0), 0)))
        write_stl(geom.weld(m), STL / (n + ".stl"))
        rec = inspect_project(n, build_project(n))
        print("bar", n, rec["walls"], flush=True)
