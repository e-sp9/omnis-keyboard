"""Check all pilot variants, installed tools and bottom fasteners in their original frames."""

from dataclasses import replace

from omnis_a import assembly, fasteners, joint_checks

from foundation import ADD, P
from iris import a, pose, vol
from mount import fixed


def run(side):
    st, fr, tr, c, p = fixed(side)
    for d in (2.8, 2.9, 3.0, 3.1, 3.2):
        prm = replace(P, insert_hole_d=d)
        base = assembly.base_world(prm, side)
        h = {"base": base, "foot": (st + fr + tr).translate((0, 0, -ADD))}
        for j in fasteners.joints(prm, assembly.layout(prm, side)):
            if j.group != "底面":
                continue
            report = joint_checks.measure(prm, j, h)
            driver = j.driver().translate((0, 0, ADD))
            screw = j.screw().translate((0, 0, ADD))
            brass = j.brass(prm)
            tools = max(vol(driver, o) for o in [st, fr, tr, c, pose(c, a), p])
            shaft = max(vol(screw, o) for o in [st, fr, tr, c, pose(c, a), p])
            print(
                side,
                d,
                j.origin,
                report,
                "driver,shaft,brass",
                tools,
                shaft,
                vol(brass, base),
                flush=True,
            )


if __name__ == "__main__":
    for side in ["left", "right"]:
        run(side)
