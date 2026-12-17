"""Inside the assumed holder only. Nominal wall/clip reads are not part specifications."""

import json

import numpy as np

from .audit import rigid, volume
from .model import ADD, AX, AY, BACK, B, assembly, box, cell, sling
from .produce import OUT, stamp

Z = ADD + BACK
PIVOT = np.array((AX, AY - 26, Z - 8.7))


def spread(opening, width=17):
    # Trial assumption: entire tall portion translates laterally. The two low
    # walls, both ends and the back wall remain fixed. No spring or rib B.
    holder = box(w=width)
    for side in (-1, 1):
        clip = holder ^ B(*sorted((AX, AX + 12 * side)), AY - 9, AY + 9, Z - 14, Z - 8.1)
        holder = holder - clip + clip.translate((side * opening, 0, 0))
    return holder


def inside():
    pack = cell() + sling()
    result = {"fingerprint": stamp(), "band_on_cell": volume(cell(), sling()), "vertical": []}
    # Transfer the load through the two loops. Resolve the return bends as part
    # of this same body throughout extraction and insertion.
    for width, gap in [(17, 0), (17, 2.05), (17, 2.35), (16.5, 2.35)]:
        fixed = spread(gap, width)
        seq = [(float(d), volume(fixed, pack.translate((0, 0, -d)))) for d in np.arange(0, 21.1, 0.25)]
        peak = max(seq, key=lambda r: r[1])
        result["vertical"].append(dict(width=width, spread=gap, seated=seq[0][1], peak=peak))
    # A tilted cylinder's negative rim can pass beyond its axis endpoint.
    # Seek any permissible axial shift between the bare end walls, using the
    # full barrel, button and loop vertices at each angle.
    holder = spread(2.35)
    tilt = []
    corrected = []
    for a in np.linspace(0, 16.2, 82):
        q = pack.translate(-PIVOT).rotate((-a, 0, 0)).translate(PIVOT)
        y1, y2 = np.array(q.bounding_box())[[1, 4]] - AY
        lower, upper = -26.5 - y1, 26.5 - y2
        corrected.append(q.translate((0, a / 10, 0)))
        tilt.append(
            dict(
                angle=float(a),
                shift_min=lower,
                shift_max=upper,
                overlap=volume(q, holder),
                gap=upper - lower,
            )
        )
    result["tilt"] = dict(
        final=tilt[-1],
        tightest=min(tilt, key=lambda r: r["gap"]),
        first_hit=next(r for r in tilt if r["overlap"] > 0),
    )
    corrected += [corrected[-1].translate((0, 0, -d)) for d in np.arange(0.25, 23.01, 0.25)]
    result["shift_inside"] = max(volume(holder, q) for q in corrected)
    result["stops"] = {}
    for side in assembly.SIDES:
        carrier, frame, keeper, *_ = rigid(side)
        tongue = (carrier + frame) ^ B(10, 40, -37, 35, 0, Z + 3.1)
        pivot = np.array((AX, 32.85, Z + 0.7))

        def pose(y, a):
            return keeper.translate((0, y, 0)).translate(-pivot).rotate((-a, 0, 0)).translate(pivot)

        approach = [pose(-3, 3.5).translate((0, 0, z)) for z in np.arange(5, 0, -0.1)]
        approach.extend(pose(y, 3.5) for y in np.arange(-3, 2.81, 0.1))
        approach.extend(pose(2.8, a) for a in np.linspace(3.5, 0, 36))
        approach.extend(pose(y, 0) for y in np.linspace(2.8, 0, 29))
        block = carrier + box()
        # Opening of the two clips is independent of a lateral shift of the holder.
        result["stops"][side] = dict(
            shifted_insert_outside=max(volume(tongue, q) for q in corrected),
            keeper_tilt_peak=max(volume(block, q) for q in approach),
            spread_contact=[volume(tongue, spread(d)) for d in [0, 0.75, 1.0, 1.5, 2.05, 2.35]],
            keeper_slide_max=max(
                volume(carrier, keeper.translate((0, d, 0))) for d in np.arange(0, 2.61, 0.1)
            ),
        )
    return result


if __name__ == "__main__":
    report = inside()
    print(report)
    (OUT / "inside.json").write_text(json.dumps(report, indent=2))
