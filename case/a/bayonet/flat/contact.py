"""Recompute the spring pose at each inclination instead of fixing a contact point in space."""

import json

import numpy as np

from .audit import pose, rigid, volume
from .model import PLANE, STOP, place
from .produce import OUT, stamp
from .spring import DELTA, XC, beam, flex


def match(side):
    _, fr, _, _, fixed, cap = rigid(side)
    rows = []
    for a in [0, 1, 2, 3, 4, 4.5, 4.77, 4.8, 4.9, 5.0, 5.1, 5.2, 5.3, 5.4]:
        ideal = (
            DELTA
            + 1
            + (XC - 32.7) * np.sin(np.deg2rad(a))
            + (PLANE + DELTA - 2.4) * (np.cos(np.deg2rad(a)) - 1)
        )
        shell = place(pose(cap, STOP, 1, a), side)
        # The opposite pad is independent. Match the highest point of its horizontal land.
        short = max(0, 1.4 - 15.7 * np.tan(np.deg2rad(a)) + 1.4 * (1 / np.cos(np.deg2rad(a)) - 1))

        def leaf(d, short=short):
            return place(flex(d, short), side)

        lo, hi = 0, min(5.4, ideal + 0.6)
        for _ in range(12):
            mid = 0.5 * (lo + hi)
            if volume(leaf(mid), shell) > 0:
                lo = mid
            else:
                hi = mid
        low = leaf(lo) ^ shell
        high = leaf(hi)
        bbox = low.bounding_box() if not low.is_empty() else None
        opposite = short * 2680 * 3.6 * 0.8**3 / (4 * 20**3)
        spring_force = 2 * hi / beam().sum()
        rows.append(
            {
                "tilt": a,
                "point_prediction": float(ideal),
                "lower": lo,
                "upper": hi,
                "contact_at_lower": bbox,
                "force": spring_force,
                "short_d": short,
                "short_force": opposite,
                "support": 0.00763 * 9.81 - spring_force - opposite,
                "reference_balance": spring_force * (32.7 - XC)
                + opposite * 15.7
                - 0.00763 * 9.81 * 32.7,
                "hit": [volume(high, o) for o in (shell, fixed, fr)],
                "rim": -shell.bounding_box()[2],
                "rigid_hit": volume(shell, fixed + fr),
            }
        )
    return rows


if __name__ == "__main__":
    observations = {"fingerprint": stamp()}
    for s in ("left", "right"):
        observations[s] = match(s)
        for r in observations[s]:
            print(s, r["tilt"], r["upper"], r["rim"], r["reference_balance"], r["hit"], flush=True)
        (OUT / "contact.json").write_text(json.dumps(observations, indent=2))
