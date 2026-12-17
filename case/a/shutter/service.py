"""Separated kinematic, contact and quasistatic checks for a tethered pull."""

import numpy as np

import foundation as b
import grip
import strap
import touch
from foundation import AX
from iris import pose, vol
from make import OUT
from mount import fixed
from scan import up
from shape_base import a


def test(side):
    st, fr, tr, c, p = fixed(side)
    body = up(b.cell(), 0.6)
    case = st + fr + tr + pose(c, a)
    # Linear limits on the retainer and holder were clipped against the exported solids.
    z = np.loadtxt(OUT / (side + "-contact.csv"), delimiter=",")[:, 1:7]
    lengths = []
    for q in z:
        rows = []
        for d in (-1, 1):
            # Axis intersection in the plane at each leg, retaining yaw and pitch to first order.
            cx = AX + q[0] - 8.71 * q[4] - d * 14 * q[5]
            rise = q[2] + 14 * d * q[3]
            rows.append(strap.route(0, 0, 0, 0, 14.5, cx, rise)[0])
        lengths.append(rows)
    print(
        side,
        "two independent tangent lengths, range and differential",
        np.min(lengths),
        np.max(lengths),
        np.abs(np.diff(lengths, axis=1)).max(),
        flush=True,
    )
    print("rest diameter 13.7 slack", strap.L - strap.route(0, 0, 0, d=13.7)[0])
    # CAD interference when a user tries to close with the handle raised.
    for ang0 in (0, 2, 5, 15, 30, 45, 60, 90):
        moving = grip.pose(*strap.stage(ang0))
        print("pinch", side, ang0, [(t, vol(moving, pose(c, t))) for t in (a, 55, 35, 20, 0)])
    # Keep the pin on its saddle, then use the prescribed moving pivot. Mechanical
    # advantage by virtual work: h'(angle) / finger moment arm in mm/rad.
    for pin in [True, False]:

        def state(t):
            return (t, 0, 0) if pin else strap.stage(t)

        rows = []
        for ang0 in np.linspace(0, 48 if pin else 90, 97 if pin else 181):
            u = state(ang0)
            h = strap.solve(*u)
            if not np.isfinite(h):
                break
            pulled = grip.pose(*u)
            film = strap.legs(u, h)
            cell = up(body, -h)
            arm = grip.press(ang0, x=10.42)[2] if ang0 < 80 else float("nan")
            # First contact can only push while the line of action stays on the same side.
            pad = touch.press_at(ang0)[0] if ang0 <= 31 else touch.turnhands(u)[1]
            ratio = (
                (strap.solve(*state(ang0 + 0.01)) - h) / np.deg2rad(0.01) / arm
                if ang0 < 31 and arm > 0
                else float("nan")
            )
            rows.append(
                [
                    ang0,
                    h,
                    arm,
                    ratio,
                    vol(pulled, case),
                    vol(film, case),
                    vol(cell, case),
                    vol(pad, case),
                    vol(pad, pulled),
                    vol(pad, film),
                    vol(film, cell),
                    vol(pulled, cell),
                ]
            )
        q = np.asarray(rows)
        print(
            "fixed pin",
            pin,
            "first nonpositive arm",
            q[q[:, 2] <= 0][0, :3],
            "first collisions",
            [(j, t[0, 0] if len(t := q[q[:, j] > 1e-5]) else None) for j in range(4, 12)],
            "max",
            np.nanmax(q, 0),
            flush=True,
        )
        np.savetxt(
            OUT / f"{side}-pull-{int(pin)}.csv",
            q,
            delimiter=",",
            header="deg,lift,arm,ratio,key_case,film_case,cell_case,pad_case,pad_key,pad_film,film_cell,key_cell",
        )


if __name__ == "__main__":
    for side in ["left", "right"]:
        test(side)
