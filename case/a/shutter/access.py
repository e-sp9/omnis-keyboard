"""Independent checks for direct access to a lead and oblique reading of the two recesses."""

import numpy as np

import foundation as b
import grip
import leads
import strap
from iris import a, pose, vol
from make import OUT
from mount import fixed
from play import move
from scan import d_shape, terms, up


def negative(side, length):
    path = leads.tails(side)[1].copy()
    path[:, 1] -= (length - 57) / 2
    return up(b.fixtures.cable_tube(path, 1.70), 0.6)


def rod(start, end):
    return b.M.batch_hull([b.M.sphere(0.5, 64).translate(pt) for pt in (start, end)])


def witness(side):
    st, fr, tr, cap, p = fixed(side)
    open_door = pose(cap, a)
    start = np.array([31.971, -22.611, -2])
    end = np.array([31.971, -31.391, 9.706])
    tool = rod(start, end)
    case = st + fr + tr + open_door
    params = np.loadtxt(OUT / (side + "-contact.csv"), delimiter=",")[:, 1:13]
    print(
        "fixed case rod overlap",
        side,
        [vol(tool, q) for q in (fr, st, tr, open_door, p, grip.key())],
        flush=True,
    )
    for w, l, h in [(17, 57, 14), (16.5, 56, 13.5), (17, 56, 13.5), (16.8, 56.8, 14)]:
        holder = up(d_shape(w, l, h), 0.60)
        lead = negative(side, l)
        lug = up(terms(l), 0.60)
        full = up(b.cell(), 0.6).translate((0, (l - 57) / 2, 0))
        # Remove only the closed clamp pads and restore them at the 2.05 mm open position.
        jaws = up(b.opened(w, 2.05, l, h), 0.60)
        relieved = holder ^ jaws
        small = up(b.cell(13.7, 49.5), 0.6).translate((0, (l - 57) / 2, 0))
        print("jaws open vs AA max/min", w, l, vol(relieved, full), vol(relieved, small), flush=True)
        # Same 57 mm nominal retainer. Separately test empty fit, cell fit and the same probe.
        print(
            side,
            "static",
            w,
            l,
            h,
            "body vs case,retainer,terminal,lead vs case",
            vol(holder, case),
            vol(holder, p),
            vol(lug, case + p),
            vol(lead, case + p),
            "max cell vs empty holder",
            vol(full, holder),
            "rod vs holder,lead",
            vol(tool, holder),
            vol(tool, lead),
            flush=True,
        )
        rows = []
        for j, q in enumerate(np.vstack((np.zeros(12), params))):

            def shift(m, delta):
                return up(move(up(m, -0.6), delta), 0.6)

            obj = shift(holder, q)
            frame = shift(p, q[6:])
            wire = shift(lead, q)
            terminal = shift(lug, q)
            rows.append(
                [
                    j,
                    vol(obj, case),
                    vol(obj, frame),
                    vol(frame, case),
                    vol(wire, case + frame),
                    vol(terminal, case + frame),
                    vol(tool, obj),
                    vol(tool, frame),
                    vol(tool, wire),
                ]
            )
        data = np.asarray(rows)
        ok = data[np.max(data[:, 1:6], 1) < 1e-5]
        access = (
            ok[(np.max(ok[:, 6:8], 1) < 1e-7) & (ok[:, -1] > 1e-6)] if vol(tool, case) < 1e-7 else []
        )
        print(
            "assembled",
            len(ok),
            "reaches",
            len(access),
            "example",
            access[0] if len(access) else None,
            flush=True,
        )
        np.savetxt(
            OUT / f"{side}-rod-{w}-{l}.csv",
            data,
            delimiter=",",
            header="id,case,retainer,frame,lead,terminal,rod_holder,rod_frame,rod_wire",
        )


def sight(side):
    st, fr, tr, c, p = fixed(side)
    # Looking at the pocket floor just inside the recess. Include lips and cover at full open.
    obj = st + fr + tr + pose(c, a) + grip.key() + strap.legs((0, 0, 0), 0) + up(b.cell(), 0.60)
    rows = []
    for sign in [-1, 1]:
        pts = np.mgrid[-1.38:1.40:0.04, -1.38:1.40:0.04].reshape(2, -1).T
        pts = pts[(np.abs(pts[:, 1]) < 0.459) | ((sign > 0) & (np.abs(pts[:, 0]) < 0.459))]
        xyz = np.c_[pts + [14.25, b.AY + sign * 21.35], np.full(len(pts), 2.799)]
        for theta in [0, 10, 20, 30, 40, 50, 60]:
            for phi in range(0, 360, 30 if theta else 360):
                dx, dy = (
                    4
                    * np.tan(np.deg2rad(theta))
                    * np.array([np.cos(np.deg2rad(phi)), np.sin(np.deg2rad(phi))])
                )
                step = np.array([dx if side == "left" else -dx, dy, -4])
                pct = 100 * sum(not obj.ray_cast(pt, pt + step) for pt in xyz) / len(xyz)
                rows.append([sign, theta, phi, pct])
            group = [r for r in rows if r[:2] == [sign, theta]]
            print(
                "sight",
                side,
                sign,
                theta,
                "min",
                min(group, key=lambda r: r[-1]),
                "max",
                max(r[-1] for r in group),
                flush=True,
            )
    np.savetxt(
        OUT / (side + "-sight.csv"), rows, delimiter=",", header="sign,tilt,azimuth,visible_percent"
    )


def focused(side):
    start = np.array([31.9055, -23.3918, -2.0])
    end = np.array([31.9009, -31.7391, 9.1092])
    st, fr, tr, c, frame = fixed(side)
    shield = st + fr + tr + pose(c, a) + grip.key()
    params = np.loadtxt(OUT / (side + "-contact.csv"), delimiter=",")[:, 1:13]
    holder = up(d_shape(), 0.6)
    wire = negative(side, 57)
    terminal = up(terms(), 0.6)
    rows = []
    for j in [22, *[k for k in range(len(params)) if k != 22]]:
        q = params[j]

        def shift(o, vec):
            return up(move(up(o, -0.6), vec), 0.6)

        obj = shift(holder, q)
        retainer = shift(frame, q[6:])
        lead = shift(wire, q)
        lug = shift(terminal, q)
        for dx in (0, 0.02, -0.02, 0.05, -0.05) if j == 22 else (0,):
            for dy in (0, 0.02, -0.02, 0.05, -0.05) if j == 22 else (0,):
                tool = rod(start, end + [dx, dy, 0])
                rows.append(
                    [
                        j,
                        dx,
                        dy,
                        vol(tool, shield),
                        vol(tool, obj),
                        vol(tool, retainer),
                        vol(tool, lead),
                        vol(tool, lug),
                        tool.min_gap(shield, 2),
                        tool.min_gap(obj, 2),
                    ]
                )
                if j == 22 and dx == dy == 0:
                    print("directed", side, q, rows[-1], flush=True)
    arr = np.array(rows)
    reach = arr[(arr[:, 3:6].max(1) < 1.0e-7) & (arr[:, 6] > 1.0e-6)]
    print(
        "focused",
        side,
        "pose 22 hits",
        len(reach[reach[:, 0] == 22]),
        "exact vector poses",
        reach[(reach[:, 1] == 0) & (reach[:, 2] == 0), 0],
        "lug max",
        arr[:, 7].max(),
        flush=True,
    )
    np.savetxt(
        OUT / (side + "-focused.csv"),
        arr,
        delimiter=",",
        header="id,dx,dy,shield,holder,retainer,wire,lug,shieldGap,boxGap",
    )


# Nearby directions found by maximizing the smaller clearance to the end wall
# and the stator while retaining contact with the lead. Re-test the whole
# segment against the exported assembly at three different tessellations.
examples = [
    (22, [31.49278727, -23.19246514, -2.0], [32.33729992, -31.86100353, 9.35975674]),
    (22, [31.36469865, -23.534391, -2.0], [32.45769305, -32.05832332, 9.79732516]),
    (23, [31.57247159, -23.382688, -2.0], [32.19927843, -31.51999158, 9.05695676]),
]


def counter(side):
    from wire import pair_at

    st, fr, tr, c, frame = fixed(side)
    wall = st + fr + tr + pose(c, a) + grip.key()
    params = np.loadtxt(OUT / (side + "-contact.csv"), delimiter=",")[:, 1:13]
    for j, low, high in examples:
        q = params[j].copy()
        q[[2, 8]] += 0.6
        obj = move(d_shape(), q)
        retainer = move(up(frame, -0.6), q[6:])
        terminal = move(terms(), q)
        wire = pair_at(side, q, 0)[0][1]
        for n in [32, 64, 128]:
            tool = b.M.batch_hull([b.M.sphere(0.5, n).translate(pt) for pt in (low, high)])
            gaps = [tool.min_gap(t, 2.0) for t in (wall, obj, retainer)]
            overlaps = [vol(tool, t) for t in (wall, obj, retainer, wire, terminal)]
            print(
                "witness", side, j, low, n, "gaps", np.round(gaps, 7), "overlaps", overlaps, flush=True
            )
            if n == 128:
                assert min(gaps) > 0 and overlaps[3] > 0 and overlaps[4] == 0


if __name__ == "__main__":
    for side in ("left", "right"):
        counter(side)
        focused(side)
        witness(side)
        sight(side)
