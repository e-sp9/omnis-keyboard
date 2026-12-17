"""Thickness controls, angular release interval and inaccessible metal."""

import json
from unittest.mock import patch

import numpy as np

from build import write_stl

from . import model as m
from .audit import pose, rigid, volume
from .model import ADD, AX, AY, BACK, B, M, P, X, Y, assembly, box, drum, g, place
from .produce import OUT, stamp
from .spring import DELTA, XC, flex


def thickness(side):
    results = {}
    parts = rigid(side)
    _, _, _, _, _fixed, cap = parts
    full = place(cap, side, 0, 1)
    bays = m.shell.weight_bays(P, assembly.layout(P, side))
    for increase in [5.0, 5.6, 6.0, 6.2, 6.4]:
        with patch.object(m, "ADD", increase):
            carrier = m.tray(side)
            shell = m.ring(side)
            if increase in [5.0, 6.0]:
                for shape, tag in [(carrier.translate((0, 0, -m.PLANE)), "seat"), (shell, "rim")]:
                    write_stl(
                        m.mirror(shape, side), OUT / "thin" / (side + str(increase) + tag + ".stl")
                    )
            aa = m.cell()
            strap = m.sling()
            pocket = place(m.cutout() + m.flexure(True), side)
            floors = [
                volume(pocket, B(x1, x2, y1, y2, increase, increase + 1.4)) for x1, x2, y1, y2 in bays
            ]
            results[increase] = {
                "floor_hits": floors,
                "joint": volume(carrier, shell),
                "strap": volume(full, strap),
                "aa": volume(full, aa),
                "gap": full.min_gap(aa + strap, 6),
                "roof_above_leaf": increase + P.foot_h - 10.8,
            }
    return results


def terminal(side):
    _tr, fr, _plate, _slot, rigid_part, cap = rigid(side)
    cropped = rigid_part ^ B(0, 69, -36, 34, 3.3, 10)
    endpoints = []
    for t in [9.95, 9.99, 10, 10.01, 10.5, 11.2]:
        endpoints.append(
            [t, max(volume(place(cap, side, t, d), cropped) for d in np.linspace(0.6, -9, 49))]
        )
    # Min overlap on each side of the degree where the last gate stops touching.
    # For two radii the threshold delta is arcsin(delta / radius). Add the
    # hard-stop error separately; it can independently shorten or lengthen travel.
    errors = []
    for change in [0, 0.15, 0.3, 0.35]:
        err = np.degrees(np.arcsin(change / 25.02))
        stop = np.degrees(np.arcsin(change / 23.5))
        errors.append([change, 10 - err, 10 + err, 11.2 - stop, 11.2 + stop, 1.2 - stop - err])
    # At -1.0 and 11.2 degrees the moving arch reaches either end wall.
    # At ±120 and ±240 the stationary runners do not enter the slotted track.
    entry = [
        [t, volume(cropped, place(cap, side, t, 1))]
        for t in [0, 9.5, 10, 10.5, 11.2, 11.5, 12, 131.2, 251.2]
    ]
    # Check lift starts with the load at the rear pair of strips and an
    # opposite point on the face. Reconstruct the deformed leaf in each pose.
    progress = []
    for a in np.linspace(0, 4.77, 15):
        z = (
            DELTA
            + 1
            + (XC - 32.7) * np.sin(np.deg2rad(a))
            + (m.PLANE + DELTA - 2.4) * (np.cos(np.deg2rad(a)) - 1)
        )
        disk = place(pose(cap, 11.2, 1, a), side)
        leaf = place(flex(z, max(0, 1.4 - 15.7 * np.sin(np.deg2rad(a)))), side)
        progress.append(
            [float(a), float(z), volume(disk, leaf), volume(leaf, fr), volume(leaf, rigid_part)]
        )
    return {"exit_peak": endpoints, "angular": errors, "entry": entry, "lift": progress}


def rods(s, rig):
    tray, frame, _keeper, _spring, _fixed, cap = rig
    # Conservative candidate search over terminal discs including their circumference.
    rays = {}
    for label, sgn, radius, offset in [("minus", -1, 7.25, 26), ("plus", 1, 2.75, 24.5)]:
        dest = []
        for r in np.linspace(0, radius, 7):
            for theta in np.deg2rad(np.arange(0, 360, 10)):
                dest.append(
                    [AX + r * np.cos(theta), AY + sgn * offset, ADD + BACK - 8.71 + r * np.sin(theta)]
                )
        dest = np.array(dest)
        a = np.deg2rad(np.arange(90, 180.01, 0.25))
        v = np.stack([np.cos(a), sgn * np.sin(a)], axis=1)
        origin = np.array([X, Y])
        valid = []
        for rho in [32.25, 32.40, 32.55, 32.7, 32.79]:
            base = origin + rho * v[:, None, :]
            slope = (dest[None, :, :2] - base) / dest[None, :, 2:]
            q = base + 2.2 * slope
            ok = np.linalg.norm(q - origin, axis=2) >= 32.25
            for z in [3.9, 6.8]:
                x, y = np.moveaxis(abs(base + z * slope - [AX, AY]), 2, 0)
                ok &= ((x < 7.65) & (y < 27.15)) | ((sgn < 0) & (x < 5.65) & (y < 28.9))
            valid.extend((rho, i, j) for i, j in zip(*np.where(ok)))
        # Intersect finite cylinders extending from outside the case. Remove lid for the
        # frame-only control. The loose check expands the aperture and shrinks the disk.
        expanded = frame - drum(X, Y, 33.3, -1, 4)
        small = cap ^ drum(0, 0, 32.5, -1, 10)
        free = [0, 0, 0]
        body = expanded + tray + box()
        for rho, i, j in valid:
            p = np.r_[origin + rho * v[i], 0.0]
            q = dest[j]
            u = q - p
            u = u / np.linalg.norm(u)
            z = np.array([0.0, 0.0, 1.0])
            b = np.cross(z, u)
            b = b / np.linalg.norm(b)
            rod = g.move(
                M.cylinder(np.linalg.norm(p - q) + 2.5, 0.5, 0.5, 32),
                np.c_[b, np.cross(u, b), u],
                p - 2 * u,
            )
            free[0] += 1
            if volume(rod, body) < 1e-7:
                free[1] += 1
                if volume(rod, place(small, s).translate((*(-0.75 * v[i]), 0))) < 1e-7:
                    free[2] += 1
        rays[label] = {
            "count": 5 * len(dest) * len(a),
            "candidates": len(valid),
            "tested_frame_clear_lid_clear": free,
        }
    return rays


if __name__ == "__main__":
    report = {"fingerprint": stamp()}
    for side in assembly.SIDES:
        report[side] = {
            "height": thickness(side),
            "latch": terminal(side),
            "rods": rods(side, rigid(side)),
        }
        print(side, report[side], flush=True)
        (OUT / "bounds.json").write_text(json.dumps(report, indent=2))
