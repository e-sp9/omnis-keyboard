"""Failure screens. Endpoints sampled, so a zero count is not a certificate."""

import json
from math import radians

import numpy as np

from .audit import (
    ADD,
    AX,
    AY,
    BACK,
    OUT,
    PLANE,
    B,
    M,
    X,
    Y,
    assembly,
    box,
    cell,
    place,
    product,
    rigid,
    sling,
    volume,
    zone,
)
from .loads import stiffness
from .model import drum, g


def rods(s, rig):
    tray, frame, keeper, spring, fixed, cap = rig
    # Conservative candidate search over terminal discs including their circumference.
    rays = {}
    for label, sgn, radius, offset in [("minus", -1, 7.25, 26), ("plus", 1, 2.75, 24.5)]:
        dest = []
        for r in np.linspace(0, radius, 7):
            for theta in np.deg2rad(np.arange(0, 360, 10)):
                dest.append(
                    [AX + r * np.cos(theta), AY + sgn * offset, ADD + BACK - 8.7 + r * np.sin(theta)]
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
        rays[label] = dict(
            count=5 * len(dest) * len(a), candidates=len(valid), tested_frame_clear_lid_clear=free
        )
    return rays


def samples(s):
    rig = rigid(s)
    tray, frame, keeper, spring, fixed, cap = rig
    p = zone(s)
    result = dict(rods=rods(s, rig))
    rotations = {}
    for angle in [0, 1, 1.5, 2, 3]:
        q = (
            B(-9.25, 9.25, -29.5, 29.5, -14.5, 0)
            .rotate((-angle, 0, 0))
            .translate((AX, AY - 0.2, ADD + BACK + 0.65))
        )
        rotations[angle] = p.min_gap(q, 30)
    result["rotated_box"] = rotations
    # Reassembly with long end already in the opposite guide, then slide 2.6.
    result["keeper_lift_at_2_6"] = volume(tray, keeper.translate((0, 2.6, 0.5)))
    reaches = []
    for t, d in [(0, 0), (6, 0.6), (12, 0.6), (15, 0.6), (20, 0), (40, -3)]:
        obj = place(cap, s, t, d)
        reaches.append([t, d, volume(obj, fixed), volume(obj.translate((0, 0, -0.1)), fixed)])
    result["stages"] = reaches
    origin = np.array([AX, AY - 26.0, ADD + BACK - 8.7])
    pack = cell() + sling()
    tilted = pack.translate(-origin).rotate((-16.2, 0, 0)).translate(origin)
    block = (tray + frame) ^ B(8, 40, -37, 35, 0, ADD + 16)
    result["insert_vertical"] = {
        offset: max(volume(block, tilted.translate((0, offset, -z))) for z in np.arange(0, 23.01, 0.25))
        for offset in [-0.5, 0, 0.5]
    }
    # One representative 12 mm fingertip on each side of the horizontal diameter.
    fingers = M.sphere(6, 64).translate((X + 38.7, Y, -1.5)) + M.sphere(6, 64).translate(
        (X - 38.7, Y, -1.5)
    )
    result["pinch"] = volume(fingers, frame + tray)
    result["wrong_index_press"] = [
        volume(place(cap, s, t, 1.2), fixed + cell() + box()) for t in (0, 120, 240)
    ]
    result["open_pull_15"] = max(
        volume(place(cap, s, 15, d), fixed) for d in np.arange(0.6, -8.0, -0.2)
    )
    result["index"] = [volume(place(cap, s, t, 0), fixed + cell() + box()) for t in [0, 120, 240]]
    # A lid pushed until it hits the carrier can load the entire contact patch.
    pad = cap.slice(2.399)
    if s == "right":
        pad = pad.mirror((0, 1))
    lower = fixed.slice(PLANE + 0.001) ^ pad.translate((X, Y))
    result["flat_area"] = lower.area()
    hardware = B(AX - 7.75, AX + 7.75, AY - 27.2, AY + 27.2, -10, 10)
    result["nominal_k1"] = volume(tray + frame, hardware)
    result["boss_clearance"] = min(
        volume(frame, place(cap, s, 40, -3).translate((dx, 0, 0))) for dx in [-0.3, 0.3]
    )
    return result


def torque():
    slope = 0.19 / radians(1) / 24.4
    results = []
    for n, dist, skin, poly in product(
        [2, 5, 10], [36, 48, 52], [0.2, 0.45, 0.7, 1.0], [0.1, 0.2, 0.35]
    ):
        fs = stiffness() * 1.6
        start = poly * (8 * min(fs, n) + 26 * max(0, n - fs))
        rise = n * 24.4 * (slope + poly) / (1 - slope * poly)
        results.append([n, dist, skin, poly, n * dist * skin / 2, start, rise])
    return results


if __name__ == "__main__":
    result = {s: samples(s) for s in assembly.SIDES}
    print(result, flush=True)
    result["torque"] = torque()
    (OUT / "limits.json").write_text(json.dumps(result, indent=2))
