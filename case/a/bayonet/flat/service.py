"""Assembled holder, draw/replace and handling controls. Dimensions of the holder are assumptions."""

import json
from itertools import product

import numpy as np

from .audit import pose, rigid, volume
from .model import (
    ADD,
    AX,
    AY,
    BACK,
    STOP,
    B,
    M,
    P,
    assembly,
    box,
    cell,
    lugs,
    place,
    sling,
    tray,
    zone,
)
from .produce import OUT, stamp


def opened(w=17, gap=2.05):
    clip = box(w=w)
    z = ADD + BACK
    for side in [-1, 1]:
        top = clip ^ B(*sorted([AX, AX + 12 * side]), AY - 9, AY + 9, z - 14, z - 8.1)
        clip = clip - top + top.translate((side * gap, 0, 0))
    return clip


def fits(side):
    carrier, frame, plate, _, _, cap = rigid(side)
    fixed = carrier + frame
    z = ADD + BACK
    s = sling()
    hardware = {}
    for name, o in assembly.half(P, side, knurl=False).items():
        if name in ("battery", "foot"):
            continue
        hardware[name] = volume((carrier + plate + box() + lugs() + s), o.translate((0, 0, ADD)))
    result = {
        "hardware": hardware,
        "storage": [volume(s, o) for o in [fixed, plate, box(), cell(), place(cap, side, 0, 1)]],
        "short_seat": [],
        "bores": [],
    }
    # A rigid T head should stop at the slot. The film may fold or tear.
    result["anchor_gap"] = [s.min_gap(carrier, 5), s.min_gap(plate, 5)]
    result["heads"] = []
    for y in (AY - 16, AY + 16):
        head = s ^ B(29.5, 31.7, y - 4, y + 4, z, z + 0.12)
        result["heads"].append(
            [[d, volume(head.translate((0, 0, d)), plate)] for d in (0, 0.2, 0.3, 0.4, 0.6, 1.0)]
        )
    for l, h in product([56, 58], [13.5, 14.5]):
        holder = box(17.5, l, h) + lugs(l)
        custom = tray(side, length=l, height=h)
        result["short_seat"].append(
            [
                l,
                h,
                volume(fixed, holder),
                volume(custom, holder),
                max(volume(custom, holder.translate(d)) for d in product([-0.5, 0.5], repeat=3)),
            ]
        )
    for l in [56, 57, 58]:
        column = B(AX - 7.75, AX + 7.75, AY - l / 2 + 1.3, AY + l / 2 - 1.3, -9, ADD + 1.5)
        result["bores"].append([l, volume(fixed, column), volume(frame + tray(side, length=l), column)])
    result["lug"] = [
        [d, fixed.min_gap(lugs(58, d), 5), volume(lugs(58, d + 0.5), fixed)] for d in [2.0, 2.5, 2.8, 3]
    ]
    result["spread"] = [[g, volume(fixed, opened(17, g))] for g in [0, 0.75, 1, 1.25, 1.5, 2.05, 2.35]]
    # Probe where the free edge rests, and how far it must be raised before two pads clear.
    sheet = 41.8
    pad = M.sphere(6, 64)
    result["under_lip"] = volume(pad.translate((sheet, AY, 4.1 + 6)), fixed + box() + cell() + plate)
    result["pinch"] = []
    center = np.array([AX - 7.28, AY, 4.09])
    for a in [0, 10, 20, 30, 45, 60, 75, 90]:
        fingers = pad.translate((39, AY, 4.015 - 6)) + pad.translate((39, AY, 4.12 + 6))
        f = fingers.translate(-center).rotate((0, a, 0)).translate(center)
        result["pinch"].append([a, volume(f, fixed + opened() + cell() + plate), volume(f, sling(0, a))])
    # The two anchored runs stay fixed. The lower fold and handle rise twice as fast as the cell.
    bearing = fixed + plate
    positions = [(0, a) for a in range(0, 91, 5)] + [(float(d), 90) for d in np.arange(0.25, 7.26, 0.25)]
    variants = [opened(17, 2.05), opened(16.5, 2.35)]
    rows = []
    for d, a in positions:
        band = sling(d, a)
        power = cell().translate((0, 0, -d))
        assembly0 = power + band
        rows.append(
            [
                a,
                d,
                volume(assembly0, bearing),
                volume(band, power),
                *[volume(assembly0, c) for c in variants],
            ]
        )
    result["draw"] = {
        "count": len(rows),
        "peak": [max(rows, key=lambda q: q[k]) for k in range(2, 6)],
        "last": rows[-1],
    }
    # Negative-end first. The moving envelope includes the wrap and both runs.
    q = cell() + (sling(0, 90) ^ B(AX - 7.4, AX + 7.4, AY - 20, AY + 20, 4.12, z - 1.4))
    pivot = np.array([AX, AY - 26, z - 8.71])
    target = fixed ^ B(8, 40, -37, 35, 0, ADD + 16)
    result["insert"] = []
    for slope in [0, 0.1]:
        trial = []
        for a in np.linspace(0, 16.2, 82):
            part = q.translate(-pivot).rotate((-a, 0, 0)).translate(pivot + [0, slope * a, 0])
            trial.append([a, volume(part, target), volume(part, variants[0])])
        result["insert"].append([slope, *[max(trial, key=lambda row: row[j]) for j in [1, 2]]])
    forbidden = zone(side)
    distances = []
    for tilt in [0, 1, 1.5, 2, 3]:
        r = np.radians(tilt)
        blocks = [B(-9.45, 9.45, -29.7, 29.7, -14.5, 0), B(-3.7, 3.7, -32.2, 32.2, -11.5, -1.9)]
        q = [p.rotate((-tilt, 0, 0)).translate((AX, AY, z + 0.65)) for p in blocks]
        bound = B(
            AX - 9.45,
            AX + 9.45,
            AY - 29.7 - 14.5 * np.sin(r),
            AY + 29.7 + 14.5 * np.sin(r),
            z - 15.15 - 29.7 * np.sin(r),
            z + 0.65 + 29.7 * np.sin(r),
        )
        distances.append([tilt, *[forbidden.min_gap(p, 30) for p in q + [bound]]])
    result["U5"] = distances
    return result


def pinch(angle, r=6):
    # Spherical pad touches the outer corner, leaving its lowest point 0.05 above
    # the surrounding frame. Minimum friction for opposing in-plane forces.
    best = None
    for p in np.arange(20, 91, 0.25):
        a = np.deg2rad(angle)
        v = np.deg2rad(p)
        x, y = -32.7 * np.cos(v), 32.7 * np.sin(v)
        height = (32.7 - x) * np.sin(a) + 1.8 * np.cos(a) - 3.4
        slope = (r + 0.05 - height) / r
        if not 0 < slope < 1:
            continue
        A = np.cos(a)
        B0 = np.sin(a) * np.cos(v)
        if slope > np.hypot(A, B0):
            continue
        beta = np.arcsin(slope / np.hypot(A, B0)) - np.arctan2(B0, A)
        if beta < 0:
            continue
        rad = np.cos(beta)
        cy = rad * np.sin(v)
        mu = np.sqrt(1 - cy**2) / cy
        if best is None or mu < best[0]:
            best = [
                mu,
                p,
                height,
                32.7
                + (x - 32.7) * np.cos(a)
                + 1.8 * np.sin(a)
                + r * (np.sin(beta) * np.sin(a) - rad * np.cos(v) * np.cos(a)),
                y + r * cy,
            ]
    return best


def touch(side):
    carrier, frame, _, _, _, cap = rigid(side)
    output = []
    for a in [3, 4, 4.90, 5]:
        u, p, h, x, y = pinch(a)
        fingers = M.sphere(6, 64).translate((x, y, -6.05)) + M.sphere(6, 64).translate((x, -y, -6.05))
        fingers = place(fingers, side)
        output.append(
            [
                a,
                u,
                p,
                h,
                2 * y,
                volume(fingers, frame + carrier),
                volume(fingers, place(pose(cap, STOP, 1, a), side)),
                fingers.min_gap(place(pose(cap, STOP, 1, a), side), 2),
            ]
        )
    return output


if __name__ == "__main__":
    data = {"fingerprint": stamp()}
    for side in assembly.SIDES:
        r = fits(side)
        r["grip"] = touch(side)
        data[side] = r
        print(side, r, flush=True)
        (OUT / "service.json").write_text(json.dumps(data, indent=2))
