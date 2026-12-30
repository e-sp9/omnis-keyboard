"""Pair deposited layers of the key, plate and shell in their assembled frames."""

import numpy as np
from manifold3d import CrossSection, FillRule

from . import geom as g, shell
from .toolpaths import _bead, _free_radius


# Diametral closure after deposition, additional to the measured toolpath.
SOCKET_SHRINK = .15


def edge(lines, v, sign):
    """Outer edge of each connected bead run across a narrow transverse section."""
    cover = [
        poly
        for a, b, width, _ in lines
        if min(a[1], b[1]) - 1 < v < max(a[1], b[1]) + 1 and max(sign * a[0], sign * b[0]) > 49
        for poly in _bead(a, b, width, 32)
    ]
    if not cover:
        return []
    strip = CrossSection(cover, FillRule.Positive) ^ g.rect(sign * 68, v, 38, 0.04)
    runs = []
    for span in strip.decompose():
        x, _, y, _ = span.bounds()
        runs.append(sorted((sign * x, sign * y)))
    merged = []
    for start, end in sorted(runs):
        if merged and start < merged[-1] + 0.05:
            merged[-1] = max(merged[-1], end)
        else:
            merged.append(end)
    return merged


def check_key(diameters):
    """Check every deposited layer, including both lead-ins and the entire shank."""
    target = [2.327] + [2.471] * 5 + [1.590] * 6 + [1.411, 1.210]
    if len(diameters) != len(target) or not np.allclose(diameters, target, rtol=0, atol=.005):
        raise ValueError(f"段付きキーの層ごとの外径が規格外: {diameters}")


def profile(layers, name, p, lay):
    sign = 1 if lay.side == "left" else -1

    # Include one layer of the stem and of the stop beyond the mating surfaces.
    def levels(depth):
        for n in range(1, round(depth / p.layer) + 2):
            level = round(n * p.layer, 3)
            if not layers.get(level):
                raise ValueError(f"{name} の高さ {level} mm に造形線がない")
            yield layers[level]

    if name == "plate_key":
        outer = [
            float(max(max(np.linalg.norm(a), np.linalg.norm(b)) + w / 2 for a, b, w, _ in lines))
            for lines in levels((len(layers) - 1) * p.layer)
        ]
        diameters = [2 * r for r in outer]
        check_key(diameters)
        return {"key_outer_radii_mm": outer[:round(p.key_head_h / p.layer) + 1],
                "key_diameters_mm": diameters}

    probes = [v + delta for v in p.tongues for delta in (-2.5, 0, 2.5)]
    if name.endswith("_plate"):
        bores = [
            [_free_radius(lines, [np.array([sign * u, v])]) for lines in levels(p.key_depth)]
            for u, v in p.plate_locators
        ]
        tips = []
        for v in probes:
            # Last layer that projects past the inner face of the lip.
            tips.append(
                max(
                    (
                        [z - p.seat_t, max(runs)]
                        for z, lines in layers.items()
                        if 1.2 <= z <= 2.2 and (runs := edge(lines, v, sign)) and max(runs) > 78
                    ),
                    default=None,
                )
            )
        return {"key_inner_radii_mm": bores, "tongue_tips_wu_mm": tips}

    rot, origin = shell.frame(p, lay)
    sections = []
    for v in probes:
        corners = []
        previous = 0
        for z, lines in sorted(layers.items()):
            bottom, previous = previous, z
            if not 72 < z < 77:
                continue
            # The last run is the outer wall. Transform the bottom of each
            # inward shelf bead to the plate frame, including the layer stair.
            for x in edge(lines, v, sign)[:-1]:
                u, _, w = rot.T @ (np.array([x, v, bottom + p.foot_h]) - origin)
                if 77 < u < 80 and -0.7 < w < 0.7:
                    corners.append([float(u), float(w)])
        sections.append(corners)
    return {"lip_corners_uw_mm": sections}


def fit(inner, outer, layer, shrink=SOCKET_SHRINK):
    """The leading discs go through every preceding bore layer during insertion."""
    # The first shoulder layer must stop the flat end, not the shank.
    if (
        not np.isfinite([*inner, *outer, shrink]).all()
        or not 0.45 < inner[-1] < 1.1
        or not 0.6 < outer[-1] < 1.0
        or min(outer[:-1]) < 1.1
        or max(inner[:-1]) >= 1.6
    ):
        raise ValueError("段付きキーの頭、軸または座面の造形線を確認できない")
    recess = (len(inner) - len(outer)) * layer
    clearance = [r - shrink / 2 - max(outer[: len(inner) - 1 - i]) for i, r in enumerate(inner[:-1])]
    if recess < 0.15 or min(clearance) < 0.015:
        raise ValueError(f"片側すき間 {min(clearance):.5f} mm、引っ込み {recess:.3f} mm")
    # The entrance bevel and the flat end do not locate the straight bearing land.
    play = max(inner[1:-1]) - shrink / 2 - min(outer[1:-1]) + .841 - outer[-1]
    if outer[-1] >= .841 or play > .1000001:
        raise ValueError(f"段付きキーの片側の遊び {play:.5f} mm")
    return clearance, recess


def audit(results, files, layer):
    outer = results[files["plate_key"]]["key_outer_radii_mm"]
    for side in ("left", "right"):
        plate = results[files[side + "_plate"]]
        bores = plate["key_inner_radii_mm"]
        if len(bores) != 2:
            raise ValueError("プレート裏のくぼみの数が合わない")
        plate["key_fits"] = []
        for n, inner in enumerate(bores, 1):
            clear, recess = fit(inner, outer, layer)
            plate["key_fits"].append({"clearance_mm": clear, "recess_mm": recess})
            print(
                f"{side} 段付きキー {n} の片側すき間は最小 {min(clear):.5f} mm、引っ込みは {recess:.3f} mm。"
            )
        roof = results[files[side + "_base"]]["lip_corners_uw_mm"]
        samples = []
        for tip, corners in zip(plate["tongue_tips_wu_mm"], roof, strict=True):
            if not tip or not corners or min(x for x, _ in corners) >= tip[1]:
                raise ValueError(f"{side} の舌片と天井に掛かりがない")
            depth = tip[1] - min(x for x, _ in corners)
            lift = min(w for x, w in corners if x <= tip[1]) - tip[0]
            if depth < 1.0 or not 0.12 <= lift <= 0.20:
                raise ValueError(f"{side} の舌片の掛かり {depth:.3f} mm、浮き {lift:.3f} mm")
            samples.append([depth, lift])
        plate["tongue_depth_lift_mm"] = samples
        print(
            f"{side} 舌片の掛かりは最小 {min(d for d, _ in samples):.3f} mm、"
            f"浮きは {min(z for _, z in samples):.4f}〜{max(z for _, z in samples):.4f} mm。"
        )


def roofs(layers, name, p):
    """Measure deposited coverage inside every pad, from the bed through two skins."""
    import shapely as sh
    from . import plate, roof_audit

    count = round((p.seat_t - p.clip_t) / p.layer)
    levels = [round(i * p.layer, 3) for i in range(1, count + 3)]
    if sorted(layers)[:len(levels)] != levels:
        raise ValueError("Missing pocket layer")
    sign = -1 if name.startswith("right") else 1
    pads = [sh.box(sign * u - w/2, v - d/2, sign * u + w/2, v + d/2) for u, v, w, d in plate.PADS]
    for i, z in enumerate(levels):
        roads = layers[z]
        lines, radii = roof_audit.geometry(roads)
        tree = sh.STRtree(lines)
        for pad in pads:
            candidates = tree.query(pad, predicate="dwithin", distance=radii.max())
            ink = sh.union_all(sh.buffer(lines[candidates], radii[candidates], quad_segs=6))
            fraction = (pad & ink).area / pad.area
            if (i < count and fraction > 0) or (i >= count and fraction < .99):
                raise ValueError(f"{name} pocket {pad.bounds} Z={z}: coverage {fraction:.5f}")
    return len(pads)
