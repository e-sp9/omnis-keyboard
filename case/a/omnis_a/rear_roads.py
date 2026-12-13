"""Inspect the edges of the actual perimeter and bridge roads in PCB coordinates."""

import numpy as np
from manifold3d import CrossSection, FillRule

from . import geom as g


def ink(lines, offset, window):
    from .toolpaths import _bead

    x0, y0, x1, y1 = window
    paths = []
    for a, b, w, kind in lines:
        if "support" in kind.lower():
            continue
        if (
            min(a[0], b[0]) > x1 + w
            or max(a[0], b[0]) < x0 - w
            or min(a[1], b[1]) > y1 + w
            or max(a[1], b[1]) < y0 - w
        ):
            continue
        paths.extend(_bead(a - offset, b - offset, w))
    return CrossSection(paths, FillRule.Positive)


def limits(layers, rect):
    occupied = [
        (z, (layer ^ rect).bounds()) for z, layer in layers.items() if not (layer ^ rect).is_empty()
    ]
    if not occupied:
        raise ValueError("背面の測定位置に造形線がありません")
    return occupied


def require(test, what):
    if not test:
        raise ValueError("背面の造形線 " + what)


def slider(lines, step):
    from .toolpaths import _walls

    # Printed upside down. The printed Y axis points into the keyboard.
    layers = {z: ink(paths, np.zeros(2), (-5, -3, 5, 5)) for z, paths in lines.items() if z <= 5 and paths}
    gaps, first, walls = [], [], []
    for sign in (-1, 1):
        arm = limits(layers, g.rect(sign * 1.25, 3.1, 2.5, 1.5))
        require(len(arm) >= 6, "フォークの欠落")
        for z, box in arm:
            (first if z == step else gaps).append((box[0] if sign > 0 else -box[2]) - 0.75)
            walls.append(_walls(lines[z], (0, 3.1), (sign * 2.6, 3.1)))
    thumb = limits(layers, g.rect(0, -1.53, 1.6, 0.04))
    # Maximum X extent of the printed thumb inside the 1 mm throat.
    tongue = limits(layers, g.rect(0, -1.1, 4, 1))
    apron = limits(layers, g.rect(3, 0.4, 0.5, 2))
    require(len(first) == 2 and min(first) >= 0.15, "フォーク初層の逃げ")
    require(min(gaps) >= 0.10 and max(gaps) <= 0.13, f"フォーク {min(gaps):.3f}〜{max(gaps):.3f}")
    require(min(walls) >= 2, "フォークの外周不足")
    face = limits(layers, g.rect(0, -1.1, 2.1, 2.2))
    return {
        "ramp": [(round(6.85 - z + step, 4), round(-box[1], 4)) for z, box in face],
        "fork_first_mm": min(first),
        "fork_min_mm": min(gaps),
        "fork_max_mm": max(gaps),
        "fork_perimeters": min(walls),
        "thumb_left": max(-box[0] for _, box in tongue),
        "thumb_right": max(box[2] for _, box in tongue),
        "thumb_bottom": 6.85 - max(z for z, _ in thumb),
        "thumb_top": 6.85 - min(z for z, _ in thumb) + step,
        "skirt_bottom": 6.85 - max(z for z, _ in apron),
        "skirt_front": -min(box[1] for _, box in apron),
        "switch_body_mm": 1.3 - max(box[3] for _, box in apron),
    }


def bezel(lines, name, p):
    x, y, z = p.rear_origin
    if name == "rear_fit_test":
        x, y, z = 0, 0, 6.16
    elif name == "right_foot":
        x = -x
    layers = {
        round(height - z, 3): ink(roads, np.array([x, y]), (x - 17, y - 7, x + 19, y + 2.5))
        for height, roads in lines.items()
        if -0.5 < height - z < 7.5
    }
    # Detect rounding differences between the printed seat and its 0.20 mm
    # pins, even when the CAD datum is between layers.
    heights = []
    for u, v in p.rear_locators:
        widths = [(k, (layer ^ g.rect(u, v, 4, 4)).area()) for k, layer in layers.items()]
        seat = max(k for k, area in widths if area > 12)
        pin = max(k for k, area in widths if 1.6 < area < 2.3)
        require(abs(pin - seat - 0.2) < 0.001, "位置決めピンの高さ")
        heights.append(seat)
    require(abs(heights[0] - heights[1]) < 0.001, "基板座面の段差")
    seat = heights[0]

    def edges(u, w):
        throat = limits(layers, g.rect(u, 1.52, w, 0.08))
        bottom = max(k for k, _ in throat if k < 3)
        top = min(k for k, _ in throat if k > 3.8) - p.layer
        require(not any(bottom < k < top for k, _ in throat), "開口を横切る造形線")
        return bottom, top

    floor, roof = edges(0, 5.4)
    # Check the entire straight wall and the two thinner returns behind
    # the silver ribs. Count only wall roads, never the gap infill.
    counts, widths = [], []
    # Require continuous coverage of both outer skins over the full width.
    # Allow 0.01 mm for G-code coordinate rounding on each edge.
    sill = g.rect(0, 0.81, 9.6, 0.40) + g.rect(0, 1.39, 9.6, 0.40)
    returns = g.rect(-6.4, 1.36, 3, 0.08) + g.rect(6.4, 1.36, 3, 0.08)
    for k, layer in layers.items():
        if -0.3 < k < 5.3:
            require((returns - layer).area() < 1e-5, f"リブ裏の壁が欠損 Z={k}")
        if not -0.3 < k < 1.3:
            continue
        require((sill - layer).area() < 1e-5, f"USB 下壁が欠損 Z={k}")
        roads = [
            (a, b, w) for a, b, w, kind in lines[round(k + z, 3)]
            if "wall" in kind.lower() and min(a[1], b[1]) <= y + 1.6 and max(a[1], b[1]) >= y + 0.6
        ]
        for u in x + np.linspace(-4.8, 4.8, 49):
            crossed = [
                w for a, b, w in roads
                if min(a[0], b[0]) <= u < max(a[0], b[0])
                and 0.6 <= a[1] - y + (b[1] - a[1]) * (u - a[0]) / (b[0] - a[0]) <= 1.6
            ]
            counts.append(len(crossed))
            widths.append(sum(crossed))
    require(len(counts) == 8 * 49 and min(counts) >= 2 and min(widths) >= 0.8, "USB 下壁の外周不足")
    require(
        min(seat + 1.61 - floor, roof - seat - 4.87) >= 0.32,
        f"USB 上下 {roof - seat - 4.87:.3f} / {seat + 1.61 - floor:.3f}",
    )
    slit = limits(layers, g.rect(p.switch_x, 1.52, 3.9, 0.08))
    low = max(k for k, _ in slit if k < 4.2)
    high = min(k for k, _ in slit if k >= 4.2) - p.layer
    # Keep each layer separate so the fillet below the thumb cannot
    # shorten the measured stroke. The sloping roof is checked separately.
    stops = []
    for k, layer in layers.items():
        if low < k <= high:
            left = layer ^ g.rect(p.switch_x - 1.5, 1.1, 3, 1)
            right = layer ^ g.rect(p.switch_x + 1.5, 1.1, 3, 1)
            require(not left.is_empty() and not right.is_empty(), "スリット端の欠損")
            stops.append((k, round(p.switch_x - left.bounds()[2], 4),
                          round(right.bounds()[0] - p.switch_x, 4)))
    rail = limits(layers, g.rect(13, 0, 6, 0.1))
    passage = min(k for k, _ in rail if k > 1) - p.layer - pin - p.pcb_t
    require(passage >= 0.15, f"ピン上の通過余裕 {passage:.3f}")
    guide = limits(
        {k: v for k, v in layers.items() if 2.3 < k < 6.4}, g.rect(p.switch_x + 3.1, 0.75, 0.8, 2)
    )
    # For every roof layer take the innermost road across the full swept
    # width. Compare its bottom to the highest overlapping thumb layer.
    roof_lines = limits({k: v for k, v in layers.items() if 5.24 < k < 6.5}, g.rect(p.switch_x, 1, 4, 2))
    return {
        "ramp": [(round(k - p.layer, 4), round(box[1], 4)) for k, box in roof_lines],
        "sill_walls": min(counts),
        "sill_width_mm": min(widths),
        "passage_mm": passage,
        "pin_height_mm": pin - seat,
        "seat_offset_mm": seat,
        "usb_upper_mm": roof - seat - 4.87,
        "usb_lower_mm": seat + 1.61 - floor,
        "slit_floor": low,
        "slit_roof": high,
        "stops": stops,
        "guide_floor": max(k for k, _ in rail),
        "guide_back": min(box[1] for _, box in guide),
    }


def inspect(lines, name, p):
    if name == "rear_switch_slider":
        result = slider(lines, p.layer)
    elif name in ("left_foot", "right_foot", "rear_fit_test"):
        result = bezel(lines, name, p)
    else:
        return {}
    return {key: value if key in ("ramp", "stops") else round(float(value), 4) for key, value in result.items()}


def guide(name, host, moving):
    gaps = {
        "chamfer": min(
            base - top for base, inner in host["ramp"] for top, outer in moving["ramp"] if outer > inner
        ),
        "upper": host["slit_roof"] - moving["thumb_top"],
        "lower": moving["thumb_bottom"] - host["slit_floor"],
        "rail": moving["skirt_bottom"] - host["guide_floor"],
        "front": host["guide_back"] - moving["skirt_front"],
        "back": moving["switch_body_mm"],
    }
    require(
        min(gaps.values()) >= 0.12 and gaps["upper"] >= 0.30 and gaps["chamfer"] > 0.15,
        f"{name} ガイド {gaps}",
    )
    from .rear_checks import effective_stem_push, stroke_ok, tolerance_margin

    # Bound both directions using the narrowest throat and widest thumb.
    # Use both extrema of the measured play to check under- and over-travel.
    occupied = [(left, right) for k, left, right in host["stops"] if k > moving["thumb_bottom"]]
    require(bool(occupied), "スリット端の造形線")
    for i, side in enumerate(("left", "right")):
        travel = min(row[i] for row in occupied) - moving["thumb_" + side]
        low = effective_stem_push(travel, moving["fork_max_mm"])
        high = effective_stem_push(travel, moving["fork_min_mm"])
        margin = tolerance_margin(travel)
        require(stroke_ok(low) and stroke_ok(high) and margin > 0, f"{name} 有効押し込み {low:.4f}〜{high:.4f}")
        gaps[side + "_travel"] = travel
        gaps[side + "_push"] = low
        gaps[side + "_margin"] = margin
    return {k: round(v, 4) for k, v in gaps.items()}


def audit(results):
    moving = results["rear_switch_slider.stl"]
    for name in ("left_foot.stl", "right_foot.stl", "rear_fit_test.stl"):
        host = results[name]
        gaps = host["guide_mm"] = guide(name, host, moving)
        print(
            f"{name} 有効押し込み {gaps['left_push']:.4f}/{gaps['right_push']:.4f} mm、"
            f"公差込み余裕 {gaps['left_margin']:.4f}/{gaps['right_margin']:.4f} mm"
        )
        print(
            f"{name} 下壁 {host['sill_walls']:.0f}本 {host['sill_width_mm']:.3f} mm、"
            f"ピン通過 {host['passage_mm']:.3f} mm、USB 上下 {host['usb_upper_mm']:.3f}/{host['usb_lower_mm']:.3f} mm、"
            f"つまみ上下 {gaps['upper']:.3f}/{gaps['lower']:.3f} mm、"
            f"ガイド下・前・後 {gaps['rail']:.3f}/{gaps['front']:.3f}/{gaps['back']:.3f} mm、"
            f"面取り {gaps['chamfer']:.3f} mm、フォーク片側 {moving['fork_min_mm']:.3f}〜{moving['fork_max_mm']:.3f} mm"
        )


def boundaries(p, coupon, slider_lines, moving):
    """Perturb individual deposited roads, leaving the source archives intact."""

    def rejects(label, expected, action):
        try:
            action()
        except ValueError as error:
            if expected not in str(error):
                raise
            print(f"{label}  検出")
        else:
            raise ValueError(f"境界試験で見逃し {label}")

    # The coupon has the same layer phase as the full feet. Add a spurious
    # road a layer below each roof, or one layer above the lower guide.
    for label, z, u, v, message in (
        ("USB-C天井の垂れ", 11.4, 0, 1.52, "USB"),
        ("スリット天井の垂れ", 10.4, p.switch_x, 1.52, "ガイド"),
        ("ピン上の段差", 8.2, p.switch_x, 0, "ピン上"),
        ("ガイドの盛り上がり", 8.6, p.switch_x, 0, "ガイド"),
    ):
        road = (np.array([u - 1, v]), np.array([u + 1, v]), 0.42, "Bridge")
        changed = coupon | {z: [*coupon[z], road]}
        rejects(
            label, message, lambda lines=changed: guide("試験片", bezel(lines, "rear_fit_test", p), moving)
        )

    edge = p.switch_x + 2.36
    wall = (np.array([edge, 0.8]), np.array([edge, 1.4]), 0.42, "Outer wall")
    changed = coupon | {10.0: [*coupon[10.0], wall]}
    rejects("スリット端の押出線を内側へ", "有効押し込み",
            lambda: guide("試験片", bezel(changed, "rear_fit_test", p), moving))

    for u, v, message in [(0, 0.81, "USB 下壁"), (5.8, 1.36, "リブ裏")]:
        height = 6.8 if not u else 9.8
        paths = [
            (a, b, w, kind) for a, b, w, kind in coupon[height]
            if min(a[0], b[0]) > u or max(a[0], b[0]) < u or abs(a[1] - v) > 0.25
        ]
        changed = coupon | {height: paths}
        rejects(message + "の欠損", message, lambda lines=changed: bezel(lines, "rear_fit_test", p))

    # Translate the right fork wall on just one layer, both in and out.
    for delta in (-0.06, 0.08):
        paths = []
        for a, b, w, kind in slider_lines[0.8]:
            if 0.9 < min(a[0], b[0]) and max(a[0], b[0]) < 1.2 and max(a[1], b[1]) > 3.8:
                a, b = a + [delta, 0], b + [delta, 0]
            paths.append((a, b, w, kind))
        changed = slider_lines | {0.8: paths}
        rejects(
            f"フォーク内壁を{delta:+.2f} mm移動", "フォーク", lambda lines=changed: slider(lines, p.layer)
        )


def archives(folder, p):
    """Replay the four coupled road checks from saved BambuStudio archives."""
    import zipfile

    from .toolpaths import _segments

    results = {}
    for name in ("left_foot", "right_foot", "rear_fit_test", "rear_switch_slider"):
        with zipfile.ZipFile(folder / (name + ".3mf")) as archive:
            layers, _ = _segments(archive, {round(i * p.layer, 3) for i in range(1, 85)})
        results[name + ".stl"] = inspect(layers, name, p)
        if name == "rear_fit_test":
            coupon = layers
        elif name == "rear_switch_slider":
            slider_lines = layers
    audit(results)
    boundaries(p, coupon, slider_lines, results["rear_switch_slider.stl"])
    return results


if __name__ == "__main__":
    import argparse
    from pathlib import Path

    from .params import DEFAULT

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    archives(parser.parse_args().folder, DEFAULT)
