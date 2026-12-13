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
    gaps, walls = [], []
    for sign in (-1, 1):
        arm = limits(layers, g.rect(sign * 1.25, 3.1, 2.5, 1.5))
        require(len(arm) >= 6, "フォークの欠落")
        for z, box in arm:
            gaps.append((box[0] if sign > 0 else -box[2]) - 0.75)
            walls.append(_walls(lines[z], (0, 3.1), (sign * 2.6, 3.1)))
    thumb = limits(layers, g.rect(0, -1.53, 1.6, 0.04))
    apron = limits(layers, g.rect(3, 0.4, 0.5, 2))
    require(min(gaps) >= 0.03 and max(gaps) <= 0.12, f"フォーク {min(gaps):.3f}〜{max(gaps):.3f}")
    require(min(walls) >= 2, "フォークの外周不足")
    face = limits(layers, g.rect(0, -1.1, 2.1, 2.2))
    return {
        "ramp": [(round(6.85 - z + step, 4), round(-box[1], 4)) for z, box in face],
        "fork_min_mm": min(gaps),
        "fork_max_mm": max(gaps),
        "fork_perimeters": min(walls),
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
    # The lower lip is just one variable-width extrusion across the tab.
    for k, layer in layers.items():
        if 0 < k < 1.3:
            require((g.rect(0, 1.505, 9, 0.02) - layer).area() < 0.001, "タブの前壁が途切れています")
    require(
        min(seat + 1.61 - floor, roof - seat - 4.87) >= 0.32,
        f"USB 上下 {roof - seat - 4.87:.3f} / {seat + 1.61 - floor:.3f}",
    )
    slit = limits(layers, g.rect(p.switch_x, 1.52, 3.9, 0.08))
    low = max(k for k, _ in slit if k < 4.2)
    high = min(k for k, _ in slit if k >= 4.2) - p.layer
    rail = limits(layers, g.rect(13, 0, 6, 0.1))
    guide = limits(
        {k: v for k, v in layers.items() if 2.3 < k < 6.4}, g.rect(p.switch_x + 3.1, 0.75, 0.8, 2)
    )
    # For every roof layer take the innermost road across the full swept
    # width. Compare its bottom to the highest overlapping thumb layer.
    roof_lines = limits({k: v for k, v in layers.items() if 5.24 < k < 6.5}, g.rect(p.switch_x, 1, 4, 2))
    return {
        "ramp": [(round(k - p.layer, 4), round(box[1], 4)) for k, box in roof_lines],
        "pin_height_mm": pin - seat,
        "seat_offset_mm": seat,
        "usb_upper_mm": roof - seat - 4.87,
        "usb_lower_mm": seat + 1.61 - floor,
        "slit_floor": low,
        "slit_roof": high,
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
    return {key: value if key == "ramp" else round(float(value), 4) for key, value in result.items()}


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
    return {k: round(v, 4) for k, v in gaps.items()}


def audit(results):
    moving = results["rear_switch_slider.stl"]
    for name in ("left_foot.stl", "right_foot.stl", "rear_fit_test.stl"):
        host = results[name]
        gaps = host["guide_mm"] = guide(name, host, moving)
        print(
            f"{name} USB 上下 {host['usb_upper_mm']:.3f}/{host['usb_lower_mm']:.3f} mm、"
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
        ("ガイドの盛り上がり", 8.4, p.switch_x, 0, "ガイド"),
    ):
        road = (np.array([u - 1, v]), np.array([u + 1, v]), 0.42, "Bridge")
        changed = coupon | {z: [*coupon[z], road]}
        rejects(
            label, message, lambda lines=changed: guide("試験片", bezel(lines, "rear_fit_test", p), moving)
        )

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
