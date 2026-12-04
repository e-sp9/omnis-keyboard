"""Inspect deposited lines in BambuStudio's exported 3MF, in STL coordinates."""

from collections import defaultdict
import math
import re
from xml.etree import ElementTree as ET

import numpy as np

from . import assembly, fixtures, parts, shell


def _segments(archive, wanted):
    root = ET.fromstring(archive.read("3D/3dmodel.model"))
    item = root.find(".//{*}build/{*}item")
    transform = np.fromstring(item.attrib["transform"], sep=" ")
    rotation = transform[:9].reshape(3, 3).T
    if not np.allclose(rotation[2], [0, 0, 1]):
        raise ValueError("Slicer changed the build face")
    offset = transform[9:11]
    layers = defaultdict(list)
    supported = 0
    feature = ""
    z = None
    pos = np.zeros(2)
    width = 0.42
    relative = True
    epos = 0.0
    for line in archive.read("Metadata/plate_1.gcode").decode().splitlines():
        if line.startswith("; Z_HEIGHT:"):
            z = round(float(line.split(":")[1]), 3)
        elif line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
        elif line.startswith("; LINE_WIDTH:"):
            width = float(line.split(":")[1])
        elif line.startswith("M83"):
            relative = True
        elif line.startswith("M82"):
            relative = False
        elif line.startswith("G92 E"):
            epos = float(line[5:].split()[0])
        elif line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
            args = {
                s[0]: float(s[1:])
                for s in line.split(";")[0].split()[1:]
                if re.fullmatch(r"[XYEIJ][-+.\d]+", s)
            }
            end = np.array([args.get("X", pos[0]), args.get("Y", pos[1])])
            delta = args.get("E", 0.0) if relative else args.get("E", epos) - epos
            if "E" in args:
                epos = epos + delta
            if z is not None and delta > 0 and np.any(pos != end):
                if "support" in feature.lower():
                    supported += 1
                if z in wanted and feature not in ("Custom", "Skirt", "Brim"):
                    points = [pos, end]
                    if line.startswith(("G2 ", "G3 ")) and "I" in args and "J" in args:
                        centre = pos + np.array([args["I"], args["J"]])
                        a, b = np.arctan2(*(pos - centre)[::-1]), np.arctan2(*(end - centre)[::-1])
                        sweep = (
                            (b - a) % (2 * math.pi)
                            if line.startswith("G3 ")
                            else -((a - b) % (2 * math.pi))
                        )
                        n = max(1, math.ceil(abs(sweep) / 0.075))
                        theta = a + np.linspace(0, sweep, n + 1)
                        points = centre + np.linalg.norm(pos - centre) * np.column_stack(
                            (np.cos(theta), np.sin(theta))
                        )
                        points[-1] = end
                    for a, b in zip(points, points[1:]):
                        layers[z].append(
                            (
                                (a - offset) @ rotation[:2, :2],
                                (b - offset) @ rotation[:2, :2],
                                width,
                                feature,
                            )
                        )
            pos = end
    return layers, supported


def _clear(lines, probes):
    a, b, w = [np.array([line[i] for line in lines]) for i in range(3)]
    ab = b - a
    norm = np.maximum(np.sum(ab * ab, axis=1), 1e-12)
    free = []
    for q in probes:
        t = np.clip(np.sum((q - a) * ab, axis=1) / norm, 0, 1)
        free.append(float(np.min(np.linalg.norm(a + t[:, None] * ab - q, axis=1) - w / 2)))
    return round(min(free), 3)


def _walls(lines, a, b):
    """Count distinct perimeter centres crossing the specified finite section."""
    a, b = np.array(a), np.array(b)
    ray = b - a
    hits = []
    cross = lambda u, v: u[0] * v[1] - u[1] * v[0]
    for start, end, _, kind in lines:
        if "wall" not in kind.lower():
            continue
        seg = end - start
        den = cross(ray, seg)
        if abs(den) < 1e-10:
            continue
        t, u = cross(start - a, seg) / den, cross(start - a, ray) / den
        if 0 <= t <= 1 and 0 <= u <= 1:
            hits.append(round(t, 4))
    return len(set(hits))


def inspect(archive, name, p):
    lay = assembly.layout(p, "right")
    r, o = shell.ball_cup_frame(p, lay)
    where = o + r @ np.array([p.ball_win_hw + 0.22, -7.4, 1.4])
    base_z = round(round((where[2] - p.foot_h) / p.layer) * p.layer, 3)
    pin_z = round(p.foot_h + 3.0, 1)
    card_z = round(p.ball_z - 3.5, 1)
    layers, support = _segments(archive, {0.2, 0.6, 1.0, 2.0, 3.0, 20.0, base_z, pin_z, card_z})
    out = {"support_lines": support}
    first = layers[0.2]
    if name == "right_main_pcb_mock":
        probes = []
        for k in lay.keys:
            ca, sa = math.cos(math.radians(k.rot)), math.sin(math.radians(k.rot))
            for x, y in [(0, 0), *parts.TERMINALS, parts.LEG]:
                probes.append(np.array([k.u - x * ca - y * sa, k.v - x * sa + y * ca]))
        out["first_layer_free_radius_mm"] = _clear(first, probes)
    if name in ("right_ball_pcb_mock", "right_sensor_mock"):
        out["first_layer_free_radius_mm"] = _clear(first, [np.zeros(2)])
    if name == "right_ball_cup":
        w = p.ball_win_hw - p.ball_cup_gap
        probes = [np.array([s * (w - parts.FLEX_BEAM - parts.FLEX_SLOT / 2), -11]) for s in (-1, 1)]
        out["slot_first_layer_free_radius_mm"] = _clear(first, probes)
        out["beam_perimeters"] = min(
            _walls(layers[1.0], (s * (w - 0.94), -12.1), (s * (w + 0.05), -12.1)) for s in (-1, 1)
        )
    if name == "right_foot":
        rot, orig = fixtures.optical_frame(p)
        world = lambda x, y: ((orig + rot @ np.array([x, y, 20])) * [-1, 1, 1])[:2]
        y = fixtures.board_plane(p) + 0.6
        w = p.sensor_wh[0] / 2 + p.card_gap + 2.4
        out["stand_perimeters"] = min(
            _walls(layers[20.0], world(s * (w - 1.15), y), world(s * (w + 0.04), y)) for s in (-1, 1)
        )
        probes = [
            np.array([-x, y - 7 * math.cos(math.radians(a))]) for x, y, a in fixtures.pin_sites(p, lay)
        ]
        out["case_pin_free_radius_mm"] = _clear(layers[pin_z], probes)
        counts = []
        # For each upper cup support, cross its longest outer edge at midspan,
        # from outside the contour to the inside of the second perimeter.
        towers = fixtures.cup_towers(p, lay).mirror((1, 0, 0))
        for poly in towers.slice(20.0 - p.layer / 2).to_polygons():
            edges = np.roll(poly, -1, axis=0) - poly
            i = np.argmax(np.linalg.norm(edges, axis=1))
            dx, dy = edges[i]
            inward = np.array([-dy, dx]) / np.linalg.norm(edges[i])
            mid = poly[i] + edges[i] / 2
            counts.append(_walls(layers[20.0], mid - .1*inward, mid + 1.05*inward))
        out["cup_tower_perimeters"] = min(counts)
        probes = [
            world(p.sensor_wh[0] / 2 - 1.3, y)
            for y in (fixtures.board_plane(p) - 1, fixtures.board_plane(p) + p.pcb_t + 1)
        ]
        out["card_pin_free_radius_mm"] = _clear(layers[card_z], probes)
    if name == "right_lock_pin":
        out["pin_perimeters"] = _walls(first, (2.55, -4), (1.35, -4))
    if name == "right_base":
        # Horizontal traverse at fixed G-code layer, through the material behind the groove.
        tests = []
        for s in (-1, 1):
            x = s * (p.ball_win_hw + 0.22)
            q = []
            for depth in (1.01, 1.82):
                y = (base_z + p.foot_h - 0.1 - o[2] - r[2, 0] * x - r[2, 2] * depth) / r[2, 1]
                pos = o + r @ np.array([x, y, depth])
                q.append(pos[:2] * [-1, 1])
            tests.append(_walls(layers[base_z], *q))
        out["groove_perimeters"] = min(tests)
    return out
