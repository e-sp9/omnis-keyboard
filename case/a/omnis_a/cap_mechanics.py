"""How well a key stands while it is printed, and how it comes off its stand (N, mm).

The nozzle pushes at the height that is being printed. Three things may give way: a layer of the key
itself, the bed below it, and the ties. The key is taken as rigid, turning about an edge of its foot.
"""

from functools import cache

import numpy as np
import shapely as sh

from . import cap_stand as stand
from .keycaps import ROOF, WIDTH, require

# Assumed: lower end of the published tension across the layers (35 +- 3 MPa) of printed PLA. The
# lines of a tie run along its pull, which is at least as strong.
TENSION = 32.0
STIFFNESS = 2500.0  # MPa, assumed for printed PLA
MARGIN = 1.50  # by which the roof must outlast the high ties
LEAST = 6.0  # what the print has to stand at any height


def modulus(area):
    """Section moduli of an outline, for a push along y and along x."""
    out = []
    for turn in (0, 90):
        a = sh.affinity.rotate(area, turn, origin=(0, 0))
        x0, y0, x1, y1 = a.bounds
        rows = np.linspace(y0, y1, 121)
        middle = (rows[1:] + rows[:-1]) / 2
        width = np.array([a.intersection(sh.LineString([(x0 - 1, y), (x1 + 1, y)])).length for y in middle])
        d = rows[1] - rows[0]
        centre = (width * middle).sum() / width.sum()
        inertia = (width * ((middle - centre) ** 2 + d * d / 12)).sum() * d
        out.append(inertia / max(y1 - centre, centre - y0))
    return out


def body(name):
    """Section and moduli of the key in steps of four layers, and its separate pieces at every height."""
    key = stand.to_print(stand.shape(name), name)
    top = key.bounding_box()[5]
    rows = []
    for z in np.arange(stand.FIRST / 2, top - 0.3, 4 * stand.LAYER):
        area = max(sh.get_parts(stand.outline(key, z)), key=lambda p: p.area)
        rows.append((z, area.area, *modulus(area)))
        pieces = len(key.trim_by_plane((0, 0, -1), -(z + 0.02)).decompose())
        require(pieces == 1, name, "separate piece below", z, pieces)
    return top, np.array(rows)


def strength(name, ties):
    """Push that the weakest place stands, for every height of the print."""
    top, rows = body(name)
    base = max(sh.get_parts(stand.foot(name)), key=lambda p: p.area)
    foot = min(modulus(base))
    levels = stand.levels(name)
    pull = {row: TENSION * sum(v for k, v in ties.items() if k.startswith(row)) for row in levels}
    least = {}
    for h in np.arange(0.5, top, 0.25):
        below = rows[rows[:, 0] < h - 0.2]
        layer = TENSION * min((below[:, 2:].min(1) / (h - below[:, 0])).min() if len(below) else np.inf, np.inf)
        least[h] = {"layer": layer, "ties": np.inf}
        done = [(row, z) for row, z in levels.items() if h > z + stand.TIE[row][1]]
        if done:
            # All rows stretch with their height above the foot, until the first one breaks.
            stretch = min(pull[row] / z for row, z in done)
            least[h]["ties"] = stretch * sum(z * z for _, z in done) / h
    row, z = next(iter(levels.items()))
    before = z + stand.TIE[row][1]
    held = [v["ties"] for v in least.values() if np.isfinite(v["ties"])]
    pad = stand.pad(name)[0] | stand.foot(name)
    return {
        "height_mm": round(float(top), 2),
        "foot_mm2": round(base.area, 1),
        "smallest_section_mm2": round(float(rows[:, 1].min()), 1),
        "layer_N": round(float(min(v["layer"] for v in least.values())), 1),
        "printed_lowest_N": round(float(min(held)), 1),
        # Pull on the bed for a push of LEAST: the key alone up to the first ties, then key and pad.
        "bed_alone_MPa": round(float(LEAST * before / foot), 2),
        "bed_joined_MPa": round(float(LEAST * top / min(modulus(pad.convex_hull))), 3),
    }


def release(name, ties):
    """Pull at the edge of the pad that opens the two high ties while the stand turns about the row below."""
    _, low, high = (0, *stand.levels(name).values())[-3:]
    lever = stand.PAD[1]  # from the hem to the far edge of the pad
    force = TENSION * sum(v for k, v in ties.items() if k.startswith("high"))
    return round(force * (high - low) / lever, 1)


def roof(name, ties):
    """Bending of the roof beside a high tie, at the moment at which the tie breaks.

    The roof is taken as a cantilever from the side of the key, though it is held all around. The pull
    of the tie spreads over its own width and once its distance from the side. The thickness is the
    least of the key above the pocket.
    """
    key = stand.shape(name)
    z = stand.levels(name)["high"]
    pocket = stand.to_cap(stand.pocket(name, stand.sides(name), z), name).bounding_box()
    thick = np.inf
    for x in np.linspace(pocket[0], pocket[3], 25):
        for y in np.linspace(pocket[1], pocket[4], 25):
            top = key.ray_cast((x, y, 14), (x, y, ROOF - 1))
            low = key.ray_cast((x, y, ROOF - 1), (x, y, 14))
            if top and low:
                thick = min(thick, top[0].position[2] - low[0].position[2])
    arm = WIDTH[name] / 2 - stand.sides(name)
    high = [v for k, v in ties.items() if k.startswith("high")]
    width = stand.TIE["high"][0] + arm
    stress = TENSION * max(high) * arm / (width * thick**2 / 6)
    require(np.isfinite(thick) and TENSION / stress >= MARGIN, name, "roof", thick, stress)
    return {"thickness_mm": round(float(thick), 3), "stress_MPa": round(float(stress), 1), "margin": round(float(TENSION / stress), 2)}


def lever(name, force):
    """Bending of the pad behind the handle, with its two ribs, under the pull at its far edge."""
    solid = stand.stand(name)
    start = stand.rear(name) + stand.HANDLE[0] + stand.RIB
    end = stand.rear(name) + stand.PAD[1]
    worst = slope = sag = 0.0
    steps = np.linspace(end - 0.05, start + 0.05, 60)
    curve = []
    for y in steps:
        cut = solid.rotate((-90, 0, 0)).slice(-float(y))  # (x, z) at this y
        area = sh.union_all([sh.Polygon(p) for p in cut.to_polygons()])
        x0, z0, x1, z1 = area.bounds
        rows = np.linspace(z0, z1, 121)
        middle = (rows[1:] + rows[:-1]) / 2
        wide = np.array([area.intersection(sh.LineString([(x0 - 1, v), (x1 + 1, v)])).length for v in middle])
        d = rows[1] - rows[0]
        centre = (wide * middle).sum() / wide.sum()
        inertia = (wide * ((middle - centre) ** 2 + d * d / 12)).sum() * d
        moment = force * (end - y)
        worst = max(worst, moment * max(z1 - centre, centre - z0) / inertia)
        curve.append(moment / (STIFFNESS * inertia))
    for i in range(len(steps) - 1, -1, -1):  # from the handle outwards
        slope += curve[i] * (steps[0] - steps[1])
        sag += slope * (steps[0] - steps[1])
    return {"stress_MPa": round(float(worst), 1), "sag_mm": round(float(sag), 2)}


@cache
def evaluate(name, sections):
    ties = dict(sections)
    data = strength(name, ties)
    force = release(name, ties)
    data.update(printed_N=force, roof=roof(name, ties), pad=lever(name, force))
    require(data["layer_N"] >= LEAST and data["printed_lowest_N"] >= LEAST, name, data)
    require(data["smallest_section_mm2"] >= 4 and data["foot_mm2"] >= 15, name, data)
    require(force <= 10, name, "hard to remove", data)
    require(data["pad"]["stress_MPa"] <= TENSION and data["pad"]["sag_mm"] <= 1.0, name, "soft pad", data)
    return data
