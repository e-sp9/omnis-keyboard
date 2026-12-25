"""Mechanical snapshot of the fitted B.Cu components. All dimensions in mm.

Run python -m omnis_case.pcb path/to/kicad on the archived production tree to
verify the original snapshot before applying the mechanical layout. J1 has bare pads, TP are flush, and SK sockets
are tested separately using their actual Rev C shapes.
"""
import argparse
import hashlib
import json
import math
import re
from functools import lru_cache
from pathlib import Path

from . import fixtures, geom, shell

FILE = Path(__file__).with_name("pcb_production.json")
# Conservative package heights for the collision gauges. Courtyard rather
# than pad pitch sets XY. JST uses the housing outline and full mating height.
HEIGHT = {
    "JST_SH_BM": 4.25, "DDC0005A": 1.10, "R_0603": .75,
    "NINA-B306": 2.5, "JST_SH": 2.95, "SWPA3015S": 1.6, "CL21": 1.55,
    "GCJ21": 1.45, "CL31": 1.8, "CL05": .55, "MLCC_0402": .65, "R_0402": .50,
    "RT0402": .40, "MCS0402": .40, "AC1206": .75, "SC59": 1.30, "SOT23": 1.55,
    "SOT563": .60, "DBV000": 1.55, "DCK0005A": 1.10, "DRV0006A": .80,
    "DBZ0003A": 1.12, "DCU0008A": .90, "SOT-583": .60, "PowerDI-5": 1.10,
    "TS-1187A": 1.60, "SOD323": 1.30,
}


def footprints(text):
    """Read top-level footprints only, including quoted and escaped strings."""
    stack = []
    for match in re.finditer(r'"(?:\\.|[^"\\])*"|[()]|[^\s()]+', text):
        token = match[0]
        if token == "(":
            stack.append([])
        elif token == ")":
            node = stack.pop()
            if len(stack) == 1 and node[0] == "footprint":
                yield node
            elif len(stack) > 1:
                stack[-1].append(node)
        elif stack:
            stack[-1].append(token.strip('"'))


def fields(node, *types):
    return [x for x in node if isinstance(x, list) and x[0] in types]


def extract(folder, side):
    name = side + "_main"
    source = (folder / name / (name + ".kicad_pcb")).read_bytes()
    rows = {}
    pads = []
    antenna_origin = None
    front = {}
    mirror = 1 if side == "left" else -1
    for fp in footprints(source.decode()):
        ref = next(v[2] for v in fields(fp, "property") if v[1] == "Reference")
        if ref.startswith(("TP", "SK")):
            continue
        x, y, *angle = map(float, fields(fp, "at")[0][1:])
        deg = angle[0] if angle else 0.
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))

        def centre(u, v):
            return [round(mirror*(x + c*u + s*v - 140), 3), round(100 - y + s*u - c*v, 3)]

        if fields(fp, "layer")[0][1] != "B.Cu":
            # Check the 0603 LED body on F.Fab before adding the gauge allowance.
            outline = {(float(q[1]), float(q[2])) for poly in fields(fp, "fp_poly")
                       if fields(poly, "layer")[0][1] == "F.Fab"
                       for pts in fields(poly, "pts") for q in fields(pts, "xy")}
            if ref != "D23" or outline != {(u, v) for u in (-.8, .8) for v in (-.4, .4)}:
                raise ValueError((ref, outline))
            front[ref] = [round((x-140)*mirror, 4), round(100-y, 4), 1.85, 1.05, .60, (deg*mirror) % 360]
            continue
        if ref == "U5":
            antenna_origin = centre(0, 0)
        if ref == "J1":
            for pad in sorted(fields(fp, "pad"), key=lambda f: f[1]):
                pads.append(centre(*map(float, fields(pad, "at")[0][1:3])))
            continue
        height = next((h for typ, h in HEIGHT.items() if typ in fp[1]), None)
        layer = "B.Fab" if "JST_SH" in fp[1] else "B.CrtYd"
        points = []
        for edge in fields(fp, "fp_line", "fp_rect", "fp_poly"):
            if fields(edge, "layer")[0][1] == layer:
                points.extend(fields(edge, "start", "end"))
                for pts in fields(edge, "pts"):
                    points.extend(fields(pts, "xy"))
        if not points or not height or ref in rows:
            raise ValueError((ref, fp[1], layer))
        a, b = zip(*[(float(q[1]), float(q[2])) for q in points])
        uv = centre((max(a)+min(a))/2, (max(b)+min(b))/2)
        rows[ref] = [*uv, round(max(a)-min(a), 4), round(max(b)-min(b), 4), height, (deg*mirror) % 360]
    return {"sha256": hashlib.sha256(source).hexdigest(), "pads": pads,
            "antenna_origin": antenna_origin, "front": front, "bodies": dict(sorted(rows.items()))}


# Candidate component centres for the staggered plates, in the same (u, v)
# coordinates as the archived board. Package sizes and rotations are unchanged.
# These placements are for fit checks only, pending the routed main boards.
FIT_CENTRES = {
    "left": {
        "C11": (4.3, -3.9),
        "C6": (53.8, 34.7),
        "D10": (7.975, 22.8),
        "D12": (46.6, 17.275),
        "D13": (72.5, 13.1),
        "D16": (28.8, 36.7),
        "D7": (56.5, -5.5),
        "J4": (55.7, -13.45),
        "L1": (5.0, 20.5),
        "R42": (-4.1, 22.4),
        "U4": (15.4, -12.8),
    },
    "right": {
        "C11": (-7.8, 15.5),
        "C12": (-8.1, 19.7),
        "C13": (12.1, 17.6),
        "C24": (59.7, -3.0),
        "C27": (62.1, -7.3),
        "C7": (57.4, 36.3),
        "D12": (55.4, 17.375),
        "D13": (72.9, 27.55),
        "D15": (10.5, 20.6),
        "D18": (73.9, 37.6),
        "D8": (72.45, 5.0),
        "D9": (11.875, 4.95),
        "J2": (61.2, 29.025),
        "J5": (61.163, 9.505),
        "R12": (40.0, 17.2),
        "R36": (54.8, 6.7),
        "R39": (49.4, 10.4),
        "SW2": (6.7, -10.7),
        "U14": (56.1, 3.7),
        "U15": (63.5, -9.8),
        "U9": (-4.9, 19.2),
    },
}


@lru_cache
def snapshot(side):
    data = json.loads(FILE.read_text())[side]
    data["source_sha256"] = data.pop("sha256")
    for ref, centre in FIT_CENTRES[side].items():
        data["bodies"][ref][:2] = centre
    return data


def components(p, lay):
    datum = fixtures.main_datum(p) - p.pcb_t
    return shell.to_world(p, lay, geom.union_all(
        geom.prism(geom.rect(u, v, w, d, angle), datum - h, datum)
        for u, v, w, d, h, angle in snapshot(lay.side)["bodies"].values()
    ))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kicad", type=Path)
    args = parser.parse_args()
    for side in ("left", "right"):
        data = extract(args.kicad, side)
        if data != json.loads(FILE.read_text())[side]:
            raise SystemExit(f"{side} の実基板が検査用データと一致しません")
        print(side, len(data["bodies"]), data["sha256"])
