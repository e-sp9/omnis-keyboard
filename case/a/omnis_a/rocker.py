"""#46. Local coordinates on either foot, +Z into the keyboard.

The production set stays intact. The alternate set contains only replacement
parts and a section for checking the axle and positive stop.
"""

import hashlib
import itertools
import json

import numpy as np

from . import assembly, fasteners, manifest, shell
from . import geom as g
from .params import DEFAULT, ROCKER

X, Y, TOP = ROCKER.holder
AX, AZ = ROCKER.pivot
FRONT, BACK = ROCKER.ends


def spin(shape, angle):
    return shape.translate((-AX, 0, -AZ)).rotate((0, angle, 0)).translate((AX, 0, AZ))


D = ROCKER.lift
UP = (0, 0, D)
P, Q = ROCKER.shoe
KEY = ROCKER.pad_travel


def profile():
    a, b = ROCKER.edges
    return g.section(
        [
            (a, -22.85),
            (a + 1.5, -24.60),
            (14.2, -24.60),
            (19.35, FRONT),
            (b - 1.5, FRONT),
            (b, FRONT + 1.5),
            (b, BACK - 1.5),
            (b - 1.5, BACK),
            (18.2, BACK),
            (14.20, 21.30),
            (a + 1.5, 21.30),
            (a, 19.80),
        ]
    )


def rail(section, lo, hi):
    return g.prism(section, -hi, -lo).rotate((90, 0, 0))


def bore():
    # Roof facets close at one layer per side, ream the bearing after printing.
    r = ROCKER.bore / 2
    circle = g.CrossSection.circle(r, 64)
    top = g.section([(-0.8 * r, 0.64 * r), (0.8 * r, 0.64 * r), (0, 1.44 * r)])
    return rail((circle + top).translate((AX, AZ)), -50, 50)


def pin():
    return rail(g.CrossSection.circle(ROCKER.pin / 2, 64).translate((AX, AZ)), -28.45, 34.55)


def pin_seal():
    outline = shell.foot_outline(DEFAULT, assembly.layout(DEFAULT, "left"))
    return bore() ^ g.prism(outline, 0, 6) ^ g.box(10, 15, 34.55, 50, 0, 6)


def door():
    panel = g.prism(profile(), 0, ROCKER.skin)
    for sign, corner, start, slope in ((1, 2.84, 14.2, 1.30), (-1, 10.40, 14.20, 1.0)):
        n = np.array([-slope, sign, slope])
        wedge = g.box(start, 22, -32, 30, 0, 2.01)
        panel -= wedge.trim_by_plane(n, (corner - 0.08) / np.linalg.norm(n))
    barrel = g.CrossSection.circle(2.44, 80).translate((AX, AZ)) + g.rect(AX, 1.3, 4.88, 2.6)
    key = g.box(10.0, 11.85, -23.70, -18.6, 2.0, 6.20)
    stop = g.box(7.4, AX, 14.0, 18.6, 1.5, 4.65)
    return g.weld((panel + rail(barrel, -23.80, 20.9) + key + stop) - bore())


def lock(travel=0):
    # The spring pushes the cross head against a shoulder. The blade travels
    # parallel to Z. Its flat face carries opening load across the guide.
    head = fasteners.shaft(8.02, 0.60, 7.1, (P, Q))
    bridge = g.box(2.98, 12.02, -37.6, -28.62, 6.85, 8.85)
    arm = g.box(11.56, 14.15, -32, -18.30, 6.85, 8.85) + g.box(9.3, 13.5, -32, -26.2, 6.85, 8.85)
    tooth = g.box(12.12, 14.15, -24.45, -18.30, 5.26, 7.1)
    spring = fasteners.shaft(5.50, 2.9, 10, (P, Q))
    return g.weld((head + bridge + arm + tooth) - spring).translate((0, 0, travel))


def liner():
    # Folded wear shoe, fitted after measuring the two flanks.
    return (
        g.box(11.87, 14.43, -24.69, -24.45, 5.26, 6.79)
        + g.box(11.87, 12.12, -24.45, -18.30, 5.26, 6.79)
        + g.box(14.15, 14.43, -24.45, -18.30, 5.26, 6.79)
    )


def lock_print(obj):
    return obj.rotate((180, 0, 0)).translate((0, 0, 8.85))


def spring(travel=0):
    return fasteners.shaft(5.00, 2.9 + travel, 11.2, (P, Q))


def spring_plate():
    return g.box(3.05, 11.98, -37.54, -28.74, 11.20, 11.6)


def frame(p, side):
    lay = assembly.layout(p, side)
    body = assembly.foot_world(p, side)
    body -= g.box(14.25, 34.1, -31, 30.45, 5.6, 7.3)
    body -= g.box(12, 21, 28, 36.1, 5.6, 14.1)
    body -= g.box(27, 38, -39, -30, 5.6, 14.1)
    body += g.box(13, 33.4, -32.9, 35.1, 0.01, 5.6)
    body += shell.pad_pockets(p, lay) ^ g.box(0, 110, -55, 50, 0, 1)
    body -= fasteners.bottom_holes(p)
    layer = g.prism(shell.foot_outline(p, lay), 0, D)
    layer -= shell.pad_pockets(p, lay)
    for xy in p.base_screws:
        layer -= fasteners.shaft(p.m2_head_d, -1, D + 0.1, xy)
    return body.translate(UP) + layer


def foot(p, side):
    body = frame(p, side)
    mask = g.grow(profile(), ROCKER.seam)
    body -= g.prism(mask, -1, 2.38)
    # Printed from the outside in. The rebate narrows gradually to a
    # bearing shelf surrounding the two ends of the box.
    opening = g.section([(15.48, -29.02), (34.43, -29.02), (34.43, 25.65), (15.48, 25.65)])
    inner = g.section([(14.5, -29.02), (34.43, -29.02), (34.43, 25.65), (14.5, 25.65)])
    bevel = g.section(
        [(14.5, FRONT - 0.38), (35.48, FRONT - 0.38), (35.48, BACK + 0.38), (14.5, BACK + 0.38)]
    )
    body -= g.loft(bevel, 2.31, inner, 4.15)
    body -= g.prism(opening, 3.95, 14)
    body -= g.box(15.48, 34.43, -30.70, 28.34, 4.22, 21.0)
    # Axle and short lever channel, open from above. Diagonal ends
    # protect both stationary pad lands.
    body -= g.prism(mask, 0.12, 12) ^ g.box(1, 14.78, -32, 30, 0, 13)
    body -= g.prism(mask.translate((-0.64, 0)), 0.85, 12) ^ g.box(1, 14.78, -32, 30, 0, 13)
    body -= g.prism(mask.translate((-0.25, 0)), 0.20, 12) ^ g.box(1, 14.78, -32, 30, 0, 13)
    body -= g.box(8.48, 14.78, -24.73, 21.70, 2.2, 12.2)
    body -= g.box(14.4, 15.55, -26, 22.70, 2.32, 12.1)
    body -= g.box(3.30, 13, -24.73, 21.70, 0.65, 11.9)
    # Witness-free front bearing. Insert the rod from the rear.
    body -= g.box(19.75, 30.25, -33.24, -30.5, 8.3, 14)
    body -= bore() ^ g.box(10, 15, -28.70, 55, 0, 6)
    body -= fasteners.shaft(8.8, -1, 12, (P, Q))
    body -= g.box(2.70, 12.32, -37.86, -28.31, 6.85, 12.5)
    body -= g.box(9.00, 14.45, -32.3, -18.03, 6.85, 12.5)
    # Back the keeper in shear with a sloping cheek. Both end lands are
    # retained, so the guide is connected before the roof closes.
    rib = g.section([(-27.8, 3.5), (-26.2, 3.5), (-18.30, 11.4), (-18.30, 11.6), (-27.8, 11.6)])
    body += g.prism(rib, 14.46, 15.48).rotate((90, 0, 90))
    for y in BANDS:
        body -= g.box(15.08, 34.92, y - 0.83, y + 0.83, 2.53, 3.09)
        for x in (15.32, 34.68):
            body -= g.box(x - 0.24, x + 0.24, y - 0.83, y + 0.83, 2.60, 15.5)
    # Recess for the insulating sheet across the entire lever aperture.
    body -= g.box(2.82, 15.65, -27.55, 24.10, 11.15, 11.65)
    return g.weld(body)


BANDS = (-29.57, 26.42)


def band(y):
    # Heat welded PET ribbon through the two transverse tunnels.
    return g.box(15.24, 34.76, y - 0.60, y + 0.60, 2.94, TOP + 0.15) - g.box(
        15.39, 34.61, y - 0.62, y + 0.62, 3.09, TOP
    )


def mounts():
    return g.union_all(band(y) for y in BANDS)


def shims():
    # Nominal packing only. Fit the hard shims to the measured box.
    lands = []
    for a, b in ((17.2, 19.3), (30.7, 32.8)):
        for c, d in ((Y - 28.5, -29.02), (25.65, Y + 28.5)):
            lands.append(g.box(a, b, c, d, 4.22, TOP - 14))
        for c, d in ((-30.70, Y - 28.5), (Y + 28.5, 28.34)):
            lands.append(g.box(a, b, c, d, 5.7, 10.5))
    for c, d in ((-28.4, -26.4), (21.0, 25)):
        for a, b in ((15.48, X - 8.5), (X + 8.5, 34.43)):
            lands.append(g.box(a, b, c, d, 5.7, 10.5))
    return g.union_all(lands)


def make(p):
    left, right = (foot(p, side) for side in assembly.SIDES)
    lid = door()
    release = lock_print(lock())
    sample = left ^ g.box(1.5, 19, FRONT - 9, BACK + 9, -1, 11.6)
    sample -= g.box(16, 22, FRONT - 0.5, BACK + 0.5, -1, 13)
    return {
        "turn_left_foot": left,
        "turn_right_foot": right.mirror((1, 0, 0)),
        "turn_lid": lid,
        "turn_right_lid": lid.mirror((1, 0, 0)),
        "turn_lock": release,
        "turn_right_lock": release.mirror((1, 0, 0)),
        "turn_fit": g.weld(sample),
    }


def identify(folder, files):
    return hashlib.sha256(
        "".join(manifest.digest(folder / (k + ".stl")) for k in sorted(files)).encode()
    ).hexdigest()[:12]


def build(folder, write):
    from dataclasses import asdict

    parts = make(DEFAULT)
    for k, m in parts.items():
        mesh = write(m, folder / (k + ".stl"))
        print(k, mesh.volume, mesh.body_count)
        if mesh.body_count != 1:
            raise ValueError(k)
    data = {
        "model": asdict(ROCKER),
        "base": manifest.MODEL,
        "files": {k: manifest.digest(folder / (k + ".stl")) for k in parts},
        "fingerprint": identify(folder, parts),
    }
    (folder / "build.json").write_text(json.dumps(data, indent=2) + "\n")
    print(data["fingerprint"])


def load(folder):
    from dataclasses import asdict

    data = json.loads((folder / "build.json").read_text())
    if (
        data["model"] != json.loads(json.dumps(asdict(ROCKER)))
        or data["base"] != manifest.MODEL
        or set(data["files"])
        != {
            "turn_left_foot",
            "turn_right_foot",
            "turn_lock",
            "turn_right_lock",
            "turn_lid",
            "turn_right_lid",
            "turn_fit",
        }
        or any(manifest.digest(folder / (k + ".stl")) != v for k, v in data["files"].items())
        or identify(folder, data["files"]) != data["fingerprint"]
    ):
        raise ValueError("Invalid rocker set")
    print(ROCKER.model, data["fingerprint"])
    return data["files"]


def estimate(folder, work, report, engine):
    from . import workdir

    files = load(folder)
    work = (work or workdir.scratch("rocker-slice")).resolve()
    work.mkdir(parents=True, exist_ok=True)
    settings = {}
    for kind, profile_name in (
        ("machine", engine.MACHINE),
        ("process", engine.PROCESS),
        ("filament", engine.FILAMENT),
    ):
        settings[kind] = work / f"{kind}.json"
        preset = engine.resolve(kind, profile_name)
        if kind == "process":
            preset["enable_support"] = "0"
        settings[kind].write_text(json.dumps(preset))
    results = {}
    for k in files:
        row = engine.slice_stl(folder / (k + ".stl"), work, settings, DEFAULT)
        results[k] = row
        print(k, row.get("seconds"), row.get("grams"), row.get("error"), flush=True)
    (report or work / "audit.json").write_text(
        json.dumps({"fingerprint": identify(folder, files), "parts": results}, indent=2)
    )
    if any("error" in r for r in results.values()):
        raise SystemExit(1)


def cylinder(x, y, z, length, radius):
    return rail(g.CrossSection.circle(radius, 96).translate((x, z)), y - length / 2, y + length / 2)


def cell():
    return cylinder(X, Y, TOP - 0.8 - 7.25, 50.5, 7.25)


def holder():
    """Illustrative cutaway only. Collision tests use solid external gauges."""
    box = fasteners.battery(DEFAULT).rotate((0, 180, 0)).translate((X, Y, TOP))
    return box - g.box(X - 7.7, X + 7.7, Y - 27.0, Y + 26.6, -1, TOP - 0.7)


def parts_in_place(folder):
    from check import load_manifold

    return {k: load_manifold(folder / (k + ".stl"))[1] for k in load(folder)}


def harnesses(lay):
    from . import harness, routes

    for i in range(3):
        if i == 1 and lay.side == "right":
            # Raise one loop off the inverted holder, preserving its length.
            points = list(routes.CONTROLS[lay.side, i, 0])
            points[3] = (points[3][0], 36.349224, points[3][2])
            points[-1] = (*points[-1][:2], 17.70)
            ends = harness.ends(DEFAULT, lay, i, 0)
            length, r = harness.limits(harness.spline(ends, points), harness.STRAIGHT)
            if abs(length - 98.0) > 0.04 or r < 2.5:
                raise ValueError((length, r))
            yield harness.envelope(harness.curve(ends, points), ends, harness.DIAMETERS[i])
        else:
            yield harness.tube(DEFAULT, lay, i)


def lead(lay, negative):
    """Fixed insulated wire, from the boot at the terminal to J1."""
    from . import battery, fixtures, harness

    p = DEFAULT
    _, main, ends = battery.fixed_ends(p, lay, 0, negative)
    main = main + UP
    ends = (ends[0], ends[1], ends[2] + UP, ends[3])
    if negative:
        start = np.array([X + 3.1, Y - 29.85, TOP - 5])
        x, y, _ = fasteners.battery_exit(p, lay, True)
        end = np.array([x, y, start[2]])
        r = p.battery_radius
        theta = np.linspace(0, np.pi / 2, 49)[:, None]
        arc = end + r * (np.sin(theta) - 1) * (end - start) / np.linalg.norm(end - start)
        arc[:, 2] += r * (1 - np.cos(theta[:, 0]))
        prefix = np.vstack((start, arc[:-1]))
        ends = (arc[-1], *ends[1:])
        points, straight = battery.NEGATIVE[lay.side, 0], 1.2
    else:
        left = lay.side == "left"
        start = np.array([X + (-2.41 if left else 2.41), Y + 34.11, TOP + 1.2])
        prefix = np.empty((0, 3))
        incline = np.radians(75 if left else 0)
        ends = (start, np.array([0.0, -np.cos(incline), np.sin(incline)]), *ends[2:])
        points = [
            (22.5, 29.0, 20.0) if left else (26.7, 27.3, 16.8),
            (27.5 if left else 26.7, 22.3, 21.3),
            *battery.POINTS[lay.side, 0][3:],
        ]
        straight = 0.8
    points = [(x, y, z + D) for x, y, z in points]
    loop = harness.curve(ends, points, straight=straight)
    _, radius = harness.limits(harness.spline(ends, points, straight), straight)
    path = np.vstack([prefix, loop, main[-2::-1]])
    # The 0.6 mm conductor and 0.3 mm jacket extend to the terminal face.
    # Include the boot, but exclude its solder tail from the flexible length.
    boot = (
        fasteners.shaft(1.2, -0.60, 0.45).rotate((0, 90, 0))
        if negative
        else fasteners.shaft(1.2, -1.20, 0.35)
    )
    wire = fixtures.cable_tube(path, p.battery_wire_d) + boot.translate(start)
    return wire, path, min(radius, p.battery_radius)


def guard():
    return g.box(3.02, 15.45, -27.35, 23.90, 11.31, 11.51)


def ribbon():
    """Unloaded film lift loop. Exposed tab folds over the cell crown."""
    # U-section with the loose end folded back within the relief.
    a = np.linspace(-np.pi / 2, 1.45 * np.pi, 256)

    def points(rad):
        return np.column_stack([X + rad * np.cos(a), TOP - 8.05 + rad * np.sin(a)])

    return rail(g.section(np.vstack([points(7.32), points(7.27)[::-1]])), Y - 4, Y + 4)


def extraction():
    """Spring compression, positive end first, release spring, then lift.
    Triples are displacement toward -Y, rotation about the negative end and
    lift toward the table. The reverse path inserts a cell.
    """
    waypoints = [(0, 0, 0), (0.90, 0, 0), (0.90, 3.5, 0), (0, 6, 0.6), (0, 7, 4), (0, 7, 23), (0, 0, 27)]
    for a, b in itertools.pairwise(waypoints):
        yield from np.linspace(a, b, 25, endpoint=False)
    yield waypoints[-1]


def draw_cell(shape, pose):
    shift, angle, up = pose
    end = np.array([X, Y - 25.25, TOP - 8.05])
    return shape.translate(-end).rotate((-angle, 0, 0)).translate(end + [0, -shift, -up])
