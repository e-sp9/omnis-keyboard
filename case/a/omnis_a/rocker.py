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
    return shape.translate((-AX, 0, -AZ)).rotate((0, -angle, 0)).translate((AX, 0, AZ))


D = ROCKER.lift
UP = (0, 0, D)
KEY = ROCKER.travel
SIDE, INNER = ROCKER.edges
LUGS = (-9.0, 7.0)
EJECT = (9.65, -18.92)
LOCK_TOP = 9.76
RAIL = 0.29
SLOPE = 1.24
TIP = 3.72
NOSE = 7.32
EDGE = 8.76
# Installed against the keeper, the inclined face seats on the loop.
SEAT = EDGE - NOSE - (4.18 - TIP + RAIL) / SLOPE
CLOSED = 0.0
OPEN = 96.0


def profile():
    return g.section(
        [(SIDE, -23.6), (18.50, FRONT), (INNER, FRONT), (INNER, BACK), (18.50, BACK), (SIDE, 19.35)]
    )


def rail(section, lo, hi):
    return g.prism(section, -hi, -lo).rotate((90, 0, 0))


def bore():
    r = ROCKER.bore / 2
    cut = g.CrossSection.circle(r, 64) + g.section([(-0.8 * r, 0.64 * r), (0.8 * r, 0.64 * r), (0, 1.44 * r)])
    return rail(cut.translate((AX, AZ)), -46, 45)


def pin():
    # Feed two short pins from the open battery chamber, towards the
    # blind outer ends. There is no installation hole on a side wall.
    profile = g.CrossSection.circle(ROCKER.pin / 2, 64).translate((AX, AZ))
    return rail(profile, FRONT - 3.95, FRONT + 7.1) + rail(profile, BACK - 7.1, BACK + 3.95)


def door():
    panel = g.prism(profile(), 0, ROCKER.skin)
    barrel = g.CrossSection.circle(1.860, 80).translate((AX, AZ)) + g.rect(AX, 1.0, 3.50, 2.0)
    for lo, hi in [(FRONT + 1.50, FRONT + 7.0), (BACK - 6.90, BACK - 1.50)]:
        panel += rail(barrel, lo, hi)
    for y in LUGS:
        loop = g.box(7.04, 8.76, y - 4.5, y + 4.5, 1.3, 6.06)
        panel += loop - g.box(6, 11, y - 2.76, y + 2.76, 1.96, 4.18)
    # The inner curtain remains behind the fixed shoulder even if the
    # latch wears, and adds a longitudinal stiffener behind the catches.
    for lo, hi in [(-21.75, -4.2), (2.20, 18.99)]:
        panel += g.box(12.75, 13.75, lo, hi, 1.4, 5.1)
    # A return at the side overlaps the head of the key, even with
    # backlash on the two hooks. The outside face follows the slab.
    panel += g.box(SIDE, 1.82, -23.37, 19.08, 1.26, 4.12)
    return g.weld(panel - bore())


def lock(travel=0):
    # The button moves only across the thickness of the wall. Two inclined
    # ramps seat the door as the return spring extends.
    part = g.box(SIDE, 2.22, -15.20, 13.20, 2.19, LOCK_TOP)
    for low, high in [(-16.9, -14.3), (12.3, 14.9)]:
        part += g.box(1.98, 5.70, low, high, 2.57, LOCK_TOP)
    for y in LUGS:
        part += g.box(1.82, 10.13, y - 2.32, y + 2.32, 6.64, LOCK_TOP)
        part += g.box(9.10, 10.13, y - 2.32, y + 2.32, 3.5, 7.00)
        ramp = g.section([(NOSE, 2.64), (9.38, 2.64), (9.38, TIP + (9.38 - NOSE) * SLOPE), (NOSE, TIP)])
        part += rail(ramp, y - 2.32, y + 2.32)
    part += g.box(2.02, 3.32, -15.2, 13.2, 2.19, 9.76)
    part -= g.box(-1, 2.18, -20, 20, 0, 4.77)
    return g.weld(part).translate((travel, 0, -RAIL))


def lock_print(obj):
    return obj.rotate((180, 0, 0)).translate((0, 0, LOCK_TOP - RAIL))


def spring(travel=0):
    return fasteners.shaft(5.4, 3.32 + travel, 14.10).rotate((0, 90, 0)).translate((0, -1, 5.8))


def eject(lift=0):
    return fasteners.shaft(4.3, ROCKER.skin - lift, 10.12, EJECT)


def stops():
    # Two fixed pads determine the closed plane independently of wear.
    return g.box(2.55, 5.1, -22.9, -20.05, 1.6, 2.41) + g.box(2.55, 5.1, 17.65, 18.92, 1.6, 2.41)


def guide():
    body = g.box(SIDE, 15.16, -23.46, 19.23, 1.94, 10.80)
    body -= g.box(-1, 14.10, -15.51, 13.51, 1.87, 9.90)
    body -= g.box(1.98, 7.78, -17.22, 15.22, 1.87, 9.90)
    body -= g.box(12.12, 14.10, -22.0, 19.35, 1.87, 10.12)
    body -= fasteners.shaft(5.06, 1.87, 10.12, EJECT)
    body -= g.box(4.42, 12.26, -19, 17.46, 1.83, 2.28)
    body -= g.box(-1, 2.18, -25, 23, 0, 4.46)
    return g.weld(body + datum_x() + stops())


def keeper():
    # One dielectric strip bonded across both running ears. It traps
    # the side button and its return spring even with the door open.
    strip = g.box(4.60, 12.00, -18.75, 17.22, 1.94, 2.28)
    strip -= g.box(4, 5.72, -15.49, 13.49, 1.0, 3.0)
    for y in LUGS:
        strip -= g.box(6.38, 12.2, y - 4.86, y + 4.86, 1.0, 3.0)
    return strip - fasteners.shaft(5.06, 1.0, 3.0, EJECT)


def guide_print(obj):
    return obj.rotate((180, 0, 0)).translate((0, 0, 10.8))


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


def datum_x():
    return g.union_all(g.box(15.0, X - 8.5, y - 1.7, y + 1.7, 7.5, 10.8) for y in (-15.0, 13.0))


def datum_yz():
    stops = [g.box(17.25, 20.25, -31.0, Y - 28.5, 5.0, 9.4)]
    for a, b in ((17.2, 20.4), (29.6, 32.8)):
        for c, d in ((-30.7, -29.04), (25.67, 28.34)):
            stops.append(g.box(a, b, c, d, 3.32, TOP - 14))
    return g.union_all(stops)


def foot(p, side):
    body = frame(p, side)
    rim = g.grow(profile(), ROCKER.seam)
    body -= g.prism(rim, -1, 1.92)

    def neck(xa, y0, y1, ay0, ay1):
        return g.section(
            [
                (-1, ay0),
                (xa, ay0 - 0.36 * (xa + 1)),
                (18.5, y0),
                (34.44, y0),
                (34.44, y1),
                (18.5, y1),
                (xa, ay1 + 0.42 * (xa + 1)),
                (-1, ay1),
            ]
        )

    body -= g.loft(
        neck(14.9, -30.50, 27.36, -23.55, 19.12), 1.84, neck(14.90, -29.04, 25.67, -22.05, 17.72), 3.59
    )
    body -= g.box(15.49, 34.44, -30.70, 28.34, 3.59, 21)
    body -= g.box(-1, 15.55, -23.78, 19.56, 1.83, 13.7)
    body -= g.box(19.75, 30.25, -33.24, -30.5, 7.70, 14)
    # Cut away only below the stack. Both barrels are beyond the
    # footprint of the first weight, leaving its floor a shallow ramp.
    chamber = g.section([(34.25, 1.81), (38.72, 1.81), (38.72, 2.91), (34.44, 7.14), (34.25, 7.1)])
    body -= rail(chamber, FRONT - 0.40, BACK + 0.40)
    body -= rail(
        g.section([(34, 0.02), (37.82, 0.02), (38.72, 0.82), (38.72, 2.10), (34, 2.1)]),
        FRONT - 0.40,
        BACK + 0.40,
    )
    for lo, hi in ((FRONT - 0.40, -22.74), (19.72, BACK + 0.40)):
        body -= g.box(33.08, 34.46, lo, hi, 1.82, 4.55)
    body -= bore() ^ g.box(34, 41, FRONT - 4.33, BACK + 4.33, 0, 6)
    return g.weld(body + datum_yz())


def bedding():
    # Fill the opposing clearances *after* seating on the moulded datums.
    pads = [g.box(33.50, 34.43999, y - 3, y + 3, 7.40, 10.0) for y in (-26.30, 23.75)]
    pads += [g.box(x - 1.8, x + 1.8, Y + 28.5, 28.34, 6.1, 9.5) for x in (19.0, 31.0)]
    return g.union_all(pads)


def make(p):
    left, right = (foot(p, side) for side in assembly.SIDES)
    lid = door()
    release = lock_print(lock())
    # An open frame: reproduce both blind pins, the side mechanism and
    # the same closing stop, without the footprint of the keyboard.
    sample = left ^ g.box(-1, 43.20, -36.08, 33.0, -1, 10.98)
    mount = guide_print(guide())
    return {
        "turn_guide": mount,
        "turn_right_guide": mount.mirror((1, 0, 0)),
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
            "turn_guide",
            "turn_right_guide",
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
