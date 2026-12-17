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
LUGS = (-11.1, 7.9)
# Z increases away from the print bed. The ledges normal to Z carry the load.
LOCK_LOW = 1.78
LOCK_TOP = 9.46
TIP = 4.10
NOSE = 7.45
EDGE = 8.75
SEAT = 0.0
CY = -1.6
JX, JZ = 5.90, 5.95
SPRING_WALL = 14.42
SZ = 6.1
SPRING_SEAT = 2.98
CLOSED = 0.0
OPEN = 98.0


def profile():
    return g.section(
        [(SIDE, -23.6), (18.50, FRONT), (INNER, FRONT), (INNER, BACK), (18.50, BACK), (SIDE, 19.35)]
    )


def rail(section, lo, hi):
    return g.prism(section, -hi, -lo).rotate((90, 0, 0))


def bore():
    r = ROCKER.bore / 2
    cut = g.CrossSection.circle(r, 64) + g.section(
        [(-0.8 * r, 0.64 * r), (0.8 * r, 0.64 * r), (0, 1.225 * r)]
    )
    return rail(cut.translate((AX, AZ)), -46, 45)


def pin():
    # Feed two short pins from the open battery chamber, towards the
    # blind outer ends. There is no installation hole on a side wall.
    profile = g.CrossSection.circle(ROCKER.pin / 2, 64).translate((AX, AZ))
    return rail(profile, FRONT - 2.90, FRONT + 7.1) + rail(profile, BACK - 7.1, BACK + 2.90)


def door():
    panel = g.prism(profile(), 0, ROCKER.skin)
    barrel = g.CrossSection.circle(1.76, 80).translate((AX, AZ)) + g.rect(AX, 1.0, 3.50, 2.0)
    for lo, hi in [(FRONT + 1.50, FRONT + 7.0), (BACK - 6.90, BACK - 1.50)]:
        panel += rail(barrel, lo, hi)
    for y in LUGS:
        # On closing, the oblique back of the eye retracts the plunger.
        loop = rail(
            g.section([(6.76, 1.24), (EDGE, 1.24), (EDGE, 5.42), (7.46, 7.06), (6.76, 7.06)]),
            y - 4.05,
            y + 4.05,
        )
        panel += loop - g.box(6, 11, y - 2.68, y + 2.68, ROCKER.skin, 4.39)
    # Longitudinal beams beside the cell and a return behind the opening.
    for a, b in ((-26.88, -6.4), (3.2, 23.05)):
        panel += g.box(12.88, 14.10, a, b, 1.32, 5.10)
    panel += g.box(16.34, 18.70, -27.6, 24.5, 1.26, 3.34)
    panel += g.box(18.25, 20.18, -27.6, 24.5, 1.26, 2.34)
    panel += g.box(31.30, 33.46, -27.6, 24.5, 1.34, 3.34)
    panel += g.box(29.82, 31.75, -27.6, 24.5, 1.30, 2.34)
    panel += g.box(SIDE, 1.70, -23.51, -17.17, 1.28, 3.70)
    panel += g.box(SIDE, 1.70, 13.97, 19.25, 1.28, 3.70)
    panel += g.box(SIDE, 1.70, -17.62, 14.42, 1.20, 3.20)
    lead = rail(g.section([(INNER - 0.14, 0), (INNER + 0.20, 0), (INNER + 0.20, 0.34)]), FRONT - 1, BACK + 1)
    return g.weld(panel - bore() - lead)


def cross_pin():
    rod = g.CrossSection.circle(0.5, 48).translate((JX, JZ))
    return rail(rod, -23.57, -15.57) + rail(rod, 12.37, 20.37)


def cross_bore():
    radius = ROCKER.bore / 2
    cut = g.CrossSection.circle(radius, 48) + g.section([(-0.56, 0.46), (0.56, 0.46), (0, 0.96)])
    section = cut.translate((JX, JZ))
    return rail(section, -23.96, -14.8) + rail(section, 11.6, 20.76)


def lock(travel=0):
    # Print on the broad contact face at LOCK_LOW. Under the two bridges
    # both the shoe and the outer wall have contact with the build plate.
    face = g.section(
        [
            (2.08, LOCK_LOW),
            (SPRING_SEAT, LOCK_LOW),
            (SPRING_SEAT, LOCK_TOP),
            (SIDE + 0.44, LOCK_TOP),
            (SIDE, LOCK_TOP - 0.44),
            (SIDE, 4.9),
            (2.08, 3.43),
        ]
    )
    part = rail(face, -16.80, 13.60)
    for low, high in [(-18.92, -15.72), (12.52, 15.72)]:
        part += g.box(2.12, 7.80, low, high, LOCK_LOW, LOCK_TOP)
    part -= g.box(JX - KEY - 0.86, JX + 0.86, -21, 18, JZ - 0.72, JZ + 0.72)
    for y in LUGS:
        part += g.box(1.85, 10.18, y - 2.24, y + 2.24, 7.99, LOCK_TOP)
        part += g.box(9.19, 10.18, y - 2.24, y + 2.24, LOCK_LOW, 8.30)
        part += g.box(NOSE, 9.63, y - 2.24, y + 2.24, LOCK_LOW, TIP)
    # The two short walls overlap the mouth of the stationary spring tube.
    for lo, hi in ((-7.52, -6.40), (3.20, 4.32)):
        part += g.box(2.08, 3.98, lo, hi, LOCK_LOW, LOCK_TOP)
    return g.weld(part).translate((travel, 0, 0))


def lock_print(obj):
    return obj.translate((0, 0, -LOCK_LOW))


def spring(travel=0):
    # Samini 12-0632. Envelope of the outside diameter.
    return fasteners.shaft(6.0, SPRING_SEAT + travel, SPRING_WALL).rotate((0, 90, 0)).translate((0, CY, SZ))


def stops():
    return (
        g.box(14.57, 15.38, -19.8, 16.6, 1.40, 2.66)
        + g.box(2.58, 11.34, -20.6, -19.32, 1.40, 2.64)
        + g.box(2.58, 11.34, 16.12, 17.4, 1.40, 2.64)
    )


def tunnel():
    # The guide captures the spring on all four sides.
    return g.box(5.13, 15.38, CY - 4.44, CY + 4.44, 1.78, 10.45) - g.box(
        4, SPRING_WALL, CY - 3.5, CY + 3.5, SZ - 3.42, SZ + 3.42
    )


def guide():
    body = g.box(SIDE, 15.38, -20.60, 17.40, 1.98, 10.70)
    body -= g.box(-1, 14.10, -17.17, 13.97, 1.87, 9.88)
    body -= g.box(2.12, 9.75, -19.30, 16.10, 1.87, 9.88)
    body -= g.box(12.22, 14.57, -21.0, 18.0, 1.87, 9.88)
    body -= g.box(-1, 2.40, -21, 18, 0, 4.00)
    body -= g.box(5.13, SPRING_WALL, CY - 3.5, CY + 3.5, SZ - 3.42, SZ + 3.42)
    return g.weld((body + stops() + tunnel()) - cross_bore())


def guide_print(obj):
    return obj.rotate((180, 0, 0)).translate((0, 0, 10.70))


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


TIES = (-24.0, 22.95)
ANCHORS = (14.10, 36.04)


def datum_x():
    # Reference the low sidewalls close to the ends. The two raised
    # gripping flanks of the PP holder need room to spread.
    section = g.section([(15.0, 8.5), (15.48, 8.5), (16.50, 9.54), (16.50, 13.50), (15.0, 13.50)])
    return g.union_all(rail(section, y - 1.7, y + 1.7) for y in TIES)


def tie_ducts():
    bits = []
    for y in TIES:
        for x in ANCHORS:
            for z in (y - 1.36, y + 1.36):
                bits.append(g.box(x - 0.56, x + 0.56, z - 0.56, z + 0.56, 8.0, 17.0))
            bits.append(g.box(x - 0.56, x + 0.56, y - 1.36, y + 1.36, 8.0, 9.2))
    return g.union_all(bits)


def cords(top=TOP):
    # Centreline envelopes for two independent return loops. No knot
    # column above the holder. Terminate on the outside of the base.
    from . import fixtures

    a, b = ANCHORS
    loops = []
    for y in TIES:
        i, j = y - 1.36, y + 1.36
        high = top + 0.25
        path = np.array(
            [
                (a, i, high),
                (a, i, 8.60),
                (a, j, 8.60),
                (a, j, high),
                (b, j, high),
                (b, j, 8.60),
                (b, i, 8.60),
                (b, i, high),
                (a, i, high),
            ]
        )
        loops.append(fixtures.cable_tube(path, 0.50))
    return g.union_all(loops)


def datum_yz():
    stops = [g.box(17.25, 20.25, -31.8, Y - 28.5, 5.0, 9.4)]
    for a, b in ((17.2, 20.4), (29.6, 32.8)):
        for c, d in ((-31.25, -29.55), (25.55, 28.65)):
            stops.append(g.box(a, b, c, d, 3.32, TOP - 14))
    return g.union_all(stops)


def foot(p, side):
    body = frame(p, side)
    rim = g.grow(profile(), ROCKER.seam)
    body -= g.prism(rim, -1, 1.96)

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
        neck(14.9, -30.50, 27.36, -23.55, 19.12), 1.84, neck(14.90, -29.95, 25.84, -22.90, 17.72), 3.51
    )
    body -= g.box(15.49, 34.44, -31.25, 28.65, 3.51, 21)
    body -= g.box(-1, 15.75, -20.98, 17.78, 1.83, 13.7)
    body -= g.box(-1, 15.75, -23.90, 19.64, 1.83, 3.94)
    body -= g.box(12.12, 14.55, -27.42, 23.59, 1.83, 5.62)
    body -= cross_bore()
    body -= g.box(19.75, 30.25, -33.85, -30.5, 7.70, 14)
    # Cut away only below the stack. Both barrels are beyond the
    # footprint of the first weight, leaving its floor a shallow ramp.
    chamber = g.section([(34.25, 1.81), (38.94, 1.81), (38.94, 2.91), (34.44, 7.14), (34.25, 7.1)])
    body -= rail(chamber, FRONT - 0.40, BACK + 0.40)
    body -= rail(
        g.section([(34, 0), (37.95, 0), (38.94, 0.82), (38.94, 2.10), (34, 2.1)]),
        FRONT - 0.40,
        BACK + 0.40,
    )
    for lo, hi in ((FRONT - 0.40, -22.74), (19.72, BACK + 0.40)):
        body -= g.box(30.42, 34.46, lo, hi, 1.82, 4.55)
    body -= bore() ^ g.box(34, 41, FRONT - 4.33, BACK + 4.33, 0, 6)
    for y in TIES:
        body += g.box(34.44, 35.46, y - 2.5, y + 2.5, 9.8, 13.5)
    return g.weld(body + datum_yz() + datum_x() - tie_ducts())


def bedding():
    # Fill the opposing clearances *after* seating on the moulded datums.
    pads = [g.box(33.50, 34.43999, y - 2.0, y + 2.0, 11.70, 13.40) for y in TIES]
    # Extend the dark bedding under the seam, on the end walls alone.
    pads[1] += g.box(33.50, 34.43999, 24.70, 26.98, 7.8, 12.0)
    pads += [g.box(x - 1.8, x + 1.8, Y + 28.5, 28.65, 6.1, 9.5) for x in (19.0, 31.0)]
    return g.union_all(pads)


def make(p):
    left, right = (foot(p, side) for side in assembly.SIDES)
    lid = door()
    release = lock_print(lock())
    # An open frame: reproduce both blind pins, the side mechanism and
    # the same closing stop, without the footprint of the keyboard.
    sample = left ^ g.box(-1, 43.20, -36.08, 33.0, -1, 10.78)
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
    return stepped_shell() + (box - g.box(X - 9, X + 9, Y - 28.5, Y + 28.5, 0, TOP + 1))


def stepped_shell(length=57.0, width=17.0, height=14.0, wall=2.0, central=13.0, low=8.1, registered=True):
    # COMF 3211W-0320. The lateral spans of the raised areas, side
    # thickness and internal floor are gauge assumptions, not callouts.
    x0 = X - 8.5 if registered else X - width / 2
    y0 = Y - 28.5 if registered else Y - length / 2
    x1, y1 = x0 + width, y0 + length
    z0 = TOP - 14
    back = z0 + height
    blank = g.box(x0, x1, y0, y1, z0, back)
    blank -= g.box(x0 + 0.8, x1 - 0.8, y0 + wall, y1 - wall, 0.0, back - 0.7)
    for a, b, h in (
        (y0 + wall, (y0 + y1) / 2 - 8.0, low),
        ((y0 + y1) / 2 - 8.0, (y0 + y1) / 2 + 8.0, central),
        ((y0 + y1) / 2 + 8.0, y1 - wall, low),
    ):
        blank -= g.box(x0 - 1, x1 + 1, a, b, 0, back - h)
    return blank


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
    waypoints = [
        (0, 0, 0),
        (0.90, 0, 0),
        (0.90, 2.5, 0),
        (0.48, 6, 0.6),
        (0.48, 7, 4),
        (0.48, 7, 23),
        (0, 0, 27),
    ]
    for a, b in itertools.pairwise(waypoints):
        yield from np.linspace(a, b, 25, endpoint=False)
    yield waypoints[-1]


def draw_cell(shape, pose):
    shift, angle, up = pose
    end = np.array([X, Y - 25.25, TOP - 8.05])
    return shape.translate(-end).rotate((-angle, 0, 0)).translate(end + [0, -shift, -up])
