"""#46. Local coordinates on either foot, +Z into the keyboard.

The production set stays intact. The alternate set contains only replacement
parts and the two sections that test the axle, stops and breakaway torque.
"""

import hashlib
import json

import numpy as np
from manifold3d import Manifold

from . import assembly, fasteners, manifest
from . import geom as g
from .params import DEFAULT, ROCKER

X, Y, TOP = ROCKER.holder
AX, AZ = ROCKER.pivot
FRONT, BACK = ROCKER.ends


def spin(shape, angle):
    return shape.translate((-AX, 0, -AZ)).rotate((0, angle, 0)).translate((AX, 0, AZ))


def profile():
    a, b = ROCKER.edges
    # End the wide part before the rear pad and its bridge land.
    return g.section(
        [
            (a, FRONT),
            (b - 1.5, FRONT),
            (b, FRONT + 1.5),
            (b, BACK - 1.5),
            (b - 1.5, BACK),
            (17.5, BACK),
            (16.0, BACK - 1.5),
            (16.0, 20.7),
            (a, 20.7),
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
    return rail(g.CrossSection.circle(ROCKER.pin / 2, 64).translate((AX, AZ)), -38, 35)


def pin_seal():
    """Removable insulating plug recessed in the front entry, outside moving parts."""
    return bore() ^ g.box(10, 15, -39.9, -38, 0, 5.6)


def brake():
    return g.box(6.5, 8.65, -6, 6, 0.8, 3.8)


def door():
    # Continuous skin, with a relief over the crown of the cell.
    panel = g.prism(profile(), 0, 1.4)
    panel -= g.box(X - 4.05, X + 4.05, -26, 30, 0.8, 2)
    panel -= g.box(X - 2.4, X + 2.4, -26, 30, ROCKER.skin, 2)
    cheek = g.section([(14, -0.5), (15.8, -0.5), (16.85, 1.5), (14, 1.5)])
    panel -= rail(cheek, 20.7, 30)
    panel = panel.trim_by_plane((1, -1, -1.08), -11.55 / np.linalg.norm([1, 1, 1.08]))
    barrel = g.CrossSection.circle(2.29, 80).translate((AX, AZ))
    web = g.rect(AX, 1.2, 4.58, 2.4)
    arm = g.box(6, AX, -27, 30, 0, 2.4)
    barrel = rail(barrel + web, -27, 30)
    lug = g.box(8.8, AX, 16, 20.7, 1.2, 4.66)
    # Lead in the outer edge at the same angle as the supporting land.
    panel -= rail(g.section([(34.1, 0.98), (35, 0.98), (35, 1.82), (32.1, 1.82)]), -28, 30)
    return g.weld((panel + ((arm + barrel + lug) ^ g.prism(profile(), 0, 6))) - bore())


def foot(p, side):
    body = assembly.foot_world(p, side)
    # Replace only the old cradle, tie towers and floor. Keep the bosses,
    # rear seat, moulding, weights and all six pad pockets.
    body -= g.box(14.25, 34.1, -31, 30.45, 5.6, 7.3)
    body -= g.box(12, 21, 28, 36.1, 5.6, 14.1)
    body -= g.box(27, 38, -39, -30, 5.6, 14.1)
    body += g.box(13, 33.4, -32.9, 35.1, 0.05, 5.6)
    body -= fasteners.bottom_holes(p)
    # Stop surface at the far side of the aperture, plus a land under
    # either end. Open to the build plate; no buried lid support bridges.
    body -= g.prism(g.grow(profile(), ROCKER.seam), -1, 1.4)
    body -= g.box(15.9, 34.1, Y - 29.1, Y + 29.1, 1.4, 9.0)
    body -= g.box(17.15, 33.0, Y - 26.1, Y + 26.1, -1, 2)
    # End cheeks support a single pin. The lever sweeps slightly to the
    # outside before it rises, so relieve the wall below the visible line.
    span = g.grow(profile(), ROCKER.seam)
    body -= g.prism(span, -0.2, 6) ^ g.box(4, 15.56, -30, 31, -1, 8)
    body -= g.prism(span.translate((-0.75, 0)), 0.60, 6) ^ g.box(4, 15.56, -30, 31, 0, 8)
    roll = g.section([(8.31, 0), (9, 0), (9, 0.61), (7.70, 0.61)])
    body -= rail(roll, FRONT - ROCKER.seam, 20.7 + ROCKER.seam)
    body -= g.box(6.5, 9, -6.3, 6.3, 0.8, 5.7)
    # A sloping land under the edge catches inward loads. Stop against the
    # heel of the lever limits the opening without bending a body clip.
    seat = g.section([(34.45, 1.15), (34.8, 1.15), (34.8, 5.6), (34.02, 5.6), (34.02, 1.33)])
    body += rail(seat, -24, 27)
    body -= g.box(15.52, 16.1, 21.04, 28, 1.4, 5.7)
    body -= g.box(15.56, 15.9, -26.05, 21.04, 1.4, 5.6)
    # Extend the rear bearing inward with a self-supporting gusset.
    body += Manifold.batch_hull(
        [g.box(15.04, 15.98, 21.04, 25, 2.0, 5.6), g.box(15.04, 15.98, 17.5, 24, 5.5, 5.6)]
    )
    body += g.box(14.6, 15.55, 21.04, 25, 0.1, 5.6)
    body -= bore() ^ g.box(10, 15, -50, 35.4, 0, 5.6)
    return g.weld(body)


def make(p):
    left, right = (foot(p, side) for side in assembly.SIDES)
    lid = door()
    # Both cheeks joined by a light sacrificial spine for the axle test.
    sample = left ^ g.box(2, 20, FRONT - 5, BACK + 5, -1, 5.6)
    sample -= g.box(16, 22, FRONT - 1, BACK + 1, -1, 7)
    sample += g.box(2, 12, 23, BACK + 5, 0, 1.0)
    sample += g.box(2, 12, FRONT - 5, -27, 0, 1.0)
    sample = g.weld(sample)
    return {
        "turn_left_foot": left,
        "turn_right_foot": right.mirror((1, 0, 0)),
        "turn_lid": lid,
        "turn_right_lid": lid.mirror((1, 0, 0)),
        "turn_fit": sample,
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
        != {"turn_left_foot", "turn_right_foot", "turn_lid", "turn_right_lid", "turn_fit"}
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
    return box - g.box(X - 7.7, X + 7.7, Y - 26.4, Y + 26.4, -1, TOP - 0.7)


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
        ends = (start, np.array([0.0, -1.0, 0.0]), *ends[2:])
        points = [
            (22.5, 29.5, 20.0) if left else (27.0, 29.5, 18.8),
            (26.7, 22.3, 21.3),
            *battery.POINTS[lay.side, 0][3:],
        ]
        straight = 0.8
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
    """Folded 0.2 mm insulating barrier over the pivot. Slot clears the web."""
    panel = g.box(6.0, 15.90, -27, 22, 7.15, 7.35)
    panel += g.box(6.0, 6.2, -27, 22, 5.6, 7.2)
    panel += g.box(15.70, 15.90, -27, 16.6, 7.15, 12)
    panel += g.box(6.0, 15.90, -27, -26.8, 5.6, 7.2)
    panel += g.box(6.0, 15.0, 21.8, 22, 5.6, 7.2)
    return panel - g.box(5, 9.46, 9.65, 12.35, 5, 8)


def ribbon():
    """Unloaded film lift loop. Exposed tab folds over the cell crown."""
    # U-section with the loose end folded back within the relief.
    a = np.linspace(-np.pi / 2, 1.45 * np.pi, 256)

    def points(rad):
        return np.column_stack([X + rad * np.cos(a), TOP - 8.05 + rad * np.sin(a)])

    return rail(g.section(np.vstack([points(7.32), points(7.27)[::-1]])), Y - 4, Y + 4)
