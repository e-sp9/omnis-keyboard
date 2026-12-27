"""Left octagonal control surround. Print face down."""

import numpy as np

from . import geom as g
from .params import BEVEL, HEIGHT

LIP_BEVEL = 0.05
ARCH_HALF = 1.80


def key_windows(p, grow=0.):
    """One mitred window per cap, with the same reveal on all four sides."""
    from .left_corner import cap_window, keys

    return [cap_window(p, k, grow) for k in keys(p)]


def dial_window(p):
    """Straight slot over the drum. The frame passes over the widest chord, at the module face."""
    gap, c = p.dial_slot_gap, p.dial_slot_clip
    x = p.dial_w / 2 + gap
    y = np.sqrt((p.dial_d / 2) ** 2 - p.dial_axis_z ** 2) + gap
    slot = [(c - x, -y), (x - c, -y), (x, c - y), (x, y - c), (x - c, y), (c - x, y), (-x, y - c), (-x, c - y)]
    return g.section(slot).translate((p.dial_x, p.dial_y))


def octagon(l, b, r, t, bl, br, tr, tl):
    return g.section(
        [(l + bl, b), (r - br, b), (r, b + br), (r, t - tr), (r - tr, t), (l + tl, t), (l, t - tl), (l, b + bl)]
    )


def outline():
    return octagon(-18.0, -29.2, 27.18, 32.5, 4.3, 6.35, 16.33, 11.4)


def aperture(p, diagonal):
    # Oblique return closes the roof above Voice, leaving room for latch insertion.
    x = p.corner_keys[2][2]
    # A 3.60 mm flat and 87.02:280 slope keep two roads behind the
    # voice window without lengthening the unsupported case roof.
    span = ARCH_HALF + 280.0
    arch = g.section([(x - span, -55), (x + span, -55), (x + ARCH_HALF, 32.02), (x - ARCH_HALF, 32.02)])
    stop = g.section(
        [(-80.0, -80.0), (90.0, -80.0), (90.0, diagonal - 90), (-40.0, diagonal + 40), (-80.0, diagonal + 40)]
    )
    return g.grow(outline(), -0.48) ^ arch ^ stop


def apron(p, lay):
    """Continuous return on the case, from the shared facet to the left bezel land."""
    from . import parts, shell
    from manifold3d import Manifold

    r, origin = shell.ball_cup_frame(p, lay)
    border = parts.ball_arch_section(p)
    facet = g.section(((shell.facet_frame(p, lay) - origin) @ r)[:, :2]).simplify(0.01)

    def level(shape, z):
        return [(x, y, z) for x, y in shape.to_polygons()[0]]

    root = level(facet, 0.08)
    land = level(g.grow(outline(), 0.58), -p.control_rise)
    outer = Manifold.hull_points(np.array(root + level(g.grow(border, 0.53), -1.23) + land))
    ridge = [(-25.0, -19.8, -3.05), (-25.0, 11.5, -3.05)]
    fill = Manifold.hull_points(np.array(ridge + root))
    outer += fill.trim_by_plane((-0.25, 0, 1), -p.control_rise - 0.25 * (outline().bounds()[0] - 0.70))
    back = g.prism(g.grow(border, 0.1), -0.11, 1.0)
    return g.move(outer - back - g.prism(aperture(p, 41.48), -6, 2), r, origin)


def control_frame(p):
    outer = outline()
    face = g.grow(outer, -BEVEL)
    depth = HEIGHT + p.control_rise
    shoulder = p.layer + BEVEL / 0.65
    ring = g.prism(face, 0, p.layer) + g.loft(face, p.layer, outer, shoulder)
    ring += g.prism(outer, shoulder, HEIGHT - 0.16)
    ring += g.prism(g.grow(aperture(p, 40.55), -0.20), HEIGHT - 0.17, depth)
    windows = key_windows(p)
    mouths = [g.grow(win, LIP_BEVEL) for win in windows]
    mouths.append(octagon(-14.45, -26.35, 0.15, 6.55, 2.8, 1.7, 2.5, 3.8))
    for i, (win, mouth) in enumerate(zip([*windows, dial_window(p)], mouths, strict=True)):
        z = depth - 0.03 if i == len(windows) else 0.44
        ring -= g.prism(mouth, -1, 0.201) + g.loft(mouth, 0.20, win, z) + g.prism(win, z - 0.001, depth + 0.01)
    for site in p.latch_sites:
        ring += hook(p, site).translate((0, 0, depth))
    return g.weld(ring.as_original().simplify(1e-5))


def hook(p, site, pocket=False):
    x, y, angle, width = site
    if pocket:
        half = width / 2 + p.latch_clearance + 0.02
        shape = g.box(0, 2.75 if angle == 180 else 7.0, -half, half, -1, 18)
    else:
        shape = beam(p, width)
    return shape.rotate((0, 0, angle)).translate((x, y, 0))


def beam(p, width):
    """Return one XZ cantilever, in the module frame.

    The tip rides over the shoulder, then the sloping return bears directly
    on the module's back. Leave the outside open for release from inside.
    """
    from .parts import ball_cup_flange_top_z

    x = 0.0
    back = ball_cup_flange_top_z(p)
    inner, outer = x + p.latch_clearance, x + p.latch_clearance + p.latch_t
    tip = x - p.latch_engagement
    rate = .65
    # Blend the outer root into the ring without moving the bearing face.
    root = .50
    profile = g.section([(inner, -.1), (outer + root, -.1), (outer + root, 0),
                         (outer, root), (outer, back + 2.3),
                         (inner, back + 2.3), (tip, back + 1.3),
                         (tip, back + p.latch_engagement / rate),
                         (inner, back - p.latch_clearance / rate)])
    beam = g.prism(profile, -width / 2, width / 2).rotate((90, 0, 0))
    return beam.trim_by_plane((-1, 0, 0), -1.87)


def inspect(rep, p, frame, module, base, controls):
    """Sweep the released hooks through the delivered module and window."""
    from . import parts

    back = parts.ball_cup_flange_top_z(p)
    ring = frame.trim_by_plane((0, 0, -1), .001)
    arms = frame.trim_by_plane((0, 0, 1), .001).decompose()
    face = frame.slice(-p.control_rise - 0.5)
    x0, _, x1, _ = face.bounds()
    rep.expect(
        abs(x1 - x0 - 45.18) < 0.001
        and (face.hull() - outline()).area() < 0.001
        and (outline() - face.hull()).area() < 0.001,
        "凸八角枠の幅と外形",
    )
    rep.expect(
        len(arms) == 4 and abs(frame.bounding_box()[2] + HEIGHT + p.control_rise) < 0.001,
        "八角枠の出代と留め爪の数",
    )
    # At release the nose clears the shoulder by another 0.1 mm. A shear
    # bounds the outward motion of a beam bent by a load at its end.
    excursion = p.latch_engagement + .1
    strain = 1.5 * excursion * p.latch_t / back**2
    stops, flexed = [], []
    for arm in arms:
        centre = np.array(arm.bounding_box()).reshape(2, 3).mean(0)[:2]
        site = min(p.latch_sites, key=lambda pt: np.linalg.norm(centre - pt[:2]))
        dx, dy = g.rot_z(site[2])[:2, 0] * excursion / back
        stops.append(abs((arm.translate((0, 0, -.4)) ^ module).volume()))
        flexed.append(arm.transform([[1, 0, dx, 0], [0, 1, dy, 0], [0, 0, 1, 0]]))
    rep.expect(min(stops, default=0) > .10 and strain < .01, "留め爪の掛かりと解除時の曲げひずみ")
    obstacles = module + base + controls
    # Sweep each hook separately so the hull does not fill the key openings.
    peak = max((abs((g.Manifold.batch_hull([m, m.translate((0, 0, -90))]) ^ obstacles).volume())
                for m in flexed), default=0)
    # The front plate overhangs the aperture. Only the return enters the case.
    from .rear_checks import travel

    sweep = travel(ring, 2, -90, 0)
    peak = max(peak, abs((sweep ^ obstacles).volume()))
    rep.expect(peak < .0005, f"八角枠の着脱 {peak:.6f} mm³")
    rep.add(f"- 八角枠の着脱 0〜90 mm、最大干渉 {peak:.3f} mm³。"
            f"留め爪4本を各 {excursion:.2f} mm 開くときの片持ち梁の表面ひずみは推定 {strain:.2%}。")
    # Probe the perimeter of the opening in the raised case, including the oblique shoulders.
    border = aperture(p, 41.48)
    windows = g.union_all([*key_windows(p), dial_window(p)])
    land = base.trim_by_plane((0, 0, -1), 0.001).project()
    uncovered = (parts.ball_arch_section(p) - land - ring.project() - windows).area()
    leaks = rays = 0
    poly, = border.to_polygons()
    for a, b in zip(poly, np.roll(poly, 1, axis=0)):
        for xy in np.linspace(a, b, int(np.ceil(np.linalg.norm(b - a) / .2)) + 1):
            for dx, dy in ((0, 0), (-2, 0), (2, 0), (0, -2), (0, 2)):
                rays += 1
                leaks += not ring.ray_cast(
                    [*xy, -p.control_rise + 0.0001], [xy[0] + dx, xy[1] + dy, -p.control_rise - 2]
                )
    rep.expect(uncovered < .0005 and not leaks, f"八角枠の目地 {uncovered:.4f} mm²、直通 {leaks} 本")
    rep.add(f"- 左八角枠の目地を直通した光線は {rays} 本中 {leaks} 本。")
