"""Left octagonal control surround. Print face down."""

import numpy as np

from . import geom as g
from .params import BEVEL, HEIGHT, LAP, LIP_BEVEL


def key_window(p):
    """A single clipped aperture for the two clicks and the voice switch."""
    from .left_corner import keys

    upper, lower, voice = keys(p)
    margin = p.control_clearance
    x = max(k.u + k.cap_w / 2 for k in (upper, lower)) + margin
    left = voice.u - p.sw_flange / 2 - margin
    top = upper.v + upper.cap_d / 2 + margin
    bottom = lower.v - lower.cap_d / 2 - margin
    knee = lower.u - lower.cap_w / 2 - margin
    ledge = voice.v - p.sw_flange / 2 - margin
    c = p.control_clip
    # Increase the mitre next to the diagonal seam at the lower click.
    clip = 2.65
    window = g.section([(knee + c, bottom), (x - clip, bottom), (x, bottom + clip),
                        (x, top - c), (x - c, top), (left + c, top),
                        (left, top - c), (left, ledge + c), (left + c, ledge),
                        (knee - 2 * c, ledge), (knee, ledge - 2 * c), (knee, bottom + c)])
    return window


def dial_window(p):
    """Blend a flat octagonal mouth into the module's rearward sweep."""
    from .left_corner import dial_channel

    # Inset by less than a micron to absorb rounding on export to float32.
    throat = dial_channel(p).slice(0.).offset(-.00045).simplify(.00001)
    left, right = p.dial_x - p.dial_window_w / 2, p.dial_x + p.dial_window_w / 2
    bottom, top = p.dial_window_bottom, p.dial_window_top
    lo, hi = 2.55, 2.35
    mouth = g.section([(left + lo, bottom), (right - lo, bottom),
                       (right, bottom + lo), (right, top - hi),
                       (right - hi, top), (left + hi, top),
                       (left, top - hi), (left, bottom + lo)])
    if (throat - mouth).area() > 1e-7:
        raise ValueError("Dial window does not cover the module opening")
    stop = HEIGHT - p.dial_lip
    head = g.prism(mouth, -.50, .16)
    taper = g.Manifold.batch_hull([head, g.prism(throat, stop - .03, stop)])
    return taper + g.prism(throat, stop - .02, HEIGHT + 1)


def control_frame(p):
    """Use the same edge breaks as the ball bezel."""
    from .bezel import aperture

    outline = g.grow(aperture(), LAP)
    face = g.grow(outline, -BEVEL)
    thickness = HEIGHT
    ring = g.prism(face, 0, p.layer)
    ring += g.loft(face, p.layer, outline, p.layer + BEVEL / 0.65)
    ring += g.prism(outline, p.layer + BEVEL / 0.65, thickness)
    # Bevel every edge independently. Lofting the whole L would fill its notch.
    opening = key_window(p)
    cut = g.prism(opening, -1, thickness + 1)
    pts, = opening.to_polygons()
    expanded, = g.grow(opening, LIP_BEVEL).to_polygons()
    i = np.linalg.norm(expanded - pts[0], axis=1).argmin()
    expanded = np.roll(expanded, -i, axis=0)
    for i, a in enumerate(pts):
        b = pts[i-1]
        # Offset in the outward normal for the mitres at the concave corners.
        normal = g.unit((a[1] - b[1], b[0] - a[0]))
        rim = g.section([a, b, expanded[i-1], expanded[i]])
        slope = g.Plane.through([*normal, 0.65], [*a, p.layer + LIP_BEVEL / 0.65])
        cut += g.prism(rim, -0.1, thickness) ^ g.convex([slope])
    ring -= cut
    beam, _ = latch_sections(p)
    blank = g.weld(ring + pair(p, beam).translate((0, 0, HEIGHT)))
    return g.weld(blank - dial_window(p))


def latch_sections(p):
    """Return one XZ cantilever and its relieved pocket, in the module frame.

    The tip rides over the shoulder, then the sloping return bears directly
    on the module's back. Leave the outside open for release from inside.
    """
    from .parts import ball_cup_flange_top_z

    x = p.latch_land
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
    beam = g.prism(profile, -p.latch_w/2, p.latch_w/2).rotate((90, 0, 0))
    half = p.latch_w/2 + p.latch_clearance
    pocket = g.box(x, p.ball_win_hw + p.ball_flange + 1., -half, half, -1, back + 4.)
    return beam, pocket


def pair(p, shape):
    return g.union_all(m.translate((0, y, 0))
                       for y in p.latch_y for m in (shape, shape.mirror((1, 0, 0))))


def inspect(rep, p, frame, module, base, controls):
    """Sweep the released hooks through the delivered module and window."""
    from . import parts

    back = parts.ball_cup_flange_top_z(p)
    ring = frame.trim_by_plane((0, 0, -1), .001)
    arms = frame.trim_by_plane((0, 0, 1), .001).decompose()
    rep.expect(len(arms) == 4 and abs(frame.bounding_box()[2] + HEIGHT) < .001,
               "八角枠の出代と留め爪の数")
    # At release the nose clears the shoulder by another 0.1 mm. A shear
    # bounds the outward motion of a beam bent by a load at its end.
    excursion = p.latch_engagement + .1
    strain = 1.5 * excursion * p.latch_t / back**2
    stops, flexed = [], []
    for arm in arms:
        sign = np.sign(arm.bounding_box()[0])
        stops.append(abs((arm.translate((0, 0, -.4)) ^ module).volume()))
        flexed.append(arm.transform([[1, 0, sign * excursion / back, 0], [0, 1, 0, 0], [0, 0, 1, 0]]))
    rep.expect(min(stops, default=0) > .10 and strain < .01, "留め爪の掛かりと解除時の曲げひずみ")
    obstacles = module + base + controls
    # Sweep each hook separately so the hull does not fill the key openings.
    peak = max((abs((g.Manifold.batch_hull([m, m.translate((0, 0, -90))]) ^ obstacles).volume())
                for m in flexed), default=0)
    # The ring has no undercut. Extruding its largest section is conservative.
    sweep = g.prism(ring.slice(-.05), -90 - HEIGHT, 0)
    peak = max(peak, abs((sweep ^ obstacles).volume()))
    rep.expect(peak < .0005, f"八角枠の着脱 {peak:.6f} mm³")
    rep.add(f"- 八角枠の着脱 0〜90 mm、最大干渉 {peak:.3f} mm³。"
            f"留め爪4本を各 {excursion:.2f} mm 開くときの片持ち梁の表面ひずみは推定 {strain:.2%}。")
    # Trace the whole window perimeter, including the two former detents.
    # At the joint plane both the face and the rim are opaque.
    border = parts.ball_arch_section(p)
    seam = g.grow(border, .25) - g.grow(border, -.5)
    uncovered = (seam - ring.slice(-.05)).area()
    leaks = rays = 0
    poly, = border.to_polygons()
    for a, b in zip(poly, np.roll(poly, 1, axis=0)):
        for xy in np.linspace(a, b, int(np.ceil(np.linalg.norm(b - a) / .2)) + 1):
            for offset in (0, -2, 2):
                rays += 1
                leaks += not ring.ray_cast([*xy, .001], [xy[0] + offset, xy[1], -2])
    rep.expect(uncovered < .0005 and not leaks, f"八角枠の目地 {uncovered:.4f} mm²、直通 {leaks} 本")
    rep.add(f"- 左八角枠の目地を直通した光線は {rays} 本中 {leaks} 本。")
