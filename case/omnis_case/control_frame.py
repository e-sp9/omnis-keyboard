"""Left octagonal control surround. Print face down."""

import numpy as np

from . import geom as g
from .params import BEVEL, HEIGHT, LAP

LIP_BEVEL = .04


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


def body_relief(p):
    """Shallow pocket behind the web beside the slot, clear of the corner of the encoder."""
    from .left_corner import encoder_transform, on_side

    _, o = encoder_transform(p)
    half = p.encoder_whd[0] / 2 + .4
    return on_side(p, g.box(0, abs(o[0]) - p.encoder_board[2] + .35, p.dial_y - half, p.dial_y + half,
                            HEIGHT - p.dial_body_relief, HEIGHT + 1))


def control_frame(p):
    """Use the same edge breaks as the ball bezel."""
    from .bezel import aperture

    outline = g.grow(aperture(), LAP)
    face = g.grow(outline, -BEVEL)
    thickness = HEIGHT
    ring = g.prism(face, 0, p.layer)
    ring += g.loft(face, p.layer, outline, p.layer + BEVEL / 0.65)
    ring += g.prism(outline, p.layer + BEVEL / 0.65, thickness)
    # The same edge break round the slot and the four caps.
    depth = p.layer + LIP_BEVEL / 0.65
    cut = body_relief(p)
    dial = dial_window(p)
    openings = [*key_windows(p), dial]
    mouths = [*key_windows(p, LIP_BEVEL), g.grow(dial, LIP_BEVEL)]
    for opening, mouth in zip(openings, mouths, strict=True):
        cut += g.prism(opening, -1, thickness + 1)
        cut += g.loft(mouth, p.layer, opening, depth) + g.prism(mouth, -1, p.layer + .001)
    ring -= cut
    beam, _ = latch_sections(p)
    from . import upper_lock

    ring -= upper_lock.frame_relief().translate((0, 0, HEIGHT))
    return g.weld(ring + (pair(p, beam) + upper_lock.tongue()).translate((0, 0, HEIGHT)))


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
    # Keep the rear upper hook between the SK4 socket and the upper
    # mounting ear. Trim its pocket by the same amount on both sides.
    rear = shape.mirror((1, 0, 0))
    half = (shape.bounding_box()[4] - shape.bounding_box()[1]) / 2 - 1.20
    narrow = rear ^ g.box(-50, 0, -half, half, -2, 30)
    return g.union_all([*(shape.translate((0, y, 0)) for y in p.latch_y),
                        rear.translate((0, p.rear_latch_y[0], 0)),
                        narrow.translate((0, p.rear_latch_y[1], 0))])


def inspect(rep, p, frame, module, base, controls, latch):
    """Sweep the released hooks through the delivered module and window."""
    from . import parts, upper_lock

    back = parts.ball_cup_flange_top_z(p)
    ring = frame.trim_by_plane((0, 0, -1), .001)
    arms = frame.trim_by_plane((0, 0, 1), .001).decompose()
    # 上部の舌は爪と別に検査する。かんぬきを開いた位置で、枠と同じ経路を掃引する。
    tongues = [m for m in arms if abs(sum(m.bounding_box()[::3])) < 1]
    arms = [m for m in arms if m not in tongues]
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
    rep.expect(len(tongues) == 1 and abs((tongues[0] ^ latch).volume()) < .0005, "上部の舌とかんぬき")
    opened = obstacles + latch.translate((0, upper_lock.TRAVEL[0], 0))
    peak = max([peak] + [abs((g.Manifold.batch_hull([m, m.translate((0, 0, -90))]) ^ opened).volume()) for m in tongues])
    # かんぬきを差した位置では、枠を外へ 0.3 mm も動かせない。
    rep.expect(all(abs((m.translate((0, 0, -.3)) ^ latch).volume()) > .05 for m in tongues), "かんぬきの掛かり")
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
    # 窓の内側の裏面は1層下がる。残る板厚の全体が目地を塞ぐことを確かめる。
    uncovered = (seam - ring.slice(-.05 - upper_lock.SEAT_RELIEF)).area()
    leaks = rays = 0
    poly, = border.to_polygons()
    for a, b in zip(poly, np.roll(poly, 1, axis=0)):
        for xy in np.linspace(a, b, int(np.ceil(np.linalg.norm(b - a) / .2)) + 1):
            for offset in (0, -2, 2):
                rays += 1
                leaks += not ring.ray_cast([*xy, .001], [xy[0] + offset, xy[1], -2])
    rep.expect(uncovered < .0005 and not leaks, f"八角枠の目地 {uncovered:.4f} mm²、直通 {leaks} 本")
    rep.add(f"- 左八角枠の目地を直通した光線は {rays} 本中 {leaks} 本。")
