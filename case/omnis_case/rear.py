"""Rear I/O. PCB bottom is z=0, outward is +y, shell face is y=1.60."""

from manifold3d import CrossSection, Manifold

from . import fasteners as f
from . import geom as g

SW_Y = -3.1
SEAM = 0.18
LEFT, RIGHT = -8.6, 20.7


def rounded(x, z, w, h, r):
    return CrossSection.batch_hull(
        [
            CrossSection.circle(r, 64).translate((x + i * (w / 2 - r), z + j * (h / 2 - r)))
            for i in (-1, 1)
            for j in (-1, 1)
        ]
    )


def along_y(profile, low, high):
    return g.prism(profile, -high, -low).rotate((90, 0, 0))


def along_x(points, low, high):
    return g.prism(g.section(points), low, high).rotate((90, 0, 90))


def usb(p):
    return along_y(rounded(0, 3.24, p.cable_w, p.cable_h, 2), -2, 4)


def relief(x, z, w, h, r):
    profile = rounded(x, z, w, h, r)
    return Manifold.batch_hull([along_y(profile, 1.6, 1.61), along_y(g.grow(profile, 0.8, True), 2.4, 3)])


def openings(p):
    slit = along_y(rounded(p.switch_x, 4.14, 5.10, 2.2, 0.10), -1, 4)
    # Chamfer the underside of the upper guide to follow the thumb gusset.
    slit += along_x([(0.4, 4), (1.58, 4), (1.58, 5.24), (0.4, 6.42)], p.switch_x - 2.55, p.switch_x + 2.55)
    return usb(p) + relief(0, 3.24, 13.3, 7.3, 2.4) + slit + relief(p.switch_x, 4.14, 10, 4.5, 1.3)


def metal(p):
    w, d, h = p.usb_size
    return along_y(rounded(0, 3.24, w, h, h / 2), 1.6 - d, 1.6)


def post(p, dx=0):
    x = p.switch_x + dx
    return g.box(x - 0.75, x + 0.75, SW_Y - 0.75, SW_Y + 0.75, 5.1, 7.1)


def board(p):
    # HRO TYPE-C-31-M-12: peg datum to shell 6.28. Trim 0.81 from the
    # recommended 5.79 edge, retaining 0.35 beyond the front shield lands.
    outline = g.rect(0, -7, 35, 14) + g.rect(0, 0.15, 10.5, 0.30)
    outline += g.rect(17.65, -3.1, 0.7, 5.0)
    for sign in (-1, 1):
        outline -= g.rect(17.5 * sign, -13.6, 4.6, 3.8)
    holes = f.mounting_holes(p, p.rear_screws, p.rear_locators)
    card = g.prism(outline - holes, 0, p.pcb_t)
    for cx, y, width, _ in f.rear_ports():
        card += g.prism(g.rect(cx, y, width, 4.25), 1.6, 4.55)
    x = p.switch_x
    switch = g.box(x - 4.5, x + 4.5, SW_Y - 1.8, SW_Y + 1.8, 1.6, 5.1)
    # Support the bottom of the metal envelope on the mounting plane.
    return (
        card
        + g.box(-3.43, 3.43, -6.15, -5.65, 1.6, 1.85)
        # Chamfer only the printed dummy. Check the full shell during insertion.
        + (metal(p) - along_x([(0.8, 1.6), (1.7, 1.59), (1.7, 2.5)], -5, 5))
        + g.box(-3.25, 3.25, -5.72, 0.29, 1.6, 2.2)
        + switch
        + post(p)
    )


def slider():
    """The full-width skirt stops on the switch body. The fork opens in -Y."""
    profile = g.section(
        [(-4.9, 0.14), (4.9, 0.14), (4.9, -0.86), (4.63, -1.13), (-4.63, -1.13), (-4.9, -0.86)][::-1]
    )
    skirt = g.prism(profile, 2.43, 6.85)
    thumb = along_x([(0.1, 3.29), (2.25, 3.29), (2.25, 4.29), (0.1, 6.44)], -1, 1)
    # Taper the lower and outer edges so that the shoulder, nearest
    # the fork, reaches the end of the slot first even under rotation.
    thumb ^= along_y(g.section([(-0.83, 3.29), (0.83, 3.29), (1, 4.35), (1, 7), (-1, 7), (-1, 4.35)]), 0, 3)
    thumb ^= g.prism(g.section([(-1, 0), (1, 0), (1, 0.8), (0.83, 2.25), (-0.83, 2.25), (-1, 0.8)]), 3, 7)
    arms = g.box(-2.25, 2.25, -4.5, -0.8, 5.55, 6.85)
    # Lift a resting slider as the leading edge of the switch enters.
    arms -= along_x([(-4.6, 5.45), (-4.05, 5.45), (-4.6, 6.0)], -3, 3)
    # Open the mouth by 0.32 per side. Relieve the bed-facing edges
    # separately so the first layer cannot constrict the working slot.
    mouth = g.section(
        [(-0.87, -1.4), (-0.87, -4.18), (-1.19, -4.5), (1.19, -4.5), (0.87, -4.18), (0.87, -1.4)]
    )
    arms -= g.prism(mouth, 5, 7)
    arms -= along_y(g.section([(-0.87, 6.65), (0.87, 6.65), (1.07, 6.85), (-1.07, 6.85)]), -4.5, -1.4)
    # Leave the high shoulder towards ON (+X), beyond the guide and skirt.
    thumb -= g.box(-1.2, -.07, 1.83, 2.7, 3, 5.2)
    return g.weld(skirt + thumb + arms)


def slider_print():
    return slider().rotate((180, 0, 0)).translate((0, 0, 6.85))


def panel(e=0):
    return along_x(
        [(-0.1, -2.40 - e), (3, -2.40 - e), (3, 8.86 + e), (0.94, 6.80 + e), (-0.1, 6.92 + e)],
        LEFT - e,
        RIGHT + e,
    )


def cap_clearance():
    # End the flat bridge at the 45 degree roof, avoiding a knife edge.
    # Chamfer its inboard edge to keep the unsupported ceiling narrow.
    return along_x([(0.1, 6.3), (1.88, 6.3), (1.88, 7.92), (1.13, 7.92), (0.1, 8.95)], LEFT - SEAM, RIGHT + SEAM)


def notch(side):
    cut = panel(SEAM) + cap_clearance()
    if side == "right":
        # Clear the skirt at the positive stop throughout vertical removal.
        relief = g.section([(18.2, -1.49), (19.14, -1.49), (19.62, -1.01), (19.62, 0), (18.2, 0)])
        cut += g.prism(relief, -2.4, 7.3)
    for a, b in ((LEFT - 1 - SEAM, LEFT + 1 + SEAM), (RIGHT - 1 - SEAM, RIGHT + 1 + SEAM)):
        cut += g.box(a, b, -0.1, 1.20, -2.40, 8.75)
    cut += g.box(LEFT - SEAM, RIGHT + SEAM, -0.1, 1.20, -2.40, 7.92)
    return cut


def bezel(p):
    wall = panel() ^ g.box(-10, 21, 0.60, 2.4, -2.36, 10)
    wall -= g.box(-10, 22, -1, 1.12, 6.47, 10)
    # Below the seam the panel stands on the upright rear face of the foot, above its fold.
    root = g.box(LEFT, RIGHT, 0.05, 2.4 - p.seam_reveal, -4.5, -2.2)
    rail = g.box(8.5, 17.5, 0.32, 0.75, -2.3, 2.22)
    rail += along_x(
        [(0.32, 1.70), (0.75, 1.70), (0.75, 2.22), (-0.18, 2.22), (-0.18, 2.02), (0, 2.02)], 8.5, 17.5
    )
    for lo, hi in [(8.5, 10.08), (15.52, 17.5)]:
        rail += g.box(lo, hi, 0.31, 0.94, 2.2, 6.6)
    rail += g.box(8.5, 17.5, 0.31, 0.94, 6.47, 7.64)
    for lo, hi in [(8.5, 10.24), (15.36, 17.5)]:
        rail += g.box(lo, hi, -0.30, 0.94, 7.03, 7.64)
    # Clear the wider Arachne corner at the upper end of the slider slot.
    # Keep the four lower bearing surfaces and the retaining cap unchanged.
    rail -= g.box(8.4, 17.6, 0.25, 0.35, 5.85, 6.62)
    # Hide the side seams behind the two solid ends of the bottom bezel.
    for a, b in ((LEFT - 1, LEFT + 1), (RIGHT - 1, RIGHT + 1)):
        wall += g.box(a, b, 0.20, 1.02, -2.36, 8.10)
    wall += g.box(LEFT, RIGHT, 0.60, 1.12, 6.40, 7.64)
    for a, b in ((-7.7, -5.65), (5.65, 8.25)):
        wall += g.box(a, b, 0.31, 0.75, -2.3, 6.55)
    for a, b in ((-6, -4.75), (4.75, 6)):
        wall += g.box(a, b, 0.31, 0.75, 2.2, 6.55)
    return (wall + root + rail) - openings(p)


def solder_relief():
    # Keep the underside clear for four shield fillets and two locating pegs.
    return g.union_all(
        g.box(x - w / 2, x + w / 2, y - h / 2, y + h / 2, -0.8, 0.01)
        for side in (-1, 1)
        for x, y, w, h in (
            (side * 4.325, -1, 1.8, 2.8),
            (side * 4.325, -5.18, 1.8, 2.8),
            (side * 2.89, -4.68, 1.4, 1.4),
        )
    )


def foot(p, lay, m):
    frame = f.rear_frame(p, lay)
    return (m + g.move(bezel(p), *frame)) - g.move(solder_relief(), *frame)


def coupon(p):
    # Keep the same bosses and build phase. A thin web replaces the weight bay.
    seat = f.rear_bosses(p, -6.16)
    seat += f.rear_pins(p)
    seat -= f.repeated(f.pilot(p, p.insert_depth), p.rear_screws)
    web = g.box(-17.7, 20.7, -14, 1.5, -6.16, -4.4)
    # Replicate the three steps of the foot rim behind the lower rail.
    support = along_x(
        [
            (-0.91, -4.5),
            (0.45, -4.5),
            (0.45, -1.34),
            (0.29, -1.34),
            (0.29, -1.14),
            (0.09, -1.14),
            (0.09, -0.94),
            (-0.91, -0.94),
        ],
        8.5,
        17.5,
    )
    # Keep solid lands below both light seals where the foot rim is cut off.
    for x in (LEFT, RIGHT):
        web += g.box(x - 1, x + 1, -.4, 1.4, -6.16, -2.36)
    bridge = g.box(-6.3, 6.3, .60, 1.60, 6.44, 7.64)
    blank = seat + web + bridge + bezel(p) + support - solder_relief()
    return marked(p, g.weld(blank).translate((0, 0, 6.16)), "rear_fit_test")


def origin(p, part):
    if part == "rear_fit_test":
        return (0, 0, 6.16)
    x, y, z = p.rear_origin
    return (-x if part == "right_foot" else x, y, z)


def legend_center(p, part):
    # Leave room for the left pad and the right screw counterbore.
    x, y, _ = origin(p, part)
    dx = 2.60 if part == "left_foot" else -.4
    return x + p.switch_x + dx, y - 2.4


def signs(p):
    x = p.switch_x
    return g.rect(x + 2.2, -.46, .92, 2.6) + (
        rounded(x - 2.2, -.46, 2.8, 2.6, 1.06) - rounded(x - 2.2, -.46, 1.16, 1, .22))


def legend():
    """Jost O and N from the lid, in reading order with the rear edge down."""
    from shapely import Polygon, affinity
    from . import battery_logo

    o, _, n, _, _ = battery_logo.letters()
    glyphs = []
    left = 0
    for shape in (o, n, Polygon([(0, -1.4), (2.2, 0), (0, 1.4)])):
        x0, y0, x1, y1 = shape.bounds
        glyphs.append(affinity.translate(shape, left - x0, -(y0 + y1) / 2))
        left += x1 - x0 + 1.24 / .78
    width = glyphs[-1].bounds[2]
    return [affinity.affine_transform(q, [.78, 0, 0, -.78, -.39 * width, 0]) for q in glyphs]


def marked(p, blank, part):
    # Work after the foot unions and final mirror to preserve the inside rib
    # and the PCB's +X direction on both halves.
    from . import battery_logo

    wall = along_y(signs(p), 1.98, 2.55).translate(origin(p, part))
    bed = battery_logo.tapered(legend()).translate((*legend_center(p, part), 0))
    return g.weld(blank - wall - g.weld(bed.simplify(.0005), .0003), .0003)
