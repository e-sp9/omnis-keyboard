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
    return g.weld(skirt + thumb + arms)


def slider_print():
    return slider().rotate((180, 0, 0)).translate((0, 0, 6.85))


def panel(e=0):
    return along_x(
        [(-0.1, -2.40 - e), (3, -2.40 - e), (3, 8.86 + e), (0.94, 6.80 + e), (-0.1, 6.92 + e)],
        LEFT - e,
        RIGHT + e,
    )


def ribs(e=0):
    # Edge returns and centre divider support the silver bridge from the bed.
    return g.union_all(
        g.box(a - e, b + e, 0.51 - e, 0.94 + e, -2.36, 7.7 + e)
        for a, b in [(-9, -4.85), (4.85, 8.17), (17.83, 21)]
    ) - g.box(-5.65 + e, 5.65 - e, 0, 2, -3, 2.2 - e)


def cap_clearance():
    # End the flat bridge at the 45 degree roof, avoiding a knife edge.
    # Chamfer its inboard edge to keep the unsupported ceiling narrow.
    return along_x([(0.1, 6.3), (1.88, 6.3), (1.88, 7.92), (1.13, 7.92), (0.1, 8.95)], 8.17, 17.83)


def notch(side):
    cut = panel(SEAM) + cap_clearance()
    if side == "right":
        # Clear the skirt at the positive stop throughout vertical removal.
        relief = g.section([(18.2, -1.49), (19.14, -1.49), (19.62, -1.01), (19.62, 0), (18.2, 0)])
        cut += g.prism(relief, -2.4, 7.3)
    return cut


OPENINGS = ((-5.65, 5.65), (8.17, 17.83))
BED = -2.36
TAB_HEIGHT = 0.40


def bed_ties():
    # A single extrusion across each 0.20 mm neck. The broad pads carry support.
    tie = g.box(-9, 21, 0.51, 0.94, BED, BED + TAB_HEIGHT)
    for a, b in OPENINGS:
        tie += g.box(a + 0.2, b - 0.2, -1.1, 2.3, BED, BED + TAB_HEIGHT)
    return tie


def trimmed(solid, side, p):
    """Cut only the two apertures in STL coordinates, on float32 mesh planes."""
    import numpy as np

    x, y, _ = p.rear_origin
    if side == "right":
        x = -x
    for a, b in OPENINGS:
        low, high, top = map(float, np.float32([x + a, x + b, TAB_HEIGHT]))
        # The welded STL bed can lie ~0.0000001 mm below nominal zero.
        # Start in air so no coplanar skin remains across the slider path.
        solid -= g.box(low, high, y - 1.2, y + 2.4, -1e-5, top)
    return solid


def base(p, lay, m, *, for_print=False):
    frame = f.rear_frame(p, lay)
    top = g.box(-9, 21, 0.51, 0.94, 6.65, 7.7) - cap_clearance()
    if lay.side == "right":
        # Fill the inside corner beside the rear bottom insert. This gives
        # both first-layer perimeters room to turn without leaving a void.
        x, y = RIGHT + SEAM, -0.1 - SEAM
        corner = g.section(
            [(x - 0.25, y - 0.30), (x + 0.30, y - 0.30), (x + 0.30, y + 0.25), (x, y + 0.25), (x - 0.25, y)]
        )
        top += g.prism(corner, -2.36, 6.9)
    if for_print:
        top += bed_ties()
    return (m - f.bezel_notch(p, lay)) + g.move(ribs() + top, *frame)


def bezel(p):
    wall = panel() ^ g.box(-10, 21, 0.60, 2.4, -2.38, 10)
    wall -= g.box(-10, 22, -1, 1.12, 6.47, 10)
    root = along_x([(0.05, -4.5), (0.78, -4.5), (2.4, -2.36), (2.4, -2.2), (0.05, -2.2)], LEFT, RIGHT)
    rail = g.box(8.5, 17.5, 0.32, 0.75, -2.3, 2.22)
    rail += along_x(
        [(0.32, 1.70), (0.75, 1.70), (0.75, 2.22), (-0.18, 2.22), (-0.18, 2.02), (0, 2.02)], 8.5, 17.5
    )
    for lo, hi in [(8.5, 10.08), (15.52, 17.5)]:
        rail += g.box(lo, hi, 0.31, 0.94, 2.2, 6.6)
    rail += g.box(8.5, 17.5, 0.31, 0.94, 6.47, 7.64)
    for lo, hi in [(8.5, 10.24), (15.36, 17.5)]:
        rail += g.box(lo, hi, -0.30, 0.94, 7.03, 7.64)
    return (wall + root + rail) - openings(p) - ribs(SEAM)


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
    return (m + g.move(bezel(p), *frame)) - g.move(ribs(SEAM) + solder_relief(), *frame)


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
    return g.weld((seat + web + bezel(p) + support - solder_relief()).translate((0, 0, 6.16)))
