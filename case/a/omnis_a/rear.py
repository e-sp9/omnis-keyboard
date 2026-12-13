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
    slit = along_y(rounded(p.switch_x, 4.14, 4.66, 2.2, 0.35), -1, 4)
    # Chamfer the underside of the upper guide to follow the thumb gusset.
    slit += along_x([(0.4, 4), (1.48, 4), (1.48, 5.24), (0.4, 6.32)], p.switch_x - 2.33, p.switch_x + 2.33)
    return (
        usb(p)
        + relief(0, 3.24, 13.3, 7.3, 2.4)
        + slit
        + relief(p.switch_x, 4.14, 10, 4.5, 1.3)
        + g.box(-5.6, 5.6, -1, 1.41, -0.35, 2.12)
    )


def metal(p):
    w, d, h = p.usb_size
    return along_y(rounded(0, 3.24, w, h, h / 2), 1.6 - d, 1.6)


def post(p, dx=0):
    x = p.switch_x + dx
    return g.box(x - 0.75, x + 0.75, SW_Y - 0.75, SW_Y + 0.75, 5.1, 7.1)


def board(p):
    # HRO TYPE-C-31-M-12: peg datum to shell 6.28, to board edge 5.79.
    outline = g.rect(0, -7, 35, 14) + g.rect(0, 0.555, 10.5, 1.11)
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
        + metal(p)
        + g.box(-3.25, 3.25, -5.72, 1.095, 1.6, 2.2)
        + switch
        + post(p)
    )


def slider():
    """The full-width skirt stops on the switch body. The fork opens in -Y."""
    skirt = g.box(-4.14, 4.14, -0.96, 0.14, 2.23, 6.85)
    thumb = along_x([(0.1, 3.39), (2.15, 3.39), (2.15, 4.89), (1.45, 4.89), (0.1, 6.24)], -1, 1)
    arms = g.box(-2.25, 2.25, -4.5, -0.8, 5.55, 6.85)
    arms -= g.box(-0.82, 0.82, -5, -1.4, 5, 7)
    return skirt + thumb + arms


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


def base(p, lay, m):
    frame = f.rear_frame(p, lay)
    top = g.box(-9, 21, 0.51, 0.94, 6.65, 7.7)
    return (m - g.move(panel(SEAM), *frame)) + g.move(ribs() + top, *frame)


def bezel(p):
    wall = panel() ^ g.box(-10, 21, 0.60, 2.4, -2.38, 10)
    wall -= g.box(-10, 22, -1, 1.12, 6.47, 10)
    root = along_x([(0.05, -4.5), (0.78, -4.5), (2.4, -2.36), (2.4, -2.2), (0.05, -2.2)], LEFT, RIGHT)
    rail = g.box(8.5, 17.5, 0.32, 0.75, -2.3, 2.02) + g.box(9.3, 16.7, -0.18, 0.75, 1.82, 2.02)
    return (wall + root + rail) - openings(p) - ribs(SEAM)


def foot(p, lay, m):
    frame = f.rear_frame(p, lay)
    return (m + g.move(bezel(p), *frame)) - g.move(ribs(SEAM), *frame)


def coupon(p):
    # Keep the same bosses and build phase. A thin web replaces the weight bay.
    seat = f.repeated(f.shaft(p.insert_boss_d, -6.16, 0), p.rear_screws + p.rear_locators)
    seat += f.rear_pins(p)
    seat -= f.repeated(f.pilot(p, p.insert_depth), p.rear_screws)
    web = g.box(-17.7, 20.7, -14, 1.5, -6.16, -4.4)
    return g.weld((seat + web + bezel(p)).translate((0, 0, 6.16)))
