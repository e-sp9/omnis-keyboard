"""#672 capture carrier. All coordinates before reflection."""

from itertools import product

from manifold3d import Manifold as M
from omnis_a import geom as g

from foundation import AX, AY, B, post_clearance


def pad(s, t, x1, x2, y1, y2, z1, z2):
    return B(*sorted((AX + s * x1, AX + s * x2)), *sorted((AY + t * y1, AY + t * y2)), z1, z2)


def archway(s, t):
    return pad(s, t, 9.35, 12.60, 17.65, 24.35, 6, 22.2)


def shell(m):
    # Wing slots from underside. Support on three sides of each 4 mm bridge.
    for s, t in product((1,), (-1, 1)):
        m += archway(s, t)
        m -= pad(s, t, 7, 11.35, 18.85, 23.15, 5.8, 20.8)
    for t in (-1, 1):
        m -= pad(-1, t, 8.6, 10.4, 18.5, 23.5, 5.8, 24)
    m -= B(15.1, 33.8, -31.85, 29.9, 5.8, 23.5)
    m -= B(15.1, 33.6, -32.94, -29.5, 5.8, 23)
    m -= B(19.35, 29.55, 26.4, 34.90, 5.8, 23)
    m -= B(28.6, 33.6, 26.4, 32.8, 5.8, 23)
    for t in (-1, 1):
        m -= pad(1, t, 7, 35.2 - AX, 10.5, 17.4, 5.8, 24)
    # Continue the opening into the upper bore. Do not restart a lip over the slot.
    m -= B(21.85, 26.15, -34.45, -32.72, 5.8, 12)
    for t in (-1, 1):
        y = AY + t * 14
        for u in (-1, 1):
            m -= B(34.6, 36.18, *sorted((y + u * 1.73, y + u * 3.98)), 5.9, 7.2)
    # End tunnels replace both open slide guides.
    for x, lo, hi in [(16.4, -36.10, -32.9), (17.0, 29.1, 31.48)]:
        m += B(x - 2.30, x + 2.30, lo, hi, 6, 22)
        m -= B(x - 1.25, x + 1.25, lo - 0.1, hi + 0.1, 5.8, 20.8)
    return g.weld(round_edge(m, 15.1, 6))


def seats(m):
    # Never rely on square corners on the D-shaped end walls.
    m -= B(15.05, 33.85, AY - 29.35, AY + 29.35, 4.6, 7)
    for t in (-1, 1):
        m += pad(-1, t, 7.80, 9.05, 18.25, 23.75, 4.4, 11.2)
        m += pad(1, t, 7.80, 9.05, 16.55, 18.35, 4.4, 6.2)
        m += g.loft(
            g.rect(32.875, AY + t * 17.45, 1.25, 1.8),
            6.2,
            g.rect(32.875, AY + t * 19.55, 1.25, 6),
            10.6,
        )
        m += pad(1, t, 7.80, 9.05, 16.55, 22.55, 10.6, 11.2)
        # Support the bar on both sides of the 5 mm strap passage.
        m += pad(1, t, 7.85, 10.7, 10.8, 11.72, 2.4, 6)
        m += pad(1, t, 7.85, 9.15, 10.8, 11.72, 6, 10.25)
        m += bar(t)
        # Pocket for the transverse film end; two fences rise through the joint.
        y = AY + 14 * t
        m -= B(34.5, 37.65, y - 3.55, y + 3.55, 5.8, 6.1)
        for u in (-1, 1):
            m += B(34.96, 35.90, *sorted((y + u * 2.02, y + u * 3.65)), 5.6, 6.8)
        # Screen both terminal pockets over the leaf spring.
        m += g.loft(
            g.rect(34.05, AY + t * 28, 1.05, 0.95), 3.85, g.rect(34.05, AY + t * 28.7, 1.05, 2.35), 5.4
        )
        m += (
            g.loft(
                g.rect(32.7, AY + t * 36.75, 4.3, 1.2), 3.9, g.rect(32.7, AY + t * 36.15, 4.3, 2.4), 5.4
            )
            - post_clearance()
        )
        shield = pad(1, t, -5.9, 10.05, 28.9, 36.45, 5.4, 6)
        # Keep the new seat clear of the rotating pin and the flexing leaf.
        m += pad(1, t, -5.9, 4.30, 28.9, 36.45, 2.4, 5.6) - post_clearance()
        m += shield - post_clearance()
        if t < 0:
            m += B(19.1, 33.3, -32.65, -30.25, 6, 6.4) - post_clearance()
        else:
            m += B(19.7, 29.25, 27.55, 34.55, 6, 7.2) - post_clearance()
            m += B(29.15, 33.3, 27.55, 32.5, 6, 7.2) - post_clearance()
    return g.weld(round_edge(m, 14.65, 2.4))


def bridge(w=17, l=57, depth=1.4, dx=0.10, dy=0.10, fit=0.10):
    b = 20.7 - depth
    p = B(15.85, 33.05, AY - 25, AY + 25, b, 20.7)
    for t in (-1, 1):
        # Overlap the strap well, shielding the harness at the back of the plate.
        p += pad(1, t, 8, 10.25, 10.85, 17.05, b, 20.7)
    for s, t in product((-1, 1), repeat=2):
        x = w / 2 + dx
        p += pad(s, t, 7.0, (11.35 - fit if s > 0 else x + 1.1), 18.85 + fit, 23.15 - fit, b, 20.7)
        p += pad(s, t, x, x + 1.1, 19.2, 22.8, 14.5, 20.7)
        y = l / 2 + dy
        x0, x1 = (4.1, 5.95) if t < 0 else (5.25, 7.0)
        p += pad(s, t, x0, x1, 24, y + 1.25, b, 20.7)
        p += pad(s, t, x0, x1, y, y + 1.25, 15.8, 20.7)
    for x, lo, hi in [(16.4, -35.8, -24), (17.0, 21.5, 31.2)]:
        p += B(x - 1.15, x + 1.15, lo, hi, b, 20.7)
    return g.weld(p)


def bar(t):
    points = []
    for x in (32.8, 33.1):
        for z in (6.5, 9.75):
            points.append(
                M.cylinder(6.2, 0.5, 0.5, 32).rotate((-90, 0, 0)).translate((x, AY + 14 * t - 3.1, z))
            )
    return M.batch_hull(points)


def round_edge(m, x, z):
    # Open groove, radius on lid-facing lip.
    r = 0.55
    a, b = AY - 17.1, AY + 17.1
    roller = M.cylinder(b - a, r, r, 48).rotate((-90, 0, 0)).translate((x - r, a, z + r))
    return m - (B(x - r, x + 0.01, a, b, z - 0.01, z + r) - roller)
