"""The key stands on its rear wall, as a separate piece lies next to its open side to hold it.

Seen in the print, the rear wall lies flat on the bed, the dish is almost upright and faces the
front of the printer, and the open side faces the back. The stand is one piece with the pad. It
touches the key at small ties on the underside of the top, which nobody sees, and carries the
post with a gap of two layers.
"""

from functools import cache

import numpy as np
import shapely as sh
from manifold3d import CrossSection, JoinType, Manifold

from .keycaps import LETTERS, LETTER_LEAN, POST, roof, TAPER, WIDTH, depth, fit, g, height, hem, nominal, skirt_origin

LAYER, FIRST = 0.08, 0.12
PLY = 5  # layers of the pad above the first
POCKET = 0.30  # depth of the pockets around the ties
STUB = 0.25  # longest rest of a tie that may stay on the key
SAG = 2 * LAYER  # empty layers between the prop and the post
SHY = 0.12  # the edges of the prop stay back by this much, as the roads bulge over the outline
# Smallest section, at the key: width and height. The roads join one more layer below and above it.
TIE = {"low": (0.80, 4 * LAYER), "high": (0.60, 2 * LAYER)}
JOINED = 2
RIB = 1.20  # thickness of the walls of the stand
APART = 0.40  # from the underside of the top to the ribs
KEEL = 0.25, 0.10  # gap between the pad and the key in the first layer: behind the hem, at the round sides
TAB = 1.0  # width of the two tabs that join the hem and the pad in the first layer only
PAD = 27.0, 19.0  # width for a key of 16.5 mm, length behind the hem; nothing lies below the dish
TIES = {"low": 3.56, "high": 10.84}  # heights of the ties above the bed
SLOPE = np.tan(np.radians(40))  # of everything in the stand that leans over
HANDLE = 4.4, FIRST + 99 * LAYER  # distance from the hem, height
GUSSET = 3.0, 1.0  # height at the handle of the ribs that stiffen the pad, and their distance from its edge


@cache
def lean(name):
    """Angle at which the flat of the rear wall lies on the bed, so that the open side looks up a little."""
    if name in LETTERS:
        return LETTER_LEAN
    if name == "voice":
        # Retain the bed angle of the original sloping bar after shortening its skirt.
        return 5.270686538061027
    if name == "macro":
        return 5.82
    low, d = skirt_origin(name) + 0.20, depth(name) / 2
    x = np.linspace(0, WIDTH[name] / 2 - 2.0, 60)
    top = height(name, x, np.full(len(x), d - TAPER)) - fit(name, "edge")
    return float(np.degrees(np.arctan(TAPER / (np.mean(top) - low))))


@cache
def pose(name):
    """Rotation from the key to the print: the rear wall down, the dish to the front of the printer."""
    c, s = np.cos(np.radians(lean(name))), np.sin(np.radians(lean(name)))
    return np.array([[-1, 0, 0], [0, s, -c], [0, -c, -s]])


@cache
def offset(name):
    """Print position of the seat of a key: x, y at the edge of the hem on the bed, z of the seat."""
    turned = g.move(nominal(name), pose(name), np.zeros(3))
    return np.array([0.0, 0.0, -turned.bounding_box()[2]])


def to_print(solid, name):
    return g.move(solid, pose(name), offset(name))


def to_cap(solid, name):
    return g.move(solid, pose(name).T, -pose(name).T @ offset(name))


def at(name, q, z):
    """Point of the middle plane of the print, q out of the underside of the top and z above the bed."""
    r, up = pose(name), roof(name) - np.asarray(q, float)
    y = (np.asarray(z, float) - offset(name)[2] - r[2, 2] * up) / r[2, 1]
    return np.stack([r[1, 1] * y + r[1, 2] * up, np.broadcast_to(z, np.shape(y))], -1)


def slab(outline, x, thick):
    """A profile in the y-z plane of the print with a thickness along x."""
    # (u, v, w) = (y, z, x), a cyclic change of the axes.
    turn = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
    ring = sh.geometry.polygon.orient(sh.Polygon(outline)).exterior.coords[:-1]
    return g.move(g.prism(g.section(ring), x - thick / 2, x + thick / 2), turn, np.zeros(3))


def sides(name):
    """Positions of the two ribs along x."""
    if name == "macro":
        return 8.6
    return 5.35 if name == "voice" else WIDTH[name] / 2 - 2.25


def levels(name):
    if name == "macro":
        return {**TIES, "high": 12.60}
    # Place the upper pair under the thicker centre of the sloping voice roof.
    return {**TIES, "high": 8.04} if name == "voice" else TIES


def ties(name):
    """Row and side of each tie, its x, its height above the bed."""
    for row, z in levels(name).items():
        for side, x in (("left", -1), ("right", 1)):
            yield f"{row} {side}", x * sides(name), z


def wedge(name, x, points):
    """Hull of a profile whose thickness grows from the key to the rib."""
    parts = []
    for (q, z), thick in points:
        y, w = at(name, q, z)
        parts += [[x - thick / 2, y, w], [x + thick / 2, y, w]]
    return Manifold.hull_points(np.array(parts))


def size(name, z):
    return TIE[next(row for row, at_z in levels(name).items() if at_z == z)]


def tie(name, x, z, deep=0.10):
    """Starts at the rib and climbs to the key by half a layer width per layer; smallest at the key."""
    w, h = size(name, z)
    out = APART + 0.3
    points = [
        ((-POCKET - deep, z), w), ((-POCKET - deep, z + h), w), ((-POCKET, z), w), ((-POCKET, z + h), w),
        ((out, z - (out + POCKET) * SLOPE), RIB), ((out, z + h + 0.5), RIB),
    ]  # fmt: skip
    return wedge(name, x, points)


def pocket(name, x, z):
    """Room around a tie, so that its rest ends inside of the top. The upper edge is sloped."""
    w, h = size(name, z)
    w += 1.1
    points = [
        ((-POCKET, z - 0.50), w), ((-POCKET, z + h + 0.40), w),
        ((0.02, z - 0.80), w + 0.3), ((0.02, z + h + 0.68), w + 0.3),
    ]  # fmt: skip
    return wedge(name, x, points)


@cache
def shape(name):
    """The finished key."""
    cut = g.union_all([pocket(name, x, z) for _, x, z in ties(name)])
    finished = nominal(name) - to_cap(cut, name)
    # Remove nearly collinear slivers on the recut bevel before float32 export.
    return finished.as_original().simplify(.00025) if name == "thumb_main" else finished


@cache
def foot(name):
    """Section of the key in the middle of the first layer."""
    return outline(to_print(shape(name), name), FIRST / 2)


def outline(solid, z):
    return g.planar_slice(solid, z).buffer(0)


def plate(area, z0, z1):
    rings = [np.array(r.coords)[:-1] for p in sh.get_parts(area) for r in (sh.geometry.polygon.orient(p).exterior, *sh.geometry.polygon.orient(p).interiors)]
    return g.prism(CrossSection(rings), z0, z1)


def rear(name):
    """Position of the hem on the bed."""
    return foot(name).bounds[3]


def tabs(name):
    """Places near both ends of the hem where the first layer of the pad touches the key."""
    x0, _, x1, y1 = foot(name).bounds
    return [sh.box(x, y1 - 0.03, x + TAB, y1 + KEEL[0] + 0.1) for x in (x0 + 1.0, x1 - 1.0 - TAB)]


@cache
def pad(name):
    """The sheet behind and beside the foot: one layer next to it, the others further out.

    It ends where the shoulder of the key begins. So it can be pulled away from the open side
    without touching the dish.
    """
    f = foot(name)
    x0, y0, x1, y1 = f.bounds
    wide = PAD[0] + max(0, WIDTH[name] - 16.5)
    sheet = sh.box(-wide / 2, y0 + 0.7, wide / 2, y1 + PAD[1]).buffer(-2).buffer(2)
    # The round sides grow over the edge of the pad in the next layer, like over a brim.
    middle = sh.box(x0 + 1.0, y0, x1 - 1.0, y1 + 1)
    side_gap = .18 if name in ("macro", "thumb_main", "voice") else KEEL[1]
    near = f.buffer(side_gap, join_style="mitre") | (f.buffer(KEEL[0], join_style="mitre") & middle)
    notch = sh.box(x0, y0 - 1, x1, y0 + 1.5)
    return (sheet - near - notch) | sh.union_all(tabs(name)), sheet - f.buffer(1.2) - notch.buffer(1.2)


@cache
def stand(name):
    """Pad, two ribs with their ties, the prop below the post and the handle that joins them."""
    x = sides(name)
    back = rear(name) + HANDLE[0] + {"macro": 1.5, "voice": .2}.get(name, 0.)
    skirt = roof(name) - hem(name)
    top = levels(name)["high"] + 0.7
    low = 1.05 if skirt else 0.0
    one, more = pad(name)
    parts = [plate(one, 0, FIRST), plate(more, 0, FIRST + PLY * LAYER)]
    front = skirt + APART
    inner = [at(name, front, 0)] * bool(skirt) + [at(name, front, low)] * bool(skirt)
    climb = low + skirt * SLOPE
    for side in (-x, x):
        rib = [*inner, at(name, APART, climb), at(name, APART, top), at(name, APART + 1.2, top), (back + RIB, HANDLE[1]), (back + RIB, 0)]
        parts.append(slab(rib, side, RIB))
        end, flat = rear(name) + PAD[1] - GUSSET[1], FIRST + PLY * LAYER
        parts.append(slab([(back, 0), (back, GUSSET[0]), (back + RIB, GUSSET[0]), (end, flat), (end, 0)], side, RIB))
    parts += [tie(name, u, z) for _, u, z in ties(name)]
    grip = sh.box(-x - RIB / 2, back, x + RIB / 2, back + RIB)
    parts.append(plate(grip, 0, HANDLE[1]))
    parts.append(prop(name, inner, climb, back))
    body = g.union_all(parts)
    body = body.as_original().simplify(1e-6)
    if len(body.decompose()) != 1:
        raise ValueError(name, "stand", len(body.decompose()))
    return body


REACH = 1.15  # half width of the prop


def prop(name, inner, climb, back):
    """A wall under the post, two empty layers below it and a little smaller than its outline."""
    high = offset(name)[2]
    profile = [*inner, at(name, APART, climb), at(name, APART, high), at(name, roof(name) - POST + 0.10, high), (back + RIB, 0.6 * high), (back + RIB, 0)]
    wall = slab(profile, 0.0, 2 * REACH)
    r = fit(name, "round")
    post = Manifold.cylinder(roof(name) - POST + 6, r, r, 96).translate((0, 0, POST - 5))
    post = to_print(post.trim_by_plane((0, -1, 0), -fit(name, "flat")), name)
    around = [(SHY * np.cos(t), SHY * np.sin(t), -SAG) for t in np.arange(8) * np.pi / 4]
    clear = Manifold.batch_hull([post.translate(v) for v in [*around, (0, 0, 8)]])
    return wall - clear


@cache
def printable(name):
    """Key and stand as one solid."""
    body = to_print(shape(name), name).trim_by_plane((0, 0, 1), 0) + stand(name)
    body = body.as_original().simplify(1e-6)
    if len(body.decompose()) != 1:
        raise ValueError(name, len(body.decompose()))
    return body
