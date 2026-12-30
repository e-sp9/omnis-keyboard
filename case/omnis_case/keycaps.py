"""Keycap solids in switch-seat coordinates (mm). +Y faces the distant row, Z = 0 is the switch seat."""

from functools import cache
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Error, Manifold, Mesh64
from omnis_case import geom as g
from .params import DEFAULT as P

ROOT = Path(__file__).resolve().parents[1]
WIDTH = {
    "c1": 16.5,
    "home": 16.5,
    "thumb_main": 20.66,  # 1.25u less 0.09, so that its corners meet the layers like those of a 1u key
    "thumb_sub": 16.5,
    "macro": 34.66,
    "voice": 29.25,
}
LETTERS = ("c1", "home")
THUMB = ("thumb_main", "thumb_sub")

FILES = {k: "keycap_" + ("1u" if k == "c1" else k) for k in WIDTH}
KINDS = {v: k for k, v in FILES.items()}


def kind(key):
    if key.kind == "alpha":
        return "home" if key.name == "c3r1" else "c1"
    if key.kind in ("voice", "macro"):
        return key.kind
    if key.kind == "thumb":
        return "thumb_main" if key.name in ("space", "enter") else "thumb_sub"
    raise ValueError(key)


LIP = 4.96  # skirt hem
ROOF = 7.10  # underside of the top
TIP = P.sw_stem  # the switch cross ends here
POST = TIP - P.stem_depth
TAPER = 0.34
VOICE_TAPER = .220
# Keep the window and storage-tray datums. Only the moving shell is inset.
BAR_INSET = {"voice": .500, "macro": .470}
BAR_LIFT = {"voice": .99, "macro": .85}
CORNER = 1.75
SOFT = 0.20  # 45-degree break on the outside of the hem
FLOOR = 8.52  # lowest point of the letter dishes

FIT = {
    "edge": 0.81,  # shoulder radius
    "visor": 0.0,  # smaller break at the front, hides the light below the hem from the front
    "smooth": 0.0006,
    "slope": (0.34, 1.23, 0.14),  # thumb keys: fall to the front, linear and square; sideways hollow
    "lift": 0.0,  # of the whole top
    # Radius of the post. From 2.594 down the walls beside the lateral arm get too thin for a road in some layers.
    "round": 2.603,
    "cheek": 2.7,  # distance of a flat on both sides of the post, beside the ends of the lateral arm
    "flat": 2.52,  # distance of the flat below the post, the lowest place of the post in the print
    "mouth": (0.12, 0.35),  # lead-in of the socket on both sides of the arms, and its depth
    # Socket: width of the arm along y, whose walls stand in the print; floor and ceiling of the lateral
    # arm, from the middle. The floor is a stair whose edges rise by half a layer, and it must not end
    # in a strip too thin for a road near the mouth.
    "arms": (1.325, 0.700, 0.660),
}
OWN = {
    "c1": {"round": 2.600, "edge": 0.85, "flat": 2.49, "arms": (1.345, 0.700, 0.660)},
    "home": {"round": 2.600, "edge": 0.85, "flat": 2.49, "arms": (1.345, 0.700, 0.660)},
    "thumb_main": {"visor": 0.14, "edge": 0.814, "lift": 0.012, "flat": 2.54, "mouth": (0, 0.1), "arms": (1.325, 0.710, 0.670)},
    "thumb_sub": {"edge": 0.815, "lift": 0.014, "flat": 2.54, "mouth": (0, 0.1), "arms": (1.325, 0.710, 0.670)},
}


# Keep the cross clear at both cap and locating-pin slicer resolutions.
OWN["voice"] = dict(OWN["thumb_main"], edge=.64, flat=2.49, arms=(1.345, .710, .670))
OWN["macro"] = dict(OWN["voice"], visor=0., edge=.85)
# In the print frame +Y is the long rear edge. The cross is closer to
# that edge, clearing the encoder's two soldered mounting tabs.
MACRO_OFFSET = .76
MACRO_TAPER = .225
MACRO_CLIP = 6.20
RISE = {"c1": 0.36, "home": 0.36, "thumb_main": 0.03, "thumb_sub": 0.06, "voice": 0.48, "macro": 1.56}
HEM_RELIEF = 0.33


def roof(name):
    return ROOF + (RISE.get(name, 0.0))


def fit(name, key):
    return OWN.get(name, {}).get(key, FIT[key])


def depth(name):
    return 16.5


def span(name):
    """Half extents of the crest, where the shoulder radius begins."""
    r = (MACRO_TAPER if name == "macro" else TAPER) + fit(name, "edge")
    return WIDTH[name] / 2 - r, depth(name) / 2 - r


# V1 cradle. Central radius = span² / (2 × depth × exponent).
BOWL = dict.fromkeys(LETTERS, 1.18)
EXPONENT = 1.38
# Rear wall datum retained from the original support and first-layer tabs.
REAR_SHOULDER = 9.052036043456589
LETTER_LEAN = float(np.degrees(np.arctan(TAPER / (REAR_SHOULDER - 0.85 - LIP - SOFT))))
HOME_BAR = dict(y=-4.10, half=1.35, r=0.62, h=0.34)


def eased(w, k):
    """0 at the centre, 1 at the rim. The slope peaks inside the rim and falls off towards it."""
    return w * (1 + k * (1 - w))


def height(name, x, y):
    if name == "voice":
        u = -x / (WIDTH[name] / 2)
        t = (7.25 - y) / 14.5
        return (
            9.645
            + RISE["voice"]
            - 0.34 * t
            - 1.14 * t * t
            - (0.37 * u + 0.245 * u * u) * np.clip((8.0 - y) / 6.0, 0.0, 1.0)
        )
    a, b = span(name)
    u2, v2 = (x / a) ** 2, (y / b) ** 2
    if name == "macro":
        side = ((y + MACRO_OFFSET) / b) ** 2
        return 8.63 + RISE[name] + .37 * eased(side, .5) + .52 * (abs(x) / a) ** 2 * (1 - .87 * side)
    if name in THUMB:
        t, (one, two, side) = (7.25 - y) / 14.5, fit(name, "slope")
        return 9.61 + RISE[name] + fit(name, "lift") - one * t - two * t * t + side * eased(u2, 0.3)
    z = FLOOR + BOWL[name] * (1 - (np.maximum(0, 1 - u2) * np.maximum(0, 1 - v2)) ** EXPONENT)
    if name == "home":
        bar = HOME_BAR
        run = np.maximum(0, abs(x) - bar["half"])
        z = z + bar["h"] * np.maximum(0, 1 - (run**2 + (y - bar["y"]) ** 2) / bar["r"] ** 2) ** 2
    return z


def voice_outline(inset):
    # Coordinates relative to the switch. The front edge follows the octagonal bezel.
    a, b = -WIDTH["voice"] / 2 + inset, WIDTH["voice"] / 2 - inset
    d = 8.25 - inset
    lim = 15.37 - np.sqrt(2) * inset
    return np.array([[a, -d], [b, -d], [b, lim - b], [lim - d, d], [d - lim, d], [a, lim + a]])


def macro_outline(inset):
    a, d = WIDTH["macro"] / 2 - inset, depth("macro") / 2 - inset
    cut = MACRO_CLIP - (2 - np.sqrt(2)) * inset
    return np.array([[-a, -d], [a, -d], [a, d-cut], [a-cut, d],
                     [cut-a, d], [-a, d-cut]]) - [0., MACRO_OFFSET]


def corners(vertices, r, seg=12, steps=26):
    pts = []
    for i, v in enumerate(vertices):
        pre = vertices[i - 1] - v
        post = vertices[(i + 1) % len(vertices)] - v
        pre /= np.linalg.norm(pre)
        post /= np.linalg.norm(post)
        n = pre + post
        n /= np.linalg.norm(n)
        o = v + r * n / np.sqrt(1 - (n @ pre) ** 2)
        u = np.arctan2(pre[0], -pre[1])
        w = np.arctan2(-post[0], post[1])
        phi = np.linspace(u, u + (w - u) % (np.pi * 2), seg + 1)
        pts.append(o + r * np.c_[np.cos(phi), np.sin(phi)])
    return np.vstack(
        [
            np.vstack([a, np.linspace(a[-1], b[0], steps + 1, endpoint=False)[1:]])
            for a, b in zip(pts, pts[1:] + pts[:1])
        ]
    )


def contour(name, inset, straight=26, arc=12):
    """Rounded rectangle, the same vertex count at every inset."""
    inset += BAR_INSET.get(name, 0.)
    if name == "macro":
        return corners(macro_outline(inset), CORNER-.64*inset, arc, straight)
    if name == "voice":
        return corners(voice_outline(inset), 1.75-.64*inset, arc, straight)[::-1] * [-1, 1]
    r = CORNER - 0.64 * inset
    x, y = WIDTH[name] / 2 - inset - r, depth(name) / 2 - inset - r
    t = np.linspace(0, np.pi / 2, arc + 1)
    right = np.c_[np.full(straight, x + r), np.linspace(0, y, straight, endpoint=False)]
    round_ = np.c_[x + r * np.cos(t), y + r * np.sin(t)]
    back = np.c_[np.linspace(x, 0, straight + 1, endpoint=False)[1:], np.full(straight, y + r)]
    q = np.vstack([right, round_, back])
    half = np.vstack([q, [[0, y + r]], q[:0:-1] * [-1, 1]])
    return np.vstack([half, -half])


def tidy(solid, tolerance=1e-5):
    """Drop collinear and tiny edges.

    Manifold.simplify may restore a removed part when it still knows the faces of the boolean's
    operands (3.x), so they are forgotten first and the volume is compared.
    """
    result = solid.as_original().simplify(tolerance)
    if result.status() != Error.NoError or abs(result.volume() - solid.volume()) > 2e-3:
        raise ValueError(result.status(), result.volume() - solid.volume())
    return result


def skirt_origin(name):
    return LIP + RISE.get(name, 0.) + BAR_LIFT.get(name, 0.)


def hem(name):
    return skirt_origin(name) + (HEM_RELIEF if name == "thumb_main" else 0.0)


def external(name, rings=56):
    levels, edge = [], fit(name, "edge")
    for inset, rise in ((SOFT, 0), (0, SOFT)):
        base = contour(name, inset)
        if visor := fit(name, "visor") * (rise == 0):
            base[:, 1] *= np.where(base[:, 1] < 0, 1 - visor / base[:, 1].min(), 1)
        levels.append(np.c_[base, np.full(len(base), skirt_origin(name) + rise)])
    for t in np.linspace(0, np.pi / 2, 15):
        xy = contour(name, (VOICE_TAPER if name == "voice" else MACRO_TAPER if name == "macro" else TAPER) + edge * (1 - np.cos(t)))
        levels.append(np.c_[xy, height(name, *xy.T) - edge * (1 - np.sin(t))])
    if name == "home":
        # Extra rings would not follow the bar, so refine the whole top instead.
        rings = 110
    for k in range(rings - 1, 0, -1):
        pts = xy * k / rings
        levels.append(np.c_[pts, height(name, *pts.T)])
    n = len(base)
    verts = np.vstack([*levels, [0, 0, skirt_origin(name)], [0, 0, height(name, 0.0, 0.0)]])
    a = np.arange(n * (len(levels) - 1))
    b = a + 1 - (a % n == n - 1) * n
    i = np.arange(n)
    j = (i + 1) % n
    s, top = len(a), np.zeros(n, int) + len(verts) - 1
    faces = np.vstack(
        [np.c_[a, b, b + n], np.c_[a, b + n, a + n], np.c_[j, i, top - 1], np.c_[i + s, j + s, top]]
    )
    if name in LETTERS:
        slope = np.tan(np.radians(LETTER_LEAN))
        extra = np.interp(verts[:, 2], [skirt_origin(name) + SOFT, height(name, 0, 8) - edge],
                          [RISE[name], height(name, 0, 8) - REAR_SHOULDER])
        verts[:, 1] -= slope * extra * np.clip((verts[:, 1] - 7.1) / .5, 0, 1)
        # Narrow only the skirt and outer shoulder to leave room during a tilted stroke.
        verts[:, 0] -= .08 * np.sign(verts[:, 0]) * np.clip((abs(verts[:, 0])-7.1)/.5, 0, 1)
        verts[:, 1] -= np.where(verts[:, 1] > 0, .08 * np.hypot(1, slope), -.11) * np.clip((abs(verts[:, 1])-7.1)/.5, 0, 1)
    return Manifold(Mesh64(verts, faces.astype(np.uint64))).simplify(fit(name, "smooth"))


WALL = 0.845, 0.975  # inset of the cavity at the hem and at the roof: sides and rear
FRONT = 0.775, 1.88  # the same at the front, the last wall of the print: it rises by itself


def cavity(name):
    if name in ("voice", "macro"):

        def level(inset, front, z):
            inset += BAR_INSET[name]
            front += BAR_INSET[name]
            if name == "macro":
                vs = macro_outline(inset)
                vs[:2, 1] = -8.25 - MACRO_OFFSET + front
                pts = corners(vs, .55, 6, 1)
                return np.c_[pts, np.full(len(pts), z + RISE[name])]
            vs = voice_outline(inset)
            vs[:2, 1] = -8.25 + front
            pts = corners(vs, 0.45, 6, 1) * [-1, 1]
            return np.c_[pts, np.full(len(pts), z + RISE["voice"])]

        inside = Manifold.hull_points(np.vstack([
            level(.76, .74, 4.91 + BAR_LIFT[name]), level(.92, 1.36, 7.10)
        ]))
        if name == "voice":
            # Clear the two shoulders under a tilted end without moving the
            # dish, the socket or any of the four breakaway tie pockets.
            for sign in (-1, 1):
                low = g.rect(9.55 * sign, .1, 5.9, 12.2)
                high = g.rect(10.6 * sign, .05, 3., 9.3)
                inside += g.loft(low, roof(name) - .05, high, roof(name) + .54)
        return inside.as_original().simplify(.0002)

    w, d = WIDTH[name] / 2, depth(name) / 2

    def inside(side, front, z):
        r = 0.76 if name in LETTERS else 0.60
        x, y0, y1 = w - side - r, -d + front + 0.05, d - side - r
        t = np.linspace(0, np.pi / 2, 9)
        arc = np.c_[x + r * np.cos(t), y1 + r * np.sin(t)]
        half = np.vstack([[[x + r, y0]], arc])
        return np.c_[np.vstack([half, half[::-1] * [-1, 1]]), np.full(2 * len(half), z)]

    # Both ends go on beyond the hem and the roof side is flat, so that the hull has the two slopes.
    grow = (np.subtract(WALL[1], WALL[0]) / (ROOF - LIP), np.subtract(FRONT[1], FRONT[0]) / (ROOF - LIP))
    low = inside(WALL[0] - 0.05 * grow[0], FRONT[0] - 0.05 * grow[1] - 0.05, LIP - 0.05)
    inside_shell = Manifold.hull_points(np.vstack([low, inside(WALL[1], FRONT[1] - 0.05, ROOF)]))
    return inside_shell.translate((0, 0, RISE[name]))


SEAT = 0.04  # socket depth beyond the switch cross, in the middle
RELIEF = 0.16  # of the arms beyond that depth, where the roads bulge at the edges
TENT = 0.05, 30.0  # flat end and rise of the ceiling of the lateral arm


def stem(name, top):
    """The post. Its rear side, the lowest in the print, is flat: room for the sag above the prop."""
    r = fit(name, "round")
    # Clear the inner guide when the key rocks about the foot of the cross.
    join, end = 5.18, 6.94
    post = Manifold.cylinder(join - POST, r, r, 96).translate((0, 0, POST))
    post += Manifold.cylinder(end - join, r, 2.519, 96).translate((0, 0, join))
    post += Manifold.cylinder(top - end, 2.519, 2.519, 96).translate((0, 0, end))
    for x in (-1, 1):
        post = post.trim_by_plane((x, 0, 0), -fit(name, "cheek"))
    return post.trim_by_plane((0, -1, 0), -fit(name, "flat"))


def slot(name):
    """The cross socket. In the print the lateral arm lies flat, and its ceiling rises to the middle.

    So the ceiling touches the switch cross at the two ends of the arm only; the other three sides of
    the socket hold it over their whole length.
    """
    a = P.stem_slot[0]
    along, floor, ceiling = fit(name, "arms")
    end = TIP + SEAT

    def lateral(x0, x1, wide=0.0):
        return g.rect((x0 + x1) / 2, (floor - ceiling) / 2, x1 - x0, floor + ceiling + 2 * wide)

    cross = lateral(-a / 2, a / 2) + g.rect(0, 0, along, a)
    flat, rise = TENT
    x0, x1 = a / 2 - flat, along / 2 - 0.01
    top = -ceiling - (x0 - x1) * np.tan(np.radians(rise))
    roof = [(x0, 0.01 - ceiling), (x0, -ceiling), (x1, top), (-x1, top), (-x0, -ceiling), (-x0, 0.01 - ceiling)]
    body = g.prism(cross, POST - 0.5, end) + g.prism(g.section(np.array(roof[::-1])), POST - 0.5, end)
    wide, deep = fit(name, "mouth")
    body += g.loft(lateral(-a / 2, a / 2, wide), POST - 0.01, lateral(-a / 2, a / 2), POST + deep)
    body += g.loft(g.rect(0, 0, along + 2 * wide, a), POST - 0.01, g.rect(0, 0, along, a), POST + deep)
    middle, length = (a / 2 + 0.72) / 2, a / 2 - 0.72
    for s in (-1, 1):
        ends = lateral(*sorted((0.72 * s, a / 2 * s))) + g.rect(0, s * middle, along, length)
        body += g.prism(ends, end - 0.1, end + RELIEF)
    return body


@cache
def nominal(name):
    """The cap before the pockets of the ties are cut."""
    body = external(name) - cavity(name)
    result = tidy((stem(name, roof(name) + 0.12) + body) - slot(name), 1e-6)
    if len(result.decompose()) != 1:
        raise ValueError(name, result.status())
    if name == "thumb_main":
        # Shorten both skirts without moving the post, dish or print datum.
        lo = hem(name)
        edge, full = g.section(contour(name, 0.10, straight=1)), g.section(contour(name, 0.0, straight=1))
        keep = (
            g.prism(full, lo + SOFT, 12.0)
            + g.loft(edge, lo, full, lo + SOFT)
            + g.box(-4.0, 4.0, -4.0, 4.0, 1.0, 10.0)
        )
        result = g.weld((result ^ keep).as_original().simplify(1e-5))
    return result


def to_mesh(m):
    mesh = m.to_mesh64()
    return trimesh.Trimesh(mesh.vert_properties, mesh.tri_verts, process=False)


def load_stl(path):
    tm = trimesh.load(path)
    result = Manifold(Mesh64(np.asarray(tm.vertices).copy(), np.array(tm.faces, dtype=np.uint64)))
    if result.status() != Error.NoError or not tm.is_volume:
        raise ValueError(path, result.status())
    return tm, result


ARM = 4.05
CROSSES = (1.27, 1.30, 1.33)
DOWN = P.travel_max + P.sw_stem_tol
RING = 5.50
GAP = P.cap_margin


def require(ok, *details):
    if not ok:
        raise ValueError(*details)
