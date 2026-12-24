"""Keycap solids in switch-seat coordinates (mm). +Y faces the distant row, Z = 0 is the switch seat."""

from functools import cache
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Error, Manifold, Mesh64
from omnis_a import geom as g
from .params import DEFAULT as P

ROOT = Path(__file__).resolve().parents[1]
WIDTH = {
    "c1": 16.5,
    "home": 16.5,
    "thumb_main": 20.66,  # 1.25u less 0.09, so that its corners meet the layers like those of a 1u key
    "thumb_sub": 16.5,
    "click": 29.25,
    "voice": 14.0,
}
THUMB = ("thumb_main", "thumb_sub")

FILES = {k: "keycap_" + ("1u" if k == "c1" else k) for k in WIDTH}
KINDS = {v: k for k, v in FILES.items()} | {"cap_fit_test": "c1"}


def kind(key):
    if key.name == "click1":
        return "c1"
    if key.name in ("click", "click2"):
        return "click"
    if key.kind == "alpha":
        return "home" if key.name == "c3r1" else "c1"
    if key.kind == "voice":
        return "voice"
    if key.kind == "thumb":
        return "thumb_main" if key.name in ("space", "enter") else "thumb_sub"
    raise ValueError(key)


LIP = 4.96  # skirt hem
ROOF = 7.10  # underside of the top
TIP = P.sw_stem  # the switch cross ends here
POST = TIP - P.stem_depth
TAPER = 0.34
CORNER = 1.75
SOFT = 0.20  # 45-degree break on the outside of the hem
FLOOR = 8.22  # lowest point of the letter dishes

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
    "sink": 0.0,  # depth of the rear wall below the bed, for a rim that is not straight
}
OWN = {
    "c1": {"round": 2.600, "edge": 0.85, "flat": 2.49},
    "home": {"round": 2.600, "edge": 0.85, "flat": 2.49},
    "click": {"cheek": 2.587},  # a road there is wider than the wall
    "thumb_main": {"visor": 0.14, "edge": 0.814, "lift": 0.012, "flat": 2.54, "mouth": (0, 0.1), "arms": (1.325, 0.710, 0.670)},
    "voice": {"sink": 0.08, "arms": (1.355, 0.710, 0.672), "flat": 2.50},
    "thumb_sub": {"edge": 0.815, "lift": 0.014, "flat": 2.54, "mouth": (0, 0.1), "arms": (1.325, 0.710, 0.670)},
}


def fit(name, key):
    return OWN.get(name, {}).get(key, FIT[key])


def depth(name):
    return 14.0 if name == "voice" else 16.5


def span(name):
    """Half extents of the crest, where the shoulder radius begins."""
    r = TAPER + fit(name, "edge")
    return WIDTH[name] / 2 - r, depth(name) / 2 - r


# Dish depth at the middle of a side, and how much of the slope is moved from the rim to the finger.
BOWL = {"c1": 0.76, "home": 0.76, "click": 0.76, "voice": 0.56}
EASE = 0.50
SQUIRCLE = 0.80
HOME_BAR = dict(y=-4.10, half=1.35, r=0.62, h=0.34)


def dish_floor(name):
    return 8.36 if name == "voice" else FLOOR


def eased(w, k):
    """0 at the centre, 1 at the rim. The slope peaks inside the rim and falls off towards it."""
    return w * (1 + k * (1 - w))


def height(name, x, y):
    a, b = span(name)
    u2, v2 = (x / a) ** 2, (y / b) ** 2
    if name in THUMB:
        t, (one, two, side) = (7.25 - y) / 14.5, fit(name, "slope")
        return 9.61 + fit(name, "lift") - one * t - two * t * t + side * eased(u2, 0.3)
    z = dish_floor(name) + fit(name, "lift") + BOWL[name] * eased(u2 + v2 - SQUIRCLE * u2 * v2, EASE)
    if name == "home":
        bar = HOME_BAR
        run = np.maximum(0, abs(x) - bar["half"])
        z = z + bar["h"] * np.maximum(0, 1 - (run**2 + (y - bar["y"]) ** 2) / bar["r"] ** 2) ** 2
    return z


def contour(name, inset, straight=26, arc=12):
    """Rounded rectangle, the same vertex count at every inset."""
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


def hem(name):
    return ROOF if name == "voice" else LIP


def external(name, rings=56):
    levels, edge = [], fit(name, "edge")
    for inset, rise in ((SOFT, 0), (0, SOFT)):
        base = contour(name, inset)
        if visor := fit(name, "visor") * (rise == 0):
            base[:, 1] *= np.where(base[:, 1] < 0, 1 - visor / base[:, 1].min(), 1)
        levels.append(np.c_[base, np.full(len(base), hem(name) + rise)])
    for t in np.linspace(0, np.pi / 2, 15):
        xy = contour(name, TAPER + edge * (1 - np.cos(t)))
        levels.append(np.c_[xy, height(name, *xy.T) - edge * (1 - np.sin(t))])
    if name == "home":
        # Extra rings would not follow the bar, so refine the whole top instead.
        rings = 110
    for k in range(rings - 1, 0, -1):
        pts = xy * k / rings
        levels.append(np.c_[pts, height(name, *pts.T)])
    n = len(base)
    verts = np.vstack([*levels, [0, 0, hem(name)], [0, 0, height(name, 0.0, 0.0)]])
    a = np.arange(n * (len(levels) - 1))
    b = a + 1 - (a % n == n - 1) * n
    i = np.arange(n)
    j = (i + 1) % n
    s, top = len(a), np.zeros(n, int) + len(verts) - 1
    faces = np.vstack(
        [np.c_[a, b, b + n], np.c_[a, b + n, a + n], np.c_[j, i, top - 1], np.c_[i + s, j + s, top]]
    )
    return Manifold(Mesh64(verts, faces.astype(np.uint64))).simplify(fit(name, "smooth"))


WALL = 0.845, 0.975  # inset of the cavity at the hem and at the roof: sides and rear
FRONT = 0.775, 1.88  # the same at the front, the last wall of the print: it rises by itself


def cavity(name):
    w, d = WIDTH[name] / 2, depth(name) / 2

    def inside(side, front, z, r=0.60):
        x, y0, y1 = w - side - r, -d + front + 0.05, d - side - r
        t = np.linspace(0, np.pi / 2, 9)
        arc = np.c_[x + r * np.cos(t), y1 + r * np.sin(t)]
        half = np.vstack([[[x + r, y0]], arc])
        return np.c_[np.vstack([half, half[::-1] * [-1, 1]]), np.full(2 * len(half), z)]

    # Both ends go on beyond the hem and the roof side is flat, so that the hull has the two slopes.
    grow = (np.subtract(WALL[1], WALL[0]) / (ROOF - LIP), np.subtract(FRONT[1], FRONT[0]) / (ROOF - LIP))
    low = inside(WALL[0] - 0.05 * grow[0], FRONT[0] - 0.05 * grow[1] - 0.05, LIP - 0.05)
    return Manifold.hull_points(np.vstack([low, inside(WALL[1], FRONT[1] - 0.05, ROOF)]))


DOT = dict(radius=0.88, sphere=1.90)


def marks(name):
    """One shallow dimple in the roof, on the far side of the socket."""
    r, big = DOT["radius"], DOT["sphere"]
    ball = Manifold.sphere(big, 96).translate((0, 0, ROOF - np.sqrt(big * big - r * r)))
    return ball.translate((0, 4.9, 0))


SEAT = 0.04  # socket depth beyond the switch cross, in the middle
RELIEF = 0.16  # of the arms beyond that depth, where the roads bulge at the edges
TENT = 0.05, 30.0  # flat end and rise of the ceiling of the lateral arm


def stem(name, top):
    """The post. Its rear side, the lowest in the print, is flat: room for the sag above the prop."""
    r = fit(name, "round")
    post = Manifold.cylinder(top - POST, r, r, 96).translate((0, 0, POST))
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
    if name == "voice":
        # Leave 8 µm more stock at the two rear corners of the lateral arm.
        # This keeps a continuous perimeter without changing the radius or the seat.
        for sign in (-1, 1):
            cheek = g.rect(sign * (a / 2 + 0.5 - 0.008), 0.9, 1.0, 1.0)
            body -= g.prism(cheek, POST - 1, TIP + 1)
    return body


@cache
def nominal(name):
    """The cap before the pockets of the ties are cut."""
    body = external(name)
    if name != "voice":
        body -= cavity(name)
    body -= marks(name)
    result = tidy((stem(name, ROOF + 0.12) + body) - slot(name), 1e-6)
    if len(result.decompose()) != 1:
        raise ValueError(name, result.status())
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
