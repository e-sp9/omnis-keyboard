"""Parametric low-profile keycaps for OMNIS (17 mm pitch, Kailh Choc V2 MX-type stem).

Coordinates are the case A key coordinates: the switch plate top is w = 0, the stem axis is the origin,
+v points away from the typist (towards row 1), +u along the row.  Every cap is first built in this
"use" frame; ``print_pose`` gives the rigid transform into the print frame (bed at z = 0).

Three families are compared against the current cap (``parts.keycap``):

    A  flat, very thin top with a wide 45-degree land and a large edge radius
    B  shallow cylindrical or spherical dish
    C  row-specific sculpt for the 50-degree tent: row 1 tilted towards the home row, home row flat
       and lowest, row 3 with a relieved upper edge (or a slight reverse tilt)

Fixed limits that every family shares (from params.py and the plate):
    rim (skirt bottom)       >= well floor 0.88 + worst stroke 3.60  ->  4.8 (top-down), 4.6 (upright)
    ceiling underside        >= housing top 3.10 + 0.10 + 3.60 + 0.20 margin = 7.00
    roof                     >= 1.20 (1.00 under the engraved ID)
The stem socket keeps the A-5.5.2 / A-5.7.7 post (5.20 mm) and cross (4.15 x 1.32 mm).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np
from manifold3d import CrossSection, Manifold

import common  # noqa: F401  (sets sys.path)
from omnis_a import geom, parts
from omnis_a.layout import Key
from omnis_a.params import DEFAULT as P

# ---- fixed limits ---------------------------------------------------------------------------------
CAP_D = P.cap                                    # 16.5
CAP_W_125 = P.enter_w * P.pitch - (P.pitch - P.cap)  # 20.75
RIM_DOWN = 4.8                                   # same rim as the current cap (gap 0.30 above the bezel)
RIM_UP = 4.6                                     # upright prints put the post tip on the rim plane
CEIL = 7.0                                       # ceiling underside over the housing crown
ROOF = 1.2
ENGRAVE = 0.2
WALL = 0.9
INNER_CHAMFER = 1.0                              # 45-degree fillet between ceiling and skirt (inside)
CAVITY_CORNER = 0.8                              # plan-view radius of the cavity corners
CROWN_HALF = P.sw_crown / 2.0                    # 6.2: the flat housing top ends here
POST_D = P.stem_post                             # 5.20
SLOT = P.stem_slot                               # (4.15, 1.32)
STEM_TOP = P.sw_stem                             # 6.4
SEG = 24                                         # segments per quarter circle in outlines


@dataclass(frozen=True)
class Edge:
    """Top-edge profile seen in a section normal to the edge: 45-degree land of width ``chamfer``
    on the top face, then an arc of radius ``arc`` that turns to the vertical skirt."""
    chamfer: float
    arc: float

    @property
    def inset_top(self) -> float:
        return self.arc * (1 - math.cos(math.radians(45))) + self.chamfer

    @property
    def depth(self) -> float:
        return self.chamfer + self.arc * math.sin(math.radians(45))

    def inset(self, y: float) -> float:
        """Horizontal inset of the outer surface at depth y (<= 0) below the top plane."""
        c, r = self.chamfer, self.arc
        if y >= -c:
            return self.inset_top + y               # 45-degree land
        yc = -self.depth
        if y <= yc:
            return 0.0
        s = (y - yc) / r
        return r - r * math.sqrt(max(0.0, 1 - s * s))

    def levels(self) -> list[float]:
        c, r = self.chamfer, self.arc
        out = [0.0, -c]
        for b in np.linspace(45, 0, 10)[1:]:
            out.append(-self.depth + r * math.sin(math.radians(b)))
        return out


@dataclass(frozen=True)
class Spec:
    family: str                 # "A" | "B" | "C"
    row: str                    # "R1" | "R2" | "R3" | "T"
    orient: str = "down"        # "down" (top face on the bed) | "up" (rim on the bed)
    homing: str | None = None   # None | "bar" | "dot" | "dimple"
    code: str = ""              # ID engraved on the ceiling underside
    width: float = CAP_D
    tilt: float = 0.0           # top tilt in degrees; + raises the +v (row 1 side) edge
    corner: float = 2.2         # plan-view corner radius at the rim
    edge: Edge = Edge(0.4, 1.0)
    relief: tuple = ()          # (side, Edge) pairs with a larger profile: side in "front","back"
    top: float | None = None    # top height at the key centre (defaults from roof and tilt)
    dish: str | None = None     # None | "cyl" | "sph"
    dish_depth: float = 0.0
    dish_land: float = 0.35     # flat land kept between the dish edge and the 45-degree land
    homing_v: float = -1.5      # homing centre (v), from finger.py
    slot: tuple = SLOT
    post_d: float = POST_D

    @property
    def rim(self) -> float:
        return RIM_DOWN if self.orient == "down" else RIM_UP

    @property
    def tip(self) -> float:
        """Post tip.  Upright prints need the tip on the rim plane (no support)."""
        return STEM_TOP - P.stem_depth if self.orient == "down" else self.rim

    @property
    def engagement(self) -> float:
        return STEM_TOP - self.tip

    @property
    def top_centre(self) -> float:
        if self.top is not None:
            return self.top
        t = math.radians(abs(self.tilt))
        base = CEIL + ROOF / math.cos(t) + CROWN_HALF * math.tan(t)
        return base + self.dish_depth

    @property
    def normal(self) -> np.ndarray:
        t = math.radians(self.tilt)
        return np.array([0.0, -math.sin(t), math.cos(t)])

    def ceil_z(self, u: float, v: float) -> float:
        t = math.radians(self.tilt)
        return self.top_centre - self.dish_depth - ROOF / math.cos(t) + v * math.tan(t)


# ---- convex hull ---------------------------------------------------------------------------------

def hull(points) -> Manifold:
    """Convex hull through Qhull, with every facet oriented outwards.

    Manifold.hull_points (QuickHull) returned wrong hulls for coplanar-rich point sets in case A, and the
    exact fallback in geom.point_hull is too slow for the ~1000 outline points used here.
    """
    from manifold3d import Mesh
    from scipy.spatial import ConvexHull

    pts = np.unique(np.round(np.asarray(points, dtype=float), 9), axis=0)
    h = ConvexHull(pts, qhull_options="Qt")
    used = np.unique(h.simplices)
    remap = -np.ones(len(pts), dtype=np.int64)
    remap[used] = np.arange(len(used))
    tri = h.simplices.copy()
    v = pts[used]
    for k, (a, b, c) in enumerate(tri):
        n = np.cross(pts[b] - pts[a], pts[c] - pts[a])
        if n @ h.equations[k, :3] < 0:
            tri[k] = (a, c, b)
    m = Manifold(Mesh(vert_properties=v.astype(np.float32), tri_verts=remap[tri].astype(np.uint32)))
    if m.is_empty():
        raise RuntimeError("convex hull failed")
    return m


# ---- outlines -----------------------------------------------------------------------------------

def _rrect(x0: float, x1: float, y0: float, y1: float, radii) -> np.ndarray:
    """Convex rounded rectangle with one radius per corner (ccw from lower-left), as points."""
    pts = []
    corners = ((x0, y0, 180.0), (x1, y0, 270.0), (x1, y1, 0.0), (x0, y1, 90.0))
    for (cx, cy, a0), r in zip(corners, radii):
        r = max(0.05, min(r, (x1 - x0) / 2 - 1e-3, (y1 - y0) / 2 - 1e-3))
        sx = 1 if cx == x1 else -1
        sy = 1 if cy == y1 else -1
        ox, oy = cx - sx * r, cy - sy * r
        for a in np.linspace(a0, a0 + 90.0, SEG + 1):
            pts.append((ox + r * math.cos(math.radians(a)), oy + r * math.sin(math.radians(a))))
    return np.array(pts)


def _level(spec: Spec, y: float, outer: bool = True) -> np.ndarray:
    """Outline of the outer surface at depth y below the top plane, in the top-plane frame."""
    half_w, half_d = spec.width / 2, CAP_D / 2
    prof = {"front": spec.edge, "back": spec.edge, "left": spec.edge, "right": spec.edge}
    for side, e in spec.relief:
        prof[side] = e
    s = {k: e.inset(y) for k, e in prof.items()}
    x0, x1 = -half_w + s["left"], half_w - s["right"]
    y0, y1 = -half_d + s["front"], half_d - s["back"]
    r = spec.corner
    radii = (r - max(s["left"], s["front"]), r - max(s["right"], s["front"]),
             r - max(s["right"], s["back"]), r - max(s["left"], s["back"]))
    return _rrect(x0, x1, y0, y1, [max(0.3, q) for q in radii])


def _frame(spec: Spec):
    t = math.radians(spec.tilt)
    origin = np.array([0.0, 0.0, spec.top_centre])
    eu = np.array([1.0, 0.0, 0.0])
    ev = np.array([0.0, math.cos(t), math.sin(t)])
    n = np.array([0.0, -math.sin(t), math.cos(t)])
    return origin, eu, ev, n


def _to_use(spec: Spec, pts2: np.ndarray, depth: float) -> np.ndarray:
    o, eu, ev, n = _frame(spec)
    return o + pts2[:, :1] * eu + pts2[:, 1:2] * ev + depth * n


def footprint(spec: Spec) -> CrossSection:
    r = spec.corner
    return CrossSection([_rrect(-spec.width / 2, spec.width / 2, -CAP_D / 2, CAP_D / 2, (r, r, r, r))])


def outer_body(spec: Spec) -> Manifold:
    depths = sorted({round(y, 6) for e in [spec.edge, *[e for _s, e in spec.relief]] for y in e.levels()},
                    reverse=True)
    pts = [_to_use(spec, _level(spec, y), y) for y in depths]
    # The skirt continues straight below the deepest edge level down to the rim.
    deep = -max(e.depth for e in [spec.edge, *[e for _s, e in spec.relief]]) - 3.0
    pts.append(_to_use(spec, _level(spec, deep), deep))
    rim = _level(spec, -99.0)
    pts.append(np.column_stack([rim, np.full(len(rim), spec.rim - 0.5)]))
    shell_ = hull(np.vstack(pts))
    prism = geom.prism(footprint(spec), spec.rim, spec.top_centre + 5.0)
    return shell_ ^ prism


def cavity(spec: Spec) -> Manifold:
    """Inside of the skirt: straight walls, a ceiling parallel to the top, 45-degree inner fillet."""
    t = math.radians(spec.tilt)
    w, d = spec.width / 2 - WALL, CAP_D / 2 - WALL
    # The housing body is square (13.95 mm, sharp corners) and the cavity is only 0.375 mm wider per side,
    # so the cavity corners must stay tight whatever the outer radius: (7.35 - r)*sqrt2 + r >= 6.975*sqrt2
    # needs r <= 1.28 mm.  0.8 mm leaves 0.20 mm at the corners (the current cap has 0.7 mm).
    r_in = min(CAVITY_CORNER, spec.corner - WALL)
    c = INNER_CHAMFER
    low = _rrect(-w, w, -d, d, (r_in,) * 4)
    mid = low
    top = _rrect(-w + c, w - c, -d + c, d - c, (max(0.3, r_in - c),) * 4)
    pts = [np.column_stack([low, np.full(len(low), spec.rim - 1.0)])]
    for poly, drop in ((mid, c), (top, 0.0)):
        z = np.array([spec.ceil_z(x, y) - drop / math.cos(t) for x, y in poly])
        pts.append(np.column_stack([poly, z]))
    return hull(np.vstack(pts))


def socket(spec: Spec) -> Manifold:
    a, b = spec.slot
    tip = spec.tip
    reach = spec.ceil_z(0, 0) + 0.4 + 3.0 * math.tan(math.radians(abs(spec.tilt)))
    post = Manifold.cylinder(reach - tip, spec.post_d / 2, spec.post_d / 2, 64).translate((0, 0, tip))
    cut = geom.box(-a / 2, a / 2, -b / 2, b / 2, tip - 1.0, STEM_TOP)
    cut += geom.box(-b / 2, b / 2, -a / 2, a / 2, tip - 1.0, STEM_TOP)
    return post - cut


def _dish_cutter(spec: Spec) -> Manifold | None:
    if not spec.dish or spec.dish_depth <= 0:
        return None
    d = spec.dish_depth
    top = spec.top_centre                       # rim of the dish (top plane)
    flat_w = spec.width / 2 - spec.edge.inset_top - spec.dish_land
    flat_d = CAP_D / 2 - spec.edge.inset_top - spec.dish_land
    if spec.dish == "cyl":
        a = flat_w
        r = (a * a + d * d) / (2 * d)
        cyl = Manifold.cylinder(40.0, r, r, 720, center=True).rotate((90.0, 0.0, 0.0))
        return cyl.translate((0.0, 0.0, top - d + r))
    a = min(flat_w, flat_d)
    r = (a * a + d * d) / (2 * d)
    sph = Manifold.sphere(r, 360)
    sx = flat_w / a
    sy = flat_d / a
    return sph.scale((sx, sy, 1.0)).translate((0.0, 0.0, top - d + r))


def surface_z(spec: Spec, u: float, v: float) -> float:
    """Top surface height (dish included), used to seat the homing features."""
    z = spec.top_centre + v * math.tan(math.radians(spec.tilt))
    if not spec.dish or spec.dish_depth <= 0:
        return z
    d = spec.dish_depth
    flat_w = spec.width / 2 - spec.edge.inset_top - spec.dish_land
    flat_d = CAP_D / 2 - spec.edge.inset_top - spec.dish_land
    if spec.dish == "cyl":
        a = flat_w
        r = (a * a + d * d) / (2 * d)
        return min(z, spec.top_centre - d + r - math.sqrt(max(0.0, r * r - u * u)))
    a = min(flat_w, flat_d)
    r = (a * a + d * d) / (2 * d)
    q = (u * a / flat_w) ** 2 + (v * a / flat_d) ** 2
    return min(z, spec.top_centre - d + r - math.sqrt(max(0.0, r * r - q)))


# ---- homing -----------------------------------------------------------------------------------------
BAR = dict(length=5.0, width=1.0, height=0.4, top_length=4.2, top_width=0.5)
DOT = dict(d=1.6, height=0.4, top_d=0.9)
DIMPLE = dict(d=3.0, depth=0.4, floor_d=2.2)


def _stadium(length: float, width: float, cx: float, cy: float) -> np.ndarray:
    r = width / 2
    pts = []
    for sx, a0 in ((1, -90.0), (-1, 90.0)):
        for a in np.linspace(a0, a0 + 180.0, 2 * SEG + 1):
            pts.append((cx + sx * (length / 2 - r) + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a))))
    return np.array(pts)


def _disc(d: float, cx: float, cy: float, n: int = 96) -> np.ndarray:
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.column_stack([cx + d / 2 * np.cos(a), cy + d / 2 * np.sin(a)])


def homing_feature(spec: Spec) -> tuple[str, Manifold] | None:
    if spec.homing is None:
        return None
    v = spec.homing_v
    z = surface_z(spec, 0.0, v)
    if spec.homing == "bar":
        lo = _stadium(BAR["length"], BAR["width"], 0.0, v)
        hi = _stadium(BAR["top_length"], BAR["top_width"], 0.0, v)
        h = BAR["height"]
    elif spec.homing == "dot":
        lo, hi, h = _disc(DOT["d"], 0.0, v), _disc(DOT["top_d"], 0.0, v), DOT["height"]
    else:
        top = _disc(DIMPLE["d"], 0.0, v)
        floor = _disc(DIMPLE["floor_d"], 0.0, v)
        h = DIMPLE["depth"]
        pts = np.vstack([np.column_stack([top, np.full(len(top), z + 0.3)]),
                         np.column_stack([top, np.full(len(top), z)]),
                         np.column_stack([floor, np.full(len(floor), z - h)])])
        return "cut", hull(pts)
    bump = hull(np.vstack([np.column_stack([lo, np.full(len(lo), z - 0.3)]),
                                      np.column_stack([lo, np.full(len(lo), z)]),
                                      np.column_stack([hi, np.full(len(hi), z + h)])]))
    return "add", bump


# ---- 7-segment ID -------------------------------------------------------------------------------------
SEGS = {"0": "abcdef", "1": "bc", "2": "abged", "3": "abgcd", "4": "fgbc", "5": "afgcd", "6": "afgedc",
        "7": "abc", "8": "abcdefg", "9": "abcdfg", "A": "abcefg", "b": "cdefg", "C": "adef", "d": "bcdeg",
        "E": "adefg", "F": "aefg", "H": "bcefg", "L": "def", "P": "abefg", "U": "bcdef", "t": "defg",
        "n": "ceg", "o": "cdeg", "r": "eg", "-": "g"}
GLYPH = (2.0, 3.2, 0.62, 0.6)    # width, height, stroke, gap


# Stencil gaps: every closed loop of a glyph is opened at one joint, so the ceiling inside a loop stays
# joined to the rest (an upright cap bridges its ceiling; an enclosed patch would print as a floating island).
STENCIL = {"0": {"a": "left"}, "6": {"d": "left"}, "8": {"a": "left", "d": "left"}, "9": {"a": "left"},
           "A": {"a": "left"}, "b": {"d": "left"}, "d": {"d": "right"}, "P": {"a": "left"}, "o": {"d": "left"}}
STENCIL_GAP = 0.65


def glyph_boxes(text: str) -> list[tuple[float, float, float, float]]:
    """(x0, x1, y0, y1) of every segment; text centred on x = 0, baseline y = 0."""
    w, h, s, gap = GLYPH
    total = len(text) * w + (len(text) - 1) * gap
    x = -total / 2
    boxes = []
    for ch in text:
        seg = {"a": (0, w, h - s, h), "b": (w - s, w, h / 2, h), "c": (w - s, w, 0, h / 2),
               "d": (0, w, 0, s), "e": (0, s, 0, h / 2), "f": (0, s, h / 2, h), "g": (0, w, h / 2 - s / 2, h / 2 + s / 2)}
        cuts = STENCIL.get(ch, {})
        for name in SEGS[ch]:
            x0, x1, y0, y1 = seg[name]
            end = cuts.get(name)
            if end == "left":
                x0 = s + STENCIL_GAP
            elif end == "right":
                x1 = w - s - STENCIL_GAP
            boxes.append((x + x0, x + x1, y0, y1))
        x += w + gap
    return boxes


def glyphs(text: str) -> CrossSection:
    return geom.union_all(geom.rect((a + b) / 2, (c + d) / 2, b - a, d - c) for a, b, c, d in glyph_boxes(text))


ID_V = 4.7     # centre of the engraved code in v (post edge 2.6, inner fillet starts at 6.35)


def id_cutter(spec: Spec) -> Manifold | None:
    """Recess the code 0.2 mm into the ceiling.  It reads correctly with the cap turned over front to back
    (text x -> +u, text up -> -v) and sits behind the post, clear of the inner fillet."""
    if not spec.code:
        return None
    _w, h, _s, _g = GLYPH
    t = math.radians(spec.tilt)
    cutters = []
    for x0, x1, y0, y1 in glyph_boxes(spec.code):
        poly = np.array([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
        uv = np.column_stack([poly[:, 0], ID_V - (poly[:, 1] - h / 2)])
        z0 = np.array([spec.ceil_z(u, v) for u, v in uv])
        n = np.array([0.0, -math.sin(t), math.cos(t)])
        lo = np.column_stack([uv, z0]) - 0.3 * n
        hi = np.column_stack([uv, z0]) + ENGRAVE * n
        cutters.append(hull(np.vstack([lo, hi])))
    return geom.union_all(cutters)


# ---- assembly ---------------------------------------------------------------------------------------

def build(spec: Spec) -> Manifold:
    if spec.orient == "down" and spec.homing in ("bar", "dot"):
        raise ValueError("a raised homing bump cannot be printed with the top face on the bed")
    body = outer_body(spec)
    dish = _dish_cutter(spec)
    if dish is not None:
        body -= dish
    cap = body - cavity(spec)
    cap += socket(spec) ^ geom.prism(footprint(spec), spec.tip - 0.01, spec.top_centre + 5.0)
    cap -= _socket_clear(spec)
    feat = homing_feature(spec)
    if feat is not None:
        kind, m = feat
        cap = cap + m if kind == "add" else cap - m
    cut = id_cutter(spec)
    if cut is not None:
        cap -= cut
    return geom.weld(cap)


def _socket_clear(spec: Spec) -> Manifold:
    a, b = spec.slot
    tip = spec.tip
    cut = geom.box(-a / 2, a / 2, -b / 2, b / 2, tip - 1.0, STEM_TOP)
    cut += geom.box(-b / 2, b / 2, -a / 2, a / 2, tip - 1.0, STEM_TOP)
    return cut


def current(width: float = CAP_D) -> Manifold:
    """The current main-branch cap (keycap_1u / keycap_enter) in the use frame."""
    key = Key("ref", "thumb" if width > CAP_D else "alpha", 0.0, 0.0, cap_w=width, cap_d=CAP_D)
    return parts.keycap(P, key)


CURRENT_TOP = P.cap_top
CURRENT_RIM = P.cap_skirt


# ---- print pose -------------------------------------------------------------------------------------

def print_matrix(spec: Spec) -> np.ndarray:
    """4x4 transform from the use frame to the print frame (before centring on the bed)."""
    m = np.eye(4)
    if spec.orient == "up":
        m[2, 3] = -spec.rim
        return m
    r = geom.rot_x(180.0 - spec.tilt)
    m[:3, :3] = r
    o = np.array([0.0, 0.0, spec.top_centre])
    m[:3, 3] = -r @ o
    return m


def to_print(spec: Spec, cap: Manifold) -> tuple[Manifold, np.ndarray]:
    m = print_matrix(spec)
    moved = cap.transform(m[:3, :])
    x0, y0, z0, x1, y1, _z1 = moved.bounding_box()
    shift = np.eye(4)
    shift[:3, 3] = (-(x0 + x1) / 2, -(y0 + y1) / 2, -z0)
    full = shift @ m
    return cap.transform(full[:3, :]), full


def placed(cap: Manifold, key: Key, press: float = 0.0) -> Manifold:
    return parts.place_on_key(P, key, cap, press)


# ---- the three families ------------------------------------------------------------------------------
EDGE_A = Edge(0.6, 2.0)
EDGE_B = Edge(0.4, 1.2)
EDGE_C = Edge(0.4, 1.0)
RELIEF_C = Edge(1.0, 2.6)


def family(name: str, row: str, **kw) -> Spec:
    width = CAP_W_125 if row == "T" else CAP_D
    if name == "A":
        base = Spec("A", row, width=width, corner=3.0, edge=EDGE_A)
    elif name == "B":
        base = Spec("B", row, orient="up", width=width, corner=2.4, edge=EDGE_B, dish="cyl", dish_depth=0.5)
    elif name == "C":
        base = Spec("C", row, width=width, corner=2.2, edge=EDGE_C)
    else:
        raise ValueError(name)
    return replace(base, **kw)
