"""Optional 40-key storage tray. Millimetres, rear at +Y, print face at Z=0."""

import math
from dataclasses import dataclass

import numpy as np
import shapely as sh
from shapely import affinity
from manifold3d import CrossSection, Manifold, OpType

from omnis_case import geom as g, keycaps as kc

PART = "keycap_tray"
PROJECT = "07_keycap_tray"
FIT = "keycap_tray_fit_test"
PITCH, RIM = 18.20, .90
DECK, WEB = 2.88, 1.60
JOINT, MAIN = .20, .80  # half widths at the bottom of the V
CLIP, CUT, FOOT = 1.60, 8., .32
LAYER, ENGRAVE = .16, .48
TEXT_H, TEXT_W, STROKE = 2.22, 1.75, .48
DOT = .90

# Select a tested vertical arm width here. The horizontal arm is 0.02 wider.
STEPS = (1.24, 1.26, 1.28)
WIDTH = 1.28
FIT_DECK = .96
FIT_PITCH = 22.
SHOULDER, ROOT = 3.10, 4.22  # radii
RISE = round(ROOT - SHOULDER, 2)
SEAT = DECK + RISE
LENGTH, LEAD = 2.56, .32
SPAN = 3.84


@dataclass(frozen=True)
class Seat:
    kind: str
    x: float
    y: float
    cell: tuple
    wide: str = ""
    label: str = ""
    below: str = ""
    turn: int = 0

    def place(self, solid, z=0):
        return solid.rotate((0, 0, self.turn)).translate((self.x, self.y, z))

    def cap(self, solid):
        return self.place(solid, SEAT - solid.bounding_box()[2])


def seats():
    p = PITCH

    def rows(y):
        return y - p / 2, y + p / 2

    for r in range(5):
        y = (3 - r) * p
        for c in range(6):
            x = (c - 2.5) * p
            home = {1: "F", 4: "J"}.get(c, "") if r == 2 else ""
            wide = {2: "E", 3: "W"}.get(c, "") + ("S" if r == 4 else "")
            yield Seat("home" if home else "c1", x, y, (*rows(x), *rows(y)), wide, home)

    # Share the space between the two outer thumbs equally around Voice and the main thumbs.
    y6, y7, edge = -2 * p, -3 * p, 2 * p
    voice = kc.WIDTH["voice"] / 2
    gap = (2.5 * p - kc.WIDTH["thumb_sub"] / 2 - voice - kc.WIDTH["thumb_main"]) / 2
    split = voice + gap / 2
    main = voice + gap + kc.WIDTH["thumb_main"] / 2
    for sign, word, key, number in ((-1, "LEFT", "SPACE", "1"), (1, "RIGHT", "ENTER", "2")):
        inner, outer = ("E", "W") if sign < 0 else ("W", "E")

        def cell(a, b, y):
            return *sorted((sign * a, sign * b)), *rows(y)

        x = sign * 2.5 * p
        yield Seat("thumb_sub", x, y6, cell(edge, 3*p, y6), "N", "THUMB", word)
        yield Seat("thumb_sub", x, y7, cell(edge, 3*p, y7), inner, "THUMB")
        yield Seat("thumb_main", sign * main, y6, cell(split, edge, y6), "NS" + inner, key)
        yield Seat("c1", sign * 1.5 * p, y7, cell(p, edge, y7), "N" + outer, "CLICK", number)
    yield Seat("voice", 0, y6, (-split, split, *rows(y6)), "NEW", "VOICE")
    yield Seat("macro", 0, y7 - kc.MACRO_OFFSET, (-p, p, *rows(y7)), label="MACRO", turn=180)


def positions(fit):
    if fit:
        return [((i - 1) * FIT_PITCH, 1.9, width) for i, width in enumerate(STEPS)]
    return [(s.x, s.y, WIDTH) for s in seats()]


def post(width, deck):
    """The socket rests on a flat annulus above a 45° pedestal."""
    seat = deck + RISE
    top = seat + LENGTH
    body = Manifold.cylinder(RISE, ROOT, SHOULDER, 64).translate((0, 0, deck))
    for x, y in ((width, SPAN), (SPAN, width + .02)):
        # Centre the horizontal arm between the two unequal socket walls.
        base = g.rect(0, .02, x, y)
        tip = g.rect(0, .02, x - (.48 if x == SPAN else .24), y - (.48 if y == SPAN else .24))
        body += g.prism(base, seat, top - LEAD) + g.loft(base, top - LEAD, tip, top)
    return body


# ---- text: single-stroke capitals on a 1 x 1 box, open where a counter would be too small ---
GLYPH = {
    "A": [[(0, 0), (0, .62), (.28, 1), (.72, 1), (1, .62), (1, 0)], [(0, .36), (1, .36)]],
    "B": [[(0, 0), (0, 1), (.74, 1), (.95, .86), (.95, .66), (.74, .52), (0, .52)], [(.74, .52), (1, .36), (1, .16), (.78, 0), (0, 0)]],
    "C": [[(1, .82), (.76, 1), (.24, 1), (0, .8), (0, .2), (.24, 0), (.76, 0), (1, .18)]],
    "E": [[(1, 1), (0, 1), (0, 0), (1, 0)], [(0, .5), (.8, .5)]],
    "F": [[(1, 1), (0, 1), (0, 0)], [(0, .5), (.8, .5)]],
    "G": [[(1, .82), (.76, 1), (.24, 1), (0, .8), (0, .2), (.24, 0), (.76, 0), (1, .2), (1, .46), (.58, .46)]],
    "H": [[(0, 0), (0, 1)], [(1, 0), (1, 1)], [(0, .5), (1, .5)]],
    "I": [[(0, 0), (0, 1)]],
    "J": [[(1, 1), (1, .2), (.76, 0), (.24, 0), (0, .2), (0, .34)]],
    "K": [[(0, 0), (0, 1)], [(1, 1), (0, .44)], [(.3, .61), (1, 0)]],
    "L": [[(0, 1), (0, 0), (1, 0)]],
    "M": [[(0, 0), (0, 1), (.5, .42), (1, 1), (1, 0)]],
    "N": [[(0, 0), (0, 1), (1, 0), (1, 1)]],
    "O": [[(.26, 0), (0, .2), (0, .8), (.26, 1), (.74, 1), (1, .8), (1, .2), (.74, 0), (.26, 0)]],
    "P": [[(0, 0), (0, 1), (.74, 1), (1, .84), (1, .6), (.74, .44), (0, .44)]],
    "R": [[(0, 0), (0, 1), (.74, 1), (1, .84), (1, .6), (.74, .44), (0, .44)], [(.5, .44), (1, 0)]],
    "S": [[(1, .84), (.76, 1), (.24, 1), (0, .84), (0, .66), (.24, .53), (.76, .47), (1, .34), (1, .16), (.76, 0), (.24, 0), (0, .16)]],
    "T": [[(0, 1), (1, 1)], [(.5, 1), (.5, 0)]],
    "U": [[(0, 1), (0, .2), (.26, 0), (.74, 0), (1, .2), (1, 1)]],
    "V": [[(0, 1), (.5, 0), (1, 1)]],
    "1": [[(0, .78), (.5, 1), (.5, 0)], [(0, 0), (1, 0)]],
    "8": [[(.22, .5), (0, .65), (0, .85), (.22, 1), (.78, 1), (1, .85), (1, .65), (.78, .5), (.22, .5), (0, .35), (0, .15), (.22, 0), (.78, 0), (1, .15), (1, .35), (.78, .5)]],
    "2": [[(0, .82), (.24, 1), (.76, 1), (1, .82), (1, .62), (0, 0), (1, 0)]],
    "4": [[(.77, 0), (.77, .69)], [(.32, 1), (0, .32), (1, .32)]],
    "6": [[(.95, .95), (.7, 1), (.26, .95), (0, .7), (0, .2), (.26, 0), (.74, 0), (1, .2), (1, .38), (.74, .52), (0, .52)]],
}
NARROW = {"I": .0, "1": .62, "M": 1.34, "N": 1.45}


def text(word, x, y, h=TEXT_H, w=TEXT_W, stroke=STROKE, space=0.62):
    """Centred at (x, y). Mitred strokes, so that every edge is a clean line for a 0.4 mm nozzle."""
    lines, dots, at = [], [], 0.0
    for ch in word:
        if ch == ".":         # one stroke wide it would vanish between the walls
            dots.append(sh.box(at - stroke / 2, -h / 2, at - stroke / 2 + DOT, -h / 2 + DOT))
            at += DOT + space
            continue
        wide = (w - stroke) * NARROW.get(ch, 1.0)
        lines += [sh.LineString([(at + px * wide, (py - .5) * (h - stroke)) for px, py in path]) for path in GLYPH[ch]]
        at += wide + stroke + space
    total = at - space - stroke
    return affinity.translate(sh.union_all([l.buffer(stroke / 2, cap_style="square", join_style="mitre", mitre_limit=1.18)
                                               for l in lines] + dots), x - total / 2, y)


def cross_section(area):
    rings = []
    for p in sh.get_parts(area):
        p = sh.geometry.polygon.orient(p)
        rings += [np.array(r.coords)[:-1] for r in (p.exterior, *p.interiors)]
    return CrossSection(rings)


def outline_planes(w, d, cut):
    s = math.sqrt(.5)
    ns = [((1, 0), w / 2), ((-1, 0), w / 2), ((0, 1), d / 2), ((0, -1), d / 2)]
    ns += [((a * s, b * s), (w / 2 + d / 2 - cut) * s) for a in (-1, 1) for b in (-1, 1)]
    return ns


def slab(w, d, cut, height):
    ps = [g.Plane((0, 0, 1), height), g.Plane((0, 0, -1), 0.0)]
    for (nx, ny), r in outline_planes(w, d, cut):
        ps.append(g.Plane((nx, ny, 0), r))
        ps.append(g.Plane.through((nx, ny, -1), (nx * r, ny * r, FOOT)))
        ps.append(g.Plane.through((nx, ny, 1), (nx * r, ny * r, height - .30)))
    return g.convex(ps)


def segment(cell, wide, corner=None, deck=DECK):
    """One chocolate piece: V grooves below the lettering, corners clipped at 45 degrees."""
    slope = .70  # horizontal run per mm of height, leaving a land around the lettering
    x0, x1, y0, y1 = cell
    half = {k: MAIN if k in wide else JOINT for k in "EWNS"}
    s = math.sqrt(.5)
    a, b, c, d = x0 + half["W"], x1 - half["E"], y0 + half["S"], y1 - half["N"]
    ps = [g.Plane((0, 0, 1), deck), g.Plane((0, 0, -1), -(WEB - .4))]
    for (nx, ny), pt in (((-1, 0), (a, 0)), ((1, 0), (b, 0)), ((0, -1), (0, c)), ((0, 1), (0, d))):
        ps.append(g.Plane.through((nx, ny, slope), (*pt, WEB)))
    for sx, px in ((-1, a), (1, b)):
        for sy, py in ((-1, c), (1, d)):
            ps.append(g.Plane.through((sx * s, sy * s, slope), (px - sx * CLIP, py, WEB)))
    if corner:
        sx, sy, reach = corner
        ps.append(g.Plane.through((sx * s, sy * s, slope), (sx * reach, 0, WEB)))
    return g.convex(ps)


def size():
    return 6 * PITCH + 2 * RIM, 7 * PITCH + 2 * RIM


def marks(seat):
    x = seat.x
    y = sum(seat.cell[2:]) / 2
    if seat.label:
        yield text(seat.label, x, y + 5.72)
    if seat.below:
        if seat.below.isdigit():
            yield text(seat.below, x, y - 6.02, h=2.70, w=2.25)
        else:
            yield text(seat.below, x, y - 5.72)
    if seat.kind == "home":
        half = kc.HOME_BAR["half"] + STROKE / 2
        yield sh.box(x - half, y - 5.9, x + half, y - 5.3)
    if seat.kind in kc.THUMB:
        # The low edge of the dish faces the front.
        yield sh.Polygon([(x+4.7, y+.8), (x+6.5, y+.8), (x+5.6, y-1.)])


def make(fit=False):
    if WIDTH not in STEPS:
        raise ValueError("Choose one of the coupon widths")
    parts, ink = [], []
    if fit:
        deck = FIT_DECK
        parts.append(slab(60, 16, 2, deck))
        for x, y, width in positions(True):
            parts.append(post(width, deck).translate((x, y, 0)))
            ink.append(text(f"{width:.2f}", x, -4.55, h=3.4, w=2.25, stroke=.62, space=.78))
            if width == WIDTH:
                ink.append(sh.box(x - 5.1, -7.43, x + 5.1, -6.85))
    else:
        deck = DECK
        w, d = size()
        parts.append(slab(w, d, CUT, WEB))
        reach = w / 2 + d / 2 - CUT - (RIM + JOINT) * math.sqrt(2)
        pin = post(WIDTH, deck)
        for s in seats():
            corner = None
            if abs(s.x) > 2 * PITCH and abs(s.y) > 2.5 * PITCH:
                corner = (math.copysign(1, s.x), math.copysign(1, s.y), reach)
            parts.extend((segment(s.cell, s.wide, corner), s.place(pin)))
            ink.extend(marks(s))
    body = Manifold.batch_boolean(parts, OpType.Add)
    body -= g.prism(cross_section(sh.union_all(ink)), deck - ENGRAVE, deck + .01)
    return g.weld(body.as_original().simplify(1e-4))
