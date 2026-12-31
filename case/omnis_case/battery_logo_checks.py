"""Compare the manufactured mark with the blank lid and the five design outlines."""

import numpy as np
import shapely as sh
from shapely import affinity

from . import battery, battery_logo, geom


def check_letters(grooves, *, sliced=False):
    # Inter-road pores smaller than one 0.4 mm nozzle footprint are not glyphs.
    minimum = np.pi * .2 ** 2 if sliced else 0
    marks = sorted((q for q in sh.get_parts(grooves) if q.area > minimum),
                   key=lambda q: q.bounds[0])
    if len(marks) != 5:
        raise ValueError(f"Expected five separate grooves, found {len(marks)}")
    if [len(q.interiors) for q in marks] != [1, 0, 0, 0, 0]:
        raise ValueError("Expected one counter in O only")
    island = (sh.Polygon(marks[0].interiors[0]) - grooves).area
    if island < 3:
        raise ValueError(f"O island too small: {island:.3f} mm²")
    for char, mark, path in zip("OMNIS", marks, battery_logo.letters(), strict=True):
        # At the first layer midpoint the 45° slope has receded 0.10 mm.
        target = path.buffer(.04 - .10)
        overlap = (mark & target).area / (mark | target).area
        if not mark.is_valid or overlap < (.85 if sliced else .95):
            raise ValueError(f"Broken {char} groove: overlap {overlap:.3f}")
    return island


def geometry(cap):
    blank = battery.printpart("cap", battery.blank_lid(), False)
    lost, added = blank - cap, cap - blank
    # Independent design envelope in print space, including float32 rounding.
    zone = geom.box(16.98, 20.99, -10.66, 10.66, -.001, 6)
    outside = abs((lost - zone).volume()) + abs((added - zone).volume())
    if outside >= .0005 or abs(added.volume()) >= .0005:
        raise ValueError(f"Changes outside logo or raised material: {outside:.6f} mm³")
    depth = lost.bounding_box()[5]
    if lost.is_empty() or abs(depth - .20) > 1e-5:
        raise ValueError(f"Wrong logo depth: {depth} mm")
    # Require uninterrupted material under the entire rectangle, including
    # spaces between letters. A blind pocket from the inside must fail too.
    area = blank ^ zone
    thickness = area.bounding_box()[5] - depth
    backing = geom.box(16.98, 20.99, -10.66, 10.66, depth, depth + thickness)
    if thickness < 1.40 - 1e-5 or abs((backing - cap).volume()) >= .0005:
        raise ValueError("Insufficient backing behind the mark")
    section = geom.planar_slice(lost, .10)
    check_letters(affinity.affine_transform(section, [0, 1, 1, 0, 0, -19]))
    # Compare the whole taper too. The welding step moves some vertices by
    # fractions of a micron, so use the same volume tolerance as the hatch.
    ideal = blank - battery_logo.cutter()
    if abs((ideal - cap).volume()) + abs((cap - ideal).volume()) >= .0005:
        raise ValueError("Incorrect logo taper or contour")
    return depth, thickness, outside


def first_layer(roads):
    """Sweep the actual variable-width beads in the underside reading frame."""
    prev = None
    starts = 0
    for a, b, _, kind in roads:
        wall = kind in ("Outer wall", "Overhang wall")
        if wall and not np.array_equal(prev, a) and abs(a[0] - 19) <= 5 and abs(a[1]) <= 15:
            starts += 1
        prev = b if wall else None
    if starts:
        raise ValueError(f"Outer wall starts inside logo: {starts}")
    points = np.array([r[:2] for r in roads])[:, :, ::-1] - [0, 19]
    radii = np.array([r[2] for r in roads]) / 2
    ink = sh.union_all(sh.buffer(sh.linestrings(points), radii, quad_segs=16))
    island = check_letters(sh.box(-11, -2.45, 11, 2.45) - ink, sliced=True)
    return dict(outer_starts_in_mark=starts, o_island_mm2=island)
