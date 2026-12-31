"""Cross-section audit of the 1.2 mm pressure zone in printed coordinates."""

import numpy as np
from manifold3d import CrossSection, FillRule

from . import fasteners, geom, joint_checks, shell


def bands(p, lay, name, *, mate=None):
    """Include the conical mouth and the two sloping sides of each teardrop."""
    axes = []
    for j in fasteners.joints(p, lay):
        if mate is not None and j.mate != mate:
            continue
        if name != lay.side + "_" + {"saddle": "encoder_retainer"}.get(j.host, j.host):
            continue
        if j.host == "corner_bridge":
            from . import upper_lock
            rot, off = shell.ball_cup_frame(p, lay)
            mat = geom.rot_y(180) @ rot.T
            axes.append((joint_checks.cutter(p, j), j.depth, mat @ j.rotation,
                         mat @ (j.origin - off) + [0, -20, upper_lock.REAR]))
            continue
        if j.host == "saddle":
            # Retainer print (left_corner.saddle_print): the face of the card is on the bed.
            from .left_corner import encoder_transform
            rot, off = shell.ball_cup_frame(p, lay)
            mat = geom.rot_y(-90 * p.encoder_side) @ rot.T
            axes.append((joint_checks.cutter(p, j), j.depth, mat @ j.rotation,
                         mat @ (j.origin - off) - [0.0, 0.0, abs(encoder_transform(p)[1][0])]))
            continue
        if j.host == "plate":
            rot, off = shell.frame(p, lay)
            off = off + rot[:, 2] * (-p.seat_t)
        elif j.host == "corner_module":
            rot, off = shell.ball_cup_frame(p, lay)
        else:
            rot = np.eye(3)
            off = np.array([0.0, 0.0, p.foot_h if j.host == "base" else 0.0])
        mat = np.diag([-1 if lay.side == "right" else 1, 1, 1]) @ rot.T
        void = joint_checks.cutter(p, j)
        axes.append((void, j.depth, mat @ j.rotation, mat @ (j.origin - off)))
    for void, depth, rot, off in axes:
        shell_zone = void.minkowski_sum(fasteners.shaft(2.4, -0.0001, 0.0001)) - void
        shell_zone ^= geom.box(-5, 5, -5, 5, -depth + 0.001, -0.001)
        yield geom.move(shell_zone, rot, np.array(off))


def section_audit(section, roads):
    from .toolpaths import _bead

    x0, y0, x1, y1 = section.bounds()
    dense, sparse = [], []
    for a, b, width, kind in roads:
        w = width / 2
        if (
            min(a[0], b[0]) > x1 + w
            or max(a[0], b[0]) < x0 - w
            or min(a[1], b[1]) > y1 + w
            or max(a[1], b[1]) < y0 - w
        ):
            continue
        label = kind.lower()
        if "sparse" in label:
            sparse.extend(_bead(a, b, width))
        elif any(k in label for k in ("wall", "solid", "gap", "surface", "bridge", "vertical shell")):
            # "Floating vertical shell" is BambuStudio's name for the perimeters of a region that
            # starts on a lower one (unsupported_walls counts them as walls too).
            dense.extend(_bead(a, b, width))
    loose = (section ^ CrossSection(sparse, FillRule.Positive)).area() if sparse else 0.0
    # A missing extrusion can fit a 0.4 mm nozzle within the band. Sub-bead
    # gaps between rounded ends are not proof of a missing wall. Test sparse
    # beads independently, at their real width, even at the band boundary.
    filled = CrossSection(dense, FillRule.Positive) if dense else CrossSection()
    missing = section - filled
    return loose, geom.grow(missing, -0.20, True), missing.area()


def inspect(zones, layers, step):
    count, loose, holes = 0, 0.0, 0.0
    nominal = total = 0.0
    for index, zone in enumerate(zones):
        bottom, top = zone.bounding_box()[2::3]
        measured = 0
        # Use the actual slab midpoints, including the thin layers of a
        # shared smooth-timelapse schedule. Never create empty dictionary keys.
        lower = 0.
        for z in sorted(layers):
            middle = (lower + z) / 2
            if bottom <= middle <= top and (not layers[z] or z - lower > step + 1e-5):
                raise ValueError(f"圧入穴 {index + 1} の欠層 Z={z}")
            lower = z
            if not bottom <= middle <= top:
                continue
            sec = zone.slice(middle)
            if sec.is_empty():
                continue
            area, missing, raw = section_audit(sec, layers[z])
            nominal += raw
            total += sec.area()
            loose += area
            holes += missing.area()
            measured += 1
        if not measured:
            raise ValueError(f"圧入穴 {index + 1} の検査層がありません")
        count += measured
    return dict(
        inserts=len(zones),
        insert_layers=count,
        sparse_mm2=round(loose, 5),
        missing_road_mm2=round(holes, 5),
        nominal_coverage_pct=round(100 * (1 - nominal / total), 3),
    )
