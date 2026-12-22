"""Cross-section audit of the 1.2 mm pressure zone in printed coordinates."""

import numpy as np
from manifold3d import CrossSection, FillRule

from . import fasteners, geom, shell


def bands(p, lay, name):
    """Include the conical mouth and the two sloping sides of each teardrop."""
    axes = []
    if name == "rear_fit_test":
        for x, y in p.rear_screws:
            axes.append((fasteners.pilot(p, p.insert_depth), p.insert_depth, np.eye(3), [x, y, 6.16]))
    if name == "insert_fit_test":
        for i in range(5):
            x, d = 1 + 8.2 * i, 2.8 + 0.1 * i
            axes.append(
                (fasteners.crown(p, p.insert_depth, d), p.insert_depth, geom.rot_x(90), [x, -10.8, 4.25])
            )
            for row, depth in enumerate((p.insert_depth, p.encoder_depth)):
                axes.append((fasteners.pilot(p, depth, d), depth, np.eye(3), [x, 8 * row, depth + 1.2]))
    if name == "seam_base_fit_test":
        from . import assembly, seam_fit
        for j in seam_fit.joints(p, assembly.layout(p, "left")):
            axes.append((fasteners.pilot(p, j.depth), j.depth, j.rotation, j.origin - [0.0, 0.0, p.foot_h]))
    for j in fasteners.joints(p, lay):
        if name != lay.side + "_" + {"saddle": "encoder_retainer"}.get(j.host, j.host):
            continue
        if j.host == "saddle":
            # Retainer print: module frame turned 180 degrees about x, back plate on the bed.
            rot, off = shell.ball_cup_frame(p, lay)
            mat = np.diag([1.0, -1.0, -1.0]) @ rot.T
            from .left_corner import ear_pilot
            axes.append((ear_pilot(p), j.depth, mat @ j.rotation,
                         mat @ (j.origin - off) + [0.0, 0.0, p.encoder_back_z]))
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
        void = fasteners.pilot(p, j.depth)
        if j.group == "ファセット":
            void = fasteners.crown(p, j.depth, slope=fasteners.facet_boss(p)[2])
        if j.group == "光学":
            void = fasteners.crown(p, j.depth).mirror((0, 1, 0))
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
        for k in range(max(1, int(bottom / step)), int(top / step) + 2):
            z = round(k * step, 3)
            sec = zone.slice(z - step / 2)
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
