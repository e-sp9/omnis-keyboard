"""Independent tests of the shipped solids and the actual red SVG contours."""

from functools import cache
from math import isfinite
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

from . import battery, battery_wires, fasteners, fixtures, foam, geom as g, plate, shell, workdir

EPS = .0005  # mm³, float32 STL face rounding


def check_plate(p, lay, printed):
    """Compare the entire volume, including blind holes, with the pre-pocket deck."""
    raw = g.weld(plate.uncut(p, lay).translate((0, 0, p.seat_t)))
    body = printed if lay.side == "left" else printed.mirror((1, 0, 0))
    cut = plate.pockets()
    depth = p.seat_t - p.clip_t
    if abs(depth - foam.GAP) > 1e-6 or abs(depth / p.layer - round(depth / p.layer)) > 1e-6:
        raise ValueError("Pocket depth must match whole layers and the compressed pad")
    cavity = g.prism(cut, 0, depth)
    removed = raw - body
    for name, delta in (("added material", body - raw), ("outside pockets", removed - cavity),
                        ("missing pocket", cavity - removed)):
        if abs(delta.volume()) >= EPS:
            raise ValueError(f"{lay.side} {name}: {delta.volume():.6f} mm³")
    # Two full extrusion widths of stock, and at least the full latch thickness overhead.
    rim = g.prism(g.grow(cut, .90) - cut, .001, depth - .001)
    roof = g.prism(cut, depth + .0001, depth + p.clip_t + p.well_step - .001)
    if max(abs((rim - body).volume()), abs((roof - body).volume())) >= EPS:
        raise ValueError("Thin pocket rim or roof")


def fits(region, safe, gap):
    """Containment of the entire face, even when just one corner reaches the margin."""
    if not safe.contains_properly(region) or region.distance(safe.boundary) <= gap:
        raise ValueError("Cut edge outside safe area or touching margin")


def antenna(p, lay):
    # 15 x 12 RF keep-out plus 1 mm in plane. Extend through the foam.
    return shell.to_world(p, lay, g.box(.4, 17.4, -46.5, -32.5, -8.5, -.5))


def support_board(p, lay, steps=None):
    """Plate-frame FR4 supporting the pads. Leave the printable insertion gauge unchanged."""
    # The insertion gauge is relieved at the rear screw. Both production
    # boards (a86feee7) retain this common strip. Verify it on STEP import.
    strip = g.box(1., 9.5, 33.5, 37.5, -p.seat_t - p.pcb_t, -p.seat_t)
    if not steps:
        return fixtures.main_board(p, lay) + strip
    r, o = shell.frame(p, lay)
    board = g.move(steps["FR4"], r.T, -r.T @ o)
    if abs((strip - board).volume()) >= EPS:
        raise ValueError("Missing rear PCB support under foam")
    return board


@cache
def battery_sweep():
    # The cell translates along Y and pivots around X. The lid rotates about Y.
    # Hull the full stroke including the extraction phase, then include the leaf travel.
    cell = battery.cell(14.5, 50.5)
    path = [battery.place(cell, 14.5, 50.5, *pose) for pose in battery.motion(14.5, 50.5)]
    lid = battery.lid()
    caps = [battery.flip(lid, min(i, 154) * .1, 0, max(0, i-154) * .1) for i in range(222)]
    leaf = battery.leaf()
    return Manifold.batch_hull(path + caps + [leaf, leaf.translate((1.35, 0, 0))])


def clearance(piece, obstacles, contact=(), minimum=.25):
    """Only the intended bearing surfaces may touch. Accept additional STEP or cable solids."""
    peak = 0.
    for name, obstacle in obstacles.items():
        if obstacle.is_empty():
            raise ValueError(f"Missing obstacle: {name}")
        gap = piece.min_gap(obstacle, minimum + .1)
        volume = abs((piece ^ obstacle).volume())
        if not isfinite(gap + volume) or volume >= EPS:
            raise ValueError(f"{name} interference {volume:.6f} mm³")
        if name not in contact and gap < minimum:
            raise ValueError(f"{name} clearance {gap:.4f} mm")
        peak = max(volume, peak)
    return peak


def floor_margins(p, region, foot, keepouts):
    """Check above the bearing face, then enforce cable, service and RF margins in XY."""
    fits(region, g.planar_slice(foot, p.foot_h - .001), 1.)
    outline = foam.footprint(region)
    raised = foot.trim_by_plane((0, 0, 1), p.foot_h + .001)
    envelope = g.prism(outline, p.foot_h, p.foot_h + foam.LINER + foam.TAPE)
    clearance(envelope, {"rib": raised}, minimum=1.)
    # Span each obstacle's entire height, even for a cable routed above the liner.
    for name, obstacle in keepouts.items():
        bounds = obstacle.bounding_box()
        column = g.prism(outline, bounds[2] - 1, bounds[5] + 1)
        clearance(column, {name: obstacle}, minimum=3. if name == "RF" else 2.)
    return envelope


def step_main(path, p, lay):
    """KiCad STEP, origin 140x100 mm, no extra pad thickness. Final solid is the FR4."""
    import cadquery as cq

    solids = cq.importers.importStep(str(path)).solids().vals()
    if len(solids) < 2 or not 1.51 < solids[-1].BoundingBox().zmax < 1.54:
        raise ValueError(f"Expected a populated KiCad STEP: {path}")
    height = solids[-1].BoundingBox().zmax
    workdir.scratch().mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory(dir=workdir.scratch()) as folder:
        tmp = Path(folder) / "body.stl"
        for i, solid in enumerate(solids):
            solid.exportStl(str(tmp), tolerance=.002, angularTolerance=.065, relative=False)
            source = trimesh.load(tmp)
            mesh = Mesh(np.float32(source.vertices), np.uint32(source.faces))
            mesh.merge()
            body = Manifold(mesh)
            if body.is_empty() or body.volume() <= 0:
                raise ValueError(f"Invalid STEP solid {i}")
            if i == len(solids) - 1:
                body = body.scale((1, 1, p.pcb_t / height))
                name = "FR4"
            else:
                offset = p.pcb_t - height - .085 if body.bounding_box()[5] > 1.60 else .085
                body = body.translate((0, 0, offset))
                name = f"component {i}"
            if lay.side == "right":
                body = body.mirror((1, 0, 0))
            yield name, shell.to_world(p, lay, body.translate((0, 0, -p.seat_t - p.pcb_t)))
    # Optional cross sections of the installed ribbon, already in assembly coordinates.
    ribbon = path.with_name(f"{lay.side}_ffc.npy")
    if ribbon.exists():
        yield "FFC", cable(np.load(ribbon, allow_pickle=False))


def cable(sections):
    """Join four-corner stations in order, preserving the free bends and both broad faces."""
    if sections.ndim != 3 or sections.shape[1:] != (4, 3) or len(sections) < 2 or not np.isfinite(sections).all():
        raise ValueError("Invalid ribbon cross sections")
    rings = np.arange(4 * len(sections)).reshape(-1, 4)
    start = rings[:-1].ravel()
    end = np.roll(rings[:-1], -1, axis=1).ravel()
    caps = np.array([[0, 1, 2], [0, 2, 3]])
    triangles = np.vstack((caps, np.column_stack((start, start+4, end+4)),
                           np.column_stack((start, end+4, end)), rings[-1, 0] + caps[:, ::-1]))
    solid = Manifold(Mesh(np.float32(sections.reshape(-1, 3)), np.uint32(triangles)))
    if solid.is_empty() or solid.volume() <= 0:
        raise ValueError("Invalid ribbon solid")
    return solid


def inspect(rep, p, lay, printed, h, steps=None):
    check_plate(p, lay, printed)
    obstacles = {k: h[k] for k in ("base", "plate", "foot", "main_pcb", "weights", "keys",
                                    "switch_upper", "switch_lower", "switch_pins", "switch_leg",
                                    "rear_pcb", "wire", "battery")}
    obstacles.update(RF=antenna(p, lay), sockets=fixtures.socket_envelopes(p, lay),
                     motion=battery_sweep(), roof=battery.roof(), lug=battery.lug(lay.side))
    leads = {k: m for k, m, _ in battery_wires.leads(p, lay)}
    obstacles.update(leads)
    for i, joint in enumerate(fasteners.joints(p, lay)):
        obstacles[f"screw {i}"] = joint.screw()
        obstacles[f"insert {i}"] = joint.brass(p)
    if steps:
        obstacles.update(steps)
    for kind in foam.KINDS:
        region = foam.read(lay.side, kind)
        if kind == "plate":
            safe = g.planar_slice(g.prism(plate.pockets(), -1, 1), 0)
            fits(region, safe, .30)
            board = support_board(p, lay, steps)
            fits(region, g.planar_slice(board, -p.seat_t - .1), .30)
            contact = ("plate", "main_pcb", "FR4")
        else:
            keepouts = {k: obstacles[k] for k in ("RF", "motion", "FFC") if k in obstacles}
            envelope = floor_margins(p, region, h["foot"], keepouts | leads)
            clearance(envelope, obstacles, ("foot",), minimum=1.)
            contact = ("foot",)
        body = foam.installed(p, lay, kind, region)
        peak = clearance(body, obstacles, contact, minimum=1. if kind == "floor" else .25)
        rep.add(f"- {lay.side} {kind} SVG {region.area:.2f} mm²、最大干渉 {peak:.3f} mm³。")
