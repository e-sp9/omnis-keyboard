"""REV.0 linear bending experiment. Units mm, N, MPa.

Four-node Mindlin plates with MITC4 edge shear interpolation. Rasterize the
actual reliefs and wells, integrating material thickness in 0.1 mm slices.
No membrane coupling across steps, socket stiffness or friction. These are
screening estimates, not a strength or electrical contact qualification.
"""

import argparse
from pathlib import Path

import numpy as np
import shapely as sh
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import factorized

from omnis_case import assembly, foam, foam_checks, geom, plate, shell
from omnis_case.params import DEFAULT as P

CORNERS = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
# INOAC SlimFlex, 2026-04-01, compression load (MPa), PET support series:
# https://www.slimflex.jp/wp-content/uploads/3efc33f8160066328558a83a9bd6685b.pdf
# Footnote *2 (0.013 MPa at 10%) is for SR-S-70P. Keep this only as a
# sensitivity case to compare with earlier calculations using that stress.
PRESSURES = {
    "SR-S-24P (25%)": .008,
    "SS-24P (25%)": .011,
    "SR-S-24P (0.9 mm, linear estimate)": .008 * (1 - foam.GAP/.9) / .25,
    "SS-24P (1.0 mm, linear estimate)": .011 * (1 - foam.GAP/1.) / .25,
    "sensitivity (0.013 MPa at 10%, scaled to 11.1%)": .013 * (1 - foam.GAP/.9) / .10,
}


def matrices(h, e, nu):
    """Square element with degrees of freedom (w, rotation x, rotation y) at each node."""
    d = e / (1 - nu**2) * np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1-nu)/2]])
    bend = np.zeros((12, 12))
    shear = np.zeros_like(bend)
    x, y = CORNERS.T
    for r, s in CORNERS / np.sqrt(3):
        dx = x * (1 + y*s) / (2*h)
        dy = y * (1 + x*r) / (2*h)
        b = np.zeros((3, 12))
        b[0, 1::3] = b[2, 2::3] = dx
        b[1, 2::3] = b[2, 1::3] = dy
        a = np.zeros((2, 12))
        a[0, ::3], a[1, ::3] = dx, dy
        a[0, 1::3], a[1, 2::3] = -(1+y*s)/4, -(1+x*r)/4
        bend += b.T @ d @ b * h**2 / 48
        shear += a.T @ a * (5/6) * e/(2*(1+nu)) * h**2/4
    return bend, shear


class Model:
    def __init__(self, solid, h, modulus, nu, seat=False, board_t=None):
        xmin, ymin, zmin, xmax, ymax, zmax = solid.bounding_box()
        ij = np.mgrid[np.floor(xmin/h):np.ceil(xmax/h), np.floor(ymin/h):np.ceil(ymax/h)].reshape(2, -1).T
        centres = (ij+.5)*h
        t = np.zeros(len(ij))
        # The simplified PCB includes projections far below the FR4.
        levels = [zmax - P.pcb_t/2] if board_t else np.arange(zmin+.05, zmax, .10)
        for z in levels:
            section = geom.planar_slice(solid, z)
            t += (board_t or .10) * sh.contains_xy(section, *centres.T)
        keep = t >= .4
        nodes, indices = np.unique((ij[keep, None] + (CORNERS+1)/2).reshape(-1, 2),
                                   axis=0, return_inverse=True)
        self.xy = nodes*h
        self.centres = centres[keep]
        self.cells = indices.reshape(-1, 4)
        dofs = (3*self.cells[:, :, None] + np.arange(3)).reshape(-1, 12)
        bend, shear = matrices(h, modulus, nu)
        thick = t[keep, None, None]
        ke = thick**3*bend + thick*shear
        k = coo_matrix((ke.ravel(), (np.repeat(dofs, 12, axis=1).ravel(),
                                     np.tile(dofs, 12).ravel()))).tocsc()
        # Simply supported washer/insert lands. No rotational clamps.
        fixed = np.zeros(len(nodes)*3, bool)
        for centre in P.plate_screws:
            fixed[::3] |= np.linalg.norm(self.xy-centre, axis=1) <= P.m2_head_d/2
        if seat:
            outline = shell.seam_outline(P, assembly.layout(P, "left"))
            inner = geom.grow(outline, -P.wall)
            fixed[::3] |= ~sh.contains_xy(geom.planar_slice(geom.prism(inner, 0, 1), .5), *self.xy.T)
        self.k = k
        self.free = np.flatnonzero(~fixed)
        self.solve = factorized(k[self.free][:, self.free])

    def load(self, regions, backing=None):
        force = np.zeros(len(self.xy)*3)
        for region, amount in regions:
            cells = self.cells[sh.contains_xy(region, *self.centres.T)]
            if not len(cells):
                raise ValueError("Unresolved load. Reduce element size.")
            np.add.at(force, 3*cells.ravel(), amount/cells.size)
        result = np.zeros_like(force)
        if backing is None:
            result[self.free] = self.solve(force[self.free])
        else:
            # Hold the surrounding material flat during insertion or extraction.
            # The backing has a 20 mm square opening around the switch.
            xy = (self.xy - [backing.u, backing.v]) @ geom.rot_z(backing.rot)[:2, :2]
            inside = np.max(np.abs(xy), axis=1) < 10.
            free = self.free[inside[self.free // 3]]
            if np.any(force[~np.repeat(inside, 3)]):
                raise ValueError("Backing touches the load")
            result[free] = factorized(self.k[free][:, free])(force[free])
        return result[::3]

    def peak_near(self, displacement, centres, radius):
        return max(np.abs(displacement[np.linalg.norm(self.xy-q, axis=1) <= radius]).max()
                   for q in centres)


def key_loads(key):
    def box(w, d, offset=0.):
        centre = np.array([key.u, key.v]) + geom.rot_z(key.rot)[:2, :2] @ [0, offset]
        return sh.Polygon(geom.rect_corners(*centre, w, d, key.rot))
    yield "flange", [(box(P.sw_flange, P.sw_flange)-box(P.hole, P.hole), 30.)]
    yield "latches", [(box(P.sw_clip_w, P.clip_d, s*(P.hole+P.clip_d)/2), 15.) for s in (-1, 1)]


def latch_distortion(model, loads, w):
    """Remove rigid switch translation and tilt. Bound local motion over both contact patches."""
    def nodes(patches):
        mask = sh.contains_xy(sh.union_all([face for face, _ in patches]), *model.centres.T)
        return np.unique(model.cells[mask])

    flange = nodes(loads["flange"])
    contact = np.union1d(flange, nodes(loads["latches"]))
    basis = np.column_stack((model.xy, np.ones(len(w))))
    tilt = np.linalg.lstsq(basis[flange], w[flange], rcond=None)[0]
    return float(np.ptp(w[contact] - basis[contact] @ tilt))


def key_deflection(model, keys, backing):
    results = {"flange": {}, "latches": {}, "flange distortion": {}, "latches distortion": {}}
    for key in keys:
        loads = dict(key_loads(key))
        for name, patches in loads.items():
            w = model.load(patches, key if backing else None)
            results[name][key.name] = float(abs(w).max())
            results[name + " distortion"][key.name] = latch_distortion(model, loads, w)
    return {name: (max(values, key=values.get), max(values.values())) for name, values in results.items()}


def experiment(h, steps=None):
    lay = assembly.layout(P, "left")
    before, after = plate.uncut(P, lay), plate.plate(P, lay)
    for label, deck, seat in (("old", before, True), ("new", after, True), ("screws only", after, False)):
        model = Model(deck, h, 3000, .35, seat=seat)
        for backing in ((False, True) if seat else (False,)):
            support = label + (" with backing" if backing else "")
            for name, (key, peak) in key_deflection(model, lay.keys, backing).items():
                print(h, support, name, key, round(peak, 5))
        if not seat:
            pads = foam.read("left", "plate")
            loads = [(pad, pad.area) for pad in pads.geoms]
            plate_motion = abs(model.load(loads)).max()
    # Two cantilever ledges sharing the pull. Use the entire relief depth as lever arm.
    print("latch root MPa", 6*15*P.clip_d / (P.sw_clip_w*P.clip_t**2))
    for side in assembly.SIDES:
        layout = assembly.layout(P, side)
        solids = dict(foam_checks.step_main(steps / f"{side}_main.step", P, layout)) if steps else None
        board = foam_checks.support_board(P, layout, solids)
        for t in (1.44, 1.60, 1.76):
            fr4 = Model(board, h, 18000, .15, board_t=t)
            delta = fr4.load(loads)
            for grade, pressure in PRESSURES.items():
                lift = pressure * (plate_motion + abs(delta).max())
                seat = pressure * fr4.peak_near(delta, P.supports(side), 1.6)
                print(f"{h} {side} {t:.2f} {grade} {pressure*pads.area:.4f} N "
                      f"plate {pressure*plate_motion:.5f} board {pressure*abs(delta).max():.5f} "
                      f"sum {lift:.5f} pin projection {P.sw_pin-t-lift:.5f} seat loss {seat:.5f} "
                      f"seat gap {P.pcb_t+P.pcb_relief-t-seat:.5f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pitch", type=float, choices=(.4, .5, .6), default=.5)
    parser.add_argument("--step-dir", type=Path, help="as in check.py --foam-step-dir")
    args = parser.parse_args()
    experiment(args.pitch, args.step_dir)
