"""Trilinear eight-node brick model of one curved bayonet leaf; mm, N, MPa."""

from pathlib import Path
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import factorized
from check import load_manifold
from omnis_case.params import BEAM_H, ROOT, FOLLOWER, START, PRELOAD, CAM, CONTACT_R
import argparse

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--voxel", type=float, choices=(0.20, 0.25), default=0.20)
args = parser.parse_args()
dx = args.voxel
E = 3000.0
nu = 0.35
cup = load_manifold(Path(__file__).resolve().parent / "stl" / "right_ball_cup.stl")[1]


# Map each horizontal STL slice to brick centroids using even/odd crossings.
cup = cup.mirror((1, 0, 0)).rotate((0, 0, -START[0]))
origin = np.array([26.0, -3.0, 0.0])
nx, ny, nz = np.ceil(np.array([5.0, 12.0, BEAM_H]) / dx).astype(int)
X, Y = np.meshgrid(
    origin[0] + (np.arange(nx) + 0.5) * dx, origin[1] + (np.arange(ny) + 0.5) * dx, indexing="ij"
)
vox = []


phi = np.degrees(np.arctan2(Y, X))
for k in range(nz):
    z = (k + 0.5) * dx
    inside = np.zeros(X.shape, dtype=bool)
    for poly in cup.slice(z).to_polygons():
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            if abs(a[1] - b[1]) > 1e-12:
                inside ^= ((a[1] > Y) != (b[1] > Y)) & (X < a[0] + (b[0] - a[0]) * (Y - a[1]) / (b[1] - a[1]))
    inside &= (phi >= ROOT) & (phi <= FOLLOWER[1]) & (np.hypot(X, Y) < 30.3)
    ij = np.column_stack(np.where(inside))
    vox.extend(np.column_stack((ij, np.full(len(ij), k))))
vox = np.array(vox, dtype=int)
corners = np.array([(x, y, z) for z in (0, 1) for y in (0, 1) for x in (0, 1)])
coords, index = np.unique((vox[:, None, :] + corners).reshape(-1, 3), axis=0, return_inverse=True)
elements = index.reshape(-1, 8)
xyz = origin + coords * dx
dofs = (3 * elements[:, :, None] + np.arange(3)).reshape(-1, 24)
ln = E * nu / ((1 + nu) * (1 - 2 * nu))
mu = E / (2 * (1 + nu))
D = np.zeros((6, 6))
D[:3, :3] = ln
for j in range(6):
    D[j, j] += 2 * mu if j < 3 else mu
sign = 2 * corners - 1


def gradient(q):
    B = np.zeros((6, 24))
    for i, (cx, cy, cz) in enumerate(sign):
        x, y, z = q
        gx = cx * (1 + cy * y) * (1 + cz * z) / (4 * dx)
        gy = cy * (1 + cx * x) * (1 + cz * z) / (4 * dx)
        gz = cz * (1 + cx * x) * (1 + cy * y) / (4 * dx)
        B[:, 3 * i : 3 * i + 3] = [[gx, 0, 0], [0, gy, 0], [0, 0, gz], [gy, gx, 0], [0, gz, gy], [gz, 0, gx]]
    return B


K = np.zeros((24, 24))
for q in sign / np.sqrt(3):
    B = gradient(q)
    K += B.T @ D @ B * (dx / 2) ** 3
row = np.repeat(dofs, 24, axis=1).ravel()
col = np.tile(dofs, (1, 24)).ravel()
matrix = coo_matrix((np.tile(K.ravel(), len(vox)), (row, col)), shape=(3 * len(coords),) * 2).tocsc()
x, y, z = xyz.T
angle = np.degrees(np.arctan2(y, x))
fixed = angle <= ROOT + np.degrees(dx / 29)
free = np.flatnonzero(np.repeat(~fixed, 3))
solve = factorized(matrix[free][:, free])
print("dx", dx, "elements", len(vox), "DOF", len(free))
# Unit forces distributed over the shoe contact and the radial cam face.
tip = (angle >= FOLLOWER[0]) & (angle <= FOLLOWER[1])
shoe, cam = tip & (z == 0) & (np.hypot(x, y) < 28.4), tip & (np.hypot(x, y) <= CONTACT_R + dx)
loads = np.zeros((len(coords), 3, 2))
loads[shoe, 2, 0] = 1 / shoe.sum()
loads[cam, :2, 1] = xyz[cam, :2] / np.hypot(x[cam], y[cam])[:, None] / cam.sum()
loads = loads.reshape(-1, 2)
unit = np.zeros_like(loads)
unit[free] = solve(loads[free])
compliance = loads.T @ unit
for state, radial in (("lock", .03), ("crest", CAM[1][1] - CONTACT_R)):
    forces = np.linalg.solve(compliance, [PRELOAD, radial])
    u = unit @ forces
    eps = u[dofs] @ gradient((0, 0, 0)).T
    strain = np.zeros((len(eps), 3, 3))
    strain[:, range(3), range(3)] = eps[:, :3]
    for n, (a, b) in enumerate(((0, 1), (1, 2), (2, 0))):
        strain[:, a, b] = strain[:, b, a] = eps[:, 3 + n] / 2
    peak = np.linalg.eigvalsh(strain)[:, -1] * 100
    print(state, "three leaves axial N", 3 * forces[0], "single cam N", forces[1],
          "principal tensile % (p99, max)", np.percentile(peak, 99), peak.max())
    # Voxel corners and clamped nodes overestimate local stress. Report the
    # peak separately from the distributed strain and the beam estimate.
    if not (np.all(forces > 0) and np.percentile(peak, 99) < 1 and peak.max() < 2):
        raise ValueError("Leaf compliance or peak strain outside model range")
