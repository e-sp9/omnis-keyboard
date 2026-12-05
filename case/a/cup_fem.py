"""Trilinear eight-node brick model of the +x cantilever; mm, N, MPa."""

from pathlib import Path
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import factorized
from check import load_manifold
from omnis_a.params import DEFAULT as p
import argparse

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--voxel", type=float, choices=(0.20, 0.25), default=0.20)
args = parser.parse_args()
dx = args.voxel
E = 3000.0
nu = 0.35
cup = load_manifold(Path(__file__).resolve().parent / "stl" / "right_ball_cup.stl")[1]


# Map each horizontal STL slice to brick centroids using even/odd crossings.
origin = np.array([24.0, -19.5, 0.0])
nx, ny, nz = np.ceil(np.array([7.0, 15.5, 13.3]) / dx).astype(int)
X, Y = np.meshgrid(
    origin[0] + (np.arange(nx) + 0.5) * dx, origin[1] + (np.arange(ny) + 0.5) * dx, indexing="ij"
)
vox = []


def edge(z):
    return p.ball_win_hw - p.ball_cup_gap + (p.ball_flange + p.ball_cup_gap) * np.clip((z - p.wall) / 3, 0, 1)


for k in range(nz):
    z = (k + 0.5) * dx
    inside = np.zeros(X.shape, dtype=bool)
    for poly in cup.slice(z).to_polygons():
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            if abs(a[1] - b[1]) > 1e-12:
                inside ^= ((a[1] > Y) != (b[1] > Y)) & (X < a[0] + (b[0] - a[0]) * (Y - a[1]) / (b[1] - a[1]))
    inside &= X > edge(z) - 2.5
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
fixed = (y <= -19.25) | (x < edge(z) - 2.0) | (y >= -4.2)
free = np.flatnonzero(np.repeat(~fixed, 3))
solve = factorized(matrix[free][:, free])
print("dx", dx, "elements", len(vox), "DOF", len(free), flush=True)
lug = (y >= -9 - 0.1 * dx) & (y < -8.3) & (z >= 0.55) & (z <= 1.01) & (x > p.ball_win_hw + 0.08)
tip = (y < -5.0) & (y > -5.7) & (x >= edge(z) - 0.45) & (x <= edge(z) + 0.15)
for label, nodes in (("push", lug), ("release", tip & (z >= 2.3) & (z <= 4.5))):
    selected = np.where(nodes)[0]
    # Apply distributed lateral pressure at exposed outermost nodal columns only.
    planes = {}
    for i in selected:
        key = tuple(coords[i, 1:])
        planes[key] = max(planes.get(key, i), i, key=lambda j: x[j])
    ids = list(planes.values())
    rhs = np.zeros(3 * len(coords))
    rhs[3 * np.array(ids, dtype=int)] = -1 / len(ids)
    u = np.zeros_like(rhs)
    u[free] = solve(rhs[free])
    low = -np.mean(u[0::3][lug])
    factor = p.ball_snap / low
    # Slot closure at the free end, not at the point of force application.
    tip_disp = -np.min(u[0::3][tip]) * factor
    eps = (u[dofs] @ gradient((0, 0, 0)).T) * factor
    strain = np.zeros((len(eps), 3, 3))
    strain[:, range(3), range(3)] = eps[:, :3]
    for n, (a, b) in enumerate(((0, 1), (1, 2), (2, 0))):
        strain[:, a, b] = strain[:, b, a] = eps[:, 3 + n] / 2
    peak = np.linalg.eigvalsh(strain)[:, -1]
    print(
        label,
        "load N",
        factor,
        "tip mm",
        tip_disp,
        "margin mm",
        1 - tip_disp,
        "strain99.9/peak %",
        np.percentile(peak, 99.9) * 100,
        max(peak) * 100,
        flush=True,
    )
    integration_peak = 0.0
    for q in sign / np.sqrt(3):
        eps = u[dofs] @ gradient(q).T * factor
        strain[:, range(3), range(3)] = eps[:, :3]
        for n, (a, b) in enumerate(((0, 1), (1, 2), (2, 0))):
            strain[:, a, b] = strain[:, b, a] = eps[:, 3 + n] / 2
        integration_peak = max(integration_peak, np.linalg.eigvalsh(strain)[:, -1].max())
    print(label, "Gauss-point max principal tensile %", integration_peak * 100, flush=True)
