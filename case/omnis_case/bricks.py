"""Linear isotropic trilinear eight-node elements. Coordinates in mm, stress in MPa."""

import numpy as np
from scipy.sparse import coo_matrix


def assemble(vox, origin, dx, E, nu):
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
            B[:, 3 * i : 3 * i + 3] = [
                [gx, 0, 0],
                [0, gy, 0],
                [0, 0, gz],
                [gy, gx, 0],
                [0, gz, gy],
                [gz, 0, gx],
            ]
        return B

    K = np.zeros((24, 24))
    for q in sign / np.sqrt(3):
        B = gradient(q)
        K += B.T @ D @ B * (dx / 2) ** 3
    row = np.repeat(dofs, 24, axis=1).ravel()
    col = np.tile(dofs, (1, 24)).ravel()
    matrix = coo_matrix((np.tile(K.ravel(), len(vox)), (row, col)), shape=(3 * len(coords),) * 2).tocsc()
    return xyz, dofs, matrix, gradient
