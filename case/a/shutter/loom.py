"""A candidate, length-constrained rear harness through the same connector mouths."""

from pathlib import Path

import numpy as np
from omnis_a import harness
from omnis_a.params import DEFAULT as P
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree

from make import OUT
from scan import m
from wire import lead_pose, pair_at, poseq


def norm(v):
    return np.linalg.norm(v, axis=-1)


def unit(v):
    return v / norm(v)[:, None]


def trajectory(side, i, lay, qs):
    arr = np.load(Path(__file__).parent / "inputs" / ("bundle" + side + ".npy"), allow_pickle=False)
    curve = CubicSpline(np.arange(0, 49, 2), arr[i - 1])
    eye = np.eye(33)
    basis = CubicSpline(np.arange(31), eye[:-2], bc_type=((1, eye[-2]), (1, eye[-1])))
    s = np.arange(601) / 20
    A, D, E = [basis(s, k) for k in range(3)]
    result = []
    for h in np.arange(0, 48.01, 0.25):
        ctrl = curve(h)
        for _ in range(5):
            d = D @ ctrl
            grad = D[:, 1:30].T @ unit(d) / 20
            ctrl[1:30] += (
                grad
                * (harness.LENGTHS[side][i] - 6.02 - np.trapezoid(norm(d), s))
                / (grad * grad).sum()
            )
        p = A @ ctrl
        d = D @ ctrl
        e = E @ ctrl
        rad = norm(d) ** 3 / np.maximum(norm(np.cross(d, e)), 1.0e-10)
        span = np.vstack(
            [
                np.linspace(p[0] - 3.01 * unit(d)[0], p[0], 20, endpoint=False),
                p,
                np.linspace(p[-1], p[-1] + 3.01 * unit(d)[-1], 21)[1:],
            ]
        )
        ends = harness.ends(P, lay, i, h)
        assert np.allclose(span[[0, -1]], [ends[0] + [0, 0, 6], ends[2] + [0, 0, 6]], atol=1e-5)
        tree = cKDTree(span)
        gap = []
        for j in [0, 3, 23, 31, 38, 50]:
            paths, r, err = lead_pose(side, qs[j, 1:], h)
            gap.append(tree.query(np.vstack(paths))[0].min() - 0.85 - harness.DIAMETERS[i] / 2)
        exact = 99
        if h % 4 == 0:
            obj = harness.envelope(
                span,
                tuple(v if k % 2 else v + [0, 0, 6] for k, v in enumerate(ends)),
                harness.DIAMETERS[i],
            )
            exact = min(
                v.min_gap(obj, 20)
                for v in pair_at(side, qs[[0, 3, 23, 31, 38, 50][np.argmin(gap)], 1:], h)[0]
            )
        result.append([h, min(gap), rad.min(), np.trapezoid(norm(d), s) + 6.02, exact])
    np.savetxt(
        OUT / f"{side}-bundle-{i}.csv",
        result,
        delimiter=",",
        header="lift,estimated,radius,length,mesh",
    )
    print(side, i, np.min(result, 0), np.max(result, 0), flush=True)


if __name__ == "__main__":
    for side in ["left", "right"]:
        for i in [1, 2]:
            trajectory(side, i, m.assembly.layout(P, side), poseq(side, 0.6))
