from pathlib import Path

import numpy as np
from omnis_a.params import DEFAULT as P

import foundation as service
import leads
import play as lp
from iris import D_Z, variant, vol
from leads import N, basis, ends, knots
from make import OUT
from mount import fixed
from play import move, origin
from scan import m, up


def lead_pose(side, q, h, offset=True):
    rot = lp.Rotation.from_rotvec(q[3:6])

    def point(v):
        return rot.apply(v - origin) + origin + q[:3]

    low = [point(v) for v in leads.tails(side)]
    hi = ends(side)
    fn, D, w = basis()
    L = np.array([84.0, 86.0])
    a = np.maximum(0, 1 - np.interp(h, [0, 28, 42, 48], [3, 3, 1, 1]) * np.arange(1, N)[:, None] / N)
    ctrl = []
    for l, k, m_, length in zip(low, knots(side)(h), hi, L):
        mid = k + (point(k) - k) * a * a * (3 - 2 * a)
        if offset and side == "left" and not ctrl:
            mid[:2] += np.array([0.2, 0.48, 0]) * np.interp(h, [36, 48], [0, 1])
        ctrl.append(
            np.vstack(
                (
                    l[-1],
                    mid,
                    m_[1][-1] + [0, 0, 6 + h],
                    rot.apply([0, 0, length / N]),
                    -m_[2][-1] * length / N,
                )
            )
        )
    ctrl = np.array(ctrl)
    for _ in range(6):
        v = D @ ctrl
        speed = np.linalg.norm(v, axis=-1)
        grad = D[:, 1:N].T @ (v * (w / speed)[:, :, None])
        ctrl[:, 1:N] += grad * ((L - speed @ w) / np.sum(grad**2, axis=(1, 2)))[:, None, None]
    u = np.linspace(0, N, N * 16 + 1)
    p, v, a = [fn(u, i) @ ctrl for i in range(3)]
    R = np.linalg.norm(v, axis=-1) ** 3 / np.maximum(1e-12, np.linalg.norm(np.cross(v, a), axis=-1))
    paths = [np.vstack((l[:-1], k, b[1][-2::-1] + [0, 0, 6 + h])) for l, k, b in zip(low, p, hi)]
    return paths, np.min(R), np.max(abs(np.linalg.norm(D @ ctrl, axis=-1) @ w - L))


from omnis_a import fasteners, harness

O = OUT
volume = vol


def poseq(side, d):
    q = np.loadtxt(Path(__file__).parent / "inputs" / (side + "-reachable.csv"), delimiter=",")
    q[:, 3] += d
    q[:, 9] += d
    return q


def pair_at(side, q, h, offset=True):
    paths, r, err = lead_pose(side, q, h, offset=offset)
    return [m.fixtures.cable_tube(path, 1.7) for path in paths], r, err


def test(side, d, full=True):
    st, fr, tr, cap, p = fixed(side) if d == D_Z else variant(side, d)
    qs = poseq(side, d)
    upper = m.assembly.half(m.P, side, knurl=False)
    screws = m.g.union_all(
        m.drum(x, y, 1, 8.6, 14.6) + m.drum(x, y, 2, 6.6, 8.6) for x, y in P.base_screws
    )
    metal = m.g.union_all(service.metal(side))
    route = []
    out = []
    observations = []
    lay = m.assembly.layout(P, side)
    mat = {h: [up(harness.tube(P, lay, i, h), 6) for i in (1, 2)] for h in (0, 48)}
    inserts = m.g.union_all([up(j.brass(P), 6) for j in fasteners.joints(P, lay)])
    print(side, d, "inserts", vol(inserts, st + tr + fr + p), inserts.min_gap(p, 7))
    for i, q in enumerate(qs):
        v = q[1:13]
        plate = move(up(p, -d), v[6:])
        box = move(m.box(), v)
        for h in np.arange(0, 48.001, 0.25 if full else 1.0):
            _, r, err = lead_pose(side, v, h)
            route.append([i, h, r, err])

        idx = set(qs[:, j].argmin() for j in [16, 18, 19, 20]) | set(
            qs[:, j].argmax() for j in [1, 2, 3]
        )
        if i not in idx and i not in (0, 31, 33, 35, 38):
            continue
        for h in range(0, 49, 6) if full else [0, 12, 36, 48]:
            pair, r, err = pair_at(side, v, h)
            obs = (
                [st, fr, tr, plate, box, screws, metal, up(m.zone(side), h)]
                + [
                    up(upper[k], 6 + (0 if k == "rear_pcb" else h))
                    for k in (
                        "sockets",
                        "switch_pins",
                        "main_pcb",
                        "base",
                        "rear_pcb",
                        "switch_lower",
                        "switch_leg",
                    )
                ]
                + [
                    m.g.union_all(
                        [
                            up(j.brass(P), 6 + (0 if j.host == "foot" else h))
                            for j in fasteners.joints(P, lay)
                        ]
                    )
                ]
                + mat.get(h, [])
            )
            gaps = [min(c.min_gap(v, 20 if j == 7 else 4) for c in pair) for j, v in enumerate(obs)]
            out.append(
                [i, h, r, err, pair[0].min_gap(pair[1], 3), *gaps, *([99, 99] if h not in mat else [])]
            )
            for j, x in enumerate(gaps):
                if x < 0.001:
                    observations.append((i, h, j, max(vol(c, obs[j]) for c in pair)))
        if i % 10 == 0:
            print("wire", side, d, i, np.round(np.min(out, axis=0), 5), flush=True)
    name = side if full else side + "-08"
    np.savetxt(O / (name + "-reachable.csv"), qs, delimiter=",")
    np.savetxt(O / (name + "-radius.csv"), route, delimiter=",", header="pose,h,r,err")
    np.savetxt(
        O / (name + "-wire.csv"),
        out,
        delimiter=",",
        header="pose,h,r,err,other,seat,frame,tray,plate,box,screw,weight,U5,sockets,pins,main,base,rear,lower,leg,inserts,harness1,harness2",
    )
    print(
        "min",
        side,
        d,
        np.min(out, axis=0),
        "radius",
        min(route, key=lambda x: x[2]),
        "err",
        np.max(route, axis=0)[3],
        "max overlap",
        max(observations, key=lambda x: x[-1], default=None),
    )


if __name__ == "__main__":
    for side in ["right", "left"]:
        test(side, 0.60)
