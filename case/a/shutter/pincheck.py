import numpy as np
from manifold3d import Manifold as M
from manifold3d import Mesh
from omnis_a import fixtures, parts

from scan import m
from wire import O, lead_pose, volume


def pin_data(side):
    P = m.P
    left = side == "left"
    lay = m.assembly.layout(P, side)

    def world(o):
        return m.shell.to_world(P, lay, o).translate((0, 0, 6))

    upper = m.assembly.half(P, side, knurl=False)
    pcb = upper["main_pcb"].translate((0, 0, 6))
    pins = []
    for key in lay.keys:
        turn = fixtures.key_turn(P, key, left)
        for rot in parts.QUARTERS:
            valid = turn == rot * 90
            for i, (x, y) in enumerate(parts.TERMINALS):
                u, v, _ = m.g.rot_z(rot * 90) @ [x if left else -x, y, 0.0]
                rod = M.cylinder(P.sw_pin + 0.2, 0.6, 0.6, 16).translate((u, v, -P.sw_below - P.sw_pin))
                o = world(parts.place_on_key(P, key, rod))
                pins.append((key.name, rot * 90, i, valid, o))
    valid = m.g.union_all([p[-1] for p in pins if p[3]])
    print(side, "mock pin count and board overlap", sum(p[3] for p in pins), volume(valid, pcb))
    return pcb, pins, valid, upper["switch_pins"].translate((0, 0, 6))


def sections(path):
    # Keep the same orientation of all rings as fixtures.cable_tube.
    t = np.gradient(path, axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    u = m.g.unit(np.cross(t[0], np.eye(3)[np.argmin(abs(t[0]))]))
    a = np.arange(24) * np.pi / 12
    rings = []
    for x, d in zip(path, t):
        u = m.g.unit(u - d * (u @ d))
        v = np.cross(d, u)
        rings.append(x + 0.85 * (np.cos(a)[:, None] * u + np.sin(a)[:, None] * v))

    def piece(rings):
        n = len(rings)
        faces = []
        for k in range(n - 1):
            for i in range(24):
                A = k * 24 + i
                C = k * 24 + (i + 1) % 24
                faces.extend([[A, C, C + 24], [A, C + 24, A + 24]])
        for i in range(1, 23):
            faces.extend([[0, i + 1, i], [(n - 1) * 24 + j for j in (0, i, i + 1)]])
        obj = M(
            Mesh(
                np.asarray(rings, dtype=np.float32).reshape((-1, 3)), np.asarray(faces, dtype=np.uint32)
            )
        )
        assert not obj.is_empty()
        return obj

    return [piece(q) for q in (rings[-2:], rings[-50:-1], rings[-50:-13], rings[:-49])]


if __name__ == "__main__":
    for side in m.assembly.SIDES:
        pcb, pins, valid, all_pins = pin_data(side)
        qs = np.loadtxt(O / (side + "-reachable.csv"), delimiter=",")
        records = np.loadtxt(O / (side + "-wire.csv"), delimiter=",")
        data = []
        objs = {}
        for i, h, *_ in records:
            if i not in [0, 38, 50] or h not in [0, 48]:
                continue
            paths, _, _ = lead_pose(side, qs[int(i), 1:], h)
            for k, w in enumerate(paths):
                obj = fixtures.cable_tube(w, 1.7).translate((0, 0, -h))
                objs[i, h, k] = obj
                gaps = [q.translate((0, 0, -h)).min_gap(pcb, 10) for q in sections(w)]
                data.append(
                    [
                        i,
                        h,
                        k,
                        obj.min_gap(all_pins, 10),
                        obj.min_gap(valid, 10),
                        obj.min_gap(pcb, 10),
                        *gaps,
                    ]
                )
        vals = np.array(data)
        np.savetxt(
            O / (side + "-pins.csv"),
            vals,
            delimiter=",",
            header="pose,lift,negative,allPins,publicPins,main,J1straight,J1bend,J1bendAfter22deg,freeWithLower",
        )
        for k in [0, 1]:
            cases = vals[vals[:, 2] == k]
            print(side, k, "minimum", cases.min(axis=0))
            for j in [3, 4, 5]:
                row = cases[cases[:, j].argmin()]
                v = objs[tuple(row[:3])]
                closest = (
                    min(
                        (v.min_gap(o, 9), *meta, volume(o, pcb))
                        for *meta, o in pins
                        if j == 3 or meta[-1]
                    )
                    if j != 5
                    else ""
                )
                print("col", j, "minimum", row, "closest", closest)
