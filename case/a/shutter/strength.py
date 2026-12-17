import numpy as np

from iris import R
from loadcase import Spec, nom
from shape_base import a
from support import drag


# Surface offsets refer to absolute z, preserving dependence between stack and ledge errors
def corner(a, b, c, d, e, f, h):
    # frame rear, inside of plate, outside of blade, inside of blade, tooth face, relief ceiling, erosion
    G = 0.40 + (b - a) - (d - c)
    D = 1.20 + f - b
    Rz = 1.00 + c - e
    return G, D, Rz, Rz - G - h, (G + D) - Rz + h


def results():
    from itertools import product

    arr = np.array([corner(*q) for q in product(*([[-0.1, 0.1]] * 6), [0, 0.05])])
    print("correlated G,depth,rise,engaged,full depression margin", arr.min(0), arr.max(0))
    for z in [(-0.1, 0.1, 0.1, -0.1, 0.1, 0.1, 0.05), (0.1, -0.1, -0.1, 0.1, -0.1, -0.1, 0)]:
        print(z, corner(*z))
    for E, w, h, g, r, d, wear in [
        (2680, 6.4, 1.2, 0.4, 1.0, 1.2, 0),
        (1345, 6.1, 1, 0.8, 1.0, 1.2, 0.05),
        (3200, 6.7, 1.4, 0, 1.0, 1.2, 0),
        (3200, 6.7, 1.4, 0.4, 1.0, 1.2, 0),
        (1345, 6.1, 1, 0.4, 1.0, 1.2, 0),
        (2680, 6.4, 1.2, 0.35, 1.05, 1.15, 0),
        (2680, 6.4, 1.2, 0.45, 0.95, 1.25, 0.05),
    ]:
        s = Spec(E, h, w, g, r, d, 7.05, 0.84, wear)
        for mu in [0.2, 0.35]:
            for N in [2, 5]:
                logs = []
                for t in [0, 5, 9.625, 10, 15.6, 25, 35, 45, 60, 70, a]:
                    for sign in [1, -1]:
                        out = drag("left", t, N, sign, mu, s)
                        twist = sign * (out["q"][2] + out["q"][5])
                        sl = (nom.slope - twist) / (1 + nom.slope * twist)
                        logs.append(
                            [
                                out["moment"],
                                out["lower"],
                                out["deflect"],
                                out["vm"],
                                (out["moment"] / R / N - sl) / (1 + sl * out["moment"] / R / N),
                                out["err"],
                                abs(abs(out["T"]) * R - out["moment"]),
                            ]
                        )
                v = np.array(logs)
                print(
                    E,
                    g,
                    r,
                    d,
                    mu,
                    N,
                    "M_max,z_min,d_max,vm_max,muFmin,residual,drive_err",
                    np.round([max(v[:, 0]), min(v[:, 1]), *np.max(v[:, 2:], 0)], 5),
                    flush=True,
                )


if __name__ == "__main__":
    results()
