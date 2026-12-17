import numpy as np

from iris import R
from loadcase import nom
from make import OUT
from shape_base import a
from support import drag


def evaluate():
    for sign in [1, -1]:
        for mu in [0.35, 0.20]:

            def row(t):
                info = drag("left", t, 5, sign, mu)
                return [
                    t,
                    *[
                        info[k]
                        for k in (
                            "moment",
                            "lower",
                            "deflect",
                            "vm",
                            "rear",
                            "front",
                            "ratio",
                            "err",
                            "iterations",
                        )
                    ],
                    info["q"][1] + info["q"][4],
                    info["q"][2] + info["q"][5],
                ]

            m = np.array([row(t) for t in np.arange(0, a + 0.001, 0.05)])
            centers = [m[m[:, 1].argmax(), 0], m[m[:, 2].argmin(), 0], m[m[:, 4].argmax(), 0]]
            m = np.r_[
                m,
                np.array(
                    [
                        row(t)
                        for t in np.unique(
                            np.concatenate(
                                [np.arange(max(c - 0.12, 0), min(c + 0.12, a), 0.005) for c in centers]
                            )
                        )
                    ]
                ),
            ]
            print(sign, mu, len(m), "peak", m[m[:, 1].argmax()], "min", m.min(0), "max", m.max(0))
            np.savetxt(
                OUT / f"fine-{sign}-{mu}.csv",
                m,
                delimiter=",",
                header="deg,torque,zover,z,stress,roof,front,ratio,residual,iterations,radial,tangential",
            )
            # changing contact slopes in world frame. nominal horizontal capacity
            slope = nom.slope
            direction = (slope - sign * m[:, 11]) / (1 + sign * slope * m[:, 11])
            print(
                "normal min M/contact,minimum margin,muF needed",
                min(direction * (5 * R)),
                min(direction * (5 * R) - m[:, 1]),
                max((m[:, 6 + 1] * sign - direction) / (1 + direction * m[:, 7] * sign)),
            )


if __name__ == "__main__":
    evaluate()
