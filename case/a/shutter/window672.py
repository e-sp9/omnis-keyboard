"""Internal I/O braces. Apply in print coordinates, after mirroring and subtracting ADD."""

from omnis_a import geom as g
from omnis_a import rear


def io_support(carrier, side, seat=-0.155, shoulder=0.94):
    origin = (50 if side == "left" else -50, 42.45, 7.96)
    for a, b in [(-9.6, -8.59), (20.69, 21.7)]:
        carrier += rear.along_x(
            [(0.20, -3.18), (1.02, -2.36), (1.02, -2.30), (0.20, -2.30)], a, b
        ).translate(origin)
    for a, b in [(8.49, 10.25), (15.35, 17.51)]:
        carrier -= g.box(a, b, -0.5, seat, 7.01, 7.24).translate(origin)
        carrier -= g.box(a, b, shoulder, 1.155, 7.03, 7.64).translate(origin)
    return g.weld(carrier)
