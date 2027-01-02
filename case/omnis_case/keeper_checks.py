"""Verify the released meshes in the three local seat frames."""
import numpy as np

from . import bezel, geom, keeper
from .roof_audit import require


def symmetry(part):
    require(abs((part - part.mirror((0, 1, 0))).volume()) < 1e-5, "chiral keeper")


def bearing_stock(seat, reference):
    # Retain the entire CAD footprint, including both ends of every hood.
    # An aggregate projected area alone could conceal a notch or split.
    missing = reference - seat
    for angle in (-139, -54, 54):
        region = keeper.sector(angle-17, angle+17, 2.54, 3.75, -2.1, .20)
        require(abs((missing ^ region).volume()) < .0005, f"missing ear hood {angle}")
    for side in (-1, 1):
        region = geom.box(-10.48, -7.82, 2.45, 3.46, -2.35, -.9).scale((1, side, 1))
        require(abs((missing ^ region).volume()) < .0005, f"missing rail hood {side}")
    wall = geom.box(-13.8, -13.01, 2.1, 2.46, -.22, .32)
    require(abs((missing ^ wall).volume()) < .0005, "missing detent wall")


def inspect(cup, part):
    symmetry(part)
    expected = keeper.keeper()
    require(abs((part - expected).volume()) + abs((expected - part).volume()) < 1e-5,
            "keeper profile or identification mark")
    design = bezel.bayonet(stop=bezel.PRINT_STOP)
    flipped = part.rotate((180, 0, 0)).translate((0, 0, 2*keeper.F+keeper.H))
    wrong = [part.rotate((0, 0, 180)), flipped, flipped.rotate((0, 0, 180))]
    results = []
    for j in range(3):
        mat, origin = keeper.frame(j)
        rotation = np.diag([-1, 1, 1]) @ mat @ np.diag([1, -np.linalg.det(mat), 1])
        require(abs(np.linalg.det(rotation)-1) < 1e-9, "improper keeper pose")
        physical = geom.move(part, rotation, origin*[-1, 1, 1])
        target = keeper.installed(part, j).mirror((1, 0, 0))
        require(abs((physical-target).volume()) < 1e-5, "incorrect keeper pose")
        seat = keeper.local(cup, j)
        bearing_stock(seat, keeper.local(design, j))
        clash = abs((seat ^ part).volume())
        require(clash < .0005, "keeper interference")
        blocked = min(abs((seat ^ pose).volume()) for pose in wrong)
        require(blocked > 1., "unblocked reversed keeper")
        results.append((clash, blocked))
    return results
