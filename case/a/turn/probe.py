"""Straight 1 mm probe. Conservative screen of candidate rays, not proof for a cone."""

import numpy as np

from .cell import cell, lead, lug
from .geometry import B, g, pieces


def silhouette(m, dx, dy):
    matrix = np.array([[1.0, 0, -dx, 0], [0, 1.0, -dy, 0], [0, 0, 1.0, 0]])
    return m.transform(matrix).project().simplify(0.002)


def scan(side, loss=0.0, offset=(0, 0), uncovered=False, wrapped=True):
    items = pieces(side)
    panel = items.pop("lid").translate((*offset, 0))
    wall = g.union_all(items.values()) ^ B(0, 43, -34, 34, -1, 5.1)
    # At each slice, the intersection of a tilted rod contains a radius .5 disk.
    # A shift of the centre with z can disqualify paths through a staggered slit.
    layers = []
    for z in (0.25, 0.55, 1.25, 1.7, 2.3, 2.9, 3.25, 3.95, 4.2, 4.6, 4.96):
        block = wall.slice(z)
        if not uncovered:
            block += panel.slice(z)
        layers.append((z, g.grow(block, 0.498 - loss, True)))
    # Compare terminal faces and local leads with an uninsulated can.
    targets = cell()
    if wrapped:
        targets -= B(10, 40, -24.95, 24.25, 0, 25)
    targets += lug(False) + lug(True)
    for neg in (True, False):
        targets += lead(side, neg) ^ B(10, 37, -35, 35, 5, 21)
    source = g.rect(19.5, 0, 36.8, 59)
    worst = (0.0, 0, 0)
    total = nonzero = 0
    for theta in range(0, 81, 5):
        for phi in range(0, 360, 15 if theta else 360):
            dx, dy = np.tan(np.radians(theta)) * np.array(
                [np.cos(np.radians(phi)), np.sin(np.radians(phi))]
            )
            reach = source
            for z, block in layers:
                reach -= block.translate((-z * dx, -z * dy))
                if reach.is_empty():
                    break
            if not reach.is_empty():
                target = g.grow(
                    silhouette(targets, dx, dy), 0.51 / np.cos(np.radians(theta)), True
                )
                area = (reach ^ target).area()
                nonzero += int(area > 1.0e-5)
                worst = max(worst, (area, theta, phi))
            total += 1
    return total, nonzero, worst


if __name__ == "__main__":
    for side in ("left", "right"):
        print(side, "bare", scan(side, wrapped=False))
        for loss, offset in [(0, (0, 0)), (0.2, (0.35, 0.40)), (0.2, (-0.35, -0.40))]:
            print(side, loss, offset, scan(side, loss, offset), flush=True)
