"""Contact of the front land and the lid, before choosing the rotor."""

import numpy as np
from manifold3d import CrossSection as CS

from omnis_a import geom as g


def disk(radius, chord, angle):
    return (CS.circle(radius, 144) ^ g.rect(chord - 10, 0, 20, 24)).rotate(angle)


def compare():
    for radius, chord, travel in [(6, 3.1, 55), (7.25, 3.1, 72), (7.85, 3.1, 72)]:
        ledge = g.rect(10.0, 0, 10, 30)

        def contact(turn, radius=radius, chord=chord, travel=travel, ledge=ledge):
            return (disk(radius, chord, turn - travel) ^ ledge).area()

        lost = next(t for t in np.arange(0, travel + 0.1, 0.1) if not contact(t))
        print(
            radius,
            travel,
            "contact",
            contact(0),
            "release",
            lost,
            "cam arc",
            np.radians(travel - lost) * radius,
            "rim",
            9.35 - 0.618 - 0.4 - radius,
            "ratio",
            (radius - 1.5) / radius,
        )


def finished():
    from .geometry import knob, lid, spin

    plate = lid().slice(2.16)
    for turn in (0, 6, 18, 36, 45, 48, 50, 52, 54):
        face = spin(knob(), turn).slice(1.79)
        area = (face ^ plate).area()
        worn = (
            g.grow(face, -0.20) ^ g.grow(plate.translate((0.35, 0.40)), -0.20)
        ).area()
        print(turn, area, 5 / area if area else None, worn)


if __name__ == "__main__":
    compare()
    finished()
