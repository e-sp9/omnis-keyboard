"""Regular hex at bearing, one broad course, cylindrical transition guard."""

from math import cos, pi

from manifold3d import CrossSection as C
from manifold3d import Manifold as M


def open_seat(frame, x, y, z=8.6, plane=2.6, seat=1.48, width=1.54, clip=3.28, shaft=1.23):
    def cyl(r, a, b, r2=None, n=360):
        return M.cylinder(b - a, r, r if r2 is None else r2, n).translate((x, y, a))

    frame += cyl(3.30 if y < 0 else 3.45, plane - 0.2, z)
    frame -= cyl(2.25, -1, z - 0.4)
    frame -= cyl(2.20, z - 0.50, z, n=120)
    aperture = C.circle(seat / cos(pi / 6), 6)
    outside = aperture.offset(width, circular_segments=120) ^ C.circle(clip, 120)
    frame += (outside - aperture).extrude(z + 0.2 - z).translate((x, y, z))
    frame += cyl(2.99, z + 0.2, z + 1.2, 2.25, 96)
    frame -= cyl(1.515, z + 0.2, z + 0.6, n=120)
    frame -= cyl(1.36, z + 0.5, z + 0.8, n=120)
    return frame - cyl(shaft, z + 0.7, z + 1.6, n=120)
