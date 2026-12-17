"""Screen retention and rigid sweep on the two exported bodies. N, mm and kg."""

import csv

import numpy as np
import shapely as sh
import trimesh

from iris import pose, prism, root, tooth, vol
from loadcase import nom, strong, weak
from make import OUT
from motion import shp
from mount import fixed
from shape_base import a, turn, x, y
from support import limit
from zdrive import H, pieces


def audit(side):
    st, fr, tr, cap, p = fixed(side)
    # Positions of the hard stops, not the nominal opening angles, bound travel.
    solid = shp(cap.slice(1.32))
    obstacles = shp(fr.slice(1.29))
    radius = max(np.linalg.norm(sh.get_coordinates(solid) - [x, y], axis=1))
    tab = shp(cap.slice(-0.1))
    # The tooth is flush. Check the swept OUTER profile, not its centre.
    print(side, "flush", cap.bounding_box()[2], fr.bounding_box()[2], "post", tab.area)
    # Enclose all unsampled rigid motion by the length of a half-step on the largest circle.
    steps = 1430
    envelope = radius * np.deg2rad(a / steps / 2)
    closest = min(turn(solid, t).distance(obstacles) for t in np.linspace(0, a, steps + 1))
    hard = [(turn(solid, t) & obstacles).area for t in (-1.2, a + 1.2)]
    print("sweep", radius, envelope, closest, closest - envelope, "overtravel mm2", hard)
    assert closest > envelope and min(hard) > 0.01
    # The shaft is captive even with a 0.71 radial excursion under an intact plate.
    for t in np.linspace(0, a, 13):
        # Keep-out features must exist with either normal load direction.
        assert vol(pose(cap, t, dz=-0.5), fr) > 100 and vol(pose(cap, t, dz=0.6), st) > 10
    print("capture: 13 positions, overtravel +/-0.5 or more")
    # Controlled comparison: remove engagement and the tooth can pass with the same body.
    for t in (2, 35, a - 2):
        assert vol(pose(cap, t, dz=0.40), fr) > 0.1
        assert vol(pose(cap - prism(tooth.buffer(0.02), -0.3, 0.801), t, dz=0.40), fr) < 0.001
    mesh = cap.to_mesh()
    mesh = trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts)
    mass = (
        next(
            float(row["grams"])
            for row in csv.DictReader((OUT / "measurements.csv").open())
            if row["part"] == side + "_door"
        )
        / 1000
    )
    r = np.linalg.norm(mesh.center_mass[:2] - [x, y])
    tongue = pieces(side)[1].volume() * 1.24e-6
    moment = mass * 9.80665 * r
    print(
        "sideways 1g/10g Nmm", moment, 10 * moment, "tooth 10g N", 10 * moment / 29.8, "leaf kg", tongue
    )
    for spec in (nom, weak, strong):
        # Worst lever: lump all the tongue mass at its far end at full radial distance.
        for t in (0, a):
            dz = limit(side, t, spec)[0]
            engage = spec.rise - spec.wear - dz
            # Deflection of a cantilever at its very end, including its rigid distal part.
            end = 32.6 - root
            flex = (end**3 - (end - H) ** 3) / (3 * spec.EI)
            z1 = tongue * 9.80665 * flex
            print(
                "lock",
                spec.E,
                t,
                "gap",
                spec.gap,
                "tilt limit",
                dz,
                "engagement",
                engage,
                "tooth bend 1g",
                z1,
                "10g margin",
                engage - 10 * z1,
                "limit g",
                engage / z1,
                "warpage to bind",
                spec.gap,
                "10g mean MPa",
                10 * moment / 29.8 / (1.45 - 0.3 - 0.71 - 0.10) / engage if engage > 0 else None,
            )
            if spec == nom:
                assert engage > 0.5
    # Old 0.8 mm tooth, same independent axial errors.
    assert weak.rise - 0.20 - weak.gap - weak.wear < 0
    print("old tooth corner", weak.rise - 0.20 - weak.gap - weak.wear)


if __name__ == "__main__":
    for s in ["left", "right"]:
        audit(s)
