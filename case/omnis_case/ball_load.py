"""Static support and elastic clearance in the installed trackball frame."""

import numpy as np
import shapely as sh
from trimesh.triangles import closest_point

from . import bezel as cad, ceramic_checks as cc, ceramic_roads, fixture_checks
from .roof_audit import require


def surface(solid, point, start, end):
    x, y = point[:2]
    hits = solid.ray_cast([x, y, start], [x, y, end])
    require(bool(hits), "missing cup contact")
    return hits[0].position[2]


def mount(cup, upper, foot, allowance=(0.0, 0.0, 0.0)):
    """Compare the three chamfers and four rear pads on the mating solids."""
    raw, front, rear = [], [], []
    for (a, w, r), comp in zip(cad.FLANGE_FACES, allowance, strict=True):
        for d in (0.35, 0.65, 0.8):
            for y in (-w / 4, 0, w / 4):
                pt = cad.g.rot_z(a) @ [r + d, y, 0]
                lift = comp + cad.FLANGE_TAPER * (d + cad.BEVEL_Z - 1.2) if comp else 0.0
                gap = surface(cup, pt, -1, 4) - surface(upper, pt, 3, 0)
                raw.append(gap)
                front.append(gap - lift)
    for side in (-1, 1):
        for pt in [[x, y, 0] for x in (27, 27.5) for y in (5.7, 6.3)] + [
            cad.xyz(a, r) for a in (246, 247, 248) for r in (28.6, 28.75)
        ]:
            xy = np.array(pt) * [side, 1, 1]
            rear.append(surface(foot, xy, 24, 28) - surface(cup, xy, 27, 25))
    require(max(map(abs, front)) < 0.0001, f"front flange gap {front}")
    require(max(map(abs, rear)) < 0.0001, f"rear post gap {rear}")
    # A rigid axial translation ends at the first post, not the last one.
    return dict(window_mm=(min(raw), max(raw)), window_error_mm=max(map(abs, front)),
                post_error_mm=max(map(abs, rear)), post_play_mm=max(0., min(rear)))


def posts():
    """Parallel compliance of four posts, counting only two perimeter roads."""
    d = cad.R[:, 2]
    k = 0.0
    for group, pt in [
        (cad.fixtures.cup_towers(cad.p, cad.LAY), [27, 6, 0]),
        (cad.shell._ball_lock_pillars(cad.p, cad.LAY), [15, -22, 0]),
    ]:
        group = group.decompose()
        require(len(group) == 2, "missing post")
        pt[2] = cad.BACK + cad.p.cheek_gap
        for part in group:
            z = min((cad.O + cad.R @ pt)[2], part.bounding_box()[5] - 0.15)
            dx, _ = fixture_checks.section_stiffness(
                part,
                z,
                [d],
                np.linalg.norm(d[:2]),
                cad.p.compression_modulus,
                cad.p.foot_h,
                part.slice(z - 0.05),
                track=True,
            )
            k += 1 / dx
    return k


def arm(cup, origin):
    """Bending and axial compliance along the contact normal, per unit force."""
    web = cup ^ cad.box(0, 35, -34, 34, 26, 37)
    E = cad.p.compression_modulus
    axis = (origin - cad.C) / 29
    travel = peak = 0.0
    levels = np.linspace(cad.BACK + cad.p.cheek_gap, origin[2], 161)
    for a, b in zip(levels, levels[1:]):
        z = (a + b) / 2
        part = max(sh.get_parts(cad.g.planar_slice(web, z)), key=lambda f: f.area)
        inv, stress = ceramic_roads.section_properties(part)
        offset = origin[:2] - part.centroid.coords[0]
        moment = (origin[2] - z) * axis[:2] - offset * axis[2]
        travel += (b - a) * (moment @ inv @ moment + axis[2] ** 2 / part.area) / E
        peak = max(peak, np.abs(stress @ moment + axis[2] / part.area).max() / E)
    return travel, peak


def gap(solid, states):
    """Use the exact closest triangles, culling only by the triangle inequality."""
    mesh = solid.to_mesh()
    triangles = np.asarray(mesh.vert_properties, dtype=float)[mesh.tri_verts, :3]

    def distances(t, q):
        xy = closest_point(t, np.broadcast_to(q, (len(t), 3)))
        return np.linalg.norm(xy - q, axis=1)

    nominal = distances(triangles, cad.C)
    radius = max(np.linalg.norm(q - cad.C) for q, r in states)
    near = triangles[nominal <= nominal.min() + 2 * radius + 1e-5]
    result = min(distances(near, q).min() - r for q, r in states)
    require(result >= 0.25, f"loaded clearance {result:.6f} mm")
    return result


def inspect(cup, face, foot, centers):
    k = posts()
    arms = [arm(cup, centers[1]), arm(cup.mirror((1, 0, 0)), centers[2] * [-1, 1, 1])]
    compliance = np.r_[0, [x for x, _ in arms]]
    states, base = [], []
    margin = np.full(3, np.inf)
    side = []
    peak = play = 0.0
    # The load box is affine at each diameter. Check its four corners
    # plus the previous failure load and a light operating load.
    for r, q, _, _ in cc.focus(centers, cad.p, np.linspace(*cc.RADII[::2], 301)):
        axes = (centers - q) / (r + 1.5)
        # Axial motion to first contact with a rear bearing. Positive
        # reactions throughout the load box keep the ball seated there.
        delta = centers[1:] - q
        stop = delta[:, 2] - np.sqrt((r + 1.5)**2 - np.sum(delta[:, :2]**2, axis=1))
        play = max(play, stop.min())
        for press, up in [(0, 0), (0, 0.5), (0.2, 0), (0.5, 0), (5, 0), (5, 0.5)]:
            n = cc.reactions(axes, press, up)
            margin = np.minimum(margin, n)
            if r == 27.5 and press in (0, 0.5) and not up:
                change = np.linalg.solve(axes.T, [1, 0, 0])
                side.append(min(n[1:] / abs(change[1:])))
            peak = max(peak, max(n[1:] * [e for _, e in arms]))
            q1 = q + np.linalg.solve(axes, n * compliance)
            states.append((q1, r))
            base.append((q1 + [0, 0, press / k], r))
    require(peak < 0.0085, "rear arm strain")
    return dict(
        minimum_N=margin,
        ball_play_mm=play,
        side_N=side,
        arm_mm_N=max(compliance),
        post_N_mm=k,
        arm_strain=peak,
        cup=gap(cup, states),
        bezel=gap(face, states),
        foot=gap(foot, base),
    )
