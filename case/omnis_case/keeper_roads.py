"""Checks on closed G-code beads, in mm. Coordinates follow keeper.frame."""

import manifold3d as md
import numpy as np
import shapely as sh
import trimesh
from scipy.integrate import cumulative_trapezoid, trapezoid
from scipy.optimize import linprog, nnls
from scipy.spatial import HalfspaceIntersection, cKDTree

from . import ball_load as bl
from . import bezel as cad
from . import ceramic as c
from . import ceramic_checks as cc
from . import ceramic_roads as cr
from . import geom as g
from . import rear_seat_checks as rc
from . import roof_audit as ra
from .keeper import C, F, O, U, box, frame, sector
from .roof_audit import require


def layers(group):
    levels = sorted(group)
    return [(a, h, group[h]) for a, h in zip([0] + levels, levels)]


def centers(group):
    found = []
    normals = []
    for j, u in enumerate(U):
        R, o = c.frame(C, u) if j == 0 else (np.diag(rc.frame(u)[0]), O[j])
        stock = []
        for lo, hi, roads0 in layers(group):
            if hi < o[2] - 3.9 or lo > o[2] + 5.5:
                continue
            xy = (np.array([r[:2] for r in roads0]) * [-1, 1] - o[:2]) @ R[:2, :2]
            lines = sh.linestrings(xy)
            width = np.array([r[2] * 0.5 for r in roads0])
            near = sh.distance(sh.Point(0, 0), lines) < 5.4
            if near.any():
                stock.append((lo - o[2], hi - o[2], lines[near], width[near]))
        if not j:
            xy, v = cr.bearing_center(stock)
            cc.check_load(u, v)
            q = o + R @ [*xy, 0.0]
        else:
            xy, v = rc.bearing(stock, u, normals=True)
            q = o + R @ xy
        found.append(q)
        normals.append(v)
    return np.array(found), normals


def equilibrium(samples, qs, data):
    out = []

    for j, n in enumerate(data):
        ang = np.arange(0.0, 360.0, 5.0) * np.pi / 180.0
        base = np.array([1.0, 0, 0])
        tangent = np.cross(n, base)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        p0 = np.arange(32)[:, None, None] * (np.pi / 16)
        cone = -n + 0.35 * (np.cos(p0) * tangent + np.sin(p0) * np.cross(n, tangent))
        A = np.concatenate([cone, 1.5 * np.cross(n, cone)], axis=2).reshape(-1, 6).T
        least = np.inf
        peak = 0.0
        count = 0
        for r, q, *_ in samples:
            axis = (qs[j] - q) / (r + 1.5)
            d0 = (
                axis * [np.sign(axis[0]), 1.0, 1.0]
                if j
                else c.frame(C, U[j])[0].T @ axis
            )
            t = g.unit(base - d0 * (base @ d0))
            force = d0 + 0.35 * (
                np.cos(ang)[:, None] * t + np.sin(ang)[:, None] * np.cross(d0, t)
            )
            press = np.linalg.solve(n.T, force.T)
            least = min(least, press.min())
            B = -np.c_[force, np.cross(-1.5 * d0, force)]
            for b0 in B:
                weights, _ = nnls(A, b0)
                peak = max(peak, np.linalg.norm(A @ weights - b0))
                count += 1

        require(
            count == 301 * 72 and least > 0.0 and peak < 1e-8,
            "stop friction equilibrium",
        )
        out.append(peak)
    return max(out)


def sweep(h, Q, r):
    pts = []
    for lo, z, roads0 in layers(h):
        pts.extend([[*a, *e, 0.5 * w, lo, z] for a, e, w, _ in roads0])
    p = np.asarray(pts)
    q = Q.mean(axis=0)
    reach = np.linalg.norm(Q - q, axis=1).max()

    def dist(q, p):
        a = p[:, :2]
        v = p[:, 2:4] - a
        e = q[:2] - a
        f = np.clip((v * e).sum(axis=1) / np.maximum((v * v).sum(axis=1), 1e-18), 0, 1)
        xy = np.maximum(0, np.linalg.norm(e - f[:, None] * v, axis=1) - p[:, 4])
        dz = q[2] - np.clip(q[2], p[:, 5], p[:, 6])
        return np.hypot(xy, dz)

    bound = dist(q, p)
    p = p[bound < bound.min() + 2 * reach + 1e-5]
    result = [dist(q, p).min() - d for q, d in zip(Q, r)]
    i = np.argmin(result)
    return result[i]


def stock_points(rows, j):
    # A finite subset of the closed extruded volume, ignoring any possible contribution from interior fill.
    out = []
    rot, o = frame(j)
    for a, z, ts in layers(rows):
        if z < o[2] - 3.2 or a > o[2] + 3.2:
            continue
        xy = np.array([t[:2] for t in ts])
        w = np.array([t[2] * 0.5 for t in ts])
        xy = xy * [-1, 1] - o[:2]
        use = sh.distance(sh.Point(0, 0), sh.linestrings(xy)) <= 3.5
        if not use.any():
            continue
        xy = xy[use]
        w = w[use]
        N = np.ceil(np.linalg.norm(xy[:, 1] - xy[:, 0], axis=1) / 0.08).astype(int) + 1
        i = np.repeat(np.arange(len(w)), N)
        f = (np.arange(len(i)) - np.repeat(np.cumsum(N) - N, N)) / (N[i] - 1)
        q = xy[i, 0] + (xy[i, 1] - xy[i, 0]) * f[:, None]
        theta = np.arange(24) * np.pi / 12
        q = (
            q[:, None, :] + w[i, None, None] * np.c_[np.cos(theta), np.sin(theta)]
        ).reshape(-1, 2)
        q = q[np.linalg.norm(q, axis=1) < 3.1]
        for h in np.linspace(a, z, 3):
            v = np.c_[q, np.full(len(q), h + (-o[2]))]
            out.append(v @ rot)
    return np.vstack(out)


def aperture(clip):
    m = sh.union_all(
        sh.buffer(
            sh.linestrings([v[:2] for v in clip[0.2]]),
            np.array([v[2] for v in clip[0.2]]) * 0.5,
            quad_segs=40,
        )
    )
    part = max(sh.get_parts(m), key=lambda e: e.area)
    rings = [
        sh.Polygon(t) for t in part.interiors if sh.Polygon(t).contains(sh.Point(0, 0))
    ]
    require(len(rings) == 1, "open keeper window")
    (ring,) = rings
    R = sh.minimum_bounding_radius(ring)
    origin = np.array(sh.minimum_bounding_circle(ring).centroid.coords)[0]
    # A simple closed path in real first-layer material winding once around the ball.
    outer = np.linalg.norm(np.array(ring.exterior.coords) - origin, axis=1)
    r0 = outer.max()
    require(abs(r0 - R) < 1e-6 and 2 * r0 < 2.75, "oversized keeper window")
    # every projected point at or beyond the hole and within this outer radius lies in material
    annulus = sh.Point(origin).buffer(1.89, quad_segs=128) - ring
    missed = annulus - m
    require(missed.area < 1e-6, "window continuity")
    return R, origin


def seal(j, cup, clip, shift=0.35, degrees=8, low=-0.13, high=0.25):
    R, origin = aperture(clip)
    mesh = trimesh.creation.icosphere(subdivisions=4)
    u0 = mesh.vertices.copy()
    # closed convex-body boundary. upper hemisphere supported by the socket,
    # negative hemisphere mapped onto a cylindrical skirt and a flat front disk.
    q = u0.copy()
    q *= 0.92
    front = q[:, 2] < 0
    f = np.clip(-q[:, 2] / 0.46, 0, 1)
    q[front, :2] *= np.minimum(
        1 / 0.83, 1 / np.maximum(np.linalg.norm(u0[front, :2], axis=1), 0.01)
    )[:, None]
    tree = cKDTree(stock_points(cup, j))
    dv = np.linspace(low, high, 49)
    theta = np.radians(degrees)
    err = np.diff(dv).max() / 2
    results = []
    for lift in dv:
        q[front, 2] = f[front] * (F + 0.10 - lift)
        tri = q[mesh.faces]
        bary = tri.mean(1)
        # single stationary material witness per triangle: norm is convex on a simplex.
        witness = tree.data[tree.query(bary)[1]]
        dbody = np.linalg.norm(tri - witness[:, None], axis=2).max(axis=1) + err
        rho = np.linalg.norm(tri[:, :, :2], axis=2)
        edge = np.linalg.norm(tri[:, :, :2] - np.roll(tri[:, :, :2], 1, 1), axis=2).max(
            1
        )
        a = tri[:, :, 2] + lift
        # bound plane normal displacement and radius for arbitrary in-plane translation/roll/tilt
        hi = (
            (rho + shift) * np.sin(theta)
            + (np.abs(a) + err) * (1 - np.cos(theta))
            + 2 * err
        )
        ax = np.maximum(0, np.max(abs(a - F - 0.10) + hi - 0.10, axis=1))
        lower_rad = np.maximum(
            0,
            (rho.max(1) - edge - shift) * np.cos(theta)
            - (np.max(abs(a), axis=1) + err) * np.sin(theta)
            - np.linalg.norm(origin),
        )
        hmax = (
            (rho.max() + shift)
            + np.max(abs(a) + err) * np.sin(theta)
            + np.linalg.norm(origin)
        )
        require(hmax < 1.889, "seal outside material")
        dcap = np.hypot(np.maximum(0, R - lower_rad), ax)
        dist = np.minimum(dbody, dcap)
        w = dist.argmax()
        results.append([lift, 1.425 - dist[w], *bary[w], dbody[w], dcap[w]])
    worst = min(results, key=lambda x: x[1])
    require(worst[1] >= 0.050, "escape margin")
    return dict(window_mm=2 * R, margin_mm=worst[1])


def clouds(h, j, d=0.034, x0=-16, x1=5, y0=-5.4, y1=6.0, z0=-2.5, z1=0.91):
    mat, o = frame(j)
    pts = []
    verts = (
        np.array([[x, y, z] for x in [x0, x1] for y in [y0, y1] for z in [z0, z1]])
        @ mat.T
        + o
    )
    for lo, hi, rows in layers(h):
        if hi < verts[:, 2].min() or lo > verts[:, 2].max() or not rows:
            continue
        ls0 = np.array([v[:2] for v in rows]) * [-1, 1]
        keep = (
            (ls0.max(1) > verts[:, :2].min(0) - 0.6)
            & (ls0.min(1) < verts[:, :2].max(0) + 0.6)
        ).all(1)
        if not keep.any():
            continue
        thick = np.array([v[2] * 0.5 for v in rows])[keep]
        shape = sh.union_all(
            sh.buffer(
                sh.linestrings(ls0[keep] - o[:2]),
                thick,
                quad_segs=20 if d > 0.01 else 64,
            )
        )
        q = sh.get_coordinates(sh.segmentize(sh.boundary(shape), d))
        for z in [lo, hi]:
            p = np.c_[q, np.full(len(q), z - o[2])] @ mat
            pts.append(p[((p > [x0, y0, z0]) & (p < [x1, y1, z1])).all(1)])
    return np.vstack(pts)


def profile(group):
    out = []
    for a, b, r in layers(group):
        m = sh.union_all(
            sh.buffer(
                sh.linestrings([s[:2] for s in r]),
                np.array([s[2] * 0.5 for s in r]),
                quad_segs=18,
            )
        )
        sh.prepare(m)
        out.append((F + a, F + b, m))
    return out


def stock(cap):
    p = []
    for lo, hi, m in cap:
        xy = sh.get_coordinates(sh.segmentize(m.boundary, 0.035))
        xy = xy[np.linalg.norm(xy, axis=1) < 1.85]
        if len(xy):
            p.append(np.c_[xy, np.full(len(xy), hi)])
    return np.vstack(p)


def spring(h, delta=0.60):
    # Unit force at notch. The blocking crossbar is 13.41 mm from the hub.

    cross = [(lo, hi, ra.ink(rows)) for lo, hi, rows in layers(h)]
    xs = np.arange(4.63, 14.771, 0.0125)
    stock = []
    for x in xs:
        A = []
        for lo, hi, m in cross:
            edge = sh.LineString([(-x, -2.16), (-x, 2.16)]) & m
            for seg in sh.get_parts(edge):
                if seg.length < 1e-5:
                    continue
                _, y, _, y2 = seg.bounds
                A.append(
                    [
                        seg.length * (hi - lo),
                        (y + y2) / 2,
                        (lo + hi) / 2,
                        seg.length,
                        hi - lo,
                    ]
                )
        area, y, z, wy, hz = np.array(A).T
        ybar = np.average(y, weights=area)
        zbar = np.average(z, weights=area)
        Iz = np.sum(area * ((y - ybar) ** 2 + wy**2 / 12))
        Iy = np.sum(area * ((z - zbar) ** 2 + hz**2 / 12))
        stock.append(
            [
                Iy,
                Iz,
                np.max(abs(z - zbar) + hz / 2),
                np.max(abs(y - ybar) + wy / 2),
                area.sum(),
            ]
        )
    Iy, Iz, cz, cy, A = np.array(stock).T
    n = xs[-1]
    tooth = 13.41
    e = 1997.0
    dist = n - xs
    arm = np.maximum(tooth - xs, 0)
    compliance = trapezoid(dist * arm / Iy, xs) / e
    local = trapezoid(arm * arm / Iy, xs) / e
    force = delta / compliance
    strain = force * cz * dist / (e * Iy) * 100
    stress = 2.0 * arm * cy / Iz
    u = trapezoid(dist**2 / Iy, xs) * force / e
    widths = [
        (h, (m & sh.LineString([(-13.41, -2.0), (-13.41, 2.0)])).length)
        for l, h, m in cross
    ]
    slope = cumulative_trapezoid(dist / Iy, xs, initial=0)
    deflection = cumulative_trapezoid(slope, xs, initial=0)
    pos = np.arange(16001) * 0.001
    bend = (
        np.interp(pos, xs, deflection) + slope[-1] * np.maximum(0, pos - n)
    ) / np.interp(tooth, xs, deflection)
    return dict(
        bend=bend,
        k_direct=1 / local,
        k_tool=1 / compliance,
        x=[xs[0], tooth, n],
        delta=delta,
        tip=u,
        force=force,
        maximum_percent=max(strain),
        at=xs[strain.argmax()],
        tangential_stress=max(stress),
        tangential_at=xs[stress.argmax()],
        widths=widths,
        shear=max(2.0 / A),
        capacity_delta=0.75 * delta / max(strain),
    )


def body(h, j, clip=False):
    R, q = frame(j)
    items = []
    for a, z, r in layers(h):
        if not clip and (z < q[2] - 12 or a > q[2] + 12.0):
            continue
        xy = np.array([t[:2] for t in r])
        w = np.array([t[2] for t in r]) / 2
        if not clip:
            xy = xy * [-1, 1] - q[:2]
        mask = sh.distance(sh.Point(0, 0), sh.linestrings(xy)) < 19
        xy = xy[mask]
        w = w[mask]
        if not mask.any():
            continue
        shps = sh.union_all(sh.buffer(sh.linestrings(xy), w, quad_segs=18)).simplify(
            0.0008, preserve_topology=True
        )

        path = []
        for poly in sh.get_parts(sh.orient_polygons(shps)):
            if poly.area < 0.00001:
                continue
            path.append(np.array(poly.exterior.coords)[:-1])
            path.extend(np.array(q.coords)[:-1] for q in poly.interiors)
        obj = (
            md.CrossSection(path, md.FillRule.Positive)
            .extrude(z - a)
            .translate((0, 0, a + (F if clip else -q[2])))
        )
        items.append(obj)
    return items if clip else [g.move(m, R.T, [0.0, 0.0, 0.0]) for m in items]


def proj(a):
    m = a.project()
    out = sh.Polygon()
    for lp in m.to_polygons():
        out = out.symmetric_difference(sh.Polygon(lp).buffer(0))
    return out


def project(parts, cube, turn=False):
    pool = []
    for m in parts:
        x = m ^ cube
        if not x.is_empty():
            pool.append(proj(x.rotate([90, 0, 0]) if turn else x))
    return sh.union_all(pool)


def prism(m, z0, z1):
    paths = []
    for poly in sh.get_parts(sh.orient_polygons(m)):
        if not hasattr(poly, "exterior"):
            continue
        paths.append(np.array(poly.exterior.coords)[:-1])
        paths.extend(np.array(q.coords)[:-1] for q in poly.interiors)
    return (
        md.CrossSection(paths, md.FillRule.Positive)
        .extrude(z1 - z0)
        .translate([0, 0, z0])
    )


def body2(h, j):
    mat, o = frame(j)
    crop = box(-14.23, -12.55, 1.77, 3.0, -0.56, 0.45)
    p = (
        np.array(
            [
                [x, y, z]
                for x in [-14.23, -12.55]
                for y in [1.77, 3.0]
                for z in [-0.56, 0.45]
            ]
        )
        @ mat.T
        + o
    )
    pieces = []
    for a, b, rows in layers(h):
        if a > p[:, 2].max() or b < p[:, 2].min():
            continue
        plane = np.array([r[:2] for r in rows]) * [-1.0, 1.0]
        use = (
            (plane.min(1) < p[:, :2].max(0) + 0.6)
            & (plane.max(1) > p[:, :2].min(0) - 0.6)
        ).all(1)
        if not use.any():
            continue
        w = np.array([r[2] / 2 for r in rows])[use]
        m = sh.union_all(
            sh.buffer(sh.linestrings(plane[use] - o[:2]), w, quad_segs=48)
        ).simplify(0.0001)
        solid = g.move(prism(m, a - o[2], b - o[2]), mat.T, [0.0, 0.0, 0.0]) ^ crop
        if not solid.is_empty():
            pieces.append(solid)
    return pieces


def wall_profile(h, k, j, thresh=5.0e-8):
    u = body2(h, j)
    # Material above first three layers only, inside the tooth.
    tooth = g.union_all(
        prism(
            sh.union_all(
                sh.buffer(
                    sh.linestrings([r[:2] for r in rows]),
                    np.array([r[2] * 0.5 for r in rows]),
                    quad_segs=48,
                )
            ).intersection(sh.box(-14.06, 1.1, -12.77, 2.25)),
            F + a,
            F + b,
        )
        for a, b, rows in layers(k)
        if b > 0.6
    )

    def height(a):
        rot = tooth.rotate([0.0, 0.0, -a])

        def test(d):
            z = rot.translate([0.0, 0.0, -d])
            return sum(abs((part ^ z).volume()) for part in u) > thresh

        if not test(0.0):
            return 0.0
        l = 0.0
        r = 0.65
        for _ in range(15):
            mid = (l + r) * 0.5
            if test(mid):
                l = mid
            else:
                r = mid
        return r

    # First take the same coarse scan as A21, then fill every 0.005 degree interval on the rising portion.
    arr = np.arange(0, 2.201, 0.025)
    d = np.array([height(a) for a in arr])
    require(d.max() > 0.35, "missing detent wall")
    start = max(0, np.flatnonzero(d > 0)[0] - 1)
    end = min(len(d) - 1, np.flatnonzero(d >= d.max() - 0.001)[0] + 1)
    a = np.arange(start * 5, end * 5 + 1) * 0.005
    values = np.array([height(v) for v in a])

    return a, values


def barrier(angles, heights, beam, lift):
    require(beam["maximum_percent"] <= 0.75, "release tongue strain")
    # Pose limits already allow 0.1 mm at each opposed pair. Compute
    # the reverse barrier separately with the same tolerance.
    residual = max(heights) - lift
    require(residual > 0, "lost detent overlap")
    energy = 0.5 * beam["k_direct"] * np.maximum(0, heights - 0.10) ** 2
    force = max(np.diff(energy) / (13.41 * np.radians(np.diff(angles))))
    require(force >= 2, "reverse rotation barrier")
    return dict(
        residual_mm=residual, reverse_N=force, strain_pct=beam["maximum_percent"]
    )


def engagement(roof, ear):
    return (roof.buffer(-0.05) & ear.buffer(-0.05)).area


def lands(cup, cap):
    # The opposed lands need not engage at the same height. Sweep five
    # distinct bearing areas and erode both partners independently.
    areas = []
    for a in [-139, -54, 54, -1, 1]:
        if abs(a) > 1:
            W = sector(a - 17.0, a + 17.0, 2.54, 3.66, -2.1, 0.76)
            levels = [-0.4, -0.23, -0.08, 0.04, 0.12, 0.18]
        else:
            W = box(-10.45, -7.36, 2.45, 3.48, -2.48, 0.36).scale([1, a, 1])
            levels = [-1.36, -1.18, -1.08, -0.962]
        area = max(
            engagement(
                project(cup, W ^ box(-11, 4, -4, 4, -2.6, z)),
                project(cap, W ^ box(-11, 4, -4, 4, z + 0.015, 1)),
            )
            for z in levels
        )
        require(area > 0, f"missing bearing area {a}")
        areas.append(area)
    return areas


def clearance(gap):
    require(gap >= 0.25, f"loaded road clearance {gap:.6f}")
    return gap


def states(qs, samples, cup):
    arms = np.r_[
        0, bl.arm(cup, qs[1])[0], bl.arm(cup.mirror((1, 0, 0)), qs[2] * [-1, 1, 1])[0]
    ]
    Q = []
    R = []
    extra = []
    for r, q, lens, pcb in samples:
        axes = (qs - q) / (r + 1.5)

        def offset(f, t):
            return np.linalg.solve(axes, cc.reactions(axes, f, t) * arms)

        a = offset(0, 0)
        dp = offset(1.0, 0) - a
        du = offset(0.0, 1.0) - a
        # Bound displacement between rectangular load corners by linearity.
        extra.append(max(np.linalg.norm(2.5 * dp + s * 0.25 * du) for s in [-1, 1]))
        for press, up in [(0, 0), (0, 0.5), (0.2, 0), (0.5, 0), (5, 0), (5, 0.5)]:
            Q.append(q + offset(press, up))
            R.append(r)
    return np.array(Q), np.array(R), max(extra)


def raster(k, erosion=0.006):
    # 8 micrometre grid. Erode each deposited capsule by more than half
    # the cell diagonal: a marked cell is entirely inside the road.
    mask = np.zeros((1000, 2500), np.uint8)
    for i, (_, _, rows) in enumerate(layers(k)):
        for start, end, width, _ in rows:
            a, b = (np.array([start, end]) + [16, 4]) * 125
            r = (width * 0.5 - erosion) * 125
            lo = np.maximum(0, np.floor(np.minimum(a, b) - r)).astype(int)
            hi = np.minimum(mask.shape[::-1], np.ceil(np.maximum(a, b) + r) + 1).astype(
                int
            )
            y, x = np.ogrid[lo[1] : hi[1], lo[0] : hi[0]]
            u, v = x - a[0], y - a[1]
            dx, dy = b - a
            t = np.clip((u * dx + v * dy) / max(dx * dx + dy * dy, 1.0e-16), 0, 1)
            section = mask[lo[1] : hi[1], lo[0] : hi[0]]
            section[(u - dx * t) ** 2 + (v - dy * t) ** 2 <= r * r] |= 1 << i
    return mask


def planes(q, mask, delta, angle, rim):
    rot = g.rot_z(angle)[:2, :2]
    x, y = ((q[:, :2] - delta) @ rot).T
    z = q[:, 2]
    i, j = np.rint((x + 16) * 125).astype(int), np.rint((y + 4) * 125).astype(int)
    inside = (i >= 0) & (i < 2500) & (j >= 0) & (j < 1000)
    code = np.zeros(len(i), int)
    code[inside] = mask[j[inside], i[inside]]
    valid = code > 0
    x, y, z, code = (u[valid] for u in (x, y, z, code))
    lo = F + 0.2 * np.log2(code & -code)
    hi = F + 0.2 * (1 + np.floor(np.log2(code)))
    up = z < (lo + hi) * 0.5
    d = np.where(up, lo - z, z - hi)
    # Retain one witness per cell and face. Removing constraints only
    # enlarges the allowed lift and tilt region.
    key = (
        np.rint((x + 16) * 4).astype(int) * 40 + np.rint((y + 4) * 4).astype(int)
    ) * 2 + up
    mins = np.full(8000, np.inf)
    np.minimum.at(mins, key, d)
    keep = (d == mins[key]) & (d <= 0.54)
    rows = (np.c_[np.ones(len(x)), x, y] * np.where(up, 1.0, -1.0)[:, None])[keep]
    m = rim[:, :2] @ rot.T + delta
    e = 2.25 - np.sum(m * m, axis=1)
    valid = (e > 0) & (rim[:, 2] < -0.25)
    bead = -np.c_[np.ones(valid.sum()), rim[valid, :2]]
    rhs = -np.sqrt(e[valid]) - rim[valid, 2]
    return np.vstack([rows, bead]), np.r_[d[keep] + 0.1, rhs + 0.05]


def corners(A, b):
    z = np.zeros(3)
    if min(b) < 0.001:
        res = linprog(
            [0.0, 0.0, 0.0, -1.0],
            A_ub=np.c_[A, np.ones(len(A))],
            b_ub=b,
            bounds=[(None, None)] * 4,
            method="highs",
        )
        if not res.success or res.x[3] <= 1e-7:
            return
        z = res.x[:3]
    v = HalfspaceIntersection(np.c_[A, -b], z).intersections
    require(np.isfinite(v).all(), "unbounded keeper pose")
    return v


def poses(h, k, j, at, radii, extra):
    # Linearized rigid lift/tilt. For each planar pose, the safe side
    # of each sphere/plane constraint is convex in these three variables.
    # Test every extreme point, extending the face across the entire hole.
    from itertools import product

    q = clouds(h, j, 0.04, -15.7, 3.95, -3.84, 3.84, -1.6, 0.77)
    q = q[
        (q[:, 0] > -5.0)
        | ((abs(q[:, 1]) > 1.85) & (q[:, 0] < -7.3))
        | (q[:, 0] < -12.0)
    ]
    rim = stock(profile(k))
    mask = raster(k)

    def grid(values):
        rows = []
        for x, y, w in values:
            vs = corners(*planes(q, mask, [x, y], w, rim))
            if vs is None:
                continue
            xy = (at[:, :2] - [x, y]) @ g.rot_z(w)[:2, :2]
            slopes = vs[:, 1:]
            gap = (
                (F - at[:, 2, None] - vs[:, 0] - xy @ slopes.T)
                / np.sqrt(1 + (slopes**2).sum(1))
                - radii[:, None]
                - 0.05
            ).min()
            lift = max((vs @ [1, -13.41, t]).max() for t in (-2.02, 2.02))
            rows.append((gap, x, y, w, lift))
        require(rows, "no admissible keeper pose")
        return rows

    d = np.arange(-0.2, 0.201, 0.05)
    rows = grid(product(d, d, np.arange(-2.0, 2.01, 0.5)))
    _, x, y, w, _ = min(rows)
    d = np.arange(-0.04, 0.041, 0.01)
    rows += grid(product(x + d, y + d, w + np.arange(-0.5, 0.501, 0.125)))
    return clearance(min(rows)[0] - extra), max(row[-1] for row in rows)


def installation(h, k, j, center, beam):
    """Slide in with tongue raised, turn, then release. Bound the allowed
    displacement of the outer ears for each rim displacement at the ball."""
    q = clouds(h, j, 0.020, -17.0, 5.0, -5.5, 16.8, -6.6, 0.92)
    mat, o = frame(j)
    dr = (center - o) @ mat
    contact = []
    for _, top, roads in layers(k):
        d = sh.distance(
            sh.linestrings([r[:2] for r in roads]), sh.Point(0, 0)
        ) - np.array([r[2] * 0.5 for r in roads])
        edge = d.min() - np.linalg.norm(dr[:2])
        if edge < 1.5:
            contact.append(F + top + np.sqrt(1.5**2 - edge**2) - dr[2])
    rim = max(contact)
    path = [(-53, z, 0.60) for z in np.arange(4.6, 0.01, -0.1)]
    path.extend((a, 0.0, 0.60) for a in np.arange(-53.0, 0.001, 0.25))
    path.extend((0.0, 0.0, v) for v in np.linspace(0.60, 0.0, 21))
    # A fast lookup for the interior. Test boundary cells against the
    # deposited bead polygons themselves to avoid rounding thin gaps away.
    inner = raster(k)
    outer = raster(k, -0.006)
    levels = profile(k)
    bend = beam["bend"]
    minimum = np.inf
    for a, dz, travel in path:
        x, y = (q[:, :2] @ g.rot_z(a)[:2, :2]).T
        z = q[:, 2] + dz - F
        near = (abs(y) <= 3.52) & (x >= -15.6) & (x <= 3.0) & (z <= 1.44) & (z >= -1.2)
        x, y, z = x[near], y[near], z[near]
        z += (
            travel
            * (abs(y) < 2.21)
            * bend[np.clip(np.rint(-x * 1000).astype(int), 0, 16000)]
        )
        col, row = (
            np.rint((x + 16) * 125).astype(int),
            np.rint((y + 4) * 125).astype(int),
        )
        bits = inner[row, col].astype(int)
        uncertain = (bits != outer[row, col]) & (z >= -0.25) & (z <= 1.44)
        for index, (_, _, m) in enumerate(levels):
            bits[uncertain] |= (
                sh.contains_xy(m, x[uncertain], y[uncertain]).astype(int) << index
            )
        keep = (bits > 0) & (z >= -0.25) & (z <= 1.44)
        x, y, z, bits = (v[keep] for v in (x, y, z, bits))
        front = 0.2 * np.log2(bits & -bits)
        rear = 0.2 * (1 + np.floor(np.log2(bits)))
        r = np.hypot(x, y)
        ramp = np.clip((r - 1.59) / 1.13, 0.0, 1.0)
        ear = ramp * np.clip((7.2 - r) / 3.58, 0.0, 1.0)
        up = z < (front + rear) / 2
        offset = max(0.0, rim - dz) * (1.0 - ramp)
        penetration = np.where(up, z - front + offset, rear - z - offset)
        flex = ear > 1e-8
        require(penetration[~flex].max(initial=-1.0) <= 0, "blocked keeper insertion")
        low = max(0.0, (penetration[up & flex] / ear[up & flex]).max(initial=-0.24))
        high = -(penetration[~up & flex] / ear[~up & flex]).max(initial=-0.24)
        minimum = min(minimum, high - low)
    require(minimum > 0, "blocked ear rotation")
    return dict(poses=len(path), flex_range_mm=minimum)


def audit(h, clips, cup):
    qs, normals = centers(h)
    samples = list(cc.focus(qs, cad.p, np.linspace(*cc.RADII[::2], 301)))
    error = equilibrium(samples, qs, normals)
    Q, radii, extra = states(qs, samples, cup)
    gap = clearance(sweep(h, Q * [-1, 1, 1], radii) - 0.05 - extra)
    reports = []
    for j, clip in enumerate(clips):
        # Cup STL is reflected in X. Undo the corresponding local Y
        # rotation component before measuring each separate toolpath.
        k = (
            clip
            if j == 2
            else {
                z: [(a * [1, -1], end * [1, -1], w, f) for a, end, w, f in row]
                for z, row in clip.items()
            }
        )
        report = seal(j, h, k)
        report["bearing_mm2"] = lands(body(h, j), body(k, j, True))
        a, d = wall_profile(h, k, j)
        beam = spring(k)
        report.update(installation(h, k, j, qs[j], beam))
        at = (Q - O[j]) @ frame(j)[0]
        bound, lift = poses(h, k, j, at, radii, extra)
        report.update(barrier(a, d, beam, lift), clearance_mm=bound)
        reports.append(report)
    return qs, dict(loaded_gap_mm=gap, equilibrium_residual=error, locks=reports)
