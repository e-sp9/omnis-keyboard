"""Tilt of the left encoder card and dial when the exposed rim is pushed.

Card frame (left_corner.encoder_transform): x across, y towards the bezel, z up the dial axis,
z = 0 at the bottom of the card. The card, the encoder and the dial move as one rigid stack.

1. Rigid play with lift-off. Intersect the admissible translations at the supporting planes of the
   seats and screw heads for each rotation. Assume adequate preload to prevent sliding at the ears.
2. Elastic part at 5 N. Voxel FEM (eight-node bricks) of the retainer and the two module posts it
   is screwed to, each with the module within POST of its axis (the right post is merged with the side
   wall of the module). The post roots and the cut sides are fixed, and the card is rigid and bonded
   to the two ear bosses.
   The dial disk and the shaft are added with the beam bounds of left_checks.encoder_loads.
3. Negative control. The reference retainer, gauge and dial of main cb372be are rebuilt from the same
   code, matched by SHA-256 against the STLs of that release, and must fail the same limits.

EC12E's own shaft play is excluded (no datasheet value; measured on the part).
"""

import hashlib
import io

import numpy as np
from manifold3d import Manifold
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

from . import fasteners as b, geom as g, left_corner as c, shell

PLAY_LIMIT = 0.05      # rim travel when the push is reversed at +-0.5 N (mm)
RIM_LIMIT = 0.10       # rim displacement at 5 N (mm)
TILT_LIMIT = 0.5       # tilt of the dial at 5 N (deg)
FORCE = 5.0
VOXEL = 0.5
NU = 0.35
POST = 5.0             # module kept round each retainer post in the FEM (mm, half width of the square)
REFERENCE = "cb372be"  # Seat-only retainer used as a negative control


def card_frame(p, lay):
    """World -> card frame."""
    r, o = shell.ball_cup_frame(p, lay)
    re, oe = c.encoder_transform(p)
    rot = r @ re
    return lambda m: g.move(m, rot.T, -rot.T @ (o + r @ oe))


def pushes(p):
    """Opposing pairs of (label, point on the exposed rim, unit force)."""
    rd, od = c.dial_frame(p)
    re, oe = c.encoder_transform(p)
    top = float((re.T @ (od + rd @ [0.0, 0.0, p.dial_t] - oe))[2])  # dial top above the card bottom
    rim = p.dial_d / 2
    mid = top - p.dial_t / 2
    return (
        ("外周の上端を奥へ", (0, rim, top), (0, -1, 0)),
        ("外周の上端を手前へ", (0, rim, top), (0, 1, 0)),
        ("外周を横へ（+x）", (0, rim, mid), (1, 0, 0)),
        ("外周を横へ（−x）", (0, rim, mid), (-1, 0, 0)),
        ("上面の手前寄りを下へ", (0, rim - 1.2, top), (0, 0, -1)),
        ("上面の手前寄りを上へ", (0, rim - 1.2, top), (0, 0, 1)),
    )


def tip_axis(force, point):
    """Rotation the push tends to cause: r x F, kept in the card plane."""
    m = np.cross(np.asarray(point, float), np.asarray(force, float))
    m[2] = 0.0
    return m / np.linalg.norm(m) if np.linalg.norm(m) > 1e-9 else None


def _rot(axis, deg):
    a = np.radians(deg)
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * kx + (1 - np.cos(a)) * kx @ kx


def bearing_vertices(stack, support, heads, thickness):
    """Vertices of possible bearing faces inside the card footprint (including hole cutouts).

    Only the extremal points on a supporting plane can touch the card. Recompute
    the supporting plane on every trial, including the underside of either head.
    The footprint inset is for roundoff on the hole edges. Check the untrimmed
    3D parts separately at each pose.
    """
    land = g.grow(stack.slice(thickness/2), -.001, True)

    def vertices(body, lo, hi):
        region = body ^ g.prism(land, lo, hi)
        return np.asarray(region.to_mesh().vert_properties)[:, :3].astype(float)

    return vertices(support, -2., .001), vertices(heads, thickness-.001, thickness+2.5)


def rigid_play(stack, supports, point, force, contacts, thickness, limit=6.0):
    """Envelope of feasible lift and rotation, no gross in-plane slip at a clamped interface.

    For plane normal n, n·translation lies between max(n·seat) and
    min(n·head)-thickness. Try seating on either boundary and intermediate
    translations, rotating at either contact height. Reject penetration of
    the actual card, EC12E or wheel, including contact outside these faces.
    """
    axis = tip_axis(force, point)
    lower, upper = contacts
    if not len(lower):
        return limit, np.inf
    worst = np.zeros(2)
    for on_head in ((False, True) if len(upper) else (False,)):

        def candidates(deg):
            rot = _rot(axis, deg)
            n = rot[:, 2]
            seat = lower[np.argmax(lower @ n)]
            bottom = seat @ n
            if len(upper):
                head = upper[np.argmin(upper @ n)]
                top = head @ n - thickness
            else:
                # Seat-only control: include vertical lift back to the datum.
                top = max(bottom, 0.)
            if top + 2e-6 < bottom:
                return []
            # At the boundary the material point on the card coincides
            # with the supporting vertex, with no slip on the contact line.
            pivot = head if on_head else seat
            datum = np.r_[pivot[:2], thickness if on_head else 0.]
            shift = pivot - rot @ datum
            result = []
            for offset in np.unique([bottom, (bottom + top) / 2, top, np.clip(0., bottom, top)]):
                delta = shift.copy()
                delta[2] += (offset - n @ shift) / n[2]
                # Coplanar STL seats carry about 1e-6 mm³ of float32 noise.
                if abs((g.move(stack, rot, delta) ^ supports).volume()) < 2.e-5:
                    result.append(np.linalg.norm(rot @ point + delta - point))
            return result

        lo, hi = 0., limit
        if not candidates(0.):
            raise ValueError("基準姿勢で座面またはネジ頭に干渉")
        for deg in np.arange(0., limit+.01, .25):
            moves = candidates(deg)
            if not moves:
                hi = deg
                break
            lo = deg
            worst = np.maximum(worst, (deg, max(moves)))
        for _ in range(14):
            mid = (lo + hi) / 2
            moves = candidates(mid)
            if moves:
                lo = mid
                worst = np.maximum(worst, (mid, max(moves)))
            else:
                hi = mid
    return tuple(worst)


# ---- voxel FEM ---------------------------------------------------------------------------

def voxels(solid, h):
    lo, hi = np.asarray(solid.bounding_box()).reshape(2, 3)
    origin = np.floor(lo / h) * h  # node planes on multiples of h; z = 0 is a node plane
    n = np.ceil((hi - origin) / h).astype(int)
    xs = origin[0] + (np.arange(n[0]) + 0.5) * h
    ys = origin[1] + (np.arange(n[1]) + 0.5) * h
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    cells = []
    for k in range(n[2]):
        z = origin[2] + (k + 0.5) * h
        inside = np.zeros(X.shape, dtype=bool)
        for poly in solid.slice(z).to_polygons():
            a, bb = poly, np.roll(poly, -1, axis=0)
            for (ax, ay), (bx, by) in zip(a, bb):
                if abs(ay - by) > 1e-12:
                    inside ^= ((ay > Y) != (by > Y)) & (X < ax + (bx - ax) * (Y - ay) / (by - ay))
        ij = np.column_stack(np.where(inside))
        cells.append(np.column_stack((ij, np.full(len(ij), k))))
    return origin, np.vstack(cells)


def _brick(h, E):
    sign = 2 * np.array([(x, y, z) for z in (0, 1) for y in (0, 1) for x in (0, 1)]) - 1
    lam = E * NU / ((1 + NU) * (1 - 2 * NU))
    mu = E / (2 * (1 + NU))
    D = np.zeros((6, 6))
    D[:3, :3] = lam
    D[range(6), range(6)] += [2 * mu] * 3 + [mu] * 3
    K = np.zeros((24, 24))
    for q in sign / np.sqrt(3):
        B = np.zeros((6, 24))
        for i, (cx, cy, cz) in enumerate(sign):
            gx = cx * (1 + cy * q[1]) * (1 + cz * q[2]) / (4 * h)
            gy = cy * (1 + cx * q[0]) * (1 + cz * q[2]) / (4 * h)
            gz = cz * (1 + cx * q[0]) * (1 + cy * q[1]) / (4 * h)
            B[:, 3 * i:3 * i + 3] = [[gx, 0, 0], [0, gy, 0], [0, 0, gz], [gy, gx, 0], [0, gz, gy], [gz, 0, gx]]
        K += B.T @ D @ B * (h / 2) ** 3
    return K, (sign + 1) // 2


def compliance(solid, fixed, coupled, x0, E, h=VOXEL):
    """6x6 compliance of the rigid card about x0. fixed/coupled: functions of node xyz -> bool."""
    origin, vox = voxels(solid, h)
    K, corners = _brick(h, E)
    coords, index = np.unique((vox[:, None, :] + corners[None]).reshape(-1, 3), axis=0, return_inverse=True)
    elements = index.reshape(-1, 8)
    xyz = origin + coords * h
    dofs = (3 * elements[:, :, None] + np.arange(3)).reshape(-1, 24)
    rows = np.repeat(dofs, 24, axis=1).ravel()
    cols = np.tile(dofs, (1, 24)).ravel()
    n = 3 * len(coords)
    A = coo_matrix((np.tile(K.ravel(), len(vox)), (rows, cols)), shape=(n, n)).tocsc()
    fix, cpl = fixed(xyz), coupled(xyz)
    cpl &= ~fix
    if not fix.any() or cpl.sum() < 6:
        raise ValueError("FEM boundary not found")
    c_nodes = np.flatnonzero(cpl)
    c_dofs = (3 * c_nodes[:, None] + np.arange(3)).ravel()
    free = np.setdiff1d(np.arange(n), np.r_[(3 * np.flatnonzero(fix)[:, None] + np.arange(3)).ravel(), c_dofs])
    T = np.zeros((len(c_dofs), 6))
    for k, node in enumerate(c_nodes):
        rx, ry, rz = xyz[node] - x0
        T[3 * k:3 * k + 3, :3] = np.eye(3)
        T[3 * k:3 * k + 3, 3:] = [[0, rz, -ry], [-rz, 0, rx], [ry, -rx, 0]]  # theta x r
    # Nested dissection on the voxel lattice. Keep each node's three DOFs together.
    def order(nodes):
        if len(nodes) < 60:
            return nodes
        xyz = coords[nodes]
        dim = np.argmax(np.ptp(xyz, axis=0))
        cut = xyz[:,dim]
        middle = (cut.min() + cut.max()) // 2
        return np.r_[order(nodes[cut<middle]), order(nodes[cut>middle]), nodes[cut==middle]]
    free = (3 * order(free[::3] // 3)[:, None] + np.arange(3)).ravel()
    Aff = A[free][:, free]
    Afc = A[free][:, c_dofs]
    Acc = A[c_dofs][:, c_dofs]
    X = splu(Aff, permc_spec="NATURAL", diag_pivot_thresh=0., options={"SymmetricMode": True}).solve(-(Afc @ T))
    Kq = T.T @ (Acc @ T) + T.T @ (Afc.T @ X)
    return np.linalg.inv(Kq), len(vox)


def module_bosses(p, module_card, keep=POST):
    """The two module posts that carry the retainer screws, in the card frame.

    keep > 0 also keeps the module within keep of each post axis below the post top (the right post
    is merged with the side wall of the module); keep = 0 cuts the bare posts only (Ø8.0).
    """
    r, o = c.encoder_transform(p)
    out = []
    for x, y in b.saddle_sites(p):
        post = g.box(x - keep, x + keep, y - keep, y + keep, 0.0, 10.5) if keep else b.shaft(8.0, 0.0, 10.5, (x, y))
        out.append(module_card ^ g.move(post, r.T, -r.T @ o))
    return g.union_all(out)


def elastic(p, carrier, bosses, keep=POST):
    """Compliance of the screwed card. The roots of the module posts are fixed, and so are the cut
    sides of the module kept round them (module_bosses)."""
    re, oe = c.encoder_transform(p)
    sites = np.asarray(c.ear_sites(p))
    x0 = np.r_[sites.mean(axis=0), 0.0]

    def fixed(xyz):
        m = xyz @ re.T + oe
        out = m[:, 2] < 2.0
        if keep:
            for x, y in b.saddle_sites(p):
                reach = np.maximum(np.abs(m[:, 0] - x), np.abs(m[:, 1] - y))
                out |= (reach > keep - 0.3) & (reach < keep + 0.3) & (m[:, 2] < 10.4)
        return out

    def coupled(xyz):
        near = np.min(np.linalg.norm(xyz[:, None, :2] - sites[None], axis=2), axis=1)
        return (np.abs(xyz[:, 2]) < 1e-6) & (near <= p.insert_boss_d / 2 + 1e-6) & (near >= p.insert_mouth_d / 2)

    return compliance(carrier + bosses, fixed, coupled, x0, p.compression_modulus), x0


def dial_bounds(p, force):
    """Rim travel from the PLA disk and the shaft: the beam bounds used in encoder_loads."""
    skin, E, strip = 0.8, p.compression_modulus, 4.0
    rad = p.dial_axle_d / 2
    shaft_w = np.pi * (rad**4 - (rad - skin) ** 4) / (4 * rad)
    disk_i = (strip * p.dial_t**3 - (strip - 2 * skin) * (p.dial_t - 2 * skin) ** 3) / 12
    reach = (p.dial_d - p.dial_hub_d) / 2
    disk = force * reach**3 / (3 * E * disk_i)
    shaft = force * (p.dial_t / 2) ** 3 / (3 * E * shaft_w * rad)
    return disk + shaft


def rim_response(C, x0, point, force):
    q = C @ np.r_[force, np.cross(np.asarray(point) - x0, force)]
    move = q[:3] + np.cross(q[3:], np.asarray(point) - x0)
    tilt = np.degrees(np.linalg.norm(q[3:5]))
    return float(np.linalg.norm(move)), float(tilt)


def stl_sha(m):
    import trimesh
    mesh = m.to_mesh()
    buf = io.BytesIO()
    trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False).export(
        buf, file_type="stl")
    return hashlib.sha256(buf.getvalue()).hexdigest()


REFERENCE_SHA256 = {
    "retainer": "50b696e7fc85c32230d093e77acef0fa0be29ce73d073d8f4f971bc064270424",
    "wheel": "df829a71e046406630d5a2e3eb0c9ed9b00cf1b31243d6131e0c0384f47d4015",
    "gauge": "e9664931c60c3abae23a26b872f3eefaa9f1637b18d8e3e3efcaad98b7ccb9d2"
}


def reference_params(p):
    return p.with_(dial_d=20.4, dial_t=5.6, dial_teeth=48, dial_knurl=.44, dial_gap=.81,
                   dial_hub_d=9.2, brow_depth=2.8)


def old_parts(p):
    """Reference retainer (seat only), gauge and clearance dial, in their print poses and SHA-256."""
    p = reference_params(p).with_(
        dial_measured_d=0., dial_axle_d=6.05, dial_socket_d=3.10, dial_flat_y=.55, dial_outer_flat_y=2.20,
        dial_radial_gap=.035, dial_flat_gap=.060, dial_key_gap=.095, dial_inner_flat_gap=.042,
        dial_engagement=2.40, encoder_seat_gap=.10,
    )
    retainer = c.reference_retainer(p).rotate((180, 0, 0)).translate((0, 0, p.encoder_head_z - p.encoder_seat_gap))
    wheel = c.dial_print(p, c.dial_core(p, ribs=False, facets=192))
    gauge = c.encoder_core(p, chamfer=2.8)
    return {"retainer": retainer, "wheel": wheel, "gauge": gauge}


def case(p, lay, stack, carrier, module, card, screws):
    """Rigid play of one structure for all pushes."""
    supports = carrier + module + card + screws
    contacts = bearing_vertices(stack, carrier, screws, p.pcb_t)
    out = []
    for label, point, force in pushes(p):
        deg, travel = rigid_play(stack, supports, point, force, contacts, p.pcb_t)
        out.append((label, point, np.asarray(force, float), deg, travel))
    return out


def worst_load(p, C, x0):
    """Bound all load directions and all azimuths of the top and bottom rim.

    B maps a point force to its six-component wrench. B.T @ C @ B is
    the point displacement compliance. Its norm is convex through the
    thickness (positive C). Bound between azimuths using the second
    derivative of this matrix and the linear interpolation error h²/8.
    """
    radius = p.dial_d / 2
    top = pushes(p)[0][1][2]
    disk = dial_bounds(p, FORCE)
    angles = np.radians(np.arange(0., 360., .5))
    circle = radius * np.column_stack((np.sin(angles), np.cos(angles), np.zeros_like(angles)))
    points = np.vstack([circle + [0., 0., z] for z in (top, top-p.dial_t)])
    forces = np.broadcast_to(np.eye(3), (len(points), 3, 3))
    B = np.concatenate([forces, np.cross(points[:, None, :] - x0, forces)], axis=2)
    response = B @ C
    point_compliance = response @ B.transpose(0, 2, 1)
    _, values, directions = np.linalg.svd(point_compliance)
    i = np.argmax(values[:, 0])
    speed = radius
    reach = max(np.linalg.norm(points - x0, axis=1)) + 1.
    error = (2 * speed * (speed + reach)) * np.linalg.norm(C, 2) * (angles[1] ** 2 / 8)
    travel = FORCE * (values[i, 0] + error) + disk
    tilt = np.degrees(FORCE * (np.linalg.norm(response[:, :, 3:5], 2, axis=(1, 2)).max() + error))
    # Same rim and interpolation bound for a downward 15 N proof load.
    down = 3 * (FORCE * (np.linalg.norm(point_compliance[:, 2], axis=1).max() + error) + disk)
    return travel, tilt, points[i], directions[i, 0], down


def passes(play, total, tilt):
    return play <= PLAY_LIMIT and total <= RIM_LIMIT and tilt <= TILT_LIMIT


def inspect(rep, p, lay, h, stiffness=None):

    to_card = card_frame(p, lay)
    module = to_card(h["corner_module"])
    corner = to_card(h["corner_pcb"] + h["corner_sockets"])
    new_stack = to_card(h["encoder"] + h["wheel"])
    carrier = to_card(h["saddle"])
    screws = g.union_all(to_card(j.screw()) for j in b.joints(p, lay) if j.group == "エンコーダー基板")
    rep.add("## 左エンコーダーの倒れ（持ち上がりを含む）")
    rep.add()
    rep.add(f"ダイヤルの露出した外周を押す6方向で調べた。基準：±0.5 Nで往復させたときの外周の遊び {PLAY_LIMIT:.2f} mm以下、"
            f"{FORCE:g} Nで外周の変位 {RIM_LIMIT:.2f} mm以下かつ傾き {TILT_LIMIT:g}°以下。EC12E 自身の軸のがたは含めない。")
    rep.add()
    new = case(p, lay, new_stack, carrier, module, corner, screws)
    bosses = module_bosses(p, module)
    # The retainer must stay clear of the fixed sides of the module kept round the posts.
    sides = g.union_all(g.move(g.box(x - POST - .3, x + POST + .3, y - POST - .3, y + POST + .3, 0.0, 10.4),
                               *(lambda r, o: (r.T, -r.T @ o))(*c.encoder_transform(p))) for x, y in b.saddle_sites(p))
    rep.expect((carrier ^ sides).is_empty(), "押さえがFEMの固定端（モジュールのボスの周囲）にかかる")
    (C, cells), x0 = stiffness or elastic(p, carrier, bosses)
    (C0, _), _ = elastic(p, carrier, module_bosses(p, module, 0.0), 0.0)
    # The old structure, rebuilt and matched to the main cb372be STLs.
    old = old_parts(p)
    shas = {k: stl_sha(m) for k, m in old.items()}
    matched = shas == REFERENCE_SHA256
    rep.expect(matched, f"陰性対照が {REFERENCE} のSTLとSHA-256で一致しない")
    r, o = shell.ball_cup_frame(p, lay)
    world = lambda m: g.move(m, r, o)
    old_saddle = to_card(world(old["retainer"].translate((0, 0, -(p.encoder_head_z - p.encoder_seat_gap))).rotate((180, 0, 0))))
    # Pair the seat-only control with its own aperture and load points:
    # its thicker wheel cannot seat in the production window.
    ref = reference_params(p)
    old_module = to_card(world(c.module(ref, lay)))
    old_stack = to_card(world(g.move(old["gauge"], *c.encoder_transform(ref))) +
                        world(g.move(c.dial_print(ref, old["wheel"]), *c.dial_frame(ref))))
    old_rows = case(ref, lay, old_stack, old_saddle, old_module, corner, Manifold())
    rows = []
    peak, tilt_bound, pt, direction, down = worst_load(p, C, x0)
    rep.add(f"- 外周全周の上下端で荷重方向を特異値分解。最大の点 {pt.round(3)}、方向 {direction.round(3)}。"
            f"補間誤差を含む5 Nの弾性変位上限 {peak:.5f} mm、傾き {tilt_bound:.3f}°。"
            f"真下15 Nの上限 {down:.5f} mm。柱だけの参考値 {worst_load(p, C0, x0)[0]:.5f} mm。")
    rep.expect(down < .25, "外周全周での下向き15 N変位")
    rep.expect(peak <= .095 and passes(.2*peak, peak, tilt_bound), "全方向の弾性変位または傾き")
    # The convex hulls of the opposing bearing rings overlap on a disk.
    # A tilted rigid card cannot stay between them in any azimuth.
    for site in c.ear_sites(p):
        for section, inner, outer in ((carrier.slice(-.001), 5.4, 5.8),
                                      (screws.slice(p.pcb_t + .001), 2.5, 3.6)):
            annulus = b.disc(site, outer) - b.disc(site, inner)
            rep.expect((annulus - section).area() < .0001, f"耳の座と頭の接触 {site}")
    raised = screws.translate((0., 0., .05))
    contacts = bearing_vertices(new_stack, carrier, raised, p.pcb_t)
    loose = [rigid_play(new_stack, carrier + module + corner + raised, point, force, contacts, p.pcb_t)
             for _, point, force in pushes(p)[:2]]
    swing = sum(travel for _, travel in loose)
    rep.expect(swing > PLAY_LIMIT, "左右のネジ頭が0.05 mm浮いた状態の見逃し")
    rep.add(f"- 両方のネジ頭を0.05 mm浮かせると奥と手前の往復で {swing:.4f} mm。")
    disk = dial_bounds(p, FORCE)
    for i, ((label, point, force, deg, travel), (_, _, _, odeg, otravel)) in enumerate(zip(new, old_rows)):
        rim, tilt = rim_response(C, x0, point, force * FORCE)
        opposite = i ^ 1
        play = travel + new[opposite][-1] + (rim + disk) / 5
        total = travel + rim + disk
        tilt_total = deg + tilt
        ok = passes(play, total, tilt_total)
        old_ok = passes(otravel + old_rows[opposite][-1], otravel, odeg)
        rep.expect(ok, f"左エンコーダー {label}：往復の遊び {play:.4f} mm、{FORCE:g} Nで {total:.4f} mm・{tilt_total:.3f}°")
        rep.expect(not old_ok, f"陰性対照の見逃し {label}（{REFERENCE} の座だけの押さえ {odeg:.3f}°、{otravel:.3f} mm）")
        bare = travel + rim_response(C0, x0, point, force * FORCE)[0] + disk
        rows.append([label, f"{deg:.3f}", f"{play:.4f}", f"{total:.4f}", f"{tilt_total:.3f}", f"{bare:.4f}",
                     f"{odeg:.3f}", f"{otravel:.3f}", "合格" if ok else "不合格", "不合格" if not old_ok else "合格（見逃し）"])
    rep.table(["押し方", "新：剛体の遊び（°）", "新：±0.5 N 往復の遊び（mm）", f"新：{FORCE:g} N の外周変位（mm）",
               f"新：{FORCE:g} N の傾き（°）", "参考：ボスだけの外周変位（mm）",
               "旧：倒れ（°）", "旧：外周の動き（mm）", "新の判定", "旧の判定"], rows)
    rep.add(f"- 弾性はボクセル {VOXEL} mm の有限要素（{cells} 要素、PLA {p.compression_modulus:g} MPa、ポアソン比 {NU}）。"
            f"押さえと、M2×12 を受けるモジュールのボス2本を含めた。ボスは軸から ±{POST:g} mm の正方形の範囲のモジュールごと"
            f"（右のボスはモジュールの側壁と一体）切り出し、その切り口と根元（モジュールの z < 2 mm）を固定した。"
            f"小基板は剛体で、耳のボス面（半径 {p.insert_mouth_d / 2:.2f}〜{p.insert_boss_d / 2:.2f} mm）に結合した。"
            f"ダイヤルの円盤と軸の曲げ {disk:.4f} mm を外周変位に足した。"
            f"「参考」はボスを直径8.0 mmの柱だけで切り出し、根元だけを固定した値（判定には使わない）。")
    rep.add(f"- 陰性対照は {REFERENCE} の押さえ・仮エンコーダー・ダイヤルを同じコードで作り直し、"
            f"STL の SHA-256 が一致することを確かめた（{'一致' if matched else '不一致'}）。")
