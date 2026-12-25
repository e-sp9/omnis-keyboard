"""Tilt of the left encoder card and drum when the thumb pushes the exposed rim.

Card frame (left_corner.encoder_transform): x along the bezel, y out of the case, z along the shaft,
z = 0 on the solder side of the card. The card, the encoder and the drum move as one rigid stack.

1. Rigid play with lift-off. Intersect the admissible translations at the supporting planes of the
   bar and the screw heads for each rotation. Assume adequate preload to prevent sliding.
2. Elastic part at 5 N. Voxel FEM (eight-node bricks) of the retainer, fixed under its two M2 x 6
   heads and bonded to the rigid card round the two inserts. A second FEM bends the web of the drum.
3. Negative controls. Raised card screws and a retainer with a single lug must fail the same limits.

EC12E's own shaft play is excluded (no datasheet value; measured on the part).
"""

import numpy as np
from manifold3d import Manifold
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

from . import fasteners as b, geom as g, left_corner as c, parts, shell

PLAY_LIMIT = 0.05      # rim travel when the push is reversed at +-0.5 N (mm)
RIM_LIMIT = 0.10       # rim displacement at 5 N (mm)
TILT_LIMIT = 0.5       # tilt of the drum at 5 N (deg)
FORCE = 5.0
VOXEL = 0.5
NU = 0.35
PRY = 3.5              # head-to-seat couple of one card screw (mm)


def card_frame(p, lay):
    """World -> card frame."""
    r, o = shell.ball_cup_frame(p, lay)
    re, oe = c.encoder_transform(p)
    rot = r @ re
    return lambda m: g.move(m, rot.T, -rot.T @ (o + r @ oe))


def pushes(p):
    """Opposing pairs of (label, point on the exposed rim, unit force, force of the load case)."""
    rd, od = c.dial_frame(p)
    re, oe = c.encoder_transform(p)
    top = float((re.T @ (od + rd @ [0.0, 0.0, p.dial_t] - oe))[2])  # face of the web above the card
    rim, mid = p.dial_d / 2, top - p.dial_w / 2
    return (
        ("ケースの奥へ", (0, rim, mid), (0, -1, 0), FORCE),
        ("ケースの外へ", (0, rim, mid), (0, 1, 0), FORCE),
        ("回す向き（下）", (0, rim, mid), (1, 0, 0), FORCE),
        ("回す向き（上）", (0, rim, mid), (-1, 0, 0), FORCE),
        ("左クリックの側へ", (0, rim, top - 1), (0, 0, 1), FORCE),
        ("右クリックの側へ", (0, rim, top - p.dial_w + 1), (0, 0, -1), FORCE),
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


def elastic(p, carrier, sites=None):
    """6x6 compliance of the card on the retainer, fixed under the heads of the two M2 x 6."""
    re, oe = c.encoder_transform(p)
    ears = np.asarray(c.ear_sites(p))
    x0 = np.r_[ears.mean(axis=0), 0.0]
    low = parts.ball_cup_flange_top_z(p)
    sites = p.retainer_screws if sites is None else sites

    def fixed(xyz):
        m = xyz @ re.T + oe
        near = np.min([np.hypot(m[:, 0] - x, m[:, 1] - y) for x, y in sites], axis=0)
        return (near <= p.m2_head_d / 2 + .5) & (m[:, 2] < low + p.retainer_grip + .3)

    def coupled(xyz):
        near = np.min(np.linalg.norm(xyz[:, None, :2] - ears[None], axis=2), axis=1)
        return (np.abs(xyz[:, 2]) < 1e-6) & (near <= p.insert_boss_d / 2 + 1e-6) & (near >= p.insert_mouth_d / 2)

    C, cells = compliance(carrier, fixed, coupled, x0, p.compression_modulus)
    return C, x0, cells


def drum_compliance(p):
    """3x3 compliance of a 4 mm patch at the apex of the drum with the bore held on the shaft."""
    h = p.dial_t / 3
    rim = p.dial_d / 2
    drum = c.dial(p, ribs=False)
    centre = p.dial_t - p.dial_w / 2
    x0 = np.array([0., rim, centre])

    def fixed(xyz):
        return (np.linalg.norm(xyz[:, :2], axis=1) < p.dial_axle_d / 2 + .6) & (xyz[:, 2] < h + 1e-6)

    def coupled(xyz):
        return (np.abs(xyz[:, 0]) < 2.) & (xyz[:, 1] > rim - 1.6) & (np.abs(xyz[:, 2] - centre) < 2.)

    C, _ = compliance(drum, fixed, coupled, x0, p.compression_modulus, h)
    # The apex in the card frame. Both frames share their axes.
    return C[:3, :3], np.array([0., rim, p.encoder_board[2] + p.encoder_tip + centre])


def rim_response(C, x0, point, force):
    q = C @ np.r_[force, np.cross(np.asarray(point) - x0, force)]
    move = q[:3] + np.cross(q[3:], np.asarray(point) - x0)
    tilt = np.degrees(np.linalg.norm(q[3:5]))
    return float(np.linalg.norm(move)), float(tilt)


def single_lug(p, card_saddle):
    """The retainer without its upper lug, in the card frame."""
    x, y = p.retainer_screws[1]
    r, o = c.encoder_transform(p)
    lug = g.box(x - 8, x + 3.9, y - 6, y + 6, 0, 16.0) if x < 0 else g.box(x - 3.9, x + 8, y - 6, y + 6, 0, 16.0)
    return card_saddle - g.move(lug, r.T, -r.T @ o)


def load_case(p, C, x0, D, force_scale=1.):
    """Rim travel and tilt of each push for the retainer and the drum together."""
    rows = []
    for label, point, direction, force in pushes(p):
        load = np.asarray(direction, float) * force * force_scale
        rim, tilt = rim_response(C, x0, point, load)
        rows.append((label, rim, float(np.linalg.norm(D @ load)), tilt))
    return rows


def passes(play, total, tilt):
    return play <= PLAY_LIMIT and total <= RIM_LIMIT and tilt <= TILT_LIMIT


def inspect(rep, p, lay, h, stiffness=None):
    to_card = card_frame(p, lay)
    module, corner = to_card(h["corner_module"]), to_card(h["corner_pcb"] + h["corner_sockets"])
    stack, carrier = to_card(h["encoder"] + h["wheel"]), to_card(h["saddle"])
    screws = g.union_all(to_card(j.screw()) for j in b.joints(p, lay) if j.group == "エンコーダー基板")
    (C, x0, cells), (D, _) = stiffness or (elastic(p, carrier), drum_compliance(p))
    rep.add("## 左エンコーダーの倒れ（持ち上がりを含む）")
    rep.add()
    rep.add(f"ドラムの露出した山先を6方向へ押して調べた。基準：±0.5 Nで往復させたときの遊び {PLAY_LIMIT:.2f} mm以下、"
            f"{FORCE:g} Nで変位 {RIM_LIMIT:.2f} mm以下かつ傾き {TILT_LIMIT:g}°以下。EC12E 自身の軸のがたは含めない。")
    rep.add()
    # The bearing rings under both heads and on the bar are complete, so a tilted card cannot slip between them.
    for site in c.ear_sites(p):
        for section, inner, outer in ((carrier.slice(-.001), 4.1, 5.8), (screws.slice(p.pcb_t + .001), 2.5, 3.6)):
            annulus = b.disc(site, outer) - b.disc(site, inner)
            rep.expect((annulus - section).area() < .0001, f"小基板の座と頭の接触 {site}")
    supports = carrier + module + corner
    contacts = bearing_vertices(stack, carrier, screws, p.pcb_t)
    raised = screws.translate((0., 0., .05))
    loose = bearing_vertices(stack, carrier, raised, p.pcb_t)
    rigid = [rigid_play(stack, supports + screws, point, force, contacts, p.pcb_t) for _, point, force, _ in pushes(p)]
    swing = sum(rigid_play(stack, supports + raised, point, force, loose, p.pcb_t)[1] for _, point, force, _ in pushes(p)[4:])
    rep.expect(swing > PLAY_LIMIT, "小基板のネジ頭が0.05 mm浮いた状態の見逃し")
    rep.add(f"- 境界試験　小基板のネジ頭を2本とも0.05 mm浮かせると、横の往復で {swing:.4f} mm（検出）。")
    lone, _, _ = elastic(p, single_lug(p, carrier), p.retainer_screws[:1])
    broken = load_case(p, lone, x0, D)
    rep.expect(any(rim + drum > RIM_LIMIT for _, rim, drum, _ in broken), "押さえの耳が片方だけの状態の見逃し")
    rep.add(f"- 境界試験　押さえの上の耳を除くと、最大 {max(r + d for _, r, d, _ in broken):.3f} mm（検出）。")
    rows = []
    for i, ((label, point, _, force), (deg, travel), (_, rim, drum, tilt)) in enumerate(
            zip(pushes(p), rigid, load_case(p, C, x0, D))):
        play = travel + rigid[i ^ 1][1] + (rim + drum) / force
        total = travel + rim + drum
        ok = passes(play, total, deg + tilt)
        rep.expect(ok, f"左エンコーダー {label}：往復の遊び {play:.4f} mm、{force:g} Nで {total:.4f} mm・{deg + tilt:.3f}°")
        rows.append([label, f"{force:g}", f"{deg:.3f}", f"{play:.4f}", f"{rim:.4f}", f"{drum:.4f}", f"{total:.4f}",
                     f"{deg + tilt:.3f}", "合格" if ok else "不合格"])
    rep.table(["押し方", "力（N）", "剛体の遊び（°）", "±0.5 N 往復の遊び（mm）", "押さえの変位（mm）", "ドラムの変位（mm）",
               "合計（mm）", "傾き（°）", "判定"], rows)
    rep.add(f"- 弾性はボクセル {VOXEL} mm の有限要素（押さえ {cells} 要素、PLA {p.compression_modulus:g} MPa、ポアソン比 {NU}）。"
            f"押さえはM2×6 の頭の下を固定し、小基板は剛体としてインサートのまわりで結合した。")
