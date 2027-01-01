"""Measure the printed tray and six finished cap STLs in their seated positions."""

from collections import Counter
from itertools import combinations
import math

import numpy as np
import shapely as sh
from shapely import affinity

import keycap_tray as tray
from omnis_case import geom, keycaps
from omnis_case.keycaps import require


def load(stl):
    path = stl / f"{tray.PART}.stl"
    mesh, board = keycaps.load_stl(path)
    require(mesh.body_count == 1 and np.allclose(mesh.extents, [111, 129.2, 6.56]), "Tray envelope")
    require(keycaps.to_mesh(tray.make()).export(file_type="stl") == path.read_bytes(), "Stale tray STL")
    return board


def caps(stl):
    return {k: keycaps.load_stl(stl / f"{file}.stl")[1] for k, file in keycaps.FILES.items()}


def socket(kind, cap):
    """The foot, lead, throat, roof and lowest point outside the barrel, from the mesh."""
    v = np.asarray(cap.to_mesh64().vert_properties)
    radius = np.linalg.norm(v[:, :2], axis=1)
    base = v[:, 2].min()
    foot = geom.planar_slice(cap, base + .00001)
    barrel = geom.planar_slice(cap, base + .5)
    throat = sh.Polygon(barrel.interiors[0])
    x = throat.intersection(sh.LineString([(-4, 1.97), (4, 1.97)])).length
    y = throat.intersection(sh.LineString([(2.05, -4), (2.05, 4)])).length
    dims = (1.345, 1.360) if kind in keycaps.LETTERS else (1.345, 1.380) if kind in ("voice", "macro") else (1.325, 1.380)
    require(np.allclose([x, y], dims) and np.allclose(throat.bounds, [-2.075]*2 + [2.075]*2), kind, "Socket")
    diameter = 2*np.linalg.norm(np.asarray(barrel.exterior.coords), axis=1).max()
    require(5.1999 <= diameter <= 5.21 and foot.area > 9.8, kind, "Barrel")
    depth = min(hit.position[2] for hit in cap.ray_cast((0, 0, base), (0, 0, base + 10))) - base
    mouth = max(v[(radius < 2.35) & (v[:, 2] < base + .5), 2]) - base
    hem = v[radius > 4, 2].min() - base + tray.SEAT
    require(abs(depth - 3.84) < 1e-4 and depth - tray.LENGTH >= 1.2, kind, "Socket roof")
    require(hem >= 5.5 and tray.LENGTH - tray.LEAD - mouth >= 1.88, kind, "Skirt or engagement")
    return foot, depth, mouth, hem


def clear(a, b):
    cut = a ^ b
    require(cut.status().name == "NoError" and abs(cut.volume()) < 1e-6, "Interference", cut.volume())
    return abs(cut.volume())


def inspect_post(pin, foot, width):
    """Measure a single STL pedestal in local cap coordinates, Z=0 at the shoulder."""
    height = pin.bounding_box()[-1]
    require(2.50 <= height <= 2.60 and abs(height - tray.LENGTH) < 1e-4, "Missing or short post")
    shoulder = geom.planar_slice(pin, -.0001)
    root = geom.planar_slice(pin, -tray.RISE + .0001)
    for disk, r in ((shoulder, 3.10), (root, 4.22)):
        require(disk.geom_type == "Polygon" and not disk.interiors
                and disk.contains(sh.Point(0, 0).buffer(r - .01, quad_segs=32))
                and abs(disk.bounds[2] - r) < .001, "Pedestal")
    require(shoulder.covers(foot), "Incomplete shoulder")
    # Compare 3-D volumes, including the underside of the taper and all four ends.
    nominal = tray.post(width, -tray.RISE)
    require(max(abs((a - b).volume()) for a, b in ((pin, nominal), (nominal, pin))) < .0003,
            "Incomplete post")


def passage(cap, width):
    """An untapered post bounds the union of every relative position during a straight lift."""
    span = tray.SPAN
    cross = geom.rect(0, .02, width, span) + geom.rect(0, .02, span, width + .02)
    base = cap.bounding_box()[2]
    clear(cap, geom.prism(cross, base - .1, base + tray.LENGTH))


def envelopes(cap):
    """Convex XY bounds for independent yaw and tilt of either neighbour, at any lift."""
    v = np.asarray(cap.to_mesh64().vert_properties)
    planar = sh.MultiPoint(v[:, :2]).convex_hull
    r = np.linalg.norm(v[:, :2], axis=1).max()
    # Bound the circular arcs between samples by their sagitta.
    arcs = [affinity.rotate(planar, a, (0, 0)) for a in np.arange(-3, 3.01, .5)]
    yaw = sh.GeometryCollection(arcs).convex_hull.buffer(r*(1-math.cos(math.radians(.25))) + .0001)
    # A tilt about any horizontal axis through the socket moves XY by at most this amount.
    a = math.radians(3)
    tilt = planar.buffer(np.ptp(v[:, 2])*math.sin(a) + r*(1-math.cos(a)), join_style="mitre")
    return planar, yaw, tilt


def gaps(places, bounds):
    located = [[affinity.translate(affinity.rotate(shape, s.turn, (0, 0)), s.x, s.y)
                for shape in bounds[s.kind]] for s in places]
    minimum = [min(a.distance(b) for a, b in combinations(group, 2)) for group in zip(*located)]
    require(min(minimum) > 0, "Neighbour collision", minimum)
    return minimum


def coupon(sample, solids):
    require(len(sample.decompose()) == 1, "Disconnected coupon")
    z = tray.FIT_DECK + tray.RISE
    for x, y, width in tray.positions(True):
        for kind, cap in solids.items():
            passage(cap, width)
            clear(sample, cap.translate((x, y, z - cap.bounding_box()[2])))
            # No rotation, even for Macro. Keep the entire outline clear of adjacent bases.
            require(max(abs(v) for v in cap.bounding_box()[::3]) + tray.ROOT < tray.FIT_PITCH, kind)


def bending():
    """10 N applied at the tip. Nominal elastic section stresses, N/mm²."""
    w, span = tray.WIDTH, tray.SPAN

    def moment(a, b):
        return (a*span**3 + (span-a)*b**3)/12

    ix, iy = moment(w, w+.02), moment(w+.02, w)
    # Worst direction over all load angles and all vertices of the solid cross.
    stress = 10*tray.LENGTH*max(math.hypot(x/iy, y/ix) for x, y in
                                ((span/2, (w+.02)/2), (w/2, span/2)))
    # Use the inscribed circle of the 64-sided pedestal.
    d = 2*tray.ROOT*math.cos(math.pi/64)
    base = 10*(tray.LENGTH + tray.RISE)*32/(math.pi*d**3)
    require(stress < 10 and base < 1, "Bending", stress, base)
    return stress, base


def tilted_removal(places, solids):
    """Bound all heights of a lift. A seated cross must first come off straight."""
    from omnis_case import cap_fit

    bounds = {}
    for name, cap in solids.items():
        angles = cap_fit.press_angles(name)
        poses = cap_fit.edge_poses(cap, angles)
        bounds[name] = [sh.union_all([sh.MultiPoint(body.to_mesh64().vert_properties[:, :2]).convex_hull
                                      for body in poses])]
    gap, = gaps(places, bounds)
    return gap


def inspect(stl):
    board = load(stl)
    solids = caps(stl)
    places = list(tray.seats())
    require(Counter(s.kind for s in places) == dict(c1=30, home=2, thumb_main=2, thumb_sub=4, voice=1, macro=1),
            "Wrong tray assortment")
    require(len(board.slice(tray.WEB + .01).decompose()) == len(places), "Missing tile")
    measurements = {kind: socket(kind, cap) for kind, cap in solids.items()}
    coupon(tray.make(True), solids)
    pins = board.trim_by_plane((0, 0, 1), tray.DECK + .000001).decompose()
    require(len(pins) == len(places), "Missing pedestal")
    volume = 0.
    for s in places:
        pin, = [p for p in pins if math.dist(p.bounding_box()[:2], (s.x, s.y)) < 7]
        local = pin.translate((-s.x, -s.y, -tray.SEAT)).rotate((0, 0, -s.turn))
        inspect_post(local, measurements[s.kind][0], tray.WIDTH)
        cap = s.cap(solids[s.kind])
        volume += clear(board, cap) + clear(board, cap.translate((0, 0, tray.LENGTH/2)))
    # The conservative stem prism in coupon() covers the complete vertical stroke.
    static, yaw, tilt = gaps(places, {k: envelopes(m) for k, m in solids.items()})
    removal = tilted_removal(places, solids)
    stress, base = bending()
    lines = [f"保管用40個の着座・引き抜き途中の干渉 {volume:.3f} mm³。"
             f"隣接すき間の下限は静止 {static:.3f} mm、±3°回転 {yaw:.3f} mm、±3°傾き {tilt:.3f} mm。",
             f"軸から抜いた後、大型キーを前後左右に±5°まで傾けたときの隣接すき間は {removal:.3f} mm。",
             f"先端に横荷重10 Nをかけたときの曲げ応力は十字根元 {stress:.2f} MPa、台座根元 {base:.2f} MPa。"]
    for kind, (foot, depth, mouth, hem) in measurements.items():
        lines.append(f"{kind} 挿入 {tray.LENGTH:.2f} mm、直線部 {tray.LENGTH-tray.LEAD-mouth:.2f} mm、"
                     f"天井余裕 {depth-tray.LENGTH:.2f} mm、裾の高さ {hem:.2f} mm、受け面 {foot.area:.2f} mm²。")
    return lines
