"""Fit of the exported caps on the released case: every pressing height, rests of the ties, light."""

import xml.etree.ElementTree as ET
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import cache
from itertools import combinations, product
from zipfile import ZipFile

import numpy as np
import shapely as sh
from manifold3d import CrossSection, Error, Manifold, Mesh64
from omnis_case import assembly, battery, cap_checks, fasteners, fixture_checks, left_checks, left_corner, parts, shell

from . import cap_stand as stand, cap_plates, keeper, manifest, rear_checks, satellite_checks
from .keycaps import (
    BAR_HEM, EDGE_ROCK,
    FILES as CAPS,
    LETTERS, SEAT, RELIEF,
    roof,
    hem,
    POST,
    ROOF,
    ROOT,
    THUMB,
    TIP,
    WIDTH,
    P,
    g,
    height,
    load_stl,
    span,
    kind,
    fit as own,
    require,
    DOWN,
    CROSSES,
    ARM,
    RING,
    GAP,
)

UP = P.sw_stem_tol
MATES = {"caps", "voice_cap", "click_caps", "stems", "switch_upper", "switch_lower", "corner_switch"}


def self_intersections(mesh):
    """AABB broad phase and triangle separating axes, including coplanar pairs."""
    tri = mesh.triangles
    lo, hi = tri.min(1), tri.max(1)
    boxes = sh.box(*lo[:, :2].T, *hi[:, :2].T)
    i, j = sh.STRtree(boxes).query(boxes)
    mask = (i < j) & (hi[i, 2] >= lo[j, 2]) & (hi[j, 2] >= lo[i, 2])
    pairs = np.c_[i[mask], j[mask]]
    count = 0
    for chunk in np.array_split(pairs, len(pairs) // 8000 + 1):
        i, j = chunk.T
        a, b = tri[i], tri[j]
        # Contact along a shared vertex or edge is intended.
        adj = (mesh.faces[i, :, None] == mesh.faces[j, None, :]).any(axis=(1, 2))
        for t in (a, b):
            t[adj] += (t[adj].mean(1, keepdims=True) - t[adj]) * 1e-5
        e, f = (np.roll(t, 1, axis=1) - t for t in (a, b))
        n, m = mesh.face_normals[i, None], mesh.face_normals[j, None]
        axes = np.concatenate(
            [n, m, np.cross(n, e), np.cross(m, f), np.cross(e[:, :, None], f[:, None]).reshape(len(i), 9, 3)],
            axis=1,
        )
        norm = np.linalg.norm(axes, axis=2)
        axes /= np.maximum(norm[:, :, None], 1e-16)
        u, v = (axes @ t.transpose(0, 2, 1) for t in (a, b))
        separated = (u.min(2) > v.max(2) + 1e-10) | (v.min(2) > u.max(2) + 1e-10)
        count += int((~(separated & (norm > 1e-14)).any(1)).sum())
    return count


@cache
def exported(name, stl):
    return load_stl(stl / (CAPS[name] + ".stl"))


# ---- rests of the ties -------------------------------------------------------------------


@cache
def stubs(name, length=stand.STUB):
    """What a tie could leave on the key at worst: its full section over the length of a stub."""
    low = roof(name) + stand.POCKET - length
    return {
        key: stand.to_cap(stand.tie(name, x, z), name).trim_by_plane((0, 0, 1), low).trim_by_plane((0, 0, -1), -(roof(name) + stand.POCKET + 0.03))
        for key, x, z in stand.ties(name)
    }


@cache
def project(name):
    """The key with its stand, as saved in the project, in the print frame."""
    space = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
    plate, = [k for k, rows in cap_plates.ROWS.items() if k.startswith("06") and any(name in r for r in rows)]
    with ZipFile(ROOT / "3mf" / (plate + ".3mf")) as z:
        config = ET.fromstring(z.read("Metadata/model_settings.config"))
        (key,) = [o.get("id") for o in config.findall("object") if o.find("metadata[@key='name']").get("value") == CAPS[name] + ".stl"]
        model = ET.fromstring(z.read("3D/3dmodel.model"))
        (part,) = model.findall(f".//{space}object[@id='{key}']/{space}components/{space}component")
        (path,) = [v for k, v in part.attrib.items() if k.endswith("path")]
        mesh = ET.fromstring(z.read(path.lstrip("/")))
    move = np.array(part.get("transform").split(), float).reshape(4, 3)
    points = np.array([[v.get(k) for k in "xyz"] for v in mesh.iter(space + "vertex")], float) @ move[:3] + move[3]
    faces = np.array([[t.get(k) for k in ("v1", "v2", "v3")] for t in mesh.iter(space + "triangle")], np.uint64)
    points += np.array(stand.printable(name).bounding_box()[:3]) - points.min(0)
    body = Manifold(Mesh64(points, faces))
    require(body.status() == Error.NoError and body.volume() > stand.shape(name).volume(), name, body.status())
    return body


@cache
def cut_off(name, stl=ROOT / "stl", length=stand.STUB):
    """What stays on the key when the saved stand is cut a stub length away from every tie."""
    rest = stand.to_cap(project(name), name) - exported(name, stl)[1]
    low = roof(name) + stand.POCKET - length
    out = {}
    for key, x, z in stand.ties(name):
        middle = stand.to_cap(stand.tie(name, x, z), name).bounding_box()
        u, v = (middle[0] + middle[3]) / 2, (middle[1] + middle[4]) / 2
        # Coordinates of the project are rounded, which leaves films on the bottom of the pocket.
        room = g.box(u - 1.0, u + 1.0, v - 0.7, v + 0.7, low, roof(name) + stand.POCKET - 0.004)
        pieces = [q for q in (rest ^ room).decompose() if q.volume() > 1e-4]
        require(len(pieces) == 1, name, key, "pieces", [q.volume() for q in pieces])
        out[key] = pieces[0]
    return out


@cache
def scarred(name, stl):
    """The key with the larger of both: the stubs by design and those cut from the saved project."""
    return g.union_all([exported(name, stl)[1], *stubs(name).values(), *cut_off(name, stl).values()])


def scars(name, stubs=None):
    """The rests of the ties end inside of their pockets, above the underside of the top."""
    result = {}
    for key, stub in (stubs or globals()["stubs"](name)).items():
        x0, y0, z0, x1, y1, _ = stub.bounding_box()
        near = min(abs(x0), abs(x1)) if x0 * x1 > 0 else 0.0
        result[key] = {
            "cover_mm": round(float(z0 - roof(name)), 3),
            "from_post_mm": round(float(near - P.stem_post / 2), 3),
            "size_mm": [round(float(x1 - x0), 3), round(float(y1 - y0), 3)],
        }
    require(all(r["cover_mm"] >= 0.04 and r["from_post_mm"] >= 1.0 for r in result.values()), name, result)
    return result


# ---- keyboard --------------------------------------------------------------------------


def on_keys(side, solids, p=P, yaw=0.0):
    """Solids in switch-seat coordinates, one per kind of key, moved to all keys of one half."""
    lay = assembly.layout(p, side)
    for k in lay.keys:
        yield k, shell.to_world(p, lay, parts.place_on_key(p, k, solids[kind(k)]))
    if side == "left":
        for k in left_corner.keys(p):
            turn = {"click1": yaw, "click2": -yaw, "voice": 0, "macro": 0}[k.name]
            m = solids[kind(k)].rotate((0, 180, k.rot + turn)).translate((k.u, k.v, p.corner_sink))
            yield k, g.move(m, *shell.ball_cup_frame(p, lay))


def pose(side, p, stl, files):
    """Every printed or bought part of one half in place, from the released STL files."""
    used = set()

    def read(path):
        used.add(path.stem)
        return load_stl(path)

    loader = left_checks.pose if side == "left" else fixture_checks.pose_parts
    out = {k: m for k, m in loader(p, stl, files, read).items() if k not in MATES}
    if side == "right":
        frame = shell.ball_cup_frame(p, assembly.layout(p, side))
        part = read(stl / files["right_ball_keeper"])[1].translate((0, 0, keeper.F))
        for seat in range(3):
            out[f"ball_keeper_{seat}"] = g.move(keeper.installed(part, seat), *frame)
    for part, tilt in (("cap", (0, 0, 0)), ("roof", (90, 0, 0)), ("leaf", (0, -90, 0))):
        m = read(stl / files[f"{side}_battery_{part}"])[1]
        m = (m.mirror((1, 0, 0)) if side == "right" else m).rotate(tilt)
        home = {"cap": battery.lid, "roof": battery.roof, "leaf": battery.leaf}[part]()
        shift = np.subtract(home.bounding_box()[:3], m.bounding_box()[:3])
        out["battery_" + part] = m.translate(shift)
        require(abs((out["battery_" + part] - home).volume()) < 0.01, side, part)
    slider = read(stl / files["rear_switch_slider"])[1].rotate((180, 0, 0)).translate((p.switch_x, 0, 6.85))
    out["rear_slider"] = g.move(slider, *fasteners.rear_frame(p, assembly.layout(p, side)))
    return out, used


def envelope(cap):
    """All heights of the cap at once, from UP to DOWN. The post is kept apart from the shell."""
    pts = np.asarray(cap.to_mesh64().vert_properties)[:, :3]
    pts = pts[np.linalg.norm(pts[:, :2], axis=1) > 3.0]
    outer = Manifold.hull_points(np.vstack([pts + [0, 0, UP], pts - [0, 0, DOWN]]))
    r = P.stem_post / 2 + 0.01
    boss = Manifold.cylinder(ROOF - POST + DOWN + UP, r, r, 72)
    return outer + boss.translate((0, 0, POST - DOWN))


REACH = 3.0  # gaps beyond this are not measured


def spacing(a, b):
    """Common volume and gap; the bounding boxes settle distant pairs."""
    p, q = (np.reshape(m.bounding_box(), (2, 3)) for m in (a, b))
    if np.linalg.norm(np.maximum(0, np.maximum(p[0] - q[1], q[0] - p[1]))) >= REACH:
        return 0.0, REACH
    volume = abs((a ^ b).volume())
    return volume, 0.0 if volume > 1e-7 else a.min_gap(b, REACH)


def click_play(p):
    return cap_checks.stem_play((p.stem_slot[0], sum(own("c1", "arms")[1:])), (3.95, CROSSES[0]))


ROCK = ((0, 0, 0), (3, 0, 0), (-3, 0, 0), (0, 3, 0), (0, -3, 0))


def press_angles(name):
    return ROCK + EDGE_ROCK if name in BAR_HEM else ROCK


def edge_poses(cap, angles=ROCK):
    """Pitch and roll about the bottom of the socket, the datum used for end presses."""
    for angle in angles:
        yield cap.translate((0, 0, -POST)).rotate(angle).translate((0, 0, POST))


def edge_hull(cap, angles=ROCK):
    """Conservative hulls of the shell and post over all requested poses and every travel height."""
    pts = np.vstack([m.to_mesh64().vert_properties[:, :3] for m in edge_poses(cap, angles)])
    post = np.hypot(*pts[:, :2].T) < 3.5

    def swept(points):
        return Manifold.hull_points(np.vstack([points + [0, 0, UP], points - [0, 0, DOWN]]))

    return swept(pts[~post]) + swept(pts[post])


def edge_switch(name, cap):
    """Sweep the actual housing and inner guide relative to the tilted key."""
    up, low = parts.switch(P, P.sw_height_tol)
    clearance = Manifold.cylinder(20, 3.25, 3.25, 48).translate((0, 0, -10))
    housing = rear_checks.travel((up + low) - clearance, 2, -UP, DOWN)
    bore = Manifold.cylinder(20, RING / 2, RING / 2, 96).translate((0, 0, -1))
    ring = rear_checks.travel(Manifold.cylinder(P.sw_top + P.sw_height_tol, 3.3, 3.3, 96) - bore, 2, -UP, DOWN)
    gaps = []
    angles = press_angles(name)
    for angle, pose in zip(angles, edge_poses(cap, angles), strict=True):
        hit, gap = spacing(pose, housing)
        guide, radial = spacing(pose, ring)
        require(max(hit, guide) < 1e-7 and gap > 0 and radial > 0, name, "edge press", angle, hit, guide)
        if name in LETTERS:
            require(gap >= GAP, name, "edge margin", angle, gap)
        gaps.append((gap, radial))
    return np.min(gaps, axis=0).round(5).tolist()


def edge_fit(side, p, stl, obstacles, switches, compare):
    """Check adjacent keys even when both are tilted and pressed independently."""
    caps = {n: scarred(n, stl) for n in WIDTH if side == "left" or n not in ("voice", "macro")}
    poses = dict(on_keys(side, {n: edge_hull(m, press_angles(n)) for n, m in caps.items()}, p))
    targets = dict(obstacles)
    if side == "left":
        lay = assembly.layout(p, side)
        frame = shell.ball_cup_frame(p, lay)
        tilted = satellite_checks.tilted_rim(front=0.36 + 0.12 + 0.276)
        targets["drum_motion"] = g.move(tilted, *frame)
        # The mounting bosses enter the cavities. Reverse the full stroke of the
        # module, preserving the actual recesses that a convex hull fills in.
        from .interfaces import local
        module = rear_checks.travel(local(targets["corner_module"], frame), 2, -DOWN, UP)
    for key, body in poses.items():
        for label, target in targets.items():
            if label == "corner_module" and key.kind in ("voice", "macro"):
                for pose in edge_poses(caps[kind(key)], press_angles(kind(key))):
                    cap = pose.rotate((0, 180, key.rot)).translate((key.u, key.v, p.corner_sink))
                    compare("edge_" + label, cap, module, key.name)
            else:
                compare("edge_" + label, body, target, key.name)
        for other, target in switches.items():
            if other != key.name:
                compare("edge_other_switches", body, target, key.name, other)
    for (key, a), (other, b) in combinations(poses.items(), 2):
        compare("edge_neighbours", a, b, key.name, other.name)


def half(side, p, stl, files):
    """Compare the envelopes of all keys with the parts of the half and with each other.

    An envelope holds every height, so a pair of them covers one key pressed alone, both together
    and all heights in between.
    """
    solids = {k: envelope(scarred(k, stl)) for k in WIDTH if k not in BAR_HEM}
    if side == "left":
        # The stepped hems and diagonal reliefs are non-convex. Sweeping
        # the actual surfaces keeps the socket, tie stubs and open skirt.
        for name in BAR_HEM:
            solids[name] = rear_checks.travel(scarred(name, stl), 2, -DOWN, UP)
    housing = Manifold.hull_points(np.vstack([np.asarray(m.to_mesh64().vert_properties)[:, :3] for m in parts.switch(p, p.sw_height_tol)[:1]]))
    obstacles, used = pose(side, p, stl, files)
    counts, worst, least, places = Counter(), Counter(), {}, {}

    def compare(label, a, b, *where):
        volume, gap = spacing(a, b)
        require(volume < 1e-7, side, label, where, volume)
        counts[label] += 1
        worst[label] = max(worst[label], volume)
        least[label] = min(least.get(label, REACH), gap)

    switches = {k.name: m for k, m in on_keys(side, dict.fromkeys(WIDTH, housing), p)}
    edge_fit(side, p, stl, obstacles, switches, compare)
    posed = {k: m for k, m in on_keys(side, solids, p)}
    for key, cap in posed.items():
        places[key.name] = [kind(key), *np.round([key.u, key.v, key.rot], 3).tolist()]
        for label, m in obstacles.items():
            compare(label, cap, m, key.name)
        for other, m in switches.items():
            if other != key.name:
                compare("other_switches", cap, m, key.name, other)
    for (a, first), (b, q) in combinations(posed.items(), 2):
        compare("neighbours", first, q, a.name, b.name)
    if side == "left":
        # Turn the two click keys towards each other by the play of the loosest cross.
        play = click_play(p)
        for yaw in (play, -play):
            posed = {k: m for k, m in on_keys(side, solids, p, yaw=yaw)}
            clicks = left_corner.clicks(p)
            voice = next(m for k, m in posed.items() if k.name == "voice")
            compare("turned_pair", *(posed[k] for k in clicks))
            for k in clicks:
                compare("turned_voice", posed[k], voice, k.name)
                for label in ("control_frame", "corner_module", "wheel", "base"):
                    compare("turned_" + label, posed[k], obstacles[label], k.name)
                for other, m in switches.items():
                    if other != k.name:
                        compare("turned_switches", posed[k], m, k.name, other)
    return {
        "keys": places,
        "files": sorted(used),
        "comparisons": dict(counts),
        "overlap_mm3": {k: round(v, 6) for k, v in worst.items()},
        "clearance_mm": {k: round(v, 4) if v < REACH else f">{REACH:g}" for k, v in least.items()},
    }


# ---- switch ----------------------------------------------------------------------------


def surface(name, stl):
    """Dish against its formula, along both axes and the diagonal."""
    cap = exported(name, stl)[1]
    a, b = (6., 6.75) if name == "voice" else span(name)

    if name == "macro":
        a, b = 11., 6.
    def top(x, y):
        return cap.ray_cast((x, y, 14), (x, y, 0))[0].position[2]

    ray = np.linspace(0, 1, 81)
    rows = {}
    for title, u, v in (("x", a, 0), ("back", 0, b), ("front", 0, -b), ("diagonal", 0.9 * a, 0.9 * b)):
        trace = np.array([top(t * u, t * v) for t in ray])
        require(abs(trace - height(name, ray * u, ray * v)).max() < 0.005, name, title, "surface")
        rows[title] = trace
    low = rows["x"][0]
    report = {"centre_mm": round(float(low), 3)}
    report["rise_mm"] = {k: round(float(v[-1] - low), 3) for k, v in rows.items()}
    if name in THUMB or name == "voice":
        run = np.r_[rows["front"][::-1], rows["back"][1:]]
        require(np.all(np.diff(run) > 0), name, "slope")
    elif name not in ("home", "macro"):
        require(all(np.diff(v).min() > -1e-3 for v in rows.values()), name, "ridge")
    slope = max(np.degrees(np.arctan(np.gradient(v, ray * r))).max() for v, r in ((rows["x"], a), (rows["back"], b)))
    report["steepest_deg"] = round(float(slope), 1)
    return report


def unmarked(name, cap):
    """The inner roof must be flat on both sides of the socket, across the whole central strip."""
    for lo, hi in ((-6.0, -2.8), (2.8, 6.0)):
        skin = g.box(-3.0, 3.0, lo, hi, roof(name) + .001, roof(name) + .10)
        require(abs((skin - cap).volume()) < 1e-7, name, "roof dimple")
    # A solid millimetre above the full socket, including the arm-end relief.
    disk = Manifold.cylinder(1.0, 2.30, 2.30, 96).translate((0, 0, TIP + SEAT + RELIEF + .001))
    require(abs((disk - cap).volume()) < 1e-7, name, "socket roof")


def blade_clearance(name):
    """Insert a 0.40 × 0.20 mm nipper tip from below the skirt to the inside of each tie."""
    whole = stand.to_cap(stand.printable(name), name)
    gaps = []
    for label, x, z in stand.ties(name):
        q = np.r_[x, stand.at(name, .2, z + stand.size(name, z)[1] / 2)]
        u, v, w = stand.pose(name).T @ (q - stand.offset(name))
        x0, x1 = sorted((u - np.sign(u) * .72, u - np.sign(u) * 1.12))
        blade = g.box(x0, x1, v - .10, v + .10, hem(name) - .6, w)
        require(abs((whole ^ blade).volume()) < 1e-7, name, label, "blade")
        gaps.append(blade.min_gap(whole, .5))
    return round(min(gaps), 4)


def switches(name, stl):
    mesh, cap = exported(name, stl)
    bad = int(np.sum(np.bincount(mesh.edges_unique_inverse.ravel()) != 2))
    hits = self_intersections(mesh)
    require(not bad and not hits and mesh.body_count == 1 and mesh.is_watertight, name, bad, hits)
    data = {
        "triangles": len(mesh.faces),
        "open_edges": bad,
        "self_intersections": hits,
        "volume_mm3": round(cap.volume(), 2),
        "size_mm": np.round(mesh.extents, 3).tolist(),
        "surface": surface(name, stl),
        "scars": scars(name),
        "scars_cut_from_3mf": scars(name, cut_off(name, stl)),
    }
    unmarked(name, cap)
    data["blade_gap_mm"] = blade_clearance(name)
    worn = scarred(name, stl)
    data["edge_gap_mm"], data["edge_ring_mm"] = edge_switch(name, worn)
    for label, press, tall in (("rest", 0, 0), ("full", P.sw_travel, 0), ("limit", DOWN, P.sw_height_tol)):
        top, low = parts.switch(P, tall)
        housing = (top + low) - Manifold.cylinder(20, 3.25, 3.25, 48).translate((0, 0, -10))
        ring = Manifold.cylinder(P.sw_top + tall, 3.3, 3.3, 96) - Manifold.cylinder(20, RING / 2, RING / 2, 96).translate((0, 0, -1))
        down = worn.translate((0, 0, -press))
        gap = down.min_gap(housing, 4)
        require((down ^ housing).volume() < 1e-7 and (down ^ ring).volume() < 1e-7, name, label, "housing")
        require(gap >= GAP, name, label, gap)
        data[label + "_gap_mm"] = round(gap, 4)
        if name == "c1" and label == "limit":
            # The housing widens towards the PCB, so full travel is the limiting height.
            play = click_play(P)
            data["play_deg"] = round(play, 4)
            gaps = [spacing(down.rotate((0, 0, yaw)), housing) for yaw in (-play, play)]
            # In addition to GAP at zero yaw, allow for a 0.10 mm print error at maximum yaw.
            require(all(v < 1e-7 and d >= cap_checks.NARROW for v, d in gaps), name, "turned housing", gaps)
            data["turned_gap_mm"] = round(min(d for _, d in gaps), 4)
        for part, title in ((housing, "saved"), (ring, "ring")):
            least = min(m.translate((0, 0, -press)).min_gap(part, 4) for m in cut_off(name, stl).values())
            data[f"{label}_{title}_stub_gap_mm"] = round(least, 4)
    # The post and the ring around the moving cross are concentric, a gap of their own kind.
    data["post_in_ring_mm"] = round(RING / 2 - max(r for q in cap.slice(POST + 1.5).to_polygons() if (r := np.hypot(*q.T).max()) < 3.5), 3)
    require(data["post_in_ring_mm"] >= 0.14, name, data["post_in_ring_mm"])
    for w in CROSSES:
        cross = g.prism(g.rect(0, 0, ARM, w) + g.rect(0, 0, w, ARM), POST, TIP)
        data[f"cross_{w:.2f}_mm3"] = round((cross ^ cap).volume(), 6)
    require(data["cross_1.27_mm3"] < 1e-5 and data["cross_1.30_mm3"] < 1e-5, name, data)
    seat = cap.ray_cast((0, 0, POST - 0.1), (0, 0, 10))[0].position[2]
    engaged = [cap.ray_cast((x, y, POST - 1), (x, y, 14)) for x, y in ((1.7, 0), (-1.7, 0), (0, 1.7), (0, -1.7), (0, 0))]
    roof = [14 - hits_[0].position[2] for hits_ in engaged]
    top = [cap.ray_cast((x, y, 14), (x, y, 0))[0].position[2] for x, y in ((1.7, 0), (-1.7, 0), (0, 1.7), (0, -1.7), (0, 0))]
    data["cross_depth_mm"] = round(seat - POST, 3)
    data["roof_over_cross_mm"] = round(min(t - (14 - r) for t, r in zip(top, roof, strict=True)), 3)
    require(data["cross_depth_mm"] >= 3.6 and data["roof_over_cross_mm"] >= 1.05, name, data)
    return data


# ---- light -----------------------------------------------------------------------------


SOURCE = 0.60 - P.seat_t  # height of the face that emits, on the board below the switch seat


def lights(side, pcb_angle, p, stl, files):
    """Window of the switch below Space and Enter, seen from a seated eye, and an indirect path of the light.

    The light source, on the board below the switch, must not be seen from anywhere. The top opening
    of the window, at the height of the plate, may be glimpsed from the steepest eyes only.
    """
    lay = assembly.layout(p, side)
    k = lay.thumbs[0]
    mirror = np.diag([-1 if side == "right" else 1, 1, 1])
    import render
    config = render.SEAT
    foot = g.polygons(shell.foot_outline(p, lay))[0]
    pivot = foot[foot[:, 0].argmax()]
    yaw = g.rot_z(-config["yaw"])
    R, t = shell.frame(p, lay)
    origin = mirror @ (yaw @ (R @ [k.u, k.v, 0] + t - np.r_[pivot, 0]) + [-config["gap"] / 2, pivot[1], 0])
    basis = mirror @ yaw @ R @ g.rot_z(k.rot)
    eyes = [
        (e, basis.T @ (np.array(render._orbit(config | {"elevation": e})) + [x, 0, 0] - origin))
        for e, x in product(range(36, 57, 2), range(-75, 76, 15))
    ]
    # Turning the switch by 180 degrees moves its window, never the cap.
    relative = (pcb_angle * mirror[0, 0] - k.rot) % 360
    require(relative in (0, 180), side, relative)
    y = -4.93 if relative == 0 else 4.93
    plate = load_stl(stl / files[side + "_plate"])[1]
    plate = plate.mirror((1, 0, 0)) if side == "right" else plate
    plate = plate.translate((-k.u, -k.v, -p.seat_t)).rotate((0, 0, -k.rot))
    cap = exported("thumb_main", stl)[1]
    window = g.box(-2.75 - 1e-6, 2.75 + 1e-6, y - 1.475 - 1e-6, y + 1.475 + 1e-6, -3.0, 3.3)  # rays that graze its walls count as seen
    a, b = parts.switch(p)
    housing = (a + b) - window
    flange = housing.trim_by_plane((0, 0, -1), -p.sw_flange_t)
    slider = parts.stem(p)
    seen = {}
    for title, w, d, h, mask in (("source", 1.85, 1.05, SOURCE, flange), ("window", 5.50, 2.95, 0.0, housing)):
        found = Counter()
        for x, dy in product(np.linspace(-w / 2, w / 2, 11), np.linspace(-d / 2, d / 2, 11)):
            point = (x, y + dy, h)
            for angle, eye in eyes:
                found[angle] += not any(m.ray_cast(point, eye) for m in (cap, mask, plate, slider))
        seen[title] = {
            "height_mm": h,
            "rays": 121 * len(eyes),
            "direct": found.total(),
            "from_elevation_deg": min((a for a, n in found.items() if n), default=None),
        }
    require(seen["source"]["direct"] == 0, side, pcb_angle, seen)
    few = seen["window"]
    require(few["direct"] <= 0.002 * few["rays"] and (few["from_elevation_deg"] or 90) >= 50, side, pcb_angle, seen)
    # The top of the window scatters: from there to the hem, then to a point of the plate in front.
    paths = []
    for sign, dx, v, front in product((-1, 1), (3.5, 4.5, 5.5, 6.5), (-7.65, -7.9, -8.1), (-9.5, -10.5, -11.5)):
        x = sign * dx
        chip = np.array([sign * 0.8, y, SOURCE])
        source = np.array([sign * 2.55, y, p.sw_top])
        hit = cap.ray_cast((x, v, 0), (x, v, 11))
        target = np.array([x, front, p.top])
        if not hit or not plate.ray_cast(target + [0, 0, 0.01], target - [0, 0, 0.01]):
            continue
        edge = np.array(hit[0].position)
        if abs(edge[2] - hem("thumb_main")) > 0.001:
            continue

        def clear(u, v):
            eps = 1e-5 * (v - u)
            return not any(m.ray_cast(u + eps, v - eps) for m in (cap, plate, slider, housing))

        if clear(chip, source) and clear(source, edge) and clear(edge, target):
            paths.append(np.round([chip, source, edge, target], 4).tolist())
    require(paths, side, pcb_angle, "no indirect path")
    return {
        **seen,
        "indirect_paths": len(paths),
        "path_mm": paths[0],
        "slit_mm": round(hem("thumb_main") - p.top, 3),
    }


def verify(p, stl, files):
    unexpected = set(files) ^ set(manifest.PARTS)
    require(not unexpected, "Unexpected STL inventory", unexpected)
    with ProcessPoolExecutor(5) as pool:
        halves = {s: pool.submit(half, s, p, stl, files) for s in assembly.SIDES}
        caps = {n: pool.submit(switches, n, stl) for n in WIDTH}
        rays = {s: pool.submit(lights, s, a, p, stl, files) for s, a in (("left", 349), ("right", 11))}
        report = {
            "swept_mm": [UP, -round(DOWN, 3)],
            "caps": {k: v.result() for k, v in caps.items()},
            "case": {k: v.result() for k, v in halves.items()},
            "light": {k: v.result() for k, v in rays.items()},
        }
    actual = Counter(key[0] for h in report["case"].values() for key in h["keys"].values())
    want = Counter(n for k in cap_plates.ROWS if k.startswith("06") for n, _, _ in cap_plates.seats(k))
    require(actual == want and actual.total() == 40, actual, want)
    used = set().union(*(h["files"] for h in report["case"].values()))
    rest = {(stl / path).stem for path in files.values()} - used
    require(rest == set(CAPS.values()), "Unexpected STL coverage", rest ^ set(CAPS.values()))
    return report
