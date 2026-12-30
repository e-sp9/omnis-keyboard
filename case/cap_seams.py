"""Bambu Studio seam paint for the finished surfaces of a supported key."""

import itertools

import numpy as np
import shapely as sh

from omnis_case import cap_plates, cap_roads, cap_stand, keycaps, roof_audit

ENFORCE, BLOCK = "4", "8"
# Slicer path simplification plus two microns for rounded XY coordinates.
CONTACT_MARGIN = float(cap_plates.PROCESS["resolution"]) + 0.002
# The voice bar must have no exposed starts, including the clipped shoulders.
FRONT_LIMIT = {"thumb_sub": 1, "thumb_main": 2, "voice": 0, "macro": 0}


def paint(kind, mesh, translation):
    """Classify 3MF triangles in the key frame, undoing Studio's centring and the print pose."""
    vertices = np.array([[float(v.get(k)) for k in "xyz"] for v in mesh.find("{*}vertices")])
    vertices = (vertices + translation - cap_stand.offset(kind)) @ cap_stand.pose(kind)
    triangles = mesh.find("{*}triangles")
    faces = [[int(t.get(k)) for k in ("v1", "v2", "v3")] for t in triangles]
    a, b, c = vertices[faces].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    np.divide(normals, lengths, out=normals, where=lengths > 0)
    body = cap_stand.shape(kind)
    hem = keycaps.hem(kind)

    def classify(p, n):
        x, y, z = p
        if x * x + y * y < 2.9**2 or not n.any():
            return None
        # The union with the stand can split faces. Probe through the centroid
        # along the normal, accepting only a matching face of the finished key.
        step = 0.002 * n
        if not any(n @ hit.normal > 0.98 for hit in body.ray_cast(p - step, p + step)):
            return None
        if n[2] > 0.3:
            return BLOCK
        if n[2] < -0.9 or z <= hem + 0.02 or x * n[0] + y * n[1] < 0:
            return ENFORCE
        if z > hem + 0.21 and not body.ray_cast(p + step, p + 50 * n):
            return BLOCK
        return None

    return zip(triangles, map(classify, (a + b + c) / 3, normals), strict=True)


def outer_seams(layers, item):
    """Closed Outer wall starts on the exterior, in key coordinates.

    Check the uncut silhouette directly. On a single-bead wall the start
    may touch both sides even when the cavity is slightly closer.
    """
    name = item[0]
    cap = cap_roads.key_solid(item)
    shell = cap_roads.placed(item, lambda n: cap_stand.to_print(keycaps.external(n), n))
    exposed, hem, covered = [], [], []
    loops = 0
    for _, mid, roads in cap_roads.middles(layers):
        if not roads:
            continue
        cuts = np.r_[0, np.flatnonzero(np.diff(cap_roads.paths(roads))) + 1, len(roads)]
        section = cap_roads.outline(cap, mid)
        outline = cap_roads.outline(shell, mid).boundary
        for a, b in itertools.pairwise(cuts):
            start, _, width, feature, _ = roads[a]
            if feature != "Outer wall" or start != roads[b - 1][1]:
                continue
            # A doubled-back wall also leaves a start bead, even at zero area.
            point = sh.Point(start)
            if not section.covers(point):
                continue
            loops += 1
            edge = sh.shortest_line(point, outline)
            if edge is None or edge.length > width / 2 + CONTACT_MARGIN:
                continue
            direction = np.subtract(edge.coords[1], start)
            if edge.length < 1e-8:
                raise ValueError(item, "seam on section boundary", start)
            step = direction * (0.002 / edge.length)
            hits = shell.ray_cast((*np.subtract(edge.coords[1], step), mid),
                                  (*np.add(edge.coords[1], step), mid))
            keycaps.require(hits, item, "unresolved exterior normal", start)
            normal = hits[0].normal @ cap_stand.pose(name)
            if normal[2] < -0.9:  # underside, including the flat end of the skirt
                continue
            p = cap_roads.to_key(item, (*start, mid)).tolist()
            # A later stroke can bury the entire start bead of a small loop.
            later = roof_audit.ink(roads[b:]) if b < len(roads) else None
            if later is not None and later.contains(point) and later.boundary.distance(point) >= width / 2:
                covered.append(p)
            elif p[2] <= keycaps.hem(name) + 0.35 and normal[2] <= 0.3:
                hem.append(p)
            else:
                exposed.append(p)
    keycaps.require(loops, item, "no closed outer walls")
    return {"exposed": exposed, "hem": hem, "covered": covered}


def check_seams(layers, item):
    seams = outer_seams(layers, item)
    name = item[0]
    # Only the low front corners of the thumbs have a nonzero budget.
    front = all(abs(x) >= keycaps.WIDTH[name] / 2 - keycaps.CORNER
                and y <= -keycaps.depth(name) / 2 + keycaps.CORNER
                and z <= keycaps.hem(name) + 0.60
                for x, y, z in seams["exposed"])
    keycaps.require(front and len(seams["exposed"]) <= FRONT_LIMIT.get(name, 0)
                    and len(seams["hem"]) <= 3,
                    item, "exterior seams", seams)
    return seams


def audit(path, sliced, seats, objects, *, companion=None):
    """Attach per-copy seam locations to the existing physical audit."""
    _, groups, _, _ = cap_roads.read(sliced, bed_temperature=65 if cap_roads.is_journal(companion) else cap_plates.BED_TEMP)
    groups = cap_roads.cap_groups(groups, sliced, companion)
    for (layers, item), obj in zip(cap_roads.match(groups, path.stem, seats), objects, strict=True):
        keycaps.require(tuple(obj["item"]) == item, "seam audit object mismatch")
        obj["seams"] = check_seams(layers, item)
