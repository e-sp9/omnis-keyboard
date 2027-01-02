"""Assembly motion, focus, stray light and loads on the rotary retainer."""

import numpy as np
import math
from functools import cache
from itertools import combinations, product

from scipy.optimize import root
from shapely.geometry import Point, Polygon

from .bezel import (
    AX, HEIGHT, SEAT_R,
    BEAM_H,
    PRELOAD,
    LEDGE,
    RAIL,
    trial_body,
    housing,
    springs,
    ARM_LENGTH,
    BORE,
    CAM,
    CONTACT_R,
    GAUGE_Z,
    LENS_DATUM,
    tracks,
    aperture,
    g,
    BEAM_W,
    BEVEL_Z,
    radial_at,
    FOLLOWER,
    LAND,
    RACK,
    SHOULDER,
    START,
    STAND_ANGLE,
    STAND_Y,
    trial,
    world,
    DEPTH,
    LAP,
    REVEAL,
    LIP_R,
    LIP_Y,
    bezel,
    LAY,
    OD,
    SEATS,
    TIP,
    TURN,
    C,
    M,
    R,
    assembly,
    bayonet,
    box,
    cyl,
    fixtures,
    jig,
    local,
    optical,
    p,
    parts,
    prism,
    revolve,
    shell,
    union,
)

from omnis_case import analysis, fasteners, harness, pcb, battery, battery_wires

if not __debug__:
    raise RuntimeError("Bezel acceptance checks require Python assertions. Run without -O.")


MAX = 27.575
EPS = 0.0005


def sphere(r):
    # Three rigid spherical seats. Solve for the centre rather than forcing
    # the largest ball into three simultaneous negative clearances.
    fit = root(
        lambda v: np.linalg.norm(SEATS * (p.ball_d / 2 + SEAT_R) - v, axis=1) - r - SEAT_R, np.zeros(3)
    )
    assert max(abs(fit.fun)) < 1e-7
    return M.sphere(r, 160).translate(C + fit.x), fit.x


def obstacles(p, base, foot):
    h = assembly.half(p, "right")
    obs = {
        k: v
        for k, v in h.items()
        if k not in ("ball_cup", "ball_bezel", "ball", "base", "caps", "stems")
    }
    obs["upper"] = base
    obs["foot"] = foot
    obs["packages"] = pcb.components(p, LAY)
    obs["J5"] = harness.tube(p, LAY, 0)
    obs["rear_harness"] = harness.rear(p, LAY)
    obs.update(
        battery_cap=battery.lid(),
        battery_roof=battery.roof(),
        battery_leaf=battery.leaf(),
        battery_screws=battery.screws(),
    )
    obs.update({"aa_" + k: m for k, m in battery.contacts().items()})
    obs.update({"lead_" + k: m for k, m, _ in battery_wires.leads(p, LAY)})
    obs["screws"] = union(j.screw() + j.brass(p) for j in fasteners.joints(p, LAY))
    obs["feet"] = union(cyl(4.3, -1.6, 0.6, xy, 36) for xy in shell.pad_centres(p, LAY))
    # Bound the battery approach,
    # tilting cap, 24 deg battery extraction and the ramp, pre-reflection.
    obs["battery_motion"] = box(-4, 40, -48, 110, -80, 38)
    floor = p.foot_h - p.weight_bay_d
    for i, col in enumerate(analysis.weight_stack(p, "right")):
        obs[f"weight{i}"] = analysis.weight_box(
            p, col.bay, 1, floor, floor + p.weight_t * col.pieces
        )
    caps = []
    for key in LAY.keys:
        m = parts.place_on_key(p, key, parts.keycap(p, key)) + parts.place_on_key(
            p, key, parts.stem(p)
        )
        caps.append(M.batch_hull([m, m.translate((0, 0, -3.6))]))
    obs["caps_stems_0_to_3.6"] = shell.to_world(p, LAY, union(caps))
    return {k: local(v) for k, v in obs.items()}


def contact(a, b):
    # An invalid sweep also has zero volume. Never count it as clearance.
    assert not a.is_empty() and not b.is_empty()
    overlap = a ^ b
    assert overlap.status().name == "NoError", overlap.status()
    return abs(overlap.volume())


def motion_envelope(lift):
    # A rotational superset, including the backs of all the teeth. Inflate
    # by more than chord sag. The flange cannot enter the half-space z>=0.
    z = -65 if lift else -HEIGHT
    back = cyl(TIP + 0.02, z, DEPTH)
    face = cyl(37, z, -REVEAL + 1e-5)
    # Bound the eccentric lip by a concentric inscribed circle, and the
    # flaring bore by its lower radial envelope. Both bounds also cover
    # every intermediate outward translation as the bore never narrows.
    bore = cyl(24.77, z - 1, DEPTH + 1)
    bore += revolve(
        [(24, 0), (25.18, 0), (25.18, 0.23), (26.47, 2.97), (26.47, 4), (24, 4)]
    )
    return (back + face) - bore


@cache
def shared_rays(ball, *fixed):
    # These physical blockers are shared by all sensor locations.
    fixed = (*fixed, ball)
    v = np.arange(3072)
    c = (v + 0.5) / len(v)
    a = np.pi * (3 - np.sqrt(5)) * v
    rays = (
        300
        * np.stack(
            (np.sqrt(1 - c * c) * np.cos(a), -c, np.sqrt(1 - c * c) * np.sin(a)), axis=1
        )
        @ AX.T
    )
    # A guaranteed inscribed sphere cheaply rejects rays that certainly
    # hit the ball. Test the residual silhouette against the exact mesh.
    mesh = ball.to_mesh()
    centre = np.asarray(ball.bounding_box()).reshape(2, 3).mean(axis=0)
    a0, a1, a2 = np.array(mesh.vert_properties)[np.array(mesh.tri_verts)].transpose(
        1, 0, 2
    )
    normal = np.cross(a1 - a0, a2 - a0)
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    radius = np.min(((a0 - centre) * normal).sum(axis=1)) - 1e-4
    assert radius > 27
    cone = c >= np.cos(np.radians(30))
    passing = []
    for shift, x, z in product((-0.4, 0, 0.4), *([np.linspace(-1.999, 1.999, 5)] * 2)):
        q = C + AX @ [x + shift, 29.8999, z]
        dot = rays @ (centre - q) / 300
        hit = (dot >= 0) & ((q - centre) @ (q - centre) - dot**2 < radius**2)
        for i in np.flatnonzero(~hit):
            end = q + rays[i]
            if not any(m.ray_cast(q, end) for m in fixed):
                passing.append((q, end, i, shift))
    return passing, c, cone


def ray_audit(items, obs, ball):
    # Physical geometry only. Keep the battery work envelope and swept caps
    # in the interference matrix, but never rely on them to block light.
    blockers = [*items.values()]
    basic = ("foot", "upper", "plate", "main_pcb", "ball_pcb")
    blockers.append(obs["upper"])
    extra = {
        k: m
        for k, m in obs.items()
        if k not in (*basic, "battery_motion", "caps_stems_0_to_3.6")
    }
    h = assembly.half(p, "right")
    extra["caps_stems"] = local(h["caps"] + h["stems"])
    passing, c, cone = shared_rays(ball, *(obs[k] for k in basic if k != "upper"))
    free, inside, grazes = 0, 0, []
    for q, end, i, shift in passing:
        if any(m.ray_cast(q, end) for m in blockers):
            continue
        if shift == 0:
            grazes.append(np.degrees(np.arccos(c[i])))
        if not any(m.ray_cast(q, end) for m in extra.values()):
            free += 1
            inside += int(cone[i])
    return {
        "cone_30deg": {"rays": int(cone.sum()) * 75, "escaped": inside},
        "hemisphere": {"rays": 75 * len(c), "escaped": free},
        "central_origin_without_internal_parts": {
            "count": len(grazes),
            "degrees": [min(grazes), max(grazes)] if grazes else [],
        },
        "obstacles": [*basic, *extra],
    }


def beam_rates(widths):
    # Width per layer, separately for each toe. Include the first-layer
    # compensation in the neutral axis and second moment of area.
    w = np.asarray(widths)
    z = (np.arange(len(w)) + 0.5) * 0.2
    centroid = np.average(np.broadcast_to(z[:, None], w.shape), weights=w, axis=0)
    kr = 750 * (0.2 * w**3).sum(axis=0) / ARM_LENGTH**3
    kz = (
        750
        * (0.2 * w * (0.2**2 + 12 * (z[:, None] - centroid) ** 2)).sum(axis=0)
        / ARM_LENGTH**3
    )
    return kr, kz


def preload(widths, travel, d):
    # Finite-width tips follow the maximum interference, not the
    # mathematical slope of an infinitesimal point follower. Positive
    # position is clockwise release, starting at the installed stop.
    kr, kz = beam_rates(widths)
    axial = kz.sum() * travel
    peak = d.max(axis=1)
    assert 0.5 <= axial <= 1.5 and np.all((peak >= 0.15) & (peak <= 0.25)), (
        axial,
        peak,
    )
    locked = d[:, 0]
    assert np.all((0.02 <= locked) & (locked <= 0.04)), locked
    assert np.all(d[:, 1] > locked) and np.all(d[:, -1] == 0)
    step = TURN / (d.shape[1] - 1)
    first_contact = np.flatnonzero((d > 0).any(axis=0))[0]
    slope = np.diff(d, axis=1) / (CONTACT_R * np.radians(step))
    normal = kr[:, None] * (d[:, 1:] + d[:, :-1]) / 2
    assert abs(slope).max() * 0.35 < 1
    torque, entry = {}, {}
    for mu in (0.15, 0.25, 0.35):
        # Sliding contact on both the flat shoe and the 45 degree bearing.
        drag = mu * axial * (LEDGE + np.sqrt(2) * (TIP + BORE) / 2)
        for sign, out in ((1, torque), (-1, entry)):
            ramp = sign * slope
            force = normal * (ramp + mu) / (1 - mu * ramp)
            out[str(mu)] = drag + CONTACT_R * force.sum(axis=0).max()
    strain = 150 * (travel * BEAM_H + peak.max() * BEAM_W) / ARM_LENGTH**2
    assert strain < 0.8
    return dict(
        length_mm=ARM_LENGTH,
        width_by_layer_mm=widths,
        radial_N_per_mm=kr,
        axial_N_per_mm=kz,
        preload_mm=travel,
        preload_total_N=axial,
        free_play_mm=max(0.0, -travel),
        free_rotation_deg=first_contact * step,
        press_mm=0.0,
        peak_strain_pct=strain,
        locked_radial_mm=locked,
        lock_bias_Nmm=CONTACT_R * np.dot(kr * locked, slope[:, 0]),
        peak_radial_mm=peak,
        barrier_mJ=(0.5 * kr[:, None] * (d**2 - locked[:, None] ** 2))
        .sum(axis=0)
        .max(),
        release_Nmm_by_mu=torque,
        entry_Nmm_by_mu=entry,
    )


def mechanical():
    # Gravity in desk coordinates. 1.5g is additional, in the worst direction.
    loads = {}
    for theta in (0, 45, 50, 180):
        a = np.radians(np.arange(361))
        s, c = np.sin(np.radians(theta)), np.cos(np.radians(theta))
        gravity = np.stack([s * np.cos(a), s * np.sin(a), -c * np.ones_like(a)], axis=1)
        out = np.max(gravity @ (-R[:, 2]))
        loads[theta] = {
            "outward_N": max(0, out) * 0.135 * 9.81,
            "plus_1_5g_N": (out + 1.5) * 0.135 * 9.81,
        }
    # One lug only. Effective load width is a single contact patch, not the full perimeter.
    worst = 0.135 * 9.81 * 2.5
    t = min(LAND + BORE - RAIL, DEPTH - LAND)
    width = 2 * BORE * np.sin(np.radians((SHOULDER[1] - SHOULDER[0]) / 2)) - 0.4
    stress = 6 * worst * (TIP - OD) / (width * t**2)
    kr, kz = beam_rates(np.full((round(BEAM_H / 0.2), len(START)), BEAM_W))
    strain = 150 * (PRELOAD * BEAM_H + (CAM[1][1] - CONTACT_R) * BEAM_W) / ARM_LENGTH**2
    assert 8 / stress > 2.5 and strain < 0.8 and PRELOAD > 0
    return {
        "loads": loads,
        "all_direction_resultant_N": worst,
        "twist_one_lug_MPa": stress,
        "twist_sf_at_assumed_8MPa": 8 / stress,
        "effective_land_mm": t,
        "cad_preload_N": kz.sum() * PRELOAD,
        "cad_peak_strain_pct": strain,
        "seated_ball_torque_Nmm": 0.0,
    }


def access(obs, solids):
    probes = {}
    for i, u in enumerate(SEATS):
        end = C + 24.47 * u
        tip = M.sphere(3, 48).translate(end)
        probes["seat" + str(i)] = M.batch_hull([tip, tip.translate((0, 0, -65))])
    probes["window"] = optical(cyl(1.50, -62, 29.88, n=48).rotate((-90, 0, 0)))
    fixtures = {"cup": solids["cup"]}
    return {
        k: max(contact(m, part) for part in (obs | fixtures).values())
        for k, m in probes.items()
    }


def assembly_path(cup, case):
    # Reverse of installation into the bare right case. First retract along
    # the normal, then descend diagonally to clear the bottom return.
    down = np.array([0, -1, 1])
    start = np.array([0, 0, 8])
    end = 72
    last = world(cup.translate(start + end * down))
    assert last.bounding_box()[5] < p.foot_h
    poses = [np.array([0, 0, d]) for d in np.arange(0, 8, 0.2)]
    poses += [start + down * d for d in np.arange(0, end + 0.1, 0.2)]
    # Within 1 mm of seating the 45° flange closes to contact. Check
    # interference there too, but measure free travel outside that zone.
    gap = min(cup.translate(pos).min_gap(case, 1.0) for pos in poses if pos[2] >= 1.0)
    assert gap >= 0.14, gap
    return max(contact(cup.translate(pos), case) for pos in poses), gap


def pose(angle):
    return bezel().rotate((0, 0, angle - TURN))


def motion_checks(pair, result, tests, obs, big):
    cup = tests["cup"]
    tests.update(twist_sweep=motion_envelope(False), lift_sweep=motion_envelope(True))
    # Check the bounds against actual vertices, also at release and lift.
    m = bezel()
    points = np.array(m.to_mesh().vert_properties)
    r = np.linalg.norm(points[:, :2], axis=1)
    assert r.max() < 36.98 and r[points[:, 2] > -REVEAL + 1e-5].max() <= TIP + 0.001
    assert contact(m, tests["twist_sweep"]) >= m.volume() - EPS
    angles = sorted(
        set(np.linspace(0, TURN, 181))
        | {round(f - t, 6) for f in FOLLOWER for t, _ in CAM if 0 <= f - t <= TURN}
    )
    # Separate the stationary walls from the moving leaves so the model
    # never uses an unloaded spring to certify a loaded clearance.
    gaps = []
    for angle in angles:
        model = pose(angle)
        for key, other in (
            ("cup", housing()),
            ("trial", trial_body()),
            ("leaves", springs(PRELOAD, radial_at(angle))),
            ("ball", big),
        ):
            key = "rotation/" + key
            pair[key] = max(pair.get(key, 0), contact(model, other))
        gaps.append(model.min_gap(big, 1))
    assert min(gaps) >= 0.12, min(gaps)
    result["poses_per_ring"] = len(angles)
    result["motion_gap_mm"] = min(gaps)
    # The last 0.20 mm of axial insertion loads the toe before rotation.
    open_bezel = pose(0)
    collar = open_bezel ^ cyl(29, 0, DEPTH + 0.01)
    # The base of the shoe extends farther than the bore, only to z=.20.
    sweep = prism(
        (collar ^ cyl(29, PRELOAD + 0.00001, DEPTH + 0.01)).project(), 0, DEPTH
    )
    sweep += prism(collar.project(), 0, PRELOAD)
    for name, solid in (("cup", housing()), ("trial", trial_body())):
        pair["lift_sweep/" + name] = contact(sweep, solid)
    pair["lift_sweep/leaves"] = max(
        contact(open_bezel.translate((0, 0, -u)), springs(max(0, PRELOAD - u)))
        for u in np.arange(0, DEPTH + 0.01, 0.05)
    )
    for name in ("lift_sweep", "twist_sweep"):
        pair[name + "/ball"] = contact(tests[name], big)
    pair["springs/upper"] = contact(
        springs(PRELOAD, CAM[1][1] - CONTACT_R), obs["upper"]
    )
    result["rigid_detent_control_mm3"] = contact(
        pose(np.mean(FOLLOWER) - CAM[1][0]), springs(PRELOAD)
    )
    result["reverse_stop_control_mm3"] = contact(pose(TURN + 1), housing())
    result["pull_control_mm3"] = contact(m.translate((0, 0, -0.2)), housing())
    assert (
        min(
            result[k]
            for k in (
                "rigid_detent_control_mm3",
                "reverse_stop_control_mm3",
                "pull_control_mm3",
            )
        )
        > 0.01
    )
    # Keep the former press stroke clear of the ball even though the case still blocks it.
    result["push_controls_mm3"] = {
        str(u): {
            k: contact(m.translate((0, 0, u)), other)
            for k, other in (
                ("ball", big),
                ("upper", obs["upper"]),
                ("cup", housing()),
            )
        }
        for u in (0.25, 0.30, 0.40)
    }
    result["push_gap_mm"] = {
        str(u): m.translate((0, 0, u)).min_gap(big, 1) for u in (0.25, 0.30, 0.40)
    }
    assert (
        min(result["push_gap_mm"].values()) > 0.25
        and result["push_controls_mm3"]["0.4"]["ball"] < EPS
    )
    # Exact planar distance between the projected grooves and all facets
    # of the constant octagonal blank, including the entrance corners.
    wall = Polygon(g.grow(aperture(), -0.19).to_polygons()[0])
    result["minimum_outer_wall_mm"] = min(
        wall.exterior.distance(Polygon(q)) for q in tracks().project().to_polygons()
    )
    assert result["minimum_outer_wall_mm"] >= 0.9
    pair["factory_install/upper"], result["installation_gap_mm"] = assembly_path(
        cup, obs["upper"]
    )
    result["flange_land_mm"] = p.wall - BEVEL_Z
    pair["trial/ball_sweep"] = contact(trial(), tests["ball_sweep"])
    pair["trial_window/lens"] = contact(
        jig(), optical(box(-5.30, 7.6, 27.5, 36, -4.125, 4.125))
    )
    result["flange_outward_control_mm3"] = contact(
        cup.translate((0, 0, -0.2)), obs["upper"]
    )
    result["heel_inward_control_mm3"] = contact(cup.translate((0, 0, 0.2)), obs["foot"])
    result["entry_radial_clearance_mm"] = RACK - TIP
    result["vertex_catch_mm"] = 27.425 - LIP_R
    assert result["vertex_catch_mm"] >= 2.2
    # Check the supporting polygon of the printed feet and the vertical
    # projection of the seated ball. The loose trial has no case underneath.
    points = np.asarray(trial().rotate((STAND_ANGLE, 0, 0)).to_mesh().vert_properties)
    floor = points[:, 1].min()
    feet = points[np.abs(points[:, 1] - floor) < 1e-4]
    assert abs(floor - STAND_Y * np.cos(np.radians(STAND_ANGLE))) < 1e-4
    assert len(feet) >= 4
    from shapely.geometry import MultiPoint

    footprint = MultiPoint(feet[:, [0, 2]]).convex_hull
    centre = big.rotate((STAND_ANGLE, 0, 0)).bounding_box()
    midpoint = (np.array(centre[:3]) + centre[3:]) / 2
    assert footprint.contains(Point(midpoint[0], midpoint[2]))
    result["stand_angle_deg"] = STAND_ANGLE
    result["stand_ball_to_table_mm"] = midpoint[1] - MAX - floor
    assert result["stand_ball_to_table_mm"] >= 2.5
    result["stand_bezel_to_table_mm"] = min(
        pose(t).rotate((STAND_ANGLE, 0, 0)).bounding_box()[1] - floor
        for t in angles
    )
    assert result["stand_bezel_to_table_mm"] > 0.5
    result["stand_projection_margin_mm"] = footprint.exterior.distance(
        Point(midpoint[0], midpoint[2])
    )
    # The pads now occupy the old lock gap. Inward travel by even a
    # fraction of one layer must interfere at the load-bearing faces.
    from .ball_load import mount
    result["mount_gaps_mm"] = mount(cup, obs["upper"], obs["foot"])
    assert contact(cup.translate((0, 0, shell.LOCK_GAP)), obs["foot"]) > 4.5
    assert (
        result["flange_outward_control_mm3"] > 12
        and result["heel_inward_control_mm3"] > 4.5
    )


def cover_checks(items, obs):
    face = items["bezel"]
    # Exact projected area, including all the steps of each opening.
    entry = tracks().slice(0.01)
    mask = face.slice(-0.5)
    visible = (entry - mask).area()
    assert entry.area() > 0 and visible < 1e-6
    # Verify the unbroken circular lip and its axial backstep, then
    # probe from the upper edge toward the opening on all eight sides.
    outline, lip = sorted(mask.simplify(1e-5).to_polygons(), key=len)
    assert len(outline) == 8 and len(lip) == 384
    radii = np.linalg.norm(lip - [0, LIP_Y], axis=1)
    assert np.max(abs(radii - LIP_R)) < 1e-4
    edge = g.grow(aperture(), LAP).to_polygons()[0]
    seams, leaks = [], 0
    for a, b in zip(edge, np.roll(edge, 1, axis=0)):
        for xy in np.linspace(a, b, 101, endpoint=False):
            u = xy / np.linalg.norm(xy)
            upper_z = obs["upper"].ray_cast([*xy, -1], [*xy, 2])[0].position[2]
            seams.append(upper_z + REVEAL)
            for z in (-0.01, -REVEAL / 2, -REVEAL + 0.01):
                if not face.ray_cast([*(xy + u), z], [*(26 * u), z]):
                    leaks += 1
    # The trial rim duplicates the same plane around all eight edges.
    witness = g.grow(aperture(), LAP).to_polygons()[0]
    for xy in witness:
        assert abs(trial_body().ray_cast([*xy, -1], [*xy, 2])[0].position[2]) < 1e-5
    assert 0.14 <= min(seams) <= max(seams) <= 0.16 and not leaks
    gaps = {str(d): sphere(d / 2)[0].min_gap(face, 1) for d in (54.85, 55.0, 55.15)}
    # Complement polygonal CAD with exact spheres and inscribed lip radius.
    analytic = {}
    sweep_gaps = {}
    for d in gaps:
        r = float(d) / 2
        center = sphere(r)[1] + C
        dr = LIP_R * np.cos(np.pi / 384) - np.linalg.norm(center[:2] - [0, LIP_Y])
        analytic[d] = np.hypot(dr, center[2]) - r
        # Seat centres are on Y. The largest offset over the turn
        # occurs at an endpoint (squared distance is affine in cos).
        offsets = [
            np.linalg.norm(center[:2] - g.rot_z(t)[:2, :2] @ [0, LIP_Y])
            for t in (-TURN, 0)
        ]
        bound = LIP_R * np.cos(np.pi / 384) - max(offsets)
        sweep_gaps[d] = np.hypot(bound, center[2]) - r
    assert sweep_gaps["55.15"] >= 0.12
    for values in (gaps, analytic):
        assert 0.55 <= values["55.0"] <= 0.61 and values["55.15"] >= 0.44, values
    return dict(
        height_mm=HEIGHT,
        overlap_mm=LAP,
        exposed_entry_mm2=visible,
        lip_segments=len(lip),
        lip_radius_mm=LIP_R,
        lip_shift_y_mm=LIP_Y,
        lip_notches=0,
        seam_range_mm=[min(seams), max(seams)],
        seam_rays=3 * len(seams),
        direct_seam_rays=leaks,
        minimum_gap_mm=gaps,
        inscribed_gap_mm=analytic,
        rotating_lip_bound_mm=sweep_gaps,
    )


def rear_slope(mesh):
    high = mesh.triangles[:, :, 2].max(axis=1) > 27
    angle = np.degrees(np.arcsin(-mesh.face_normals[high, 2].min()))
    if angle > 45:
        # The fixed hoods have short supported spans. Only accept those
        # faces on the release design. Measure actual support on every layer
        # independently in bezel_roads.audit.
        from . import bezel
        design = bezel.bayonet(stop=bezel.PRINT_STOP)
        from manifold3d import Manifold, Mesh
        actual = Manifold(Mesh(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32)))
        assert not actual.is_empty()
        assert abs((actual - design).volume()) < .0005, angle
    return angle


def inspect(rep, params, mesh, base, foot):
    result = {"mechanics": mechanical()}
    # The open gauge used to be the only geometry above the rear rim.
    # Check its complete uprights independently of the new bearing arms.
    import build
    gauge = build.to_trimesh(jig())
    high = gauge.triangles[:, :, 2].max(axis=1) > 27
    slope = np.degrees(np.arcsin(-gauge.face_normals[high, 2].min()))
    assert slope <= 35, slope
    rear_slope(mesh)
    tips = mesh.vertices[np.isclose(mesh.vertices[:, 2], GAUGE_Z)]
    # The print mesh is mirrored across X. Mark the lens datum to half a layer.
    midpoint = (tips.min(axis=0) + tips.max(axis=0)) * [-0.5, 0.5, 0.5]
    error = np.linalg.norm(midpoint - LENS_DATUM)
    assert error <= 0.1, error
    probe = optical(cyl(1.50, -62, 29.9, n=48).rotate((-90, 0, 0)))
    overlap = contact(probe, trial())
    assert overlap < EPS
    result["open_gauge"] = dict(
        max_overhang_above_27_deg=slope,
        datum_error_mm=error,
        cleaning_probe_mm3=overlap,
    )
    obs = obstacles(params, base, foot)
    big, _offset = sphere(MAX)
    small, _ = sphere(27.425)

    result["focus"] = {}
    for r in (27.425, 27.5, 27.575):
        _, v = sphere(r)
        dx, dy, dz = AX.T @ v
        gap = 29.9 - dy - math.sqrt(r * r - dx * dx - dz * dz)
        result["focus"][2 * r] = {
            "center_shift": v,
            "lens": gap,
            "pcb": gap + params.lens_height + params.pcb_t,
        }
        assert abs(gap - params.working_distance) < 0.0005
        assert abs(gap + params.lens_height + params.pcb_t - 7.4) < 0.0005
    items = {"cup": bayonet(PRELOAD, radial_at(TURN)), "bezel": bezel()}
    solids = items | {"ball": big}
    pair = {
        a + "/" + b: contact(solids[a], solids[b])
        for a, b in combinations(solids, 2)
    }
    beam = optical(box(-5.30, 7.6, 27.5, 29.9, -4.125, 4.125))
    for key, part in items.items():
        pair[key + "/lens_envelope"] = contact(part, beam)
    tests = dict(solids)
    for r in (27.425, 27.5, MAX):
        body, _ = sphere(r)
        sweep = M.batch_hull([body, body.translate((0, 0, -72))])
        tests[f"ball_sweep_{2*r}"] = sweep
        pair[f"sweep_{2*r}/cup"] = contact(sweep, items["cup"])
        pair[f"sweep_{2*r}/trial"] = contact(sweep, trial())
    tests["ball_sweep"] = sweep
    motion_checks(pair, result, tests, obs, big)
    cover = cover_checks(items, obs)
    pair["ball_sweep/cup"] = contact(sweep, items["cup"])
    result["cleaning_probes_mm3"] = access(obs, solids)
    result["seat_static_reaction_N"] = np.linalg.solve(
        SEATS.T, shell.ball_cup_down(p, LAY) * 0.135 * 9.81
    )

    matrix = {
        k: {j: contact(m, b) for j, b in obs.items()} for k, m in tests.items()
    }
    all_hits = {
        **pair,
        **{k + "/" + j: v for k, row in matrix.items() for j, v in row.items()},
    }
    errors = {k: v for k, v in all_hits.items() if v >= EPS}
    assert not errors, errors
    assert max(result["cleaning_probes_mm3"].values()) < EPS
    assert min(result["seat_static_reaction_N"]) > 0
    light = ray_audit(items, obs, small)["hemisphere"]
    assert not light["escaped"], light
    rep.add("## 回転ベゼルとカップ")
    rep.table(["球径 mm", "レンズ mm", "基板 mm", "ロック時の隙間 mm"],
              [[f"{d:.2f}", f"{v['lens']:.3f}", f"{v['pcb']:.3f}", f"{cover['minimum_gap_mm'][str(d)]:.3f}"]
               for d, v in result["focus"].items()])
    rep.add(f"回転{result['poses_per_ring']}姿勢、球とベゼルの着脱、カップの取付経路を含む"
            f"{len(all_hits)}組の最大干渉 {max(all_hits.values()):.3f} mm³。"
            f"着座までの最後の1 mmを除く取付経路の最小隙間 {result['installation_gap_mm']:.3f} mm。"
            f"0.20 mm変位時の重なりは外向き {result['flange_outward_control_mm3']:.3f} mm³、"
            f"内向き {result['heel_inward_control_mm3']:.3f} mm³。")
    m = result["mechanics"]
    rep.add(f"単爪 {m['all_direction_resultant_N']:.3f} N、安全率 {m['twist_sf_at_assumed_8MPa']:.2f}、"
            f"最大ひずみ {m['cad_peak_strain_pct']:.3f}%。"
            f"直通光線は目地 0 / {cover['seam_rays']}、受光面 0 / {light['rays']}。")
    return result


def sliced_mechanics(cup, face):
    def track(long, short):
        return np.lib.stride_tricks.sliding_window_view(
            np.asarray(long), np.shape(short)[-1], axis=-1
        )

    # All three lugs, all layers from the lead-in up to the back
    # face, over the entire operating stroke.
    teeth = np.asarray(face["bearing"])[:, :, None, :]
    seats = track(cup["bearing"], teeth)
    gap = seats - teeth
    assert gap.shape[2] == TURN * 20 + 1 and gap.min() >= 0, gap.min()
    # Bracket the first rigid stop contact to 0.001 degree. The sliced
    # tooth must reach parallel and stop within 0.005 degree beyond it.
    wall, lug = np.asarray(cup["stop"]), np.asarray(face["stop"])
    stop_gap = np.array(
        [(wall[:, :, i:] - lug[:, :, : wall.shape[2] - i]).min() for i in range(6)]
    )
    assert stop_gap[0] >= 0 and stop_gap[-1] < 0, stop_gap
    stop_deg = np.flatnonzero(stop_gap < 0)[0] / 1000
    # One layer forward must hit the seat, including at the stop.
    retained = (seats[:-1, :, -1] - teeth[1:, :, 0]).min(axis=(0, 2))
    assert retained.max() < -0.1
    toe = np.asarray(cup["tip"])[:, :, None, :]
    shoe = track(face["tip"], toe)
    assert np.isclose(face["shoe_z"], PRELOAD) and shoe.shape[2] == TURN * 100 + 1
    # The z=.2 shoe contacts the first layer of the toe. Match the
    # other five layers after compressing the leaf by exactly one.
    d = (shoe[1:] - toe).max(axis=(0, 3)).clip(0)
    past_stop = (np.asarray(face["past_stop"]) - toe[:, :, 0]).max(axis=(0, 2))
    assert np.all((past_stop >= 0.02) & (past_stop < d[:, 0])), past_stop
    overlap = (shoe[0] - toe[0]).max(axis=2) - d
    # All three toes must stay on the same layer from insertion to lock.
    assert overlap.min() > 0.1, overlap.min()
    onset = (np.count_nonzero(overlap > 0, axis=1) - 1) / 100
    report = preload(cup["widths"], face["shoe_z"], d)
    report.update(
        stop_overtravel_bound_deg=stop_deg,
        stop_radial_lower_bound_mm=past_stop,
        shoe_contact_from_deg=onset,
        min_floor_overlap_mm=overlap.min(),
        turn_samples=d.shape[1],
        min_turn_radial_mm=gap.min(),
        stop_clearance_mm=gap[:, :, -1].min(axis=(0, 2)),
        lift_one_layer_radial_mm=retained,
    )
    assert min(cup["slots_mm"]) - d.max() > 0.2
    assert all(15 <= t <= 45 for t in report["release_Nmm_by_mu"].values()), report
    return report
