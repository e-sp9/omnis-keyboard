"""Finger reach model in the column plane, used to choose the row-1 tilt, the row-3 edge and the homing spot.

The 50-degree tent turns the key plane about the v axis (desk y).  The fingers flex in a plane that contains
v and the key normal w, so a 2-D model in (v, w) of the key frame covers the three rows of one column.  v is
also a horizontal desk direction, so distances along v are desk distances.

Finger: three phalanges with the DIP following the PIP (``dip_ratio``) and the MCP following the PIP by
``ratio`` along the natural curl.  The pad is a circle of radius ``pad`` whose centre sits ``pad`` behind the
tip on the distal phalanx.  The MCP joint stays put between rows (the hand does not move).  The home posture
puts the pad on the centre of the home-row cap.

Per row option we solve the posture that lands the pad on the target cap centre (inverse kinematics).
The press is a rotation about the MCP joint, so the pad moves at right angles to the MCP-pad line; the
"obliquity" is the angle between that motion and the inward surface normal.  Reported per option:
    shortfall   how far the hand has to move to reach row 1 with the finger at most 95 % straight (mm)
    mismatch    row obliquity minus home-row obliquity (degrees); 0 means it presses like the home row
    path        rise and dip of a pad slid from the home cap to the target cap (catching on an edge)
    home drift  contact travel on the home cap during a 3.2 mm press (sets the homing position)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

import caps
from caps import CAP_D

PITCH = 17.0


@dataclass(frozen=True)
class Hand:
    name: str
    l1: float = 45.0        # proximal phalanx
    l2: float = 25.0        # middle phalanx
    l3: float = 20.0        # distal phalanx to the tip
    pad: float = 6.0        # pad radius
    mcp: float = 25.0       # home MCP angle below the key plane (degrees)
    pip: float = 40.0       # home PIP flexion
    ratio: float = 0.5      # MCP change per PIP change along the natural curl
    dip_ratio: float = 0.5  # DIP flexion per PIP flexion

    def scaled(self, k: float, name: str) -> "Hand":
        return Hand(name, self.l1 * k, self.l2 * k, self.l3 * k, self.pad * k, self.mcp, self.pip, self.ratio,
                    self.dip_ratio)


BASE_HAND = Hand("medium", mcp=5.0, pip=45.0)
HANDS = (BASE_HAND, BASE_HAND.scaled(0.9, "small"), BASE_HAND.scaled(1.1, "large"),
         Hand("flatter", mcp=0.0, pip=35.0), Hand("curled", mcp=12.0, pip=55.0),
         Hand("low-wrist", mcp=0.0, pip=45.0), Hand("high-wrist", mcp=10.0, pip=45.0),
         Hand("dip-2/3", mcp=5.0, pip=45.0, dip_ratio=2 / 3))
EXTEND = 0.95          # the finger reaches at most 95 % of its straight length without moving the hand


def joints(h: Hand, mcp: float, pip: float, base) -> list[np.ndarray]:
    a1 = math.radians(mcp)
    a2 = a1 + math.radians(pip)
    a3 = a2 + math.radians(pip * h.dip_ratio)
    p0 = np.asarray(base, dtype=float)
    p1 = p0 + h.l1 * np.array([math.cos(a1), -math.sin(a1)])
    p2 = p1 + h.l2 * np.array([math.cos(a2), -math.sin(a2)])
    pc = p2 + (h.l3 - h.pad) * np.array([math.cos(a3), -math.sin(a3)])
    return [p0, p1, p2, pc]


# ---- cap profiles ---------------------------------------------------------------------------------------

def profile(m, n: int = 661) -> np.ndarray:
    """Upper outline (v, w) of a cap in the plane u = 0, from a Manifold in the use frame."""
    from omnis_a import geom
    cut = m ^ geom.box(-0.005, 0.005, -20, 20, -5, 30)
    mesh = cut.to_mesh()
    vw = np.asarray(mesh.vert_properties)[:, 1:3].astype(float)
    tri = vw[np.asarray(mesh.tri_verts)]
    vs = np.linspace(-CAP_D / 2, CAP_D / 2, n)
    top = np.full(n, -np.inf)
    for a, b in ((0, 1), (1, 2), (2, 0)):
        p, q = tri[:, a], tri[:, b]
        dv = q[:, 0] - p[:, 0]
        ok = np.abs(dv) > 1e-9
        p, q, dv = p[ok], q[ok], dv[ok]
        lo, hi = np.minimum(p[:, 0], q[:, 0]), np.maximum(p[:, 0], q[:, 0])
        for k in range(len(p)):
            sel = (vs >= lo[k]) & (vs <= hi[k])
            if sel.any():
                w = p[k, 1] + (vs[sel] - p[k, 0]) / dv[k] * (q[k, 1] - p[k, 1])
                top[sel] = np.maximum(top[sel], w)
    keep = np.isfinite(top)
    return np.column_stack([vs[keep], top[keep]])


def normal_at(poly: np.ndarray, v: float) -> tuple[np.ndarray, np.ndarray]:
    w = float(np.interp(v, poly[:, 0], poly[:, 1]))
    dw = (np.interp(v + 0.05, poly[:, 0], poly[:, 1]) - np.interp(v - 0.05, poly[:, 0], poly[:, 1])) / 0.1
    n = np.array([-dw, 1.0])
    return np.array([v, w]), n / np.linalg.norm(n)


# ---- kinematics -------------------------------------------------------------------------------------------

def solve(h: Hand, base, target: np.ndarray) -> tuple[float, float] | None:
    """MCP and PIP angles that put the pad centre at target.  Damped Newton from several starts; the
    solution nearest the home posture inside the joint ranges (PIP 0-110, MCP -30-90 degrees) wins."""
    best = None
    for m0 in (h.mcp - 20, h.mcp, h.mcp + 20):
        for p0 in (h.pip - 30, h.pip, h.pip + 30):
            mcp, pip = float(m0), float(p0)
            for _ in range(80):
                pc = joints(h, mcp, pip, base)[-1]
                err = pc - target
                if np.linalg.norm(err) < 1e-8:
                    break
                j = np.zeros((2, 2))
                for k, (dm, dp) in enumerate(((1e-5, 0), (0, 1e-5))):
                    j[:, k] = (joints(h, mcp + dm, pip + dp, base)[-1] - pc) / 1e-5
                try:
                    step = np.linalg.lstsq(j, -err, rcond=None)[0]
                except np.linalg.LinAlgError:
                    break
                scale = min(1.0, 10.0 / max(1e-9, float(np.abs(step).max())))
                mcp, pip = mcp + scale * float(step[0]), pip + scale * float(step[1])
            if np.linalg.norm(joints(h, mcp, pip, base)[-1] - target) > 1e-6:
                continue
            if not (0.0 <= pip <= 110.0 and -30.0 <= mcp <= 90.0):
                continue
            cost = abs(mcp - h.mcp) + abs(pip - h.pip)
            if best is None or cost < best[0]:
                best = (cost, mcp, pip)
    return None if best is None else (best[1], best[2])


def place(h: Hand, home: np.ndarray, v_aim: float = 0.0) -> np.ndarray:
    """MCP position so that the home posture puts the pad on the home cap at v_aim."""
    q, n = normal_at(home, v_aim)
    return q + h.pad * n - joints(h, h.mcp, h.pip, (0.0, 0.0))[-1]


def curl_dir(h: Hand, base, mcp: float, pip: float) -> np.ndarray:
    c0 = joints(h, mcp, pip, base)[-1]
    c1 = joints(h, mcp + h.ratio * 0.01, pip + 0.01, base)[-1]
    d = c1 - c0
    return d / np.linalg.norm(d)


def land(h: Hand, base, poly: np.ndarray, v_aim: float):
    q, n = normal_at(poly, v_aim)
    target = q + h.pad * n
    sol = solve(h, base, target)
    if sol is None:
        return None
    mcp, pip = sol
    d = curl_dir(h, base, mcp, pip)
    press = math.degrees(math.acos(max(-1.0, min(1.0, float(-d @ n)))))
    flex = (mcp - h.mcp) + (pip - h.pip) * (1 + h.dip_ratio)
    return dict(mcp=mcp, pip=pip, pad=target, contact=q, press=press, flex=flex,
                reach=float(np.linalg.norm(target - np.asarray(base))))


def reach_row(h: Hand, base, poly: np.ndarray, v_aim: float):
    """Land on a far row.  If the pad target is beyond EXTEND of the straight finger, the hand moves towards
    it by the shortfall first (that move is the reach cost)."""
    q, n = normal_at(poly, v_aim)
    target = q + h.pad * n
    base = np.asarray(base, dtype=float)
    d = float(np.linalg.norm(target - base))
    dmax = h.l1 + h.l2 + h.l3 - h.pad
    short = max(0.0, d - EXTEND * dmax)
    moved = base + (target - base) / d * short
    out = land(h, moved, poly, v_aim)
    if out is None:
        return None
    out.update(ratio=d / dmax, shortfall=short, base=moved)
    return out


# ---- analysis used by the report -------------------------------------------------------------------------
STEM_MU = 0.3           # POM stem in the housing bore
STEM_GUIDE = 2.3        # guide length of the stem in the upper housing at rest (0.8 -> 3.1 mm)
R1_TILTS = (0.0, 2.0, 4.0, 5.0, 5.5, 6.0, 7.0, 8.0, 9.0, 10.0, 12.0, 14.0)
R3_OPTIONS = ("flat", "relief", "rev2", "rev4", "rev5.5", "rev6", "rev8")
P_TOP = caps.P.sw_top


def press_dir(base, pad) -> float:
    """Pad motion when the finger presses by flexing at the MCP: perpendicular to the MCP-pad line.
    Returned as the angle from -w, positive towards -v (towards the palm)."""
    d = np.asarray(pad, dtype=float) - np.asarray(base, dtype=float)
    return math.degrees(math.atan2(d[0], -d[1])) - 90.0 if False else math.degrees(math.atan2(-d[1], d[0]))


def obliquity(press: float, tilt: float) -> float:
    """Angle between the press direction and the inward surface normal.  A +tilt (far edge higher) turns
    the inward normal towards +v, i.e. away from the press."""
    return abs(press + tilt)


def binding_factor(tilt: float, contact_h: float) -> float:
    """Safety factor against stem self-locking if the press force followed the surface normal.

    A lateral force F sin(a) at height H above the guide top gives guide reactions whose friction is
    mu F sin(a) (2H + L) / L; the stem locks when that exceeds F cos(a)."""
    if abs(tilt) < 1e-9:
        return math.inf
    lever = contact_h - P_TOP
    limit = STEM_GUIDE / (STEM_MU * (2 * lever + STEM_GUIDE))
    return limit / math.tan(math.radians(abs(tilt)))


def r3_spec(option: str):
    if option == "flat":
        return caps.family("C", "R3")
    if option == "relief":
        return caps.family("C", "R3", relief=(("back", caps.RELIEF_C),))
    return caps.family("C", "R3", tilt=-float(option[3:]))


def pad_path(polys, r: float, v0: float, v1: float, step: float = 0.05) -> np.ndarray:
    """Centre height of a pad of radius r resting on the union of the profiles, from v0 to v1."""
    pts = np.vstack(polys)
    out = []
    for v in np.arange(v0, v1 + (step if v1 > v0 else -step) * 0.5, step if v1 > v0 else -step):
        near = pts[np.abs(pts[:, 0] - v) < r]
        out.append((v, float(np.max(near[:, 1] + np.sqrt(r * r - (near[:, 0] - v) ** 2)))))
    return np.array(out)


def path_stats(path: np.ndarray) -> dict:
    """rise: highest lift of the pad above the start while sliding; dip: deepest drop into the gap below
    the straight line between the start and the end (the pad feels the gap as a groove)."""
    w0, w1 = path[0, 1], path[-1, 1]
    line = w0 + (w1 - w0) * (path[:, 0] - path[0, 0]) / (path[-1, 0] - path[0, 0])
    return dict(rise=float(path[:, 1].max() - max(w0, w1)), dip=float((line - path[:, 1]).max()),
                end_minus_start=float(w1 - w0))


def analyse() -> dict:
    r2 = profile(caps.build(caps.family("C", "R2")))
    r1 = {t: profile(caps.build(caps.family("C", "R1", tilt=t))) + np.array([PITCH, 0.0]) for t in R1_TILTS}
    r3 = {o: profile(caps.build(r3_spec(o))) - np.array([PITCH, 0.0]) for o in R3_OPTIONS}
    flat_half = CAP_D / 2 - caps.EDGE_C.inset_top
    out = {"hands": [dict(h.__dict__) for h in HANDS], "rows": {}}
    per = []
    for h in HANDS:
        base = place(h, r2, 0.0)
        home = land(h, base, r2, 0.0)
        psi2 = press_dir(base, home["pad"])
        rec = {"hand": h.name, "psi_r2": psi2, "mcp_height": float(base[1] - 8.2), "mcp_back": float(-base[0]),
               # contact drift while the cap goes down 3.2 mm under an MCP-flexion press
               "home_drift": 3.2 * math.tan(math.radians(psi2)), "r1": {}, "r3": {}}
        for t, poly in r1.items():
            r = reach_row(h, base, poly, PITCH)
            psi = press_dir(r["base"], r["pad"])
            rec["r1"][t] = dict(shortfall=r["shortfall"], ratio=r["ratio"], psi=psi,
                                obliquity=obliquity(psi, t), mismatch=obliquity(psi, t) - psi2)
        for o, poly in r3.items():
            s = r3_spec(o)
            r = land(h, base, poly, -PITCH)
            psi = press_dir(base, r["pad"])
            rec["r3"][o] = dict(psi=psi, obliquity=obliquity(psi, s.tilt), mismatch=obliquity(psi, s.tilt) - psi2,
                                **path_stats(pad_path([r2, poly], h.pad, 0.0, -PITCH)))
        rec["theta_eq"] = psi2 - rec["r1"][0.0]["psi"]       # row-1 tilt with the home-row obliquity
        rec["phi_eq"] = rec["r3"]["flat"]["psi"] - psi2       # row-3 reverse tilt with the home obliquity
        per.append(rec)
    out["per_hand"] = per
    geo = {}
    for t in R1_TILTS:
        s = caps.family("C", "R1", tilt=t)
        poly = r1[t] - np.array([PITCH, 0.0])
        near = float(np.interp(-flat_half, poly[:, 0], poly[:, 1]))
        far_r2 = float(np.interp(flat_half, r2[:, 0], r2[:, 1]))
        stats = path_stats(pad_path([r2, r1[t]], BASE_HAND.pad, 0.0, PITCH))
        geo[t] = dict(top_centre=s.top_centre, top_max=float(poly[:, 1].max()), near_edge=near,
                      step_vs_r2=near - far_r2, binding_sf=binding_factor(t, s.top_centre),
                      slide_rise=stats["rise"], slide_dip=stats["dip"],
                      reach_gain_median=float(np.median([r["r1"][0.0]["shortfall"] - r["r1"][t]["shortfall"]
                                                         for r in per])),
                      mismatch_median=float(np.median([r["r1"][t]["mismatch"] for r in per])),
                      mismatch_worst=float(max(abs(r["r1"][t]["mismatch"]) for r in per)))
    out["r1_geometry"] = geo
    theta = float(np.median([r["theta_eq"] for r in per]))
    phi = float(np.median([r["phi_eq"] for r in per]))
    out["theta_eq_median"], out["phi_eq_median"] = theta, phi
    out["theta_eq_range"] = (min(r["theta_eq"] for r in per), max(r["theta_eq"] for r in per))
    out["phi_eq_range"] = (min(r["phi_eq"] for r in per), max(r["phi_eq"] for r in per))
    drift = float(np.median([r["home_drift"] for r in per]))
    out["home_drift_median"] = drift
    out["homing_v"] = -round(drift / 2 / 0.25) * 0.25
    # row 1: the tilt that keeps the row-1 press as oblique as the home row, minimax over the hand set,
    # rounded to 0.5 degree
    lo_t, hi_t = out["theta_eq_range"]
    theta_star = round((lo_t + hi_t) / 2 * 2) / 2
    out["r1_choice"] = theta_star
    r3sum = {}
    for o in R3_OPTIONS:
        s = r3_spec(o)
        poly = r3[o] + np.array([PITCH, 0.0])
        far = float(np.interp(flat_half, poly[:, 0], poly[:, 1]))
        near_r2 = float(np.interp(-flat_half, r2[:, 0], r2[:, 1]))
        r3sum[o] = dict(mismatch_median=float(np.median([r["r3"][o]["mismatch"] for r in per])),
                        mismatch_worst=float(max(abs(r["r3"][o]["mismatch"]) for r in per)),
                        obliquity_median=float(np.median([r["r3"][o]["obliquity"] for r in per])),
                        rise_max=max(r["r3"][o]["rise"] for r in per), dip_max=max(r["r3"][o]["dip"] for r in per),
                        upper_edge_step=far - near_r2,
                        top_max=float(r3[o][:, 1].max()), top_centre=s.top_centre,
                        binding_sf=binding_factor(s.tilt, s.top_centre))
    out["r3_summary"] = r3sum
    # row 3: smallest obliquity mismatch whose highest point stays at or under row 1's highest point
    r1_top = caps.build(caps.family("C", "R1", tilt=theta_star)).bounding_box()[5]
    cand = [o for o in R3_OPTIONS if r3sum[o]["top_max"] <= r1_top + 1e-6 and r3sum[o]["upper_edge_step"] <= 1e-6]
    out["r3_choice"] = min(cand, key=lambda o: abs(r3sum[o]["mismatch_median"]))
    out["r3_rule"] = "smallest home-row obliquity mismatch with the top no higher than row 1 and no step up at the upper edge"
    out["home_obliquity_median"] = float(np.median([r["psi_r2"] for r in per]))
    return out


if __name__ == "__main__":
    import json
    import sys
    json.dump(analyse(), sys.stdout, indent=1, default=float)
