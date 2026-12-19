"""Five seats cut from the production knob in its actual print orientation."""

from dataclasses import replace

import numpy as np

from . import fasteners, geom as g, left_corner as dial

OFFSETS = (-.02, .00, .02, .04, .06)
RIB_TIPS = (5.75, 5.80, 5.85, 5.90, 5.95)   # A-5.7.8: crush-rib row behind the clearance row
PITCH = 10.4
BACK = .80
DOT_Y = -5.95
RIB_Y = 12.0


def stations():
    for n, delta in enumerate(OFFSETS, 1):
        yield n, (n-3)*PITCH, delta


def rib_stations():
    for n, tip in enumerate(RIB_TIPS, 1):
        yield n, (n-3)*PITCH, tip


def seat(p, size, ribs):
    wheel = dial.dial_print(size, dial.dial(size, ribs))
    return wheel ^ g.box(-4.7, 4.7, -4.7, 4.7, p.dial_t-.1, p.dial_t+p.dial_engagement+.1)


def coupon(p):
    plate = g.box(-26, 26, -7.2, RIB_Y - DOT_Y + 1.25, 0., BACK)
    for n, x, delta in stations():
        size = replace(p, dial_radial_gap=p.dial_radial_gap+delta, dial_flat_gap=p.dial_flat_gap+delta,
                       dial_key_gap=p.dial_key_gap+delta, dial_inner_flat_gap=p.dial_inner_flat_gap+delta)
        plate += seat(p, size, False).translate((x, 0, BACK-p.dial_t))
        for j in range(n):
            plate -= fasteners.shaft(1.1, BACK-.4, BACK+.1, (x+1.8*(j-(n-1)/2), DOT_Y))
    for n, x, tip in rib_stations():
        plate += seat(p, replace(p, dial_rib_tip_d=tip), True).translate((x, RIB_Y, BACK-p.dial_t))
        for j in range(n):
            plate -= fasteners.shaft(1.1, BACK-.4, BACK+.1, (x+1.8*(j-(n-1)/2), RIB_Y - DOT_Y))
    return plate


def profile(section, p, delta, tol):
    """Read both arcs and both flats on the centreline, with independent targets."""
    cuts = sorted(q.bounds()[1::2] for q in (section ^ g.rect(0, 0, .04, 7)).decompose() if q.area() > .004)
    if len(cuts) != 3:
        return False
    limits = (-p.dial_axle_d/2-p.dial_radial_gap-delta, -p.dial_socket_d/2+p.dial_key_gap+delta,
              p.dial_flat_y-p.dial_inner_flat_gap-delta, p.dial_outer_flat_y+p.dial_flat_gap+delta)
    return np.allclose([cuts[0][1], *cuts[1], cuts[2][0]], limits, atol=tol, rtol=0.)


def marked(section, n):
    strip = g.rect(0, DOT_Y, 9.4, .08)
    cuts = sorted(q.bounds()[::2] for q in (strip-section).decompose() if q.area() > .015)
    expected = 1.8*(np.arange(n)-(n-1)/2)
    return len(cuts) == n and np.allclose(cuts, expected[:, None]+[-.55, .55], atol=.11)


def inspect(rep, p, body):
    from .satellite_checks import detects

    top = BACK+p.dial_engagement
    rep.expect(abs(body.bounding_box()[5]-top) < .001, "試験片の掛かり長")
    for n, x, delta in stations():
        part = body.translate((-x, 0, 0))
        layers = [part.slice(z) for z in np.arange(BACK+.10, top, p.layer)]
        solid = part.slice(BACK-.5)
        rep.expect(all(profile(layer, p, delta, .001) for layer in layers)
                   and (g.rect(0, 0, 6.5, 6.5)-part.slice(BACK-.01)).area() < .001
                   and marked(part.slice(BACK-.39), n)
                   and (g.rect(0, DOT_Y, 9.4, .08)-solid).area() < .001, f"ダイヤル試験片 {n} の穴と刻印")
        y = p.dial_outer_flat_y+p.dial_flat_gap+delta
        narrowed = layers[-1] + g.rect(0, y, 1., .04)
        detects(rep, not profile(narrowed, p, delta, .001) and not marked(solid, n),
                f"試験片 {n} のD面を0.02 mm変更、刻印を埋める")
    rep.add("- ダイヤル試験片の5穴で、丸面とD面の内外寸法、掛かり長、識別用の点を確認。")
    ribs(rep, p, body)


def rib_profile(layer, p, tip, tol):
    """Rib tips on their three azimuths, the round wall between them and both D flats."""
    def reach(a):
        u = np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])
        cut = layer ^ g.rect(*(u * 2.95), .70, .004, a)
        points = [q for poly in cut.to_polygons() for q in poly]
        return min(np.dot(q, u) for q in points) if points else np.inf
    tips = [reach(a) for a in dial.RIB_ANGLES]
    walls = [reach(a) for a in (0., 180., -60., -120.)]
    wall = p.dial_axle_d/2 + p.dial_radial_gap
    return np.allclose(tips, tip/2, atol=tol) and np.allclose(walls, wall, atol=tol + .003)


def ribs(rep, p, body):
    from .satellite_checks import detects

    # The hub prints upwards, so the rib lead-in is at the top of the seat.
    top = BACK + p.dial_engagement - dial.RIB_LEAD - .05
    for n, x, tip in rib_stations():
        part = body.translate((-x, -RIB_Y, 0))
        layers = [part.slice(z) for z in np.arange(BACK + p.layer/2, top, p.layer)]
        rep.expect(all(rib_profile(layer, p, tip, .004) for layer in layers)
                   and marked(part.slice(BACK-.39).translate((0, 2*DOT_Y)), n),
                   f"ダイヤル試験片のリブ {n}（先端の円 Ø{tip:.2f}）")
        if n == 3:
            detects(rep, not rib_profile(layers[0], p, tip + .04, .004), "リブ先端の円を0.04 mm変える")
    rep.add(f"- 奥の列の5穴で、リブ3本の先端の円 Ø{RIB_TIPS[0]:.2f}〜{RIB_TIPS[-1]:.2f}、リブの間の丸面と識別用の点を確認。")
