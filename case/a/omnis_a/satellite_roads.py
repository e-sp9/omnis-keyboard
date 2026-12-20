"""Measure the actual slicer paths at the dial, lens seats and strain relief."""

import zipfile

import numpy as np

from . import fixtures, geom as g
from .rear_roads import ink
from .toolpaths import _segments, _walls


def require(test, label):
    if not test:
        raise ValueError("造形線の不足または食い込み " + label)


def hub(lines, p, ceiling):
    roads = ink(lines, np.zeros(2), (-4,-5,4,5))
    slit = g.rect(0, 0, .04, 9)
    if ceiling:
        require((slit - roads).area() < .002, "ダイヤル穴の天井")
        return
    cuts = sorted(q.bounds()[1::2] for q in (roads ^ slit).decompose() if q.area() > .005)
    require(len(cuts) == 3, "ダイヤルのハブと中央突起")
    flats = cuts[1][1], cuts[2][0]
    require(abs(flats[0] - (p.dial_flat_y-p.dial_inner_flat_gap)) < .02
            and abs(flats[1] - (p.dial_outer_flat_y+p.dial_flat_gap)) < .02, "ダイヤル内外のD面")
    return flats


def lens(lines, p):
    # Invert the print reflection and project onto the optical section.
    rot, org = fixtures.optical_frame(p)
    mirror = np.diag([-1, 1])
    origin = mirror @ (org[:2] + rot[:2,1]*fixtures.board_plane(p))
    axes = mirror @ rot[:2,:2] @ np.diag([1, -1])
    roads = ink(lines, origin, (*origin-15, *origin+15))
    paths = roads.transform(np.column_stack([axes.T, [0., 0.]]))
    for x in (-4.66, 6.55):
        require((g.rect(x, 3.65, 1., .2) - paths).area() < .01, "レンズの受け段")
    gate = g.rect(1.15, 1.7, 13.60, 3.2)
    require((paths ^ gate).area() < .0001, "レンズのゲート逃げ")


def inspect(layers, name, p, rep=None):
    """The optional replay corrupts individual layers in memory, never the archive."""
    def boundary(label, probe, lines):
        if rep is None:
            return
        try:
            probe(lines)
        except ValueError:
            rep.add(f"- 造形線の境界試験　{name} {label}　検出")
        else:
            rep.expect(False, "造形線の改変を見逃し " + label)

    if name == "dial_fit_test":
        from .dial_fit import BACK, marked, profile, stations

        def verify(lines, marking=False):
            roads = ink(lines, np.zeros(2), (-27, -8, 27, 5))
            for n, x, delta in stations():
                section = roads.translate((-x, 0))
                if marking:
                    require(marked(section, n), f"試験片 {n} の点")
                else:
                    require(profile(section, p, delta, .009), f"試験片 {n} の内外の丸面、D面")

        for z in (BACK-p.layer, BACK):
            verify(layers[round(z, 3)], True)
        last = round(BACK+p.dial_engagement, 3)
        require(max(layers) == last, "試験片の先端高さ")
        count = round(p.dial_engagement/p.layer)
        for i in range(count):
            verify(layers[round(last-p.layer*i, 3)])
        boundary("先端の穴を埋める", verify, layers[BACK])
        boundary("刻印の層を置換", lambda q: verify(q, True), layers[p.layer])
        return {"fit_hubs": len(list(stations())), "hub_layers": count}
    if name == "left_wheel":
        last = round(p.dial_t + p.dial_engagement, 3)
        hub(layers[p.dial_t], p, True)
        flats = [hub(layers[round(z, 3)], p, False)
                 for z in np.arange(p.dial_t+p.layer, last+p.layer/2, p.layer)]
        require(max(layers) == last, "ハブの先端高さ")
        boundary("先端の空洞を天井層で埋める", lambda q: hub(q, p, False), layers[p.dial_t])
        boundary("天井を開口する", lambda q: hub(q, p, True), layers[last])
        return {"dial_flats_mm": np.round(flats[-1], 3).tolist(), "hub_layers": len(flats)}
    if name not in ("left_foot", "right_foot"):
        return {}
    left = name.startswith("left")
    sign = 1 if left else -1
    out = {}
    # Through-wall road counts at the solder relief, the board pocket and the negative lead.
    for key, a, b, top in (("BAT+", (23.6,35), (25.2,35), 10.2),
                           ("BAT-", (18,-33.8), (18,-32.3), 10.6),
                           ("lug", (13.9,35), (15.5,35), 7.2)):
        def count(lines):
            n = _walls(lines, (sign*a[0],a[1]), (sign*b[0],b[1]), end_radius=.08)
            require(n >= 2, f"{key} のガイド壁")
            return n
        samples = [count(layers[round(z,3)]) for z in np.arange(5.8,top+.01,p.layer)]
        boundary(f"{key} の壁を除去", count, [])
        out[key] = dict(walls=min(samples), layers=len(samples))
    if not left:
        for dz in (-3., 0., 3.):
            level = round(np.ceil((p.ball_z+dz)/p.layer)*p.layer, 3)
            lens(layers[level], p)
        boundary("レンズ受け段の欠落", lambda q: lens(q, p), [])
        out["lens_sections"] = 3
    return out


def replay(rep, folder, p):
    for name in ("left_wheel", "left_foot", "right_foot", "dial_fit_test"):
        with zipfile.ZipFile(folder / (name+".3mf")) as archive:
            layers, _ = _segments(archive, {round(i*p.layer,3) for i in range(1, 300)})
        values = inspect(layers, name, p, rep)
        if name == "dial_fit_test":
            rep.add(f"- ダイヤル試験片は{values['fit_hubs']}穴。各{values['hub_layers']}層の丸面とD面、刻印の造形線を検査。")
        elif name == "left_wheel":
            inner, outer = values["dial_flats_mm"]
            rep.add(f"- ダイヤルのハブは{values['hub_layers']}層。内外のD面は y={inner:.3f}／{outer:.3f} mm。")
        else:
            for key in ("BAT+", "BAT-", "lug"):
                q = values[key]
                rep.add(f"- {name} {key} の壁は{q['layers']}層で最小{q['walls']}本。")
