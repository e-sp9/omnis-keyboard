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


def press_fit(layers, name, p, rep):
    """Measure both contact layers, all three pads and the intervening circular wall."""
    from . import dial_fit as fit, left_corner as c

    coupon = name == "dial_fit_test"
    holes = fit.rib_stations() if coupon else [(1, 0., p.dial_rib_tip_d)]
    y, base = (fit.RIB_Y, fit.BACK) if coupon else (0., p.dial_t)
    wall = p.dial_axle_d + 2 * p.dial_radial_gap
    results, samples = [], []
    for n, x, target in holes:
        pad_layers, values = [], []
        for index in range(1, round(p.dial_engagement / p.layer) + 1):
            z = round(base + index * p.layer, 3)
            lines = layers[z]
            material = ink(lines, np.array([x, y]), (x-5, y-5, x+5, y+5))
            tips, walls = fit.diameters(material)
            label = f"{name} 穴{n} z={z:g} mm"
            require(np.max(abs(walls - wall)) < .020, label + " 丸面")
            if not c.PAD_START < z - base - p.layer/2 < c.PAD_START + c.PAD_LENGTH:
                require(np.max(abs(tips - wall)) < .025, label + " 接触帯の外")
                continue
            require(np.max(abs(tips - target)) < .015 and walls.min() - tips.max() > .07,
                    f"{label} 圧入パッド Ø{target:.2f} {tips}")
            for a in np.radians(c.RIB_ANGLES):
                u = np.array([np.cos(a), np.sin(a)])
                centre = np.array([x, y])
                require(_walls(lines, centre+2.65*u, centre+4.7*u) >= 2, label + " 外周2本")
            pad_layers.append(material)
            values.extend(tips)
        require(len(pad_layers) == 2, f"{name} 圧入帯の層数")
        low, high = min(values), max(values)
        if samples:
            require(low - samples[-1][1] >= .025, f"{name} 隣の穴との径の差")
        samples.append((low, high))
        forces = [fit.insertion_force(pad_layers, d, p.layer) for d in fit.shaft_sizes(p)]
        if not coupon:
            require(high < min(fit.shaft_sizes(p)) and 0 < min(forces) and max(forces) < 40.,
                    f"{name} 締め代または推定圧入力 {forces}")
        results.append(dict(target=target, min_mm=round(float(low), 4), max_mm=round(float(high), 4),
                            force_N=[round(float(load), 2) for load in forces]))
        if rep is not None:
            rep.add(f"- {name} 圧入パッド3か所×2層。設計 Ø{target:.2f}、造形線 Ø{low:.4f}〜{high:.4f} mm。"
                    f"推定圧入力 {results[-1]['force_N']} N。")
    return results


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

    if rep is not None and name in ("left_wheel", "dial_fit_test"):
        from . import left_corner as c, dial_fit as fit
        base = p.dial_t if name == "left_wheel" else fit.BACK
        first = round(base + c.PAD_START + p.layer, 3)
        erased = layers | {first: layers[round(first - p.layer, 3)]}
        boundary("圧入パッドの1層を丸面に置換", lambda q: press_fit(q, name, p, None), erased)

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
        return {"fit_hubs": len(list(stations())), "hub_layers": count,
                "pads": press_fit(layers, name, p, rep)}
    if name == "left_wheel":
        last = round(p.dial_t + p.dial_engagement, 3)
        hub(layers[p.dial_t], p, True)
        flats = [hub(layers[round(z, 3)], p, False)
                 for z in np.arange(p.dial_t+p.layer, last+p.layer/2, p.layer)]
        require(max(layers) == last, "ハブの先端高さ")
        boundary("先端の空洞を天井層で埋める", lambda q: hub(q, p, False), layers[p.dial_t])
        boundary("天井を開口する", lambda q: hub(q, p, True), layers[last])
        return {"dial_flats_mm": np.round(flats[-1], 3).tolist(), "hub_layers": len(flats),
                "pads": press_fit(layers, name, p, rep)}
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
            rep.add(f"- ダイヤル試験片の手前は{values['fit_hubs']}穴。各{values['hub_layers']}層の丸面とD面、刻印の造形線を検査。")
        elif name == "left_wheel":
            inner, outer = values["dial_flats_mm"]
            rep.add(f"- ダイヤルのハブは{values['hub_layers']}層。内外のD面は y={inner:.3f}／{outer:.3f} mm。")
        else:
            for key in ("BAT+", "BAT-", "lug"):
                q = values[key]
                rep.add(f"- {name} {key} の壁は{q['layers']}層で最小{q['walls']}本。")
