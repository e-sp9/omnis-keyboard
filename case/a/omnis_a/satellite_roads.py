"""Measure the actual slicer paths at the dial, lens seats and strain relief."""

import zipfile

import numpy as np

from . import assembly, fasteners, fixtures, geom as g
from .rear_roads import ink
from .toolpaths import _segments, _walls


def require(test, label):
    if not test:
        raise ValueError("造形線の不足または食い込み " + label)


def channel(lines, x, y, sign, top):
    """Section through the two jaws and the snap mouth, away from the tie eye."""
    u = x + sign*1.52
    walls = min(_walls(lines, (u, y), (u, y+dy), .08) for dy in (-3.85, 3.85))
    # Bambu’s only_one_wall_top draws one perimeter on either edge of
    # the last solid skin. Check filled thickness there independently.
    require(walls >= (2 if top else 3), "電池線の固定リブ")
    roads = ink(lines, np.array([x,y]), (x-2, y-3, x+2, y+3))

    if top:
        for sense in (-1, 1):
            strip = g.rect(sign*1.52, sense*2.24, .10, 2.64)
            require((strip ^ roads).area() >= .24, "固定リブの最上面")

    def throat(dx):
        strip = g.rect(sign*dx, 0, .02, 3.6)
        space = (strip - roads).decompose()
        centre = [q for q in space if not (q ^ g.rect(sign*dx, 0, .01, .01)).is_empty()]
        require(len(centre) == 1, "電池線の通り道")
        _, a, _, b = centre[0].bounds()
        return b-a

    seat, mouth = throat(0), throat(1.52)
    require(1.90 < seat < 2.10 and 1.45 < mouth < 1.67, "電池線の保持幅")
    return walls, seat, mouth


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
    lay = assembly.layout(p, "left" if left else "right")
    mirror = 1 if left else -1
    out = {}
    for negative, key in ((False, "BAT+"), (True, "BAT-")):
        x, y, sign = fasteners.battery_exit(p, lay, negative)
        x, sign = x*mirror, sign*mirror
        samples = []
        for low, high in p.battery_clips:
            for z in np.arange(low+p.layer, high+p.layer/2, p.layer):
                lines = layers[round(z, 3)]
                top = abs(z-p.battery_clips[-1][1]) < .001
                samples.append(channel(lines, x, y, sign, top))
            u = x + sign*1.52
            cut = [road for road in lines if not (
                min(road[0][0], road[1][0])-.15 < u < max(road[0][0], road[1][0])+.15
                and abs(road[0][1]-y) < 4)]
            boundary(f"{key} 上端{high:g} mmの壁を除去", lambda q: channel(q, x, y, sign, top), cut)
        walls, seat, mouth = zip(*samples)
        out[key] = dict(walls=min(walls[:-1]), top=walls[-1], layers=len(samples), seat_mm=round(min(seat), 3),
                        throat_mm=round(max(mouth), 3))
    if not left:
        for dz in (-3., 0., 3.):
            level = round(np.ceil((p.ball_z+dz)/p.layer)*p.layer, 3)
            lens(layers[level], p)
        boundary("レンズ受け段の欠落", lambda q: lens(q, p), [])
        out["lens_sections"] = 3
    return out


def replay(rep, folder, p):
    for name in ("left_wheel", "left_foot", "right_foot"):
        with zipfile.ZipFile(folder / (name+".3mf")) as archive:
            layers, _ = _segments(archive, {round(i*p.layer,3) for i in range(1, 300)})
        values = inspect(layers, name, p, rep)
        if name == "left_wheel":
            inner, outer = values["dial_flats_mm"]
            rep.add(f"- ダイヤルのハブは{values['hub_layers']}層。内外のD面は y={inner:.3f}／{outer:.3f} mm。")
        else:
            for key in ("BAT+", "BAT-"):
                q = values[key]
                rep.add(f"- {name} {key} の固定リブの外周は上下{q['layers']-1}層で最小{q['walls']}本、最上面で{q['top']}本。"
                        f"溝の最小幅 {q['seat_mm']:.3f} mm、入口の最大幅 {q['throat_mm']:.3f} mm。")
