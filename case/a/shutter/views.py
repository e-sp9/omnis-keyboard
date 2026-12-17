"""Paired orthographic Mitsuba views. Desk plane is z=0."""

import sys
from functools import lru_cache

import numpy as np
import render as r
from manifold3d import Manifold as M
from omnis_a import geom as g
from omnis_a.params import DEFAULT as P
from PIL import Image

import foundation as b
import foundation as hands
import grip
import strap
import transfer
from actual import loaded
from fingertip import follow, sphere
from foundation import B, mirror
from iris import pose
from make import OUT
from mount import fixed, read
from scan import up
from shape_base import AY, a


def setup():
    r.MATERIALS["pad"] = {
        "type": "principled",
        "base_color": {"type": "rgb", "value": [0.009] * 3},
        "roughness": 0.48,
    }
    for name, color in [
        ("coal", [0.038, 0.040, 0.044]),
        ("light", [0.73, 0.72, 0.68]),
        ("amber", [0.64, 0.29, 0.1]),
        ("tin", [0.22, 0.24, 0.26]),
    ]:
        r.MATERIALS[name] = {
            "type": "principled",
            "base_color": {"type": "rgb", "value": color},
            "roughness": 0.6,
        }


def pads(side):
    out = []
    for x, y in b.shell.pad_centres(P, b.assembly.layout(P, side)):
        dome = M.sphere(4.65, 64).translate((x, y, 3.05)) ^ B(x - 4, x + 4, y - 4, y + 4, -2, 0.6)
        out.append(dome)
    return g.union_all(out)


def grid(photos, n):
    w, h = photos[0].size
    result = Image.new("RGB", (w * n, h * (len(photos) // n)), (135, 135, 135))
    for i, im in enumerate(photos):
        result.paste(im, (w * (i % n), h * (i // n)))
    return result


setup()
VIEW = OUT / "views"
VIEW.mkdir(exist_ok=True)
r.MATERIALS["finger"] = {
    "type": "principled",
    "base_color": {"type": "rgb", "value": [0.37, 0.57, 0.63]},
    "roughness": 0.52,
}


def shot(items, ori, mid, span, dims, grazing=True, spp=12):
    return r.shoot(
        items,
        np.asarray(ori) * 250 + mid,
        np.asarray(mid),
        dims,
        spp,
        ortho_width=span,
        exposure=1.35,
        grazing=grazing,
        up=(0, 1, 0) if ori[2] == 1 else (0, 0, 1),
    )


@lru_cache(None)
def parts(side, new):
    h = r.populated(P, side, look=True)
    if new:
        del h["foot"], h["battery"]
        h = {k: v.translate((0, 0, 6)) for k, v in h.items()}
        st, f, tr, d, p = fixed(side)
        h.update(
            frame=f,
            station=st,
            carrier=tr,
            keeper=p,
            cap=d,
            cell=up(b.cell(), 0.6),
            holder=up(b.box(), 0.6),
            tabs=up(b.lugs(), 0.6),
            handle=grip.key(),
            film=strap.legs((0, 0, 0), 0),
        )
    z = P.m2_head_depth + (6 if new else 0)
    h["screws"] = g.union_all(
        (b.drum(i, j, 1, z - 0.1, z + 6) + b.drum(i, j, 1.9, z - 2, z))
        - M.cylinder(1.2, 0.866, 0.866, 6).translate((i, j, z - 2.1))
        for i, j in P.base_screws
    )
    h["rubber"] = pads(side).translate((0, 0, -0.2 if new else 0))
    return h


def scene(bottom=True, t=0, which="both", new=True, push=0, explode=False, stage=None):
    items = []
    for side in ["left", "right"] if which == "both" else [which]:
        h = dict(parts(side, new))
        colors = dict(
            r.GROUP_MATERIAL,
            screws="case",
            foot="coal",
            frame="coal",
            station="coal",
            carrier="coal",
            keeper="coal",
            cell="tin",
            holder="foot",
            tabs="tin",
            film="coal",
            handle="coal",
            rubber="pad",
            cap="coal",
            finger="finger",
        )
        if new:
            h["cap"] = pose(h["cap"], t)
        if push:
            sol = follow(side, t, push, 0.35, 2.4)
            j, k = loaded(side, sol)
            h.update(cap=pose(j, t), arm=pose(k, t), finger=pose(sphere(sol, 7, 2.4, k)[0], t))
            colors["arm"] = "coal"
        if stage is not None:
            colors.update(film="amber", handle="tin")
            if stage > 0:
                h["holder"] = up(hands.opened(), 0.6)
                if stage <= 90:
                    p = strap.stage(stage)
                    l = strap.solve(*p)
                    h["handle"] = grip.pose(*p)
                    h["cell"] = up(b.cell(), 0.6 - l)
                    h["film"] = strap.legs(p, l)
                    h["finger"] = transfer.turnhands(p)[int(stage > 31)]
                else:
                    k, o, c, fs, free, p = transfer.carry(
                        min(21, stage - 90), 10.25 if stage > 111 else 0, side=side
                    )
                    h.update(handle=k, film=o, cell=c, finger=g.union_all(fs))
        if explode:
            colors.update(cap="tin", film="amber")
        for n, m in h.items():
            dz = (
                {
                    "screws": -120,
                    "rubber": -100,
                    "frame": -100,
                    "cap": -77,
                    "station": -55,
                    "handle": -32,
                    "film": -32,
                    "cell": -32,
                    "holder": -32,
                    "tabs": -32,
                    "keeper": -32,
                }.get(n, 0)
                if explode
                else 0
            )
            obj = mirror(m.translate((-123 if which == "both" else -50, 0, dz)), side)
            obj = (
                obj.rotate((180, 0, 0)).translate((0, 0, 100))
                if bottom
                else obj.translate((0, 0, P.pad_lift + (0.2 if new else 0)))
            )
            items.append((side + n, colors[n], obj))
    return items


def save(photos, cols, title):
    im = grid(photos, cols)
    im.save(VIEW / (title + ".jpg"), quality=94)
    print(title, flush=True)


def compare():
    for mode, ori, targ, span, dims in [
        ("bottom", (0, 0, 1), (0, 5, 100), 263, (1380, 570)),
        ("side", (1, 0, 0.04), (-66, -5, 45), 137, (730, 590)),
        ("seat", (0, -1, 1.02), (0, -2, 40), 305, (1380, 720)),
        ("low", (0.26, -1, 0.31), (0, -2, 41), 321, (1380, 690)),
    ]:
        bot = mode == "bottom"
        sets = [scene(bot, new=k) for k in (False, True)]
        if mode == "side":
            save(
                [
                    shot(
                        [j for j in o if j[0].startswith(s)],
                        (k, 0, 0.04),
                        (-k * 66, -5, 45),
                        span,
                        dims,
                        False,
                    )
                    for o in sets
                    for k, s in [(1, "left"), (-1, "right")]
                ],
                2,
                mode,
            )
        else:
            save([shot(o, ori, targ, span, dims, bot) for o in sets], 1, mode)


def motion():
    for name, seq in [
        ("motion", [(0, 0), (0, 1), (a / 2, 1), (a, 0), (a / 2, -1), (0, 0)]),
        ("oblique", [(0, 0), (a, 0)]),
    ]:
        save(
            [
                shot(
                    scene(True, t, s, push=p),
                    (0, 0, 1) if name == "motion" else (0.14, -0.37, 0.92),
                    (k * 4, 4, 100),
                    135,
                    (820, 710),
                )
                for t, p in seq
                for k, s in [(1, "left"), (-1, "right")]
            ],
            2,
            name,
        )
    save(
        [
            shot(scene(True, 0, s, explode=True), (0.35, -1, 0.62), (0, 0, 110), 173, (940, 1340))
            for s in ["left", "right"]
        ],
        2,
        "exploded",
    )


def lift():
    save(
        [
            shot(
                scene(True, a, s, stage=h), (-k * 0.44, -0.29, 0.94), (-k * 24, 1, 108), 79, (760, 665)
            )
            for h in [0, 18, 60, 103, 111, 122]
            for k, s in [(1, "left"), (-1, "right")]
        ],
        2,
        "lift",
    )


def cut():
    st, fr, tr, c, p = fixed("left")

    def section(t, ys):
        clip = B(0, 70, ys, ys + 6, -15, 22)
        items = []
        for n, col, u in [
            ("frame", "coal", fr),
            ("slide", "light", pose(c, t)),
            ("guide", "tin", st),
            ("keeper", "coal", p),
            ("tray", "coal", tr),
            ("AA", "case", up(b.cell(), 0.6)),
            ("box", "foot", up(b.box(), 0.6)),
            ("band", "amber", strap.legs((0, 0, 0), 0)),
            ("key", "tin", grip.key()),
        ]:
            z = u ^ clip
            if not z.is_empty():
                items.append((n, col, z.rotate((180, 0, 0)).translate((0, 0, 24))))
        return shot(items, (0.06, 1, 0.2), (24, -ys, 15), 52, (860, 490))

    save([section(t, yp) for yp in [AY, AY + 13] for t in [0, a]], 2, "section")
    save(
        [
            shot(scene(True, t, "left", push=f), (0.06, -0.25, 0.96), (-3, 31, 100), 63, (740, 560))
            for f in [0, 1]
            for t in [0, a]
        ],
        2,
        "finger",
    )
    save(
        [
            shot(
                [(n, "coal", read(n))],
                (0.3, -0.68, 1.2),
                np.array(read(n).bounding_box()).reshape(2, 3).mean(axis=0),
                w,
                (620, 540),
            )
            for n, w in [("test_outer", 139), ("left_door", 80), ("test_inner", 130), ("post", 20)]
        ],
        2,
        "trial",
    )


def service():
    # Actual black on black polarity marks. Below, a cutaway with and without
    # a raised pull. The pulled position must be corrected before rotating.
    save(
        [
            shot(scene(True, a, side), (0, 0, 1), (-k * 29, 1, 100), 44, (720, 1030), True, 30)
            for k, side in [(1, "left"), (-1, "right")]
        ],
        2,
        "polarity",
    )
    st, fr, tr, c, p = fixed("left")
    images = []
    for phi in [0, 5]:
        sl = b.B(0, 50, AY - 11.2, AY + 10.0, -5, 25)
        items = []
        for n, col, o in [
            ("frame", "coal", fr),
            ("seat", "tin", st),
            ("holder", "coal", up(b.box(), 0.6)),
            ("cell", "case", up(b.cell(), 0.6)),
            ("pull", "amber", grip.pose(phi)),
            ("path", "light", c - grip.pose(phi)),
        ]:
            piece = sl ^ o
            if not piece.is_empty():
                items.append((n, col, piece.rotate((180, 0, 0)).translate((0, 0, 24))))
        images.append(shot(items, (0.05, -1, 0.05), (22, 1, 14), 45, (820, 460), False, 24))
    save(images, 2, "pinch")


def access():
    from access import rod, negative
    from scan import d_shape

    photos = []
    for theta in (0, 30, 50):
        for side, sign in [("left", 1), ("right", -1)]:
            # Look from over the diagonal edge. Mirror camera with the part.
            u = np.tan(np.deg2rad(theta))
            photos.append(
                shot(
                    scene(True, a, side),
                    (-sign * u * 0.8660254, -u * 0.5, 1),
                    (-sign * 35.75, -20, 97.2),
                    16,
                    (660, 455),
                    True,
                    32,
                )
            )
    save(photos, 2, "tilt")
    probe = rod([31.971, -22.611, -2], [31.971, -31.391, 9.706])
    st, fr, tr, c, p = fixed("left")
    photos = []
    for w, l, h in [(17, 57, 14), (16.5, 56, 13.5)]:
        # Slice through the negative wire in the shared pre-mirror coordinates.
        slab = b.B(31.2, 32.04, -38, -18, -3, 21)
        holder = up(d_shape(w, l, h), 0.60)
        line = negative("left", l)
        items = []
        for n, col, obj in [
            ("case", "coal", st + fr + tr + pose(c, a)),
            ("box", "light", holder),
            ("wire", "tin", line),
            ("probe", "amber", probe),
        ]:
            section = slab ^ obj
            if not section.is_empty():
                items.append((n, col, section.rotate((180, 0, 0)).translate((0, 0, 22))))
        photos.append(shot(items, (1, 0, 0), (31.97, 28, 15), 19, (820, 775), False, 22))
    save(photos, 2, "probe")


if __name__ == "__main__":
    for name in sys.argv[1:]:
        globals()[name]()
