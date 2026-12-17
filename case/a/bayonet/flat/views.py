"""Actual Manifold geometry with the same orthographic Mitsuba camera within each pair."""

import json
import sys
from functools import lru_cache

from PIL import Image

import render as r

from .audit import pose
from .model import (
    ADD,
    ANGLES,
    AX,
    AY,
    DELTA,
    STOP,
    B,
    M,
    P,
    X,
    Y,
    assembly,
    box,
    cell,
    disk,
    flexure,
    g,
    lugs,
    mirror,
    np,
    place,
    retainer,
    ring,
    shell,
    sling,
    tray,
)
from .produce import OUT
from .service import opened, pinch
from .spring import flex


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
    for x, y in shell.pad_centres(P, assembly.layout(P, side)):
        dome = M.sphere(4.65, 64).translate((x, y, 3.05)) ^ B(x - 4, x + 4, y - 4, y + 4, -2, 0.6)
        out.append(dome)
    return g.union_all(out)


@lru_cache(None)
def parts(side, b):
    h = r.populated(P, side, look=True)
    if b:
        del h["battery"], h["foot"]
        h = {k: s.translate((0, 0, ADD)) for k, s in h.items()}
        h.update(
            frame=ring(side),
            carrier=tray(side),
            keeper=retainer(),
            cell=cell(),
            holder=box(),
            tabs=lugs(),
            pull=sling(),
        )
    h["rubber"] = pads(side)
    return h


def scene(b=True, bottom=True, both=True, t=0, d=0, exploded=False, remove=False, tilt=0, hand=False):
    colors = dict(
        r.GROUP_MATERIAL,
        foot="coal",
        frame="coal",
        carrier="coal",
        keeper="tin",
        cell="tin",
        holder="foot",
        tabs="amber",
        pull="amber",
        rubber="pad",
        cap="coal",
    )
    out = []
    for side in assembly.SIDES if both else ["left"]:
        h = dict(parts(side, b))
        if b and not remove:
            h["cap"] = place(pose(disk(), t, d, tilt), side)
            if not exploded:
                h["carrier"] -= place(flexure() ^ B(-34, 37, -33, 33, 3.3, 4.25), side)
                deflection = DELTA + d
                short = 0.4 + d
                if tilt:
                    table = json.loads((OUT / "contact.json").read_text())
                    sample = next(a for a in table[side] if a["tilt"] == tilt)
                    deflection, short = sample["upper"], sample["short_d"]
                h["leaves"] = place(flex(deflection, short), side)
                colors["leaves"] = "coal"
            if hand:
                if tilt:
                    _, _, _, xx, yy = pinch(tilt)
                    pts = [(xx, yy, -6.05), (xx, -yy, -6.05)]
                else:
                    pts = [(-24, 0, -6 + 0.6 + d), (24, 0, -6 + 0.6 + d)]
                h["finger"] = place(
                    g.union_all(M.sphere(6, 64).translate(p) for p in pts), side, 0 if tilt else t
                )
                colors["finger"] = "amber"

        for name, s in h.items():
            dx = -123 if both else -50
            dz = 0
            if exploded:
                dz = {"frame": -15, "cap": -36, "rubber": -15}.get(name, 0)
            o = mirror(s.translate((dx, 0, dz)), side)
            if bottom:
                o = o.rotate((180, 0, 0)).translate((0, 0, 100))
            else:
                o = o.translate((0, 0, P.pad_lift))
            out.append((side + name, colors[name], o))
    return out


def grid(photos, n):
    w, h = photos[0].size
    result = Image.new("RGB", (w * n, h * (len(photos) // n)), (135, 135, 135))
    for i, im in enumerate(photos):
        result.paste(im, (w * (i % n), h * (i // n)))
    return result


def shoot(items, v, target, width, size, grazing=False):
    scale = 0.6 if quick else 1.0
    target = np.array(target, dtype=float)
    origin = target + np.array(v) * 250
    return r.shoot(
        items,
        origin,
        target,
        tuple(int(x * scale) for x in size),
        4 if quick else 96,
        ortho_width=width,
        exposure=1.4,
        grazing=grazing,
        up=(0, 1, 0) if v[2] == 1 else (0, 0, 1),
    )


def section(t, d):
    # Radial mid-plane of the real tongue and transverse cut through the arch.
    a = ANGLES[0]
    block = tray("left").translate((-X, -Y, 0)).rotate((0, 0, -a))
    cap = disk().rotate((0, 0, t - a)).translate((0, 0, d))
    throat = B(27.55, 37, -10, 26, -6, 14)
    return shoot(
        [
            ("track", "tin", (block ^ throat).translate((0, 0, 10))),
            ("hook", "amber", (cap ^ throat).translate((0, 0, 10))),
        ],
        (-1, -0.15, 0.15),
        (29, 2, 15),
        23,
        (740, 390),
    )


def run(what):
    if what == "profile":
        from ..views import scene as b8

        photos = []
        for pair in (scene(False, False), b8(True, False), scene(True, False)):
            for side, k in [("left", 1), ("right", -1)]:
                row = [it for it in pair if it[0].startswith(side)]
                photos.append(shoot(row, (k, 0, 0.04), (-k * 66, -5, 45), 137, (820, 680)))
        return grid(photos, 2)
    if what in ("bottom", "seat", "side"):
        v, tar, width, size = {
            "bottom": ((0, 0, 1), (0, 5, 100), 263, (1550, 640)),
            "seat": ((0, -1, 1.02), (0, -2, 40), 305, (1550, 850)),
            "side": ((1, 0, 0.04), (-66, -5, 45), 137, (820, 680)),
        }[what]
        if what == "side":
            photos = []
            for b in [False, True]:
                for side in assembly.SIDES:
                    k = 1 if side == "left" else -1
                    items = [it for it in scene(b, False, True) if it[0].startswith(side)]
                    photos.append(shoot(items, (k, 0, 0.04), (-k * 66, -5, 45), width, size))
            return grid(photos, 2)
        return grid(
            [
                shoot(scene(b, what == "bottom"), v, tar, width, size, what == "bottom")
                for b in [False, True]
            ],
            1,
        )
    if what == "section":
        return grid([section(t, d) for t, d in [(0, 0), (0, 1), (6, 0.6), (STOP, 1)]], 2)
    if what == "grazing":
        return grid(
            [
                shoot(scene(b, True, False), (0.38, -1, 0.45), (-12, 0, 100), 128, (1250, 635), True)
                for b in [False, True]
            ],
            1,
        )
    if what == "assembly":
        # In one view, show what is hidden by the flat disk in the exploded view.
        front = run("exploded")
        back = run("detail")
        tab = run("exchange")
        panel = Image.new("RGB", (front.width + back.width, back.height + tab.height), (160, 160, 160))
        panel.paste(front, (0, (panel.height - front.height) // 2))
        panel.paste(back, (front.width, 0))
        panel.paste(tab, (front.width, back.height))
        return panel
    if what == "exploded":
        return shoot(
            scene(True, True, False, STOP, 0, True), (0.8, -1, 0.82), (0, 0, 76), 191, (1280, 1350), True
        )
    if what in ("motion", "touch"):
        return grid(
            [
                shoot(
                    scene(
                        True,
                        True,
                        False,
                        t,
                        d,
                        remove=remove,
                        tilt=angle,
                        hand=what == "touch" and not remove,
                    ),
                    (-0.48, -1, 0.51),
                    (-13, 0, 100),
                    109,
                    (710, 490),
                    True,
                )
                for t, d, angle, remove in [
                    (0, 0, 0, False),
                    (STOP, 1, 0, False),
                    (STOP, 1, 4.90, False),
                    (STOP, 0, 0, True),
                ]
            ],
            2,
        )
    if what == "exchange":
        return grid(
            [
                shoot(
                    [
                        ("back", "tin", retainer().rotate((180, 0, 0)).translate((0, 0, 40))),
                        ("basket", "coal", opened().rotate((180, 0, 0)).translate((0, 0, 40))),
                        (
                            "loop",
                            "amber",
                            sling(rise, 90 if rise else 0).rotate((180, 0, 0)).translate((0, 0, 40)),
                        ),
                        ("cell", "tin", cell().rotate((180, 0, 0)).translate((0, 0, 40 + rise))),
                    ],
                    (1, -0.42, 0.6),
                    (AX, AY, 41),
                    93,
                    (850, 670),
                    True,
                )
                for rise in (0, 6)
            ],
            2,
        )
    if what == "strap":
        return grid(
            [
                shoot(
                    [
                        ("roof", "tin", retainer()),
                        ("closed", "coal", opened()),
                        ("ribbon", "amber", sling()),
                        ("cell", "tin", cell()),
                    ],
                    (1, -0.33, 0.84),
                    (AX, AY, 17),
                    80,
                    (810, 585),
                    True,
                ),
                shoot(
                    [
                        ("roof", "tin", retainer().rotate((180, 0, 0)).translate((0, 0, 36))),
                        ("ribbon", "amber", sling().rotate((180, 0, 0)).translate((0, 0, 36))),
                    ],
                    (-1, -0.2, 0.65),
                    (AX, -AY, 22),
                    80,
                    (810, 585),
                    True,
                ),
            ],
            2,
        )
    if what == "leaf":
        return grid(
            [
                shoot(
                    [
                        ("beam", "amber", (flex(z) ^ B(-34, 0, -34, 34, 0, 12)).translate((0, 0, 12))),
                        ("disk", "tin", disk().translate((0, 0, 12 + d)) ^ B(-36, -19, -34, 34, 8, 25)),
                    ],
                    (-1, -0.12, 0.12),
                    (-25, 0, 17),
                    76,
                    (900, 280),
                    True,
                )
                for z, d in [(DELTA, 0), (DELTA + 1, 1)]
            ],
            1,
        )
    if what == "edge":
        return grid(
            [
                shoot(
                    scene(True, True, False, STOP if t else 0, 1, tilt=t, hand=hand),
                    (-0.05, -1, 0.14),
                    (-14, 0, 100),
                    90,
                    (850, 380),
                    True,
                )
                for t, hand in [(0, False), (4.90, False), (0, True), (4.90, True)]
            ],
            2,
        )
    if what == "detail":
        return grid(
            [
                shoot(
                    [("track", "tin", obj.translate((0, 0, 20)))],
                    (0.45, -1, 0.94),
                    (0, 0, 23),
                    92,
                    (850, 680),
                    True,
                )
                for obj in [
                    disk(),
                    (tray("left").translate((-X, -Y, 0)) ^ B(-35, 35, -35, 35, 3, 15))
                    .rotate((180, 0, 0))
                    .translate((0, 0, 13)),
                ]
            ],
            2,
        )


if __name__ == "__main__":
    quick = "quick" in sys.argv
    setup()
    folder = OUT / ("draft" if quick else "views")
    folder.mkdir(exist_ok=True, parents=True)
    for name in sys.argv[1:]:
        if name == "quick":
            continue
        print(name, flush=True)
        run(name).save(folder / (name + ".jpg"), quality=94)
