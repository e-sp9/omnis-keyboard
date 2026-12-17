"""Mitsuba views. The two columns share a camera, materials and emitters."""

import sys
from functools import lru_cache
from pathlib import Path

from manifold3d import Manifold
from PIL import Image

import render as studio
from omnis_a import fasteners as f

from .cell import cell, holder, lug, pull, tape
from .check import angles
from .geometry import B, Y, assembly, bed, g, lift, p, pieces, shell, spin, t

OUT = Path(__file__).parent / "views"
studio.MATERIALS["pad"] = {
    "type": "diffuse",
    "reflectance": {"type": "rgb", "value": [0.009] * 3},
}
studio.MATERIALS["band"] = {
    "type": "diffuse",
    "reflectance": {"type": "rgb", "value": [0.35, 0.29, 0.22]},
}


@lru_cache(None)
def current(side):
    lay = assembly.layout(p, side)
    half = studio.populated(p, side, look=True)
    dome = Manifold.sphere(1, 96).trim_by_plane((0, 0, -1), 0).scale((3.95, 3.95, 2.2))
    half["pads"] = g.union_all(
        dome.translate((*c, 0.6)) for c in shell.pad_centres(p, lay)
    )
    socket = Manifold.cylinder(1.2, 0.866, 0.866, 6)
    half["bolts"] = g.union_all(
        j.screw() - j.world(socket.translate((0, 0, j.grip + 1)))
        for j in f.joints(p, lay)
        if j.group == "底面"
    )
    return half


def scene(side, stage, flip=True):
    items = []
    trial = stage != "main"
    colors = studio.GROUP_MATERIAL | {
        "foot": "caps",
        "pads": "pad",
        "bolts": "case",
        "knob": "caps",
        "spring": "caps",
        "cam": "caps",
        "saddle": "caps",
        "lid": "caps",
        "aa": "case",
        "band": "band",
        "holder": "caps",
        "lugs": "wheel",
    }
    for k, m in current(side).items():
        if trial and k in ("foot", "battery"):
            continue
        if stage in ("section", "explode"):
            continue
        items.append((k, m.translate((0, 0, t.extra if trial and k != "pads" else 0))))
    if trial:
        parts = pieces(side)
        opening = stage in ("rise", "out", "pull")
        if opening:
            for key in ("cam", "knob"):
                parts[key] = spin(parts[key], 72)
            parts["lid"] = lift(parts["lid"], angles(72))
        if stage in ("out", "pull"):
            del parts["lid"]
        parts.update(
            aa=cell(), band=tape(), holder=holder(), lugs=lug(True) + lug(False)
        )
        if stage == "pull":
            for key in ("aa", "band"):
                parts[key] = pull(parts[key], shift=0, up=11)
        if stage == "explode":
            for k, z in {
                "knob": -42,
                "cam": -9,
                "saddle": -21,
                "spring": -31,
                "lid": -26,
                "aa": 0,
                "band": 0,
                "holder": 0,
                "lugs": 0,
            }.items():
                parts[k] = parts[k].translate((0, 0, z))
        for k, m in parts.items():
            if stage == "section":
                m = m ^ B(0, 42, -0.45, 20, -1, 26)
                if not m.volume():
                    continue
            items.append((k, m.translate((0, Y, 0))))
    out = []
    for k, m in items:
        if side == "right":
            m = m.mirror((1, 0, 0))
        if flip:
            m = m.rotate((180, 0, 0)).translate((0, 0, 115))
        else:
            m = m.translate((0, 0, 1.6))
        out.append((side + k, colors[k], m))
    return out


def strip(
    name, stages, ref, eye, width, size, side="left", flip=True, graze=False, light=1.0
):
    if len(sys.argv) > 1 and name not in sys.argv[1:]:
        return
    frames = []
    for stage in stages:
        items = []
        if side == "pair":
            for hand, dx in [("left", -121), ("right", 121)]:
                items.extend(
                    (n, c, m.translate((dx, 0, 0)))
                    for n, c, m in scene(hand, stage, flip)
                )
        else:
            items = scene(side, stage, flip)
        pos = [a + b for a, b in zip(ref, eye)]
        im = studio.shoot(
            items,
            pos,
            ref,
            size,
            40,
            ortho_width=width,
            grazing=graze,
            up=(0, 1, 0) if flip and eye[2] > 80 else (0, 0, 1),
            light=light,
            desk="bed",
        )
        frames.append(im)
    sheet = Image.new("RGB", (len(frames) * size[0], size[1]))
    for i, im in enumerate(frames):
        sheet.paste(im, (i * size[0], 0))
    OUT.mkdir(exist_ok=True)
    sheet.save(OUT / (name + ".jpg"), quality=96, subsampling=0)
    print(name, flush=True)


def main():
    pair = ["main", "shut"]
    strip(
        "action",
        ["shut", "rise", "out"],
        (19, 1, 114),
        (-46, -33, 108),
        46,
        (540, 742),
        graze=True,
        light=3.2,
    )
    strip(
        "bottom",
        pair,
        (52, 1, 111),
        (0, -20, 220),
        124,
        (840, 800),
        graze=True,
        light=2.6,
    )
    strip(
        "right",
        pair,
        (-52, 1, 111),
        (0, -20, 220),
        124,
        (840, 800),
        "right",
        graze=True,
        light=2.6,
    )
    strip(
        "detail",
        pair,
        (17, 1, 114),
        (-90, -45, 83),
        49,
        (780, 590),
        graze=True,
        light=3.5,
    )
    strip("seat", pair, (0, 0, 38), (0, -250, 230), 282, (960, 530), "pair", False)
    strip("hero", pair, (0, 0, 38), (0, -290, 124), 280, (960, 504), "pair", False)
    strip("side", pair, (52, 0, 44), (260, 0, 12), 128, (780, 630), "left", False)
    strip("front", pair, (0, 0, 46), (0, -230, 2), 277, (960, 408), "pair", False)
    strip("layout", pair, (0, 0, 42), (0, -4, 220), 277, (945, 490), "pair", False)
    strip(
        "pull",
        ["out", "pull"],
        (22, 0, 114),
        (-85, -20, 151),
        68,
        (748, 824),
        light=1.5,
    )
    strip(
        "section", ["section"], (21, 0, 103), (1, 200, 18), 48, (1300, 762), light=2.0
    )
    strip(
        "explode",
        ["explode"],
        (25, 0, 130),
        (-120, -45, 75),
        110,
        (1150, 976),
        light=1.5,
    )
    items = []
    for i, (k, m) in enumerate(pieces("left").items()):
        if i:
            items.append(
                (
                    k,
                    "caps",
                    bed(m, k, "left").translate(
                        (
                            (i - 1) * 28
                            + 2
                            - (m.bounding_box()[0] + m.bounding_box()[3]) / 2,
                            0,
                            0,
                        )
                    ),
                )
            )
    studio.shoot(
        items, (53, -70, 160), (53, 0, 2), (1080, 680), 36, ortho_width=146, light=1.5
    ).save(OUT / "parts.jpg", quality=96)


if __name__ == "__main__":
    main()
