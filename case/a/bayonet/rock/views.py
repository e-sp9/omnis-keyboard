"""Actual Manifold geometry with the same orthographic Mitsuba camera within each pair."""

import sys
from functools import lru_cache

import render as r

from ..flat.views import grid, pads, setup
from .audit import flex, pose, slot, solid
from .hands import opened, pickup, pinch, thumb
from .model import (
    ADD,
    LIFT,
    LIP,
    RELEASE,
    STOP,
    TILT,
    UNLOCK,
    B,
    M,
    P,
    X,
    Y,
    assembly,
    box,
    cell,
    disk,
    drum,
    g,
    lugs,
    mirror,
    np,
    place,
    retainer,
    ring,
    sling,
    stator,
    tray,
)
from .produce import OUT


@lru_cache(None)
def parts(side, b):
    h = r.populated(P, side, look=True)
    if b:
        del h["battery"], h["foot"]
        h = {k: s.translate((0, 0, ADD)) for k, s in h.items()}
        h.update(
            frame=ring(side),
            station=stator(side),
            carrier=tray(side),
            keeper=retainer(),
            cell=cell(),
            holder=box(),
            tabs=lugs(),
            pull=sling(),
        )
    z = P.m2_head_depth + (ADD if b else 0)
    # Head diameter 3.8 and height 2.0. The socket depicts a 1.5 mm key.
    h["screws"] = g.union_all(
        (drum(x, y, 1, z - 0.1, z + 6) + drum(x, y, 1.9, z - 2, z))
        - M.cylinder(1.2, 0.866, 0.866, 6).translate((x, y, z - 2.1))
        for x, y in P.base_screws
    )
    h["rubber"] = pads(side).translate((0, 0, -LIP if b else 0))
    return h


def scene(
    b=True,
    bottom=True,
    both=True,
    t=0,
    d=0,
    exploded=False,
    remove=False,
    tilt=0,
    hand=False,
    single="left",
):
    colors = dict(
        r.GROUP_MATERIAL,
        screws="case",
        foot="coal",
        frame="coal",
        station="coal",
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
    for side in assembly.SIDES if both else [single]:
        h = dict(parts(side, b))
        if b and not remove:
            h["cap"] = place(pose(disk(), t, d, tilt), side)
            if not exploded:
                h["station"] -= place(slot(), side)
                h["spring"] = place(flex(t, -1) + flex(t, 1), side)
                colors["spring"] = "coal"
            if hand:

                def digit(tip, k):
                    # Only the distal ball is a test gauge. The rest shows
                    # which finger stays down as the opposite edge rises.
                    a = np.array(tip.bounding_box()).reshape(2, 3).mean(axis=0)
                    b = a + np.array([5 * k, -10, -13])
                    end = b + np.array([-5 * k, -14, -12])
                    mid = M.sphere(6.4, 48).translate(b)
                    return M.batch_hull([tip, mid]) + M.batch_hull(
                        [mid, M.sphere(6.8, 48).translate(end)]
                    )

                f = digit(thumb(6, 24, 0, t, tilt), 1)
                if not tilt:
                    f += digit(thumb(6, 24, 180, t, 0), -1)
                elif tilt == TILT and hand != "press":
                    f += digit(pickup(phi=-8)[0], -1)
                h["finger"] = place(f, side)
                colors["finger"] = "amber"

        for name, s in h.items():
            dx = -123 if both else -50
            dz = 0
            if exploded:
                dz = {"frame": -27, "cap": -48, "rubber": -27, "station": -12}.get(
                    name, 0
                )
            o = mirror(s.translate((dx, 0, dz)), side)
            if bottom:
                o = o.rotate((180, 0, 0)).translate((0, 0, 100))
            else:
                o = o.translate((0, 0, P.pad_lift + (LIP if b else 0)))
            out.append((side + name, colors[name], o))
    return out


def shoot(items, v, target, width, size, grazing=False):
    scale = 0.6 if quick else 1.0
    target = np.array(target, dtype=float)
    origin = target + np.array(v) * 250
    return r.shoot(
        items,
        origin,
        target,
        tuple(int(x * scale) for x in size),
        6 if quick else 56,
        ortho_width=width,
        exposure=1.4,
        grazing=grazing,
        up=(0, 1, 0) if v[2] == 1 else (0, 0, 1),
    )


def section(t, a):
    clip = B(-36, 36, -35, 0.02, -15, 23)
    frame = (ring("left") + stator("left") + tray("left")).translate((-X, -Y, 0))
    cover = pose(disk(), t, LIFT if a == TILT else 0, a)
    pack = (box() + cell() + sling()).translate((-X, -Y, 0))
    return shoot(
        [
            (k, c, (o ^ clip).rotate((180, 0, 0)).translate((0, 0, 22)))
            for k, c, o in [
                ("body", "tin", frame),
                ("cover", "amber", cover),
                ("battery", "light", pack),
            ]
        ],
        (-0.07, -1, 0.14),
        (0, 0, 17),
        80,
        (1040, 550),
        True,
    )


def run(what):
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
                    items = [
                        it for it in scene(b, False, True) if it[0].startswith(side)
                    ]
                    photos.append(
                        shoot(items, (k, 0, 0.04), (-k * 66, -5, 45), width, size)
                    )
            return grid(photos, 2)
        return grid(
            [
                shoot(scene(b, what == "bottom"), v, tar, width, size, what == "bottom")
                for b in [False, True]
            ],
            1,
        )
    if what == "section":
        return grid(
            [
                section(t, d)
                for t, d in [(0, 0), (STOP, 0), (STOP, UNLOCK), (RELEASE, TILT)]
            ],
            2,
        )
    if what == "grazing":
        return grid(
            [
                shoot(
                    scene(b, True, False),
                    (0.38, -1, 0.45),
                    (-6, 0, 100),
                    150,
                    (1250, 635),
                    True,
                )
                for b in [False, True]
            ],
            1,
        )
    if what == "exploded":
        return shoot(
            scene(True, True, False, STOP, 0, True),
            (0.8, -1, 0.82),
            (0, 0, 76),
            191,
            (1280, 1350),
            True,
        )
    if what in ("touch", "touch-right"):
        side = "left" if what == "touch" else "right"
        k = 1 if side == "left" else -1
        steps = [
            (0, 0, True),
            (STOP, 0, True),
            (STOP, UNLOCK, "press"),
            (RELEASE, UNLOCK, "press"),
            (RELEASE, TILT, "press"),
            (RELEASE, TILT, True),
        ]
        return grid(
            [
                shoot(
                    scene(
                        True,
                        True,
                        False,
                        t,
                        LIFT if a == TILT else 0,
                        tilt=a,
                        hand=hand,
                        single=side,
                    ),
                    (-0.23 * k, -1, 0.81),
                    (-15 * k, 0, 100),
                    99,
                    (720, 537),
                    True,
                )
                for t, a, hand in steps
            ],
            2,
        )
    if what == "motion":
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
                    ),
                    (-0.48, -1, 0.51),
                    (-13, 0, 100),
                    109,
                    (710, 490),
                    True,
                )
                for t, d, angle, remove in [
                    (0, 0, 0, False),
                    (STOP, 0, 0, False),
                    (RELEASE, LIFT, TILT, False),
                    (STOP, 0, 0, True),
                ]
            ],
            2,
        )
    if what == "leads":
        from .leads import terminals, wires
        from .service import metal

        shots = []
        for side in assembly.SIDES:
            items = [
                ("carrier", "coal", tray(side)),
                ("plate", "foot", retainer()),
                ("hardware", "tin", box() + terminals()),
                ("positive", "amber", wires(side)[0]),
                ("negative", "light", wires(side)[1]),
            ]
            items += [(f"mass{i}", "tin", q) for i, q in enumerate(metal(side))]
            shots.append(
                shoot(
                    [(name, material, mirror(o, side)) for name, material, o in items],
                    (-0.32 if side == "left" else 0.32, -0.22, 1),
                    (34 if side == "left" else -34, 0, 22),
                    89,
                    (780, 780),
                    True,
                )
            )
        return grid(shots, 2)
    if what == "exchange":
        images = []
        for d, a, f in [(0, 0, False), (0, 0, True), (2, 0, False), (5, 0, False)]:
            parts = [
                ("arm", "coal", stator("left") + tray("left") + ring("left")),
                ("back", "tin", retainer()),
                ("basket", "foot", opened()),
                ("band", "amber", sling(d, a)),
                ("AA", "tin", cell().translate((0, 0, -d))),
            ]
            if f:
                parts.append(("finger", "light", pinch(step=0)[0]))
            images.append(
                shoot(
                    [
                        (k, c, o.rotate((180, 0, 0)).translate((0, 0, 100)))
                        for k, c, o in parts
                    ],
                    (-0.45, -0.45, 0.95),
                    (24, 0, 98),
                    95,
                    (820, 680),
                    True,
                )
            )
        return grid(images, 2)
    if what == "tab":
        images = []
        for phase in (0, 0.42, 1.0):
            fingers, strip, _, _ = pinch(step=phase)
            objs = [
                ("body", "coal", stator("left") + tray("left") + ring("left")),
                ("film", "amber", strip),
                ("AA", "tin", box() + cell()),
                ("grip", "light", fingers),
            ]
            images.append(
                shoot(
                    [
                        (
                            k,
                            c,
                            (o ^ B(0, 19, -37, 36, -25, 24))
                            .rotate((180, 0, 0))
                            .translate((0, 0, 35)),
                        )
                        for k, c, o in objs
                    ],
                    (1, -0.03, 0.08),
                    (18, 1.35, 34),
                    55,
                    (650, 470),
                    True,
                )
            )
        return grid(images, 3)
    if what == "gate":
        from .model import PLANE

        frame = stator("left").translate((-X, -Y, 0))
        images = []
        for t, a, d in [(0, 0, 0), (16, 0, 0), (16, UNLOCK, 0), (RELEASE, UNLOCK, 0)]:
            cap = pose(disk(), t, d, a)
            region = B(5, 23, -17, 19, PLANE + 0.02, 6.5)
            images.append(
                shoot(
                    [
                        ("track", "tin", frame ^ region),
                        ("cap", "amber", cap ^ region ^ M.cylinder(8, 23.0, 23.0, 128)),
                    ],
                    (0.15, -0.1, 1),
                    (14, 0, 4),
                    42,
                    (620, 670),
                    True,
                )
            )
        return grid(images, 2)
    if what == "trial":
        return shoot(
            [("sample", "coal", solid("roundtrip").translate((0, 0, 2)))],
            (0.12, -1, 1.65),
            (0, 33, 5),
            193,
            (1120, 940),
            True,
        )
    if what == "rim":
        return grid(
            [
                shoot(
                    [
                        (k, "coal", o.rotate((180, 0, 0)).translate((0, 0, 12)))
                        for k, o in [
                            ("frame", ring("left") + stator("left") + tray("left")),
                            ("cover", place(disk(), "left")),
                        ]
                    ],
                    (-0.7, -1, 0.55),
                    (4, 2, 12),
                    31,
                    (850, 440),
                    glow,
                )
                for glow in (False, True)
            ],
            1,
        )
    if what == "finish":
        from .model import SEAM, H, R

        cap = disk()
        rad = R - SEAM
        tool = M.cylinder(0.21, rad + 0.1, rad + 0.1, 320).translate(
            (0, 0, H - 0.01)
        ) - M.cylinder(0.23, rad - 0.22, rad + 0.01, 320).translate((0, 0, H - 0.02))
        return grid(
            [
                shoot(
                    [
                        (k, "coal", o.rotate((180, 0, 0)).translate((0, 0, 12)))
                        for k, o in [
                            ("frame", ring("left") + stator("left") + tray("left")),
                            ("cover", place(c, "left")),
                        ]
                    ],
                    (-0.7, -1, 0.55),
                    (4, 2, 12),
                    26,
                    (850, 440),
                    True,
                )
                for c in [cap, cap - tool]
            ],
            1,
        )
    if what == "cam":
        images = []
        for t in [0, 8, 16]:
            seg = B(-9, 24, 25, 38, 2.41, 5.9)
            objs = [
                ("cam", "tin", (stator("left").translate((-X, -Y, 0)) - slot()) ^ seg),
                ("pin", "amber", disk().rotate((0, 0, t)) ^ seg),
                ("beam", "light", flex(t, 1)),
            ]
            images.append(
                shoot(objs, (0, -0.14, 1.1), (6, 32, 4), 32, (1100, 360), True)
            )
        return grid(images, 1)
    if what == "edge":
        return grid(
            [
                shoot(
                    scene(
                        True,
                        True,
                        False,
                        RELEASE if t else 0,
                        LIFT if t else 0,
                        tilt=t,
                        hand=hand,
                    ),
                    (-0.05, -1, 0.14),
                    (-15, 0, 100),
                    108,
                    (850, 380),
                    True,
                )
                for t, hand in [(0, False), (TILT, False), (0, True), (TILT, True)]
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
                    (stator("left").translate((-X, -Y, 0)) ^ B(-35, 35, -35, 35, 2, 15))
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
