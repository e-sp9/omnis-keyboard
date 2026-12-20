"""Mitsuba close-ups of the release sequence and the contact shields."""

import numpy as np
from PIL import Image, ImageDraw

from . import assembly
from . import fixtures as f
from . import section_views as v
from .battery import (
    A,
    B,
    X,
    Y,
    Z,
    contacts,
    coupon,
    flip,
    leaf,
    lid,
    pin,
    place,
    pos,
    roof,
    screws,
)
from .battery_checks import bent, catch


def mat(col, metal=0, rough=0.5):
    return dict(
        type="principled",
        base_color=dict(type="rgb", value=col),
        metallic=metal,
        roughness=rough,
    )


def items(ms):
    return [(f"m_{i}", mat, m) for i, (mat, m) in enumerate(ms) if not m.is_empty()]


def coil(t):
    a = np.linspace(0, 10 * np.pi, 132)
    r = np.linspace(4.18, 2.7, len(a))
    pts = np.c_[
        X + r * np.sin(a), np.linspace(-26.55, t - 0.31, len(a)), Z + r * np.cos(a)
    ]
    return f.cable_tube(pts, 0.6)


def kit(stage, diagram=False):
    angle = 0 if stage in ("closed", "secure") else (15.4 if stage == "press" else None)
    a0, shift, run = {
        "rim": (12.4, 0.84, 0),
        "tilt": (A, 0.84, 0),
        "load": (A, 0.84, 12),
        "out": (A, 0.84, 27),
        "shift": (0, 0.84, 0),
    }.get(stage, (0, 0, 0))
    pp = pos(a0, 50.5, 7.25, shift)
    springtip = min(
        -17.1,
        pp[1] + (Z - 3 - pp[2]) * np.tan(np.radians(a0)) + run / np.cos(np.radians(a0)),
    )
    ms = [
        ("roof" if diagram else "foot", roof()),
        ("metal", screws()),
        (
            "lock" if diagram else "foot",
            bent(catch()(0) + 0.00005) if angle == 0 else leaf(),
        ),
        ("contact", contacts()["plus"] + contacts()["minus"]),
    ]
    if stage == "empty":
        springtip = -17.1
    ms.append(("contact", coil(springtip)))
    if stage != "empty":
        for color, m in [
            ("sleeve", pin(Y - 50.5, 7.25, 43.7)),
            ("stripe", pin(Y - 6.8, 7.25, 1.4)),
            ("metal", pin(Y - 5.4, 7.25, 4.4)),
            ("contact", pin(Y - 1, 2.75, 1.0)),
        ]:
            ms.append((color, place(m, 14.5, 50.5, a0, shift, run)))
    if angle is not None:
        ms.append(("body", flip(lid(), angle)))
    return ms


def look(
    shoot, ms, c, v, span, size=(650, 450), spp=24, up=(0, 0, 1), grazing=False, exp=1.0
):
    c = np.array(c)
    v = np.array(v)
    return shoot(
        items(ms),
        c + v / np.linalg.norm(v) * 260,
        c,
        size,
        spp,
        ortho_width=span,
        desk="paper",
        up=up,
        exposure=exp,
        grazing=grazing,
    )


def step(shoot, foot, stage, spp):
    # Keep +Y at image right and the negative contact at the left.
    ms = [("body", foot)] + kit(stage, diagram=stage == "empty")
    if stage == "empty":
        # The minus sign reads across the short axis in the normal underside view.
        return look(
            shoot,
            [(c, m.rotate((180, 0, 0)).translate((0, 0, 100))) for c, m in ms],
            [18, -1, 94],
            [-0.10, -0.03, 1],
            102,
            (704, 438),
            spp,
            up=(0, 1, 0),
            grazing=True,
            exp=1.45,
        )
    ms = [
        (c, v.rotate((180, 0, 0)).rotate((0, 0, 90)).translate((0, 0, 100)))
        for c, v in ms
    ]
    return look(
        shoot,
        ms,
        [11 if stage in ("out", "load") else 3, 21, 100],
        [0.10, 1.15 if stage == "press" else -0.73, 1],
        80 if stage not in ("out", "load") else 113,
        (704, 438),
        spp,
        up=(0, 1, 0),
        grazing=stage == "closed",
        exp=1.25,
    )


def detail(shoot, kind, spp):
    stage = ["closed", "open", "tilt", "empty"][kind]
    ms = [("body", coupon()), *kit(stage, True)]
    if kind == 0:
        # Cut at Y=0 and expose the latch section. Cut from -Y.
        ms = [
            (
                c,
                (v ^ B(0, 45, 0, 38, -20, 33))
                .rotate((0, 180, 0))
                .translate((0, 0, 30)),
            )
            for c, v in ms
        ]
        return look(
            shoot, ms, [-30, 0, 25], [-0.23, -1, 0.12], 22, (700, 375), spp, exp=1.05
        )
    ms = [
        (
            c,
            (v ^ B(X, 38, -35, 36, -25, 28))
            .rotate((0, 0, -90))
            .rotate((180, 0, 0))
            .translate((0, 0, 28)),
        )
        for c, v in ms
    ]
    return look(
        shoot,
        ms,
        [[0, 0, 0], [25, 24, 19], [2, 24, 25], [-22, 24, 18]][kind],
        [0.035, -1, 0.085],
        [0, 31, 82, 36][kind],
        (700, 375),
        spp,
        exp=0.95,
    )


def render(p, shoot, materials, spp):
    materials.update(
        paper=mat([0.50, 0.49, 0.475]),
        sleeve=mat([0.67, 0.69, 0.67], 0.08),
        contact=mat([0.58, 0.57, 0.53], 0.85, 0.34),
        stripe=mat([0.10, 0.115, 0.13], 0.37),
        roof=mat([0.105, 0.18, 0.19], 0.18),
        metal=mat([0.4, 0.4, 0.4], 0.7),
        lock=mat([0.94, 0.37, 0.085], 0.24),
        body=mat([0.085, 0.092, 0.101]),
    )
    foot = assembly.foot_world(p, "left")
    steps = [
        ("closed", "丸いくぼみを探す"),
        ("press", "くぼみを押し、浮いた縁を持つ"),
        ("open", "蓋を外す"),
        ("shift", "電池を負極のばね側へ少し寄せる"),
        ("tilt", "負極側を押し、正極側を起こす"),
        ("empty", "電池を抜き、受けの＋と−を見る（図は90°回転）"),
    ]
    im = Image.new("RGB", (1480, 1614), v.BG)
    v.words(im, (28, 22), "単三電池の交換　／　左手の底面を上にしたところ", 28)
    for i, (stage, title) in enumerate(steps):
        x, y = 24 + i % 2 * 728, 78 + i // 2 * 512
        im.paste(step(shoot, foot, stage, spp), (x, y))
        if stage == "empty":
            # Leave both embossed strokes unobscured. The spring is at
            # the top in this rotated view of the empty compartment.
            pen = ImageDraw.Draw(im)
            for dy, text in [(117, "負極  −"), (296, "正極  ＋")]:
                v.words(im, (x + 65, y + dy), text, 24, anchor="lm")
                pen.line((x + 162, y + dy, x + 249, y + dy), fill=v.INK, width=2)
                pen.line((x + 239, y + dy, x + 261, y + dy), fill=v.BG, width=2)
        v.words(im, (x + 6, y + 452), f"{i + 1}　{title}", 23)
    yield "battery_exchange.jpg", im
    im = Image.new("RGB", (1472, 992), v.BG)
    v.words(im, (24, 20), "電池室の断面　／　橙は板ばね、青緑は電池受け", 28)
    for i, title in enumerate(
        (
            "蓋の爪を板ばねで留める",
            "正極の突起だけが端子に届く",
            "受けの折れ目を支点に電池が傾く",
            "負極端子とコイルばね",
        )
    ):
        x, y = 24 + i % 2 * 724, 76 + i // 2 * 454
        im.paste(detail(shoot, i, spp), (x, y))
        v.words(im, (x + 6, y + 390), title, 23)
    yield "battery_section.jpg", im
