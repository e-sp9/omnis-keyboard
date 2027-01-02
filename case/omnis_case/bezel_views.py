"""External release, optical section and cleaning from the installed solid model."""

from PIL import Image, ImageDraw, ImageFont
import numpy as np

from .bezel import (
    AX, C, CAM, CONTACT_R, FOLLOWER, M, O, PRELOAD, R, SEATS, SEAT_R, START, TURN,
    bayonet, box, g, local, optical, world, xyz,
)

INK = "#18232A"
GRAY = "#50616B"
TEAL = "#007D78"
PAPER = "#F7F8F7"


def font(size, bold=False):
    return ImageFont.truetype(
        f"/System/Library/Fonts/ヒラギノ角ゴシック W{6 if bold else 4}.ttc", size
    )


def label(im, x, y, s, size=24, col=INK, bold=False):
    ImageDraw.Draw(im).text((x, y), s, font=font(size, bold), fill=col, anchor="lt")


def layout(w, h, no, title, sub):
    im = Image.new("RGB", (w, h), PAPER)
    label(im, 38, 31, "OMNIS    /    55 mm     +     " + no, 19, TEAL, True)
    label(im, 36, 75, title, 39, INK, True)
    label(im, 38, 141, sub, 21, GRAY)
    ImageDraw.Draw(im).line((38, 188, w - 38, 188), fill="#A7B5B9", width=2)
    return im


def shot(scene, focus, view, w, h, width, up=(0, 0, 1)):
    target = np.array(focus)
    items = [
        ("piece" + str(i), mat, m)
        for i, (m, mat) in enumerate(scene)
        if not m.is_empty()
    ]
    return shoot(
        items,
        target + g.unit(np.array(view)) * 275,
        target,
        (w, h),
        samples,
        ortho_width=width,
        desk="paper",
        up=up,
        exposure=1.04,
    )


def mirror(v):
    return np.array(v) * [-1, 1, 1]


def mounted(h, step=0):
    out = []
    for k, m in h.items():
        if k == "ball_bezel":
            if step in (2, 3):
                continue
            if step == 1:
                m = world(local(m).rotate((0, 0, -TURN)).translate((0, 0, -23)))
        if k == "ball" and step == 2:
            m = m.translate(-R[:, 2] * 42)
        if k == "ball_cup" and step in (1, 2, 3):
            m = world(bayonet())
        color = materials[k]
        if step == 3:
            if k not in ("base", "ball_cup", "ball_keeper", "sensor_chip", "ball_pcb", "foot"):
                continue
            color = {"sensor_chip": "aqua", "ball_pcb": "board"}.get(k, "pla")
        if k == "ball_cup":
            for u in SEATS:
                bead = M.sphere(SEAT_R, 96).translate(C + (27.5 + SEAT_R) * u)
                out.append((world(bead), "ceramic"))
        out.append((m, color))
    if step == 3:
        out.append((world(optical(box(-27, 27, 43, 44, -25, 25))), "recess"))
    return [(m.mirror((1, 0, 0)), mat) for m, mat in out]


def section(h):
    im = layout(
        1940,
        1456,
        "02    SECTION",
        "八角ベゼルの裏の爪を、カップのばねで円錐受けに引き付ける",
        "橙は一体型のベゼル、青緑はばねを含むカップです。光軸断面の黄はセンサー、緑は基板を示します。",
    )
    v = {"bezel": local(h["ball_bezel"]), "cup": local(h["ball_cup"] + h["ball_keeper"])}
    palette = {"cup": "aqua", "bezel": "orange"}
    axis = AX[:, 1]
    y = g.unit(np.cross(xyz(START[0] - 10, 29, 2.6) - C, axis))
    mat = np.stack([axis, y, np.cross(axis, y)])

    def optical_cut(m):
        return g.move(m, mat, [0, 0, 52] - mat @ C) ^ box(-54, 48, 0, 48, 13, 92)

    scene = [
        (optical_cut(local(h["base"])), "pla"),
        (optical_cut(local(h["ball"])), "graphite"),
        (optical_cut(local(h["ball_pcb"])), "board"),
        (optical_cut(local(h["sensor_chip"])), "gold"),
        (optical_cut(local(h["foot"])), "pla"),
    ]
    scene += [(optical_cut(m), palette[k]) for k, m in v.items()]
    label(im, 36, 224, "01   球の中心と光軸を通る断面", 27, TEAL, True)
    im.paste(shot(scene, [6, 0, 52], [-0.02, -1, 0.035], 909, 625, 106), (36, 276))
    label(
        im,
        36,
        925,
        "球面からレンズ基準面まで 2.40 mm、センサー側の基板面まで 7.40 mm。",
        21,
        GRAY,
    )

    def cut(a, r, width):
        stock = [(m, palette[k]) for k, m in v.items()]
        stock += [(local(h["ball"]), "graphite"), (local(h["base"]), "pla")]
        knife = box(r - width, r + width, -0.5, 0, -3, 9)
        return [
            (
                ((m.rotate((0, 0, -a)) ^ knife).rotate((180, 0, 0))).translate(
                    (0, 0, 12)
                ),
                c,
            )
            for m, c in stock
        ]

    def detail(a, r, z, width, w, h):
        return shot(cut(a, r, width), [r, 0, 12 - z], [0, -1, 0.018], w, h, width)

    label(im, 972, 224, "02   ばねがカムの山を越える瞬間", 27, TEAL, True)
    # Look along the axis within the leaf, below the thrust ledge.
    # Keep the same colour for each solid as in the radial sections.
    turn = np.mean(FOLLOWER) - (CAM[1][0] + CAM[2][0]) / 2
    parts_at_crest = {
        "cup": bayonet(PRELOAD, CAM[1][1] - CONTACT_R),
        "bezel": v["bezel"].rotate((0, 0, turn - TURN)),
    }
    slab = box(-10, 10, 19, 40, 0.65, 0.89)
    plan = [
        ((m.rotate((0, 0, 90 - START[0] - 6)) ^ slab).translate((0, 0, 5)), palette[k])
        for k, m in parts_at_crest.items()
    ]
    im.paste(
        shot(plan, [0, 29, 5.89], [0, 0, 1], 929, 625, 17, up=(0, 1, 0)), (972, 276)
    )
    label(
        im,
        972,
        925,
        "窓と平行な断面。橙の突起が青緑のばねの先端を外へ押し広げます。",
        21,
        GRAY,
    )
    for i, (title, desc, a, r, z, width) in enumerate(
        [
            ("03   外周の目地", "重なり 0.86 mm、隙間 0.15 mm", 0, 29.3, 0.8, 6.6),
            (
                "04   45° の円錐受け",
                "球が手前に動くと爪の斜面が支える",
                START[0] - 10,
                28.3,
                2.0,
                7.0,
            ),
            (
                "05   ばね先端の予圧",
                "ベゼルの裏でばねを 0.20 mm 押す",
                START[0] + FOLLOWER[0] + 0.75,
                28.85,
                0.95,
                5.5,
            ),
            ("06   球とリップ", "Ø55 mm の球で最小 0.588 mm", 270, 25.3, 0.05, 5.6),
        ]
    ):
        x = 36 + 474 * i
        label(im, x, 1001, title, 23, TEAL, True)
        im.paste(detail(a, r, z, width, 446, 293), (x, 1050))
        label(im, x, 1373, desc, 20, GRAY)
    return im


def motion(h):
    im = layout(
        1770,
        1338,
        "03    SERVICE",
        "ケースを閉じたまま、球を取り出して清掃する",
        "電源を切り、柔らかい布の上で球を支えます。外す部品は八角ベゼル 1 個だけです。",
    )
    spec = [
        (
            "1    ベゼルを外す",
            "外周をつまみ、押さずに時計回りに 18° 回して引く。",
            [-0.31, -1, 0.47],
            -10,
            147,
        ),
        (
            "2    球を取り出す",
            "窓を下に傾け、反対の手で受け取る。",
            [-0.16, -1, 0.55],
            -20,
            162,
        ),
        (
            "3    支持球と窓を拭く",
            "左は支持球 3 個。右は奥の光学窓。",
            [-0.88, -0.49, 0.18],
            7,
            135,
        ),
        (
            "4    球を戻してロック",
            "奥まで当てて反時計回りに 18° 回す。",
            [-0.60, -1, 0.68],
            -2,
            128,
        ),
    ]
    for i, (title, note, view, t, w) in enumerate(spec):
        x, y = 36 + (i % 2) * 855, 218 + 550 * (i // 2)
        label(im, x, y, title, 27, TEAL, True)
        label(im, x + 323, y + 3, note, 20, GRAY)
        scene = mounted(h, step=i + 1)
        if i == 2:
            # The lens axis lies lower than the sightline to the three seats.
            for j, (direction, centre) in enumerate(
                (
                    ([-0.71, -0.50, 0.78], O - R[:, 1] * 6 + R[:, 2] * 6),
                    (mirror(-R @ AX[:, 1]), O + R[:, 2] * 8 + R[:, 1] * 2),
                )
            ):
                im.paste(
                    shot(scene, mirror(centre), direction, 414, 478, 78),
                    (x + j * 424, y + 49),
                )
            continue
        im.paste(
            shot(scene, mirror(O + R[:, 2] * t), view, 838, 478, w), (x, y + 49)
        )
        if i in (0, 3):
            # A front-view direction cue, kept clear of the oblique CAD view.
            icon = Image.new("RGB", (384, 384), PAPER)
            pen = ImageDraw.Draw(icon)
            pen.arc((38, 38, 346, 346), 154, 386, fill=TEAL, width=18)
            pen.polygon([(282, 225), (359, 261), (278, 306)], fill=TEAL)
            if i == 3:
                icon = icon.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
            label(icon, 102, 136, "18°", 95, TEAL, True)
            im.paste(
                icon.resize((96, 96), Image.Resampling.LANCZOS), (x + 724, y + 412)
            )
    return im


def render(h, renderer, colors, groups, spp):
    global shoot, samples, materials
    shoot, samples, materials = renderer, spp, groups
    for k, rgb in {
        "ceramic": [0.93, 0.94, 0.91],
        "recess": [0.026, 0.032, 0.038],
        "paper": [0.78, 0.80, 0.82],
        "graphite": [0.065, 0.075, 0.085],
        "aqua": [0.04, 0.48, 0.44],
        "orange": [0.93, 0.255, 0.038],
        "blue": [0.06, 0.23, 0.73],
        "gold": [0.93, 0.63, 0.14],
        "board": [0.07, 0.32, 0.16],
    }.items():
        colors[k] = {
            "type": "diffuse",
            "reflectance": {"type": "rgb", "value": rgb},
        }
    scene = mounted(h)
    yield shot(scene, mirror(O), mirror(-R[:, 2]), 1280, 1120, 92, up=mirror(R[:, 1])), "bezel.jpg"
    yield section(h), "bezel_section.jpg"
    yield motion(h), "bezel_service.jpg"
    im = layout(1770, 852, "01    ASSEMBLY", "右のアッパーケースにカップを内側から取り付ける",
                "ボトムベースを固定すると後部の支柱がカップの抜け止めになります。")
    for i, (title, note, translation) in enumerate([
        ("1   底から斜めに入れる", "中央の支持球を下に向けます。", [0, -47, 55]),
        ("2   窓に向けてまっすぐ進める", "最後の8 mmは窓に垂直に動かします。", [0, 0, 8]),
        ("3   ボトムベースを固定する", "球とベゼルは外側から取り付けます。", [0, 0, 0]),
    ]):
        x = 36 + i * 575
        label(im, x, 218, title, 25, TEAL, True)
        label(im, x, 263, note, 20, GRAY)
        focus = O + np.array([0, 0, 55])
        group = [(h["base"], "pla"), (world(bayonet().translate(tuple(translation))), "pla")]
        if i == 2:
            group = [(h[k], c) for k, c in (("base", "pla"), ("foot", "pla"),
                     ("ball_cup", "pla"), ("ball", "ball"), ("ball_bezel", "pla"))]
        group.append((world(local(h["ball_keeper"]).translate(tuple(translation))), "aqua"))
        view = [-.4, 1, -.6] if i < 2 else [.75, -1, .32]
        group = [(m.translate((0, 0, 55)).mirror((1, 0, 0)), mat) for m, mat in group]
        if i < 2:
            # Look up from below without the studio floor obscuring the window.
            group = [(m.translate((0, 0, 230)), mat) for m, mat in group]
            focus[2] += 210
            focus += R[:, 2] * 30
        im.paste(shot(group, mirror(focus), mirror(view), 549, 498, 182 if i < 2 else 114), (x, 315))
    yield im, "bezel_assembly.jpg"
