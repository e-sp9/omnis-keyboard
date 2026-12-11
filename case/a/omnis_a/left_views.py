"""Left-hand assembly and sections at the datums of the delivered STL set."""

from pathlib import Path
import subprocess

import numpy as np
from PIL import ImageDraw

from . import (
    alignment,
    assembly,
    geom,
    left_checks,
    left_corner,
    parts,
    section_views as v,
    shell,
    workdir,
)
from .layout import _voice_key, wheel_axis_w
from .params import MODEL

PALETTE = {
    "base": ("#c4cbd1", "銀ケース"),
    "foot": ("#34485b", "黒ベースと支柱"),
    "plate": ("#8092a5", "左プレート"),
    "corner_module": ("#5e4f68", "コーナーモジュール"),
    "main_pcb": ("#287f70", "メイン基板"),
    "corner_pcb": ("#51a691", "コーナー基板"),
    "saddle": ("#bb7863", "小基板の押さえ"),
    "encoder": ("#a16a45", "縦軸エンコーダー"),
    "wheel": ("#424047", "水平ホイール"),
    "voice_cap": ("#c38d67", "音声入力キー"),
    "click_caps": ("#555761", "クリックキー"),
    "sockets": ("#a87c4c", "ソケット"),
    "weights": ("#869cca", "ウエイト"),
    "battery": ("#739a53", "単三ゲージ"),
    "wire": ("#e1a429", "配線"),
    "lock_pins": ("#3985a7", "固定ピン"),
}
EYE = (1.15, -1.1, 0.77)

# A-5.3.3（0324bff3）の主キー面。現行の寸法を --set で変えても、比較図の旧版側が変わらないよう固定する。
LEGACY = "0324bff3"
LEGACY_PITCH = 17.0
LEGACY_STAGGER = (-14.0, -8.0, 0.0, -1.5, -0.5)
LEGACY_ROWS = 3
LEGACY_SPACE = (41.0, -22.5, 5.0)  # 1.75u の Space（29.25 × 16.50 mm）
LEGACY_CAP_TOP = 12.0              # キャップの天面の高さ。印刷用 STL は天面を z = 0 に置く


def legacy_caps(cap_1u, cap_space):
    """A-5.3.3 の文字15キーと Space のキャップ（キー面の座標）。キャップは当時の印刷用 STL を使う。"""
    def unprint(m):
        return m.translate((0, 0, -LEGACY_CAP_TOP)).rotate((180, 0, 0))

    def place(m, u, v, rot=0.0):
        return geom.move(m, geom.rot_z(rot), np.array([u, v, 0.0]))

    one = unprint(cap_1u)
    caps = [place(one, LEGACY_PITCH * col, shift + LEGACY_PITCH * row)
            for col, shift in enumerate(LEGACY_STAGGER) for row in range(LEGACY_ROWS)]
    return geom.union_all([*caps, place(unprint(cap_space), *LEGACY_SPACE)])


def main_pcb_thumb_view(p, lay, printed, out):
    # Turn the actual print around the Y axis so the view is from the key side.
    board = printed.rotate((0, 180, 0))
    mid = -p.pcb_t / 2
    holes = sum(alignment.signed_area(loop) < 0 for loop in board.slice(mid).to_polygons())
    assert holes == 4 * len(lay.keys), f"Expected four holes per key, found {holes} holes"
    im = v.sheet(
        "左メイン仮基板の親指キー",
        f"STLを板厚の中央で切り、キー側から見た図です。{len(lay.keys)}キー分の{holes}穴があります。",
    )
    draw = ImageDraw.Draw(im)
    axes = (np.array([1, 0, 0]), np.array([0, 1, 0]))
    scene = {"main_pcb": board}
    bounds = board.bounding_box()
    space, thumb = lay.key("space"), lay.key("thumb2")
    v.words(im, (395, 166), "基板全体", 27, anchor="mt")
    v.words(im, (1100, 166), "親指キーの拡大", 27, anchor="mt")
    full = (bounds[0], bounds[1], bounds[3], bounds[4])
    detail = (
        min(thumb.u, space.u) - 13, min(thumb.v, space.v) - 13,
        max(thumb.u, space.u) + 13, max(thumb.v, space.v) + 13,
    )
    for zoom, (box, limits) in enumerate((((68, 231, 723, 748), full), ((786, 231, 1417, 748), detail))):
        pixel = v.slice_scene(im, scene, np.array([0, 0, mid]), axes, box, limits, PALETTE)
        for key in (thumb, space):
            x, y = pixel((key.u, key.v))
            radius = abs(pixel((key.u + p.pcb_post_d / 2 + 0.26, key.v))[0] - x)
            draw.ellipse((x - radius, y - radius, x + radius, y + radius), outline="#f6c264", width=3)
            if key is space:
                label_x = x + radius + 6
                draw.line((x + radius, y, label_x, y, label_x, 782), fill="#aa611b", width=2)
                label = "内側 Space 1.5u"
            else:
                label_x = x
                draw.line((x, y + radius, x, 782), fill="#aa611b", width=2)
                label = "外側 1u"
            v.words(im, (label_x, 800), label, 20, anchor="mt")
        if zoom:
            # At this height, retain only the raised mark near Space, away from the other gauges.
            arrows = [
                loop for loop in board.slice(-p.pcb_t - 0.20).to_polygons()
                if np.linalg.norm(loop - (space.u, space.v), axis=1).max() < 5
            ]
            assert arrows, "No raised Space arrow in the PCB section"
            for loop in arrows:
                draw.polygon([pixel(pt) for pt in loop], fill="#f6c264")
    v.words(im, (786, 846), "基板裏の凸矢印はSpaceのスイッチとソケットを180°回す目印です。", 19)
    other_flipped = sum(key.name in p.left_flip_keys for key in lay.keys if key is not space)
    if other_flipped:
        v.words(im, (786, 875), f"ほかの{other_flipped}キーの凸矢印は省略しています。", 19)
    im.save(out / "left_main_pcb_thumb.png")


def render(p, stl, files, out, read):
    h = left_checks.pose(p, stl, files, read)
    lay = assembly.layout(p, "left")
    r, o = shell.ball_cup_frame(p, lay)
    dr, do = left_corner.dial_frame(p)
    vertical = np.array([0, 0, 1.0])
    back = geom.unit(np.array([r[0, 2], r[1, 2], 0]))
    scene = dict(h)
    scene["wire"] += h["encoder_leads"]
    scene["sockets"] = h["sockets"] + h["corner_sockets"] + h["corner_switch"]
    scene["lock_pins"] = h["lock_pins"] + h["corner_pin"] + h["saddle_pins"]

    def project(im, objects, box, eye=EYE, palette=PALETTE):
        return v.projection(im, objects, box, eye, palette)

    def listing(names):
        return [(k, scene[k]) for k in names]

    def section(im, pt, axes, box, bounds):
        return v.slice_scene(im, scene, pt, axes, box, bounds, PALETTE)

    def finish(im, name, palette=PALETTE):
        v.legend(im, palette)
        im.save(out / f"left_{name}.png")

    im = v.sheet(
        "左手の水平断面",
        "机と平行に切った3つの高さで、ホイールと基板、固定ピンの位置を比べます。",
    )
    ax = (np.array([1, 0, 0]), np.array([0, 1, 0]))
    dial_c = o + r @ (do + dr[:, 2] * p.dial_t / 2)
    for i, (label, z) in enumerate(
        (
            ("ホイールの中央", dial_c[2]),
            ("下のクリックの中央", (o + r @ [left_corner.clicks(p)[-1].u, left_corner.clicks(p)[-1].v, 0])[2]),
            ("ケースの前後ピン", p.foot_h + 3),
        )
    ):
        x = 52 + i * 480
        v.words(im, (x, 175), label, 25)
        section(
            im, np.array([51, 0, z]), ax, (x, 230, x + 442, 643), (-59, -53, 59, 53)
        )
        v.words(im, (x, 690), f"机から {z:.1f} mm", 22)
    finish(im, "section_horizontal")

    im = v.sheet(
        "左手の垂直断面",
        "ファセットの中央と上側の耳を通る2つの断面です。縦軸の真上にホイールが載ります。",
    )
    for i, (title, origin, bounds) in enumerate(
        (
            ("操作部と仮基板", o, (-34, -47, 84, 42)),
            ("上側の耳と背面支柱", o + r[:, 0] * p.cup_ear_x, (-30, -47, 78, 40)),
        )
    ):
        x = 53 + i * 727
        v.words(im, (x, 166), title, 26)
        section(im, origin, (back, vertical), (x, 225, x + 665, 700), bounds)
    finish(im, "section_vertical")

    im = v.sheet(
        "左手の組み付け",
        "分解は下の1〜6の順です（case/a/README.md の手順と同じ）。組み付けは逆の順です。",
    )
    # The two retainer pins and the board pin are parallel and all pull out towards their heads,
    # up the facet. Give them their own colours here and pull the board pin clear of the retainer.
    pins = dict(
        PALETTE,
        saddle_pins=("#3985a7", "押さえピン（2本）"),
        corner_pin=("#d1495b", "基板ピン（1本）"),
    )
    del pins["lock_pins"]
    up = r[:, 1]
    shift = {
        "plate": (0, 0, 47),
        "main_pcb": (0, 0, 21),
        "corner_pcb": r[:, 2] * 13,
        "corner_pin": r @ [16, p.corner_pin_pull, 6],
        "encoder": r[:, 2] * 5,
        "saddle": r[:, 2] * 23,
        "saddle_pins": r @ [0, 15, 23],
    }
    groups = [
        ("黒ベースとウエイト", ("foot", "weights", "battery"), (-0.8, -1.1, 1.3)),
        (
            "コーナーの背面とピン",
            ("corner_module", "corner_pcb", "encoder", "corner_pin", "saddle", "saddle_pins"),
            (-1.4, 0.9, 1.0),
        ),
        ("プレートとメイン基板", ("base", "main_pcb", "plate"), (-1.2, -0.9, 0.9)),
    ]
    draw = ImageDraw.Draw(im)
    for i, (title, names, eye) in enumerate(groups):
        x = 53 + i * 481
        v.words(im, (x, 171), title, 23)
        components = [(k, h[k].translate(shift.get(k, (0, 0, 0)))) for k in names]
        to_pixel = project(im, components, (x, 246, x + 435, 616), eye, pins)
        if "corner_pin" not in names:
            continue
        heads = [
            ("押さえピン（左）", (*left_corner.mount(p, -1), p.encoder_pin_z + 1.6), "saddle_pins"),
            ("押さえピン（右）", (*left_corner.mount(p, 1), p.encoder_pin_z + 1.6), "saddle_pins"),
            ("基板ピン", (*p.corner_pin_xy, p.corner_datum + p.pcb_t + p.card_gap + 1.6), "corner_pin"),
        ]
        tips = []
        for label, local, key in heads:
            head = o + r @ np.array(local) + shift[key]
            a, b = to_pixel([head, head + up * 10])
            colour = pins[key][0]
            draw.line((*a, *b), fill=colour, width=4)
            tip = (b - a) / np.linalg.norm(b - a)
            side = np.array([-tip[1], tip[0]])
            draw.polygon([tuple(b + tip * 10), tuple(b + side * 6), tuple(b - side * 6)], fill=colour)
            tips.append((b[0], b + tip * 10, label, colour))
        # One row of labels between the panel title and the model, left to right, each with a
        # leader line in the pin's colour down to its arrow.
        tips.sort(key=lambda row: row[0])
        for j, (_, end, label, colour) in enumerate(tips):
            cx = x + 70 + j * 150
            draw.line((cx, 228, *end), fill=colour, width=2)
            v.words(im, (cx, 206), label, 17, anchor="mt")
    v.words(im, (530, 632), "矢印はピンを引く向き（3本とも頭の向き、ファセットを上る向き）", 17)
    steps = (
        "1　前後のケースピンを抜き、ウエイトごと黒ベースを外す",
        "2　角のキャップ3個を抜く",
        "3　プレートとメイン基板をキー面に垂直に25 mm持ち上げ、メイン基板の線束コネクターを外す",
        "4　左右の爪を寄せ、モジュール一式を銀ケースの底から取り出す",
        "5　ケースの外で押さえピン2本を12 mm引き、押さえを外す",
        f"6　基板ピンを止まるまで（約{p.corner_pin_pull:g} mm）引いて内側へ32 mm抜き、コーナー基板を外す",
    )
    for j, step in enumerate(steps):
        v.words(im, (53, 662 + j * 19), step, 16)
    finish(im, "internal_exploded", pins)

    im = v.sheet(
        "左手の内部と固定部",
        "左図は銀ケースとプレートを外した状態。右図は前後のピンと上側の耳の受けです。",
    )
    project(
        im,
        listing(
            (
                "foot",
                "weights",
                "battery",
                "corner_module",
                "corner_pcb",
                "encoder",
                "wheel",
                "main_pcb",
                "wire",
            )
        ),
        (50, 183, 717, 704),
        (-0.95, -0.6, 1.1),
    )
    project(
        im,
        listing(
            ("foot", "lock_pins", "corner_module", "encoder", "saddle", "corner_pcb")
        ),
        (778, 183, 1441, 704),
        (-0.9, 0.7, 1.15),
    )
    finish(im, "internal_cutaway")

    im = v.sheet(
        "左手の配線とウエイト",
        "黄色は外径1.8 mmの線束とリードです。ウエイトは線束付近のみ切り取り表示しています。",
    )
    from . import fixtures as f

    lead_gap, side_gap = left_checks.lead_notch_gaps(h, r[:, 0])
    deck, _ = shell.frame(p, lay)
    for i, lift in enumerate((0, 25)):
        x = 55 + 720 * i
        v.words(
            im,
            (x, 161),
            "収納時" if lift == 0 else "メイン基板を25 mm持ち上げた状態",
            23,
        )
        wire = f.wire_envelope(p, lay, f.wire_path(p, lay, lift))
        bounds = wire.bounding_box()
        crop = geom.box(
            bounds[0] - 8,
            bounds[3] + 8,
            bounds[1] - 8,
            bounds[4] + 8,
            bounds[2] - 10,
            bounds[5] + 6,
        )
        obj = [(k, h[k] ^ crop) for k in ("corner_pcb", "encoder", "saddle", "weights")]
        obj += [
            ("main_pcb", h["main_pcb"].translate(deck[:, 2] * lift) ^ crop),
            ("wire", wire),
            ("wire", h["encoder_leads"] ^ crop),
        ]
        project(
            im,
            [(k, m) for k, m in obj if not m.is_empty()],
            (x, 219, x + (480 if lift else 662), 682),
            (1.2, 0.7, -0.88),
        )
        v.words(
            im,
            (x, 713),
            "線束はガイドの内側に収納します。"
            if not lift
            else "ガイドから線束を解くと、コネクタを手で外せます。",
            19,
        )
    # Section through the lead at the closed end of the retainer notch.
    local_wire = left_corner.encoder_leads(p)[1]
    vertices = local_wire.to_mesh().vert_properties[:, :3]
    x0, y0 = left_corner.rig(p)
    notch_y = y0 - 3.0 - p.dial_register_drop
    target = np.array([x0 + p.encoder_lead_x, notch_y - lead_gap])
    closest = vertices[np.linalg.norm(vertices[:, :2] - target, axis=1).argmin()]
    origin = o + r @ closest
    v.words(im, (1261, 290), "切欠きの断面", 21)
    v.slice_scene(
        im,
        {"wire": h["encoder_leads"], "saddle": h["saddle"]},
        origin,
        (r[:, 0], r[:, 1]),
        (1262, 353, 1445, 531),
        (-2.25, -2.4, 2.25, 2.1),
        PALETTE,
    )
    v.words(im, (1250, 554), f"設計位置　{lead_gap:.3f} mm", 18)
    v.words(im, (1250, 584), f"横遊び端　{side_gap:.3f} mm", 18)
    finish(im, "wiring_weights")

    im = v.sheet(
        "左手の試刷り部品と造形面",
        "図の下が造形面です。固定ピンはケース前後に2本、コーナー基板に1本、小基板の押さえに2本使います。",
    )
    prints = [
        ("left_corner_module", "corner_module", "モジュール・表を下"),
        ("left_wheel", "wheel", "ダイヤル・円盤を平置き"),
        ("left_encoder_mock", "encoder", "縦軸・小基板を下"),
        ("left_corner_pcb_mock", "corner_pcb", "コーナー基板・キー面を下"),
        ("left_encoder_retainer", "saddle", "押さえ・背面を下"),
        ("left_plate", "plate", "プレート・下面を下"),
        ("left_main_pcb_mock", "main_pcb", "メイン基板・キー面を下"),
        ("left_foot", "foot", "黒ベース・底を下"),
        ("right_lock_pin", "lock_pins", "固定ピン・平面を下"),
    ]
    for i, (name, k, label) in enumerate(prints):
        x, y = 53 + (i % 5) * 287, 162 + (i // 5) * 355
        v.words(im, (x, y), label, 19)
        project(
            im, [(k, read(stl / files[name])[1])], (x + 8, y + 42, x + 258, y + 238)
        )
        v.words(im, (x, y + 255), name + ".stl", 16)
    im.save(out / "left_print_fixtures.png")
    main_pcb_thumb_view(p, lay, read(stl / files["left_main_pcb_mock"])[1], out)

    im = v.sheet(
        "左手の旧版と35°コーナー",
        f"左はA-5.3.3のプレート上に置いたホイール。右は{MODEL.removesuffix('-35deg')}で、ケース手前の角に1.75uのクリック2段、音声入力キー、ダイヤルをまとめています。",
    )
    legacy = {}
    folder = workdir.scratch("reference", LEGACY)
    folder.mkdir(parents=True, exist_ok=True)

    def legacy_stl(name):
        path = folder / f"{name}.stl"
        with path.open("wb") as fp:
            subprocess.run(
                ["git", "show", f"{LEGACY}:case/a/stl/{path.name}"],
                stdout=fp,
                check=True,
                cwd=Path(__file__).parent,
            )
        return read(path)[1]

    for k in ("base", "foot", "plate", "wheel"):
        m = legacy_stl(f"left_{k}")
        if k == "plate":
            m = shell.to_world(p, lay, m.translate((0, 0, p.bottom)))
        if k == "base":
            m = m.translate((0, 0, p.foot_h))
        if k == "wheel":
            pos = (
                p.wheel_u1 - p.wheel_len / 2 - p.wheel_pad - p.wheel_play,
                p.wheel_v,
                wheel_axis_w(p),
            )
            m = shell.to_world(
                p,
                lay,
                m.translate((0, 0, -p.wheel_len / 2)).rotate((0, 90, 0)).translate(pos),
            )
        legacy[k] = m
    k = _voice_key(p, lay.alphas)
    legacy["voice_cap"] = shell.to_world(
        p, lay, parts.place_on_key(p, k, parts.keycap(p, k))
    )
    legacy["click_caps"] = shell.to_world(
        p, lay, legacy_caps(legacy_stl("keycap_1u"), legacy_stl("keycap_space"))
    )
    new = listing(
        ("foot", "base", "plate", "wheel", "corner_module", "click_caps", "voice_cap")
    )
    new.append(("click_caps", h["caps"]))
    for i, (title, objects) in enumerate(
        (("A-5.3.3", list(legacy.items())), (MODEL.removesuffix("-35deg"), new))
    ):
        x = 53 + 727 * i
        v.words(im, (x, 169), title, 25)
        project(im, objects, (x, 219, x + 663, 716), (0.15, -1.15, 1.8))
    # この図では文字キーと親指キーもクリックキーと同じ色で描く。
    finish(im, "comparison", dict(PALETTE, click_caps=(PALETTE["click_caps"][0], "文字・親指・クリックキー")))
