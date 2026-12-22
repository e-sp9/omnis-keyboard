"""Assembly sheets in the same common (pre-reflection) frame as the STL checks."""

import numpy as np

from . import assembly, fasteners, fixture_checks, fixtures, geom, left_checks, left_views, shell
from . import section_views as v


def render(p, stl, files, out, read):
    for side, pose in (("left", left_checks.pose), ("right", fixture_checks.pose_parts)):
        lay = assembly.layout(p, side)
        h = pose(p, stl, files, read)
        left = side == "left"
        if left:
            left_views.main_pcb_thumb_view(p, lay, read(stl / files["left_main_pcb_mock"])[1], out)
        prefix, hand = ("left_", "左手") if left else ("", "右手")
        palette = v.COLOURS | (left_views.PALETTE if left else {})
        from . import battery, battery_wires, harness

        slider = read(stl / files["rear_switch_slider"])[1]
        slider = slider.rotate((180, 0, 0)).translate((p.switch_x, 0, 6.85))
        h["slider"] = geom.move(slider, *fasteners.rear_frame(p, lay))
        h["rear_wire"] = harness.rear(p, lay)
        leads = {k: wire for k, wire, _ in battery_wires.leads(p, lay)}
        h["vbatt"] = leads["fuse_in"] + leads["fuse_out"]
        h["batn"] = leads["minus_out"]
        h["lug"] = battery.lug(side)
        h["holder"] = battery.roof() + battery.leaf() + battery.lid()
        h["contact"] = geom.union_all(battery.contacts().values()) + battery.screws()
        palette["lug"] = ("#41b5e5", "電池用小基板")
        palette["holder"] = ("#9f784a", "電池受け・板ばね・蓋")
        palette["contact"] = ("#72706a", "電池端子・ネジ")
        palette["batn"] = ("#853e9d", "電池線（−）")
        palette["vbatt"] = ("#b93949", "電池線（＋）")
        if not left:
            hand = "右手（実物は図を左右反転）"
        jobs = fasteners.joints(p, lay)
        h.update(
            screws=geom.union_all(j.screw() for j in jobs), inserts=geom.union_all(j.brass(p) for j in jobs)
        )
        deck, origin = shell.frame(p, lay)
        if left:
            face, hub = shell.ball_cup_frame(p, lay)
            # Include the silver receiving pads with the two frame screws.
            window = geom.move(geom.box(-18, 18, -40, -29, 0.0, 13.1), face, hub)
            h["frame"] = h["base"] ^ window
            palette["frame"] = ("#9daec4", "窓枠の受け台")
        else:
            rot, pivot = fixtures.optical_frame(p)
            local, q = fasteners.optical_mount(p)
            face, hub = rot @ local, pivot + rot @ q

        def save(im, name, keys):
            if name in ("section_horizontal", "internal_cutaway"):
                # Only include colours actually visible after clipping.
                colours = {colour for count, colour in im.crop((40, 200, 1460, 755)).getcolors(65536)}
                keys = [
                    k for k, (colour, _) in palette.items() if tuple(bytes.fromhex(colour[1:])) in colours
                ]
            v.legend(im, {k: label for k, label in palette.items() if k in keys})
            im.save(out / (prefix + name + ".png"))

        def caption(x, title):
            v.words(im, (x, 160), title, 23, anchor="mt")

        # Show the physical hand, including the half-turn of the same
        # face-up board. Project the copper onto the component face.
        orientation = "左手　J1は左手前、J2は右奥" if left else "右手　左手から180°回し、J1は右奥、J2は左手前"
        im = v.sheet("電池用小基板と配線", "背面を奥にして黒ベースを内側から見た図です。小基板の部品面を上にし、正極端子をJ1に、主基板へ向かう線をJ2につなぎます。")
        palette["terminal"] = ("#98958c", "電池端子")
        palette["pads"] = ("#f7cc64", "J1・J2のパッド")
        palette["fuse"] = ("#486444", "ヒューズ")
        h["terminal"] = geom.union_all(battery.contacts().values())
        h["fuse"] = h["lug"] ^ geom.box(15, 24, 32, 39, 7.4, 9)
        h["lug"] -= h["fuse"]
        h["pads"] = geom.union_all(
            geom.prism(geom.rect(*battery.lug_xy(side, ref), w, d), 7.4, 7.435)
            for ref, w, d in (("J1", 3.0, 3.0), ("J2", 2.0, 1.35))
        )
        keys = ["foot", "lug", "terminal", "vbatt", "batn", "pads", "fuse"]
        shown = set()
        for j, (y, label) in enumerate(((35, orientation), (-30, "負極線を案内する壁"))):
            mid = 380 + 730*j
            caption(mid, label)
            clip = geom.box(9, 27 if not j else 38, y-8, y+8, 4.7, 14)
            scene = []
            for k in keys:
                part = h[k] ^ clip
                if not part.is_empty():
                    scene.append((k, part if left else part.mirror((1, 0, 0))))
            eye = (0, -.18, 1) if not j else (0, -.55, 1)
            v.projection(im, scene, (mid-326, 220, mid+326, 738), eye, palette, shown)
        save(im, "battery_wiring", shown)
        h["lug"] += h["fuse"]

        def explode(col, title, axis, offsets, groups, eye):
            # Move parts, inserts and screws parallel to their true assembly axes.
            x = 278 + 472 * col
            caption(x, title)
            scene, lines = [], []
            for k, d in offsets.items():
                label = {"corner_sockets": "sockets", "encoder_leads": "wire"}.get(k, k)
                scene.append((label, h[k].translate(axis * d)))
            for j in jobs:
                if j.group == "エンコーダー基板" and "saddle" in offsets:
                    move = axis * offsets["saddle"]
                    scene += [("screws", j.screw().translate(move)), ("inserts", j.brass(p).translate(move))]
                if j.group not in groups:
                    continue
                gap = groups[j.group]
                d = j.rotation[:, 2]
                scene += [("screws", j.screw().translate(d * gap)), ("inserts", j.brass(p).translate(d * 5))]
                lines.append([j.origin, j.origin + d * (gap + j.grip)])
            px = v.projection(im, scene, (x - 214, 218, x + 214, 730), eye, palette, shown)
            for line in lines:
                v.dash(im, *px(line), "#c8812c")

        im = v.sheet(
            hand + "の分解図",
            "破線はネジの軸です。左から順に、各ユニットを取り付ける向きに分けて示します。図ごとに縮尺が異なります。",
        )
        shown = set()
        explode(
            0,
            "プレートとメイン基板",
            -deck[:, 2],
            {"plate": 0, "keys": 17, "main_pcb": 39, "sockets": 39},
            {"主基板": 62, "プレート": 62},
            deck @ [0.50, -0.87, -0.16],
        )
        if left:
            explode(
                1,
                "基板2枚と押さえを一緒に外す",
                face[:, 2],
                {
                    "control_frame": -20,
                    "corner_module": 0,
                    "frame": 0,
                    "corner_pcb": 32,
                    "corner_sockets": 32,
                    "encoder": 32,
                    "encoder_leads": 32,
                    "wheel": 32,
                    "saddle": 32,
                    "washer": 46,
                    "clamps": 46,
                },
                {"押さえ": 60, "コーナー基板": 60, "ファセット": 60},
                face @ [0.74, 0.67, 0.22],
            )
        else:
            h["rail"] = h["foot"] ^ geom.move(geom.box(-16, 16, -12, 9, 0, 9), face, hub)
            palette["rail"] = ("#536987", "光学基板の受け")
            explode(
                1,
                "光学基板とレンズ受け",
                -face[:, 2],
                {"rail": 0, "ball_pcb": 16, "sensor_chip": 16},
                {"光学": 30},
                face @ [0.95, 0.3, -0.46],
            )
        explode(
            2,
            "銀ケースと黒ベース",
            np.array([0, 0, -1.0]),
            {"base": 0, "foot": 36, "rear_pcb": 36, "slider": 36},
            {"底面": 64},
            (0.7, -1, -0.26),
        )
        save(im, "internal_exploded", shown)

        # The clipped support already belongs to the full case in sections.
        section = {k: m for k, m in h.items() if k not in ("rail", "frame")}
        xyz = np.eye(3)
        full = [
            "base",
            "foot",
            "plate",
            "keys",
            "main_pcb",
            "screws",
            "inserts",
            "sockets",
            "switch_lower",
            "weights",
            "battery", "holder", "lug", "contact", "vbatt", "batn",
            "rear_pcb", "slider",
        ]
        front = (
            ["control_frame", "corner_module", "corner_pcb", "encoder", "saddle", "wheel", "washer", "clamps"]
            if left
            else ["ball", "ball_bezel", "ball_cup", "ball_pcb", "sensor_chip"]
        )
        im = v.sheet(
            hand + "の縦断面",
            "基板上面はプレート上面から 2.20 mm 下です。中段は高い側の外縁、下段は背面基板の断面です。",
        )
        xyz = np.eye(3)
        from .interfaces import plate_lock, register_gap

        play = register_gap(p, lay, h)
        caption(270, "底面のネジと内壁のボス")
        caption(750, "プレートとメイン基板の締結")
        caption(1230, f"段付きキーの引っ込み {play[:, 4].min():.2f} mm")
        x, y = p.base_screws[0]
        v.slice_scene(
            im, section, xyz[0] * x, (xyz[1], xyz[2]), (55, 201, 485, 434), (y - 16, -2, y + 16, 16), palette
        )
        x, y = p.plate_screws[2]
        axes = (deck[:, 0], deck[:, 2])

        def cut(y, box, bounds, visible=full):
            return v.slice_scene(
                im,
                {k: h[k] for k in visible if k != "switch_lower"},
                origin + deck[:, 1] * y,
                axes,
                box,
                bounds,
                palette,
            )

        cut(y, (535, 201, 965, 434), (x - 15, -9, x + 15, 7))
        x, y = p.plate_locators[0]
        cut(y, (1015, 201, 1445, 394), (x - 5, -4.1, x + 5, .35), ("plate", "main_pcb", "keys"))
        v.words(im, (1230, 404), f"くぼみの周壁は最小 {play[:, 3].min():.2f} mm", 19, anchor="mt")

        rise, _, width, depth, _, _ = plate_lock(p, lay, h)[0]
        v.words(
            im,
            (380, 456),
            f"舌片の幅 {width:.1f} mm、掛かり {depth:.2f} mm、浮き {rise:.2f} mm",
            20,
            anchor="mt",
        )
        v.words(im, (1110, 456), "基板の下から高い側の内壁へ続くリブ", 20, anchor="mt")
        cut(p.tongues[0], (55, 503, 710, 752), (73.2, -3.65, 83.4, 2.4))
        cut(p.supports(side)[2][1], (777, 503, 1440, 752), (58, -26, 94, 3))
        # Keep the existing joint details and add two matched rear sections.
        from PIL import Image

        taller = Image.new("RGB", (im.width, 1260), v.BG)
        taller.paste(im)
        im = taller
        frame, datum = fasteners.rear_frame(p, lay)
        installed = v.rear_section(section, p, frame, datum)
        for i, (u, label) in enumerate(
            ((0, "USB-C の張り出し 1.30 mm"), (p.switch_x, "電源スイッチとスライダー"))
        ):
            v.words(im, (270 + 480 * i, 766), label, 22, anchor="mt")
            v.slice_scene(
                im,
                installed,
                datum + frame[:, 0] * u,
                (xyz[1], xyz[2]),
                (55 + i * 480, 810, 485 + i * 480, 1084),
                (-11, -2, 6, 10),
                palette,
            )
        v.words(im, (1230, 766), "上から見たフォークと突起", 22, anchor="mt")
        v.slice_scene(
            im,
            installed,
            datum + frame @ [p.switch_x, 0, 6],
            (xyz[0], xyz[1]),
            (1015, 810, 1445, 1084),
            (-6, -5, 6, 2.7),
            palette,
        )
        visible = {colour for _, colour in im.crop((40, 200, 1460, 1090)).getcolors(65536)}
        v.legend(im, {k: item for k, item in palette.items()
                      if tuple(bytes.fromhex(item[0][1:])) in visible}, y0=1120)
        im.save(out / (prefix + "section_vertical.png"))

        im = v.sheet(
            hand + "の電池交換",
            "蓋を外し、電池を負極側へ少し寄せます。負極側を押して正極側を起こし、つまんで取り出します。",
        )
        palette["cell"] = ("#4169b1", "単三電池")
        palette["straight"] = ("#783c84", "出口の直線部")
        caption(380, "負極側を押すと正極側が起きる")
        caption(1110, "背面基板の出口と曲げ（閉じた状態）")
        keys = ["foot", "holder", "contact", "rear_pcb", "slider", "weights"]
        scene = [("foot", h["foot"]), ("holder", battery.roof() + battery.leaf()),
                 ("contact", h["contact"]),
                 ("cell", battery.place(battery.cell(14.5, 50.5), 14.5, 50.5, battery.A))]
        crop = geom.box(0, 45, -39, 42, -28, 23)
        v.projection(im, [(k, (m ^ crop).rotate((180, 0, 0)).rotate((0, 0, 90))) for k, m in scene],
                     (62, 214, 709, 744), (0, -.82, 1), palette)
        clip = geom.box(27, 76, 11, 41, 0, 34)
        scene = [(k, h[k] ^ clip) for k in ("rear_pcb", "slider", "weights", "foot")]
        for idx in (1, 2):
            path = harness.path(p, lay, idx)
            take = np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1)).searchsorted(19.0) + 2
            scene.append(("rear_wire", fixtures.cable_tube(path[:take], harness.DIAMETERS[idx])))
            scene.append(("straight", fixtures.cable_tube(path[:9], harness.DIAMETERS[idx] + 0.20)))
        v.projection(im, scene, (785, 228, 1430, 700), (0.28, 0.52, 1), palette)
        v.words(im, (1110, 723), f"両端の直線部は各 {harness.STRAIGHT:.2f} mm", 20, anchor="mt")
        save(im, "service", keys + ["rear_wire", "cell", "straight"])
        im = v.sheet(
            hand + "の横断面",
            "背面側を上にして、机と平行に切りました。左右の図は共通の設計座標で示しています。",
        )
        caption(380, "銀ケースと黒ベースの合わせ目")
        caption(1110, "背面基板と電池室")
        for i, z in enumerate((p.foot_h + 0.5, p.rear_origin[2] + p.pcb_t / 2)):
            v.slice_scene(
                im,
                section,
                xyz[2] * z,
                xyz[:2],
                (50 + 710 * i, 215, 735 + 710 * i, 733),
                (-4, -53, 114, 49),
                palette,
            )
        save(im, "section_horizontal", full + front)
        im = v.sheet(
            hand + "の内部", "左図は組み立てた状態の断面です。右図は操作部の基板に沿って切った拡大図です。"
        )
        caption(380, "縦断面")
        caption(1110, "エンコーダーと押さえ" if left else "レンズ受けの段（光軸から 7 mm）")
        v.slice_scene(
            im, section, xyz[1] * p.ball_y, (xyz[0], xyz[2]), (50, 210, 718, 735), (-5, -4, 115, 88), palette
        )
        closeup = {k: h[k] for k in front + ["base", "foot"]}
        v.slice_scene(
            im,
            closeup,
            hub + face[:, 0] * (p.dial_x if left else 7.0),
            (face[:, 1], face[:, 2]),
            (775, 210, 1445, 735),
            (0, -5, 36, 24) if left else (-15, -10, 15, 12),
            palette,
        )
        save(im, "internal_cutaway", full + front + ["voice_cap", "click_caps"])
        for name, title, sub, choices in [
            (
                "wiring_weights",
                "の配線とウエイト",
                "基板から引き出す配線と、電池用小基板の位置を示しています。",
                [
                    (
                        "黒ベースを上から見る",
                        ["foot", "battery", "rear_pcb", "slider", "weights", "rear_wire", "wire", "vbatt", "batn", "lug", "holder", "contact"],
                        [0.03, -0.12, 1.0],
                    ),
                    (
                        "メイン基板の部品面",
                        ["main_pcb", "sockets", "rear_wire", "wire", "vbatt", "batn"],
                        deck @ [0.04, -0.24, -1],
                    ),
                ],
            ),
            (
                "print_fixtures",
                "の基板受け",
                "左図は操作部の内側です。右図は USB-C と電源スイッチを載せる共通基板の分解図です。",
                [
                    (
                        "コーナーの裏側" if left else "光学基板の受け",
                        front + ["frame"] if left else ["foot", "ball_pcb", "sensor_chip"],
                        face @ [0.25, -0.35, 1.0] if left else [0.5, 1.0, 0.54],
                    ),
                    ("背面基板と位置決めピン", ["rear_pcb", "slider", "foot"], [0.4, 1.0, 0.6]),
                ],
            ),
            (
                "comparison" if left else "retention_comparison",
                "の締結部",
                "左図は組立前の受け座です。右図は基板を固定した状態です。",
                [
                    ("圧入する側", ["corner_module", "frame"] if left else ["foot"], [0.4, 0.9, 0.6]),
                    (
                        "ネジ止めした状態",
                        ["corner_module", "corner_pcb", "washer", "saddle", "clamps", "encoder", "frame"]
                        if left
                        else ["foot", "ball_pcb", "sensor_chip"],
                        [0.4, 0.9, 0.6],
                    ),
                ],
            ),
        ]:
            physical_right = name == "wiring_weights" and not left
            im = v.sheet(("右手" if physical_right else hand) + title, sub)
            shown = set()
            for i, (label, keys, eye) in enumerate(choices):
                caption(380 + 730 * i, label)
                scene = []
                focus = name.endswith("comparison") or (name == "print_fixtures" and not i)
                rear = name == "print_fixtures" and i
                if rear:
                    clip = geom.box(28, 72, 25, 48, 1, 22)
                elif focus and not left:
                    clip = geom.move(geom.box(-19, 19, -19, 16, -14, 12), face, hub)
                else:
                    clip = None
                if focus:
                    eye = face @ ([0.28, -0.32, 1.0] if left else [0.46, 0.3, -1.0])
                for k in keys:
                    m = h[k] if clip is None else h[k] ^ clip
                    if name == "wiring_weights" and i and k == "vbatt":
                        # Only the lead from J2 reaches the main board.
                        m = leads["fuse_out"]
                    if rear and k == "rear_pcb":
                        m = m.translate((0, 0, 13))
                    if not m.is_empty():
                        scene.append((k, m))
                        lines = []
                for j in jobs:
                    if (rear and j.group == "背面") or (
                        focus and j.group in ("光学", "押さえ", "ファセット", "コーナー基板")
                    ) or (
                        "encoder" in keys and j.group == "エンコーダー基板"
                    ):
                        scene.append(("inserts", j.brass(p).translate((0, 0, 6 if rear else 0))))
                        shown.add("inserts")
                        if i or name == "print_fixtures":
                            scene.append(("screws", j.screw().translate((0, 0, 26 if rear else 0))))
                            if rear:
                                lines.append([j.origin, j.origin + [0, 0, 26]])
                            shown.add("screws")
                if physical_right:
                    scene = [(k, m.mirror((1, 0, 0))) for k, m in scene]
                    eye = np.asarray(eye) * [-1, 1, 1]
                px = v.projection(im, scene, (57 + 714 * i, 218, 725 + 714 * i, 739), eye, palette, shown)
                for line in lines:
                    v.dash(im, *px(line), "#c8812c")
            save(im, name, shown)
