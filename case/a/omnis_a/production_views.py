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
        from . import harness
        h["rear_wire"]=harness.rear(p,lay)
        if not left:
            hand = "右手（実物は図を左右反転）"
        jobs = fasteners.joints(p, lay)
        h.update(screws=geom.union_all(j.screw() for j in jobs),
                 inserts=geom.union_all(j.brass(p) for j in jobs))
        deck, origin = shell.frame(p, lay)
        upper = shell.to_world(p,lay,geom.box(-130,130,-120,120,p.backing_t-p.seat_t,35))
        h["backing"] = h["plate"] - upper
        h["plate"] ^= upper
        if left:
            face, hub = shell.ball_cup_frame(p, lay)
            # Include the silver receiving pads with the two frame screws.
            window = geom.move(geom.box(-18,18,-40,-29,0.,13.1),face,hub)
            h["frame"] = h["base"] ^ window
            palette["frame"] = ("#9daec4", "窓枠の受け台")
        else:
            rot, pivot = fixtures.optical_frame(p)
            local, q = fasteners.optical_mount(p)
            face, hub = rot @ local, pivot + rot @ q

        def save(im, name, keys):
            if name in ("section_horizontal", "section_vertical", "internal_cutaway"):
                # Only include colours actually visible after clipping.
                colours = {colour for count,colour in im.crop((40,200,1460,755)).getcolors(65536)}
                keys = [k for k,(colour,_) in palette.items()
                        if tuple(bytes.fromhex(colour[1:])) in colours]
            v.legend(im, {k: label for k, label in palette.items() if k in keys})
            im.save(out / (prefix + name + ".png"))

        def caption(x, title):
            v.words(im, (x, 160), title, 23, anchor="mt")

        def explode(col, title, axis, offsets, groups, eye):
            # Move parts, inserts and screws parallel to their true assembly axes.
            x = 278 + 472 * col
            caption(x, title)
            scene, lines = [], []
            for k, d in offsets.items():
                scene.append((k, h[k].translate(axis * d)))
                shown.add(k)
            for j in jobs:
                if j.group not in groups:
                    continue
                gap = groups[j.group]
                d = j.rotation[:, 2]
                scene += [("screws", j.screw().translate(d * gap)),
                          ("inserts", j.brass(p).translate(d * 5))]
                lines.append([j.origin, j.origin + d * (gap + j.grip)])
            px = v.projection(im, scene, (x-214, 218, x+214, 730), eye, palette)
            for line in lines:
                v.dash(im, *px(line), "#c8812c")

        im = v.sheet(hand + "の分解図", "破線はネジの軸です。左から順に、各ユニットを取り付ける向きに分けて示します。図ごとに縮尺が異なります。")
        shown = {"screws", "inserts"}
        explode(0, "プレートとメイン基板", -deck[:, 2],
                {"plate": 0, "backing": 17, "main_pcb": 39, "sockets": 39},
                {"主基板": 62, "プレート": 62}, deck @ [.50, -.87, -.16])
        if left:
            explode(1, "コーナーの基板と押さえ", face[:, 2],
                    {"corner_module": 0, "frame": 0, "corner_pcb": 15, "encoder": 15, "saddle": 29,
                     "washer": 29, "clamps": 29}, {"押さえ": 60, "コーナー基板": 60,
                    "ファセット": 60}, face @ [.74, .67, .22])
        else:
            h["rail"] = h["foot"] ^ geom.move(geom.box(-16,16,-12,9,0,9), face, hub)
            palette["rail"] = ("#536987", "光学基板の受け")
            explode(1, "光学基板とレンズ受け", -face[:, 2],
                    {"rail": 0, "ball_pcb": 16, "sensor_chip": 16}, {"光学": 30}, face @ [.95, .3, -.46])
        explode(2, "銀ケースと黒ベース", np.array([0, 0, -1.]),
                {"base": 0, "foot": 36, "rear_pcb": 36}, {"底面": 64}, (.7, -1, -.26))
        save(im, "internal_exploded", shown)

        # The clipped support already belongs to the full case in sections.
        section = {k:m for k,m in h.items() if k not in ("rail", "frame")}
        xyz = np.eye(3)
        full = ["base", "foot", "plate", "backing", "main_pcb", "screws", "inserts", "sockets", "switch_lower",
                "weights", "battery", "rear_pcb"]
        front = (["corner_module", "corner_pcb", "encoder", "saddle", "wheel", "washer", "clamps"]
                 if left else ["ball", "ball_cup", "ball_pcb", "sensor_chip"])
        im = v.sheet(hand + "の縦断面", "プレートの上面を 0 mm とし、メイン基板の上面を −2.20 mm にそろえました。基板の厚さは 1.60 mm です。")
        caption(380, "底面のネジと壁につながるボス")
        caption(1110, "プレート裏のインサートと基板")
        x, y = p.base_screws[0]
        v.slice_scene(im, section, np.array([x, 0., 0.]), (xyz[1], xyz[2]), (50, 212, 708, 724),
                      (y-11, -2, y+16, 19), palette)
        x, y = p.plate_screws[2]
        v.slice_scene(im, {k: h[k] for k in ("plate","backing","main_pcb","screws","inserts","switch_lower","sockets")}, origin+deck[:, 1]*y, (deck[:, 0], deck[:, 2]),
                      (773, 212, 1449, 724), (x-13, -10, x+13, 9), palette)
        save(im, "section_vertical", full)
        im = v.sheet(hand + "の横断面", "背面側を上にして、机と平行に切りました。左右の図は共通の設計座標で示しています。")
        caption(380, "銀ケースと黒ベースの合わせ目")
        caption(1110, "背面基板と電池ボックス")
        for i, z in enumerate((p.foot_h+.5, p.rear_origin[2]+p.pcb_t/2)):
            v.slice_scene(im, section, xyz[2]*z, xyz[:2], (50+710*i, 215, 735+710*i, 733),
                          (-4, -53, 114, 49), palette)
        save(im, "section_horizontal", full + front)
        im = v.sheet(hand + "の内部", "左図は組み立てた状態の断面です。右図は操作部の基板に沿って切った拡大図です。")
        caption(380, "縦断面")
        caption(1110, "エンコーダーと押さえ" if left else "レンズ端の抜け止め（光軸から 6 mm）")
        v.slice_scene(im, section, xyz[1]*p.ball_y, (xyz[0], xyz[2]), (50, 210, 718, 735),
                      (-5, -4, 115, 88), palette)
        closeup = {k: h[k] for k in front + ["base", "foot"]}
        v.slice_scene(im, closeup, hub + face[:, 0]*(p.dial_x if left else 6.0),
                      (face[:, 1], face[:, 2]), (775, 210, 1445, 735),
                      (0, -5, 36, 24) if left else (-15, -10, 15, 12), palette)
        save(im, "internal_cutaway", full + front + ["voice_cap","click_caps"])
        for name, title, sub, choices in [
            ("wiring_weights", "の配線とウエイト", "基板から引き出す配線と、電池ボックスのラグの向きを示しています。",
             [("黒ベースを上から見る", ["foot", "battery", "rear_pcb", "weights", "rear_wire", "wire"], [.03,-.12,1.]),
              ("メイン基板の部品面", ["main_pcb", "sockets", "rear_wire", "wire"], deck @ [.04, -.24, -1])]),
            ("print_fixtures", "の基板受け", "左図は操作部の内側です。右図は USB-C と電源スイッチを載せる共通基板の分解図です。",
             [("コーナーの裏側" if left else "光学基板の受け", front + ["frame"] if left else ["foot","ball_pcb","sensor_chip"],
               face @ [.25,-.35,1.] if left else [.5,1.,.54]),
              ("背面基板と位置決めピン", ["rear_pcb","foot"], [.4, 1., .6])]),
            ("comparison" if left else "retention_comparison", "の締結部", "左図は組立前の受け座です。右図は基板を固定した状態です。",
             [("圧入する側", ["corner_module","frame"] if left else ["foot"], [.4, .9, .6]),
              ("ネジ止めした状態", ["corner_module","corner_pcb","washer","saddle","clamps","encoder","frame"] if left
               else ["foot","ball_pcb","sensor_chip"], [.4,.9,.6])])]:
            im = v.sheet(hand + title, sub)
            shown = set()
            for i, (label, keys, eye) in enumerate(choices):
                caption(380+730*i, label)
                scene = []
                focus = name.endswith("comparison") or (name=="print_fixtures" and not i)
                rear = name=="print_fixtures" and i
                if rear:
                    clip = geom.box(28,72,25,48,1,22)
                elif focus and not left:
                    clip = geom.move(geom.box(-19,19,-19,16,-14,12), face, hub)
                else:
                    clip = None
                if focus:
                    eye = face @ ([.28, -.32, 1.] if left else [.46, .3, -1.])
                for k in keys:
                    m = h[k] if clip is None else h[k] ^ clip
                    if rear and k == "rear_pcb":
                        m = m.translate((0, 0, 13))
                    if not m.is_empty():
                        scene.append((k, m))
                        shown.add(k)
                lines = []
                for j in jobs:
                    if (rear and j.group=="背面") or (focus and j.group in
                            ("光学", "押さえ", "ファセット", "コーナー基板")):
                        scene.append(("inserts", j.brass(p).translate((0, 0, 6 if rear else 0))))
                        shown.add("inserts")
                        if i or name=="print_fixtures":
                            scene.append(("screws", j.screw().translate((0, 0, 26 if rear else 0))))
                            if rear:
                                lines.append([j.origin, j.origin + [0, 0, 26]])
                            shown.add("screws")
                px = v.projection(im, scene, (57+714*i,218,725+714*i,739), eye, palette)
                for line in lines:
                    v.dash(im, *px(line), "#c8812c")
            save(im, name, shown)
