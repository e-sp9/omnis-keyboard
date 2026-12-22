"""D-056 sheets of the left encoder: before and after, a section through the ear screws, and the assembly order."""

import numpy as np
from PIL import Image

from . import assembly, fasteners, geom, left_checks, shell, left_corner as c
from . import section_views as v
from .left_views import PALETTE
from .params import MODEL

# Mitsuba materials of render.py for the comparison.
MATERIAL = {"encoder": "switch", "saddle": "pad", "wheel": "wheel", "ear_screws": "case", "bar_screws": "case"}
SECTION = {
    "corner_module": PALETTE["corner_module"], "saddle": PALETTE["saddle"], "corner_pcb": PALETTE["corner_pcb"],
    "encoder": ("#a16a45", "エンコーダー小基板（模型）"), "wheel": PALETTE["wheel"],
    "ear_inserts": ("#c9a227", "インサート（M2）"), "ear_screws": ("#6f7c88", "M2×5（耳）"),
    "bar_screws": ("#9aa7b2", "M2×12（押さえ）"),
}


def render(p, stl, files, before, read, shoot, spp):
    """Return {file name: image}. `before` holds the STLs of A-5.7.7-35deg (main cb372be)."""
    lay = assembly.layout(p, "left")
    h = left_checks.pose(p, stl, files, read)
    # The older set was built by older code; read its STLs directly with the same placements.
    r, o = shell.ball_cup_frame(p, lay)
    re, oe = c.encoder_transform(p)
    card_r, card_o = r @ re, r @ oe + o  # card frame to world
    old = {
        "encoder": geom.move(read(before / "left_encoder_mock.stl")[1], card_r, card_o),
        "saddle": geom.move(c.saddle_print(p, read(before / "left_encoder_retainer.stl")[1]), r, o),
        "wheel": geom.move(geom.move(c.dial_print(p, read(before / "left_wheel.stl")[1]), *c.dial_frame(p)), r, o),
    }
    jobs = fasteners.joints(p, lay)
    ears = [j for j in jobs if j.group == "エンコーダー基板"]
    bars = [j for j in jobs if j.group == "押さえ"]
    h.update(ear_screws=geom.union_all(j.screw() for j in ears), ear_inserts=geom.union_all(j.brass(p) for j in ears),
             bar_screws=geom.union_all(j.screw() for j in bars))
    old["bar_screws"] = h["bar_screws"]
    out = {}

    # 1. Mitsuba, the module taken away, from above the back of the card.
    eye, target = card_r @ [6.0, -34.0, 74.0] + card_o, card_r @ [0.0, -5.5, 1.0] + card_o
    sheet = Image.new("RGB", (1840, 860), v.BG)
    v.words(sheet, (40, 22), "左エンコーダー小基板の固定（操作モジュールを外し、小基板の後ろ上から見た図）", 34)
    for i, (body, label, keys) in enumerate((
            (old, "A-5.7.7-35deg（main cb372be）", ("encoder", "saddle", "wheel", "bar_screws")),
            (h, MODEL, ("encoder", "saddle", "wheel", "bar_screws", "ear_screws")))):
        items = [(k, MATERIAL[k], body[k]) for k in keys]
        image = shoot(items, eye, target, (900, 700), spp, fov=30.0, up=tuple(card_r[:, 2]), exposure=1.15)
        sheet.paste(image, (20 + 920 * i, 130))
        v.words(sheet, (470 + 920 * i, 86), label, 28, anchor="mt")
    v.words(sheet, (40, 838), "橙：エンコーダー押さえ　黒：小基板（模型）とダイヤル　金属色：M2 ネジ。"
            "右は小基板の耳を M2×5 の2本で押さえのボスに締める", 20)
    out["left_encoder_ears_compare.jpg"] = sheet

    # 2. Sections through one screw (front to back) and through both screws (side to side).
    im = v.sheet("耳のネジ・ボス・インサートの断面",
                 "左はネジ穴の中心を通る前後の断面（x = +10.50）、右は2本のネジを通る左右の断面（y = −8.00）。座標は小基板の E 座標。")
    xs, ys, zs = card_r.T
    v.slice_scene(im, h, card_r @ [10.5, -8.0, 0.0] + card_o, (ys, zs), (60, 180, 700, 760), (-8.0, -9.0, 8.0, 7.0), SECTION)
    v.words(im, (380, 145), "A：前後の断面（右が前）", 22, anchor="mt")
    v.slice_scene(im, h, card_r @ [0.0, -8.0, 0.0] + card_o, (xs, zs), (740, 180, 1460, 760), (-16.0, -9.0, 16.0, 7.0), SECTION)
    v.words(im, (1100, 145), "B：左右の断面（後ろから見る）", 22, anchor="mt")
    v.legend(im, SECTION, 790)
    v.words(im, (54, 878), "B の下端の薄い帯は背板（印刷の高さ方向に厚さ4.1 mm）の縁です。断面が背板を15°斜めに切るので薄く見えます。", 19)
    out["left_encoder_ears_section.png"] = im

    # 3. Assembly order: three steps on the bench, then the stack goes into the module.
    im = v.sheet("左エンコーダーの組み立て順",
                 "台の上で組み、最後にモジュールの裏から入れます。8極線とスイッチ3個は外しておきます。破線は移動の軸です。")
    into = r[:, 2]
    palette = SECTION | {"corner_sockets": PALETTE["sockets"], "encoder_leads": ("#d69512", "3芯リード")}
    stack = [(k, h[k]) for k in ("saddle", "ear_inserts", "encoder", "ear_screws", "wheel",
                                  "encoder_leads", "corner_pcb", "corner_sockets")]
    scenes = (
        stack[:1] + [("ear_inserts", j.brass(p).translate(zs * 6)) for j in ears],
        stack[:2] + [("encoder", h["encoder"].translate(zs * 25))],
        stack[:4] + [("wheel", h["wheel"].translate(zs * 9))],
        [("corner_module", h["corner_module"])] + [(k, m.translate(into * 32)) for k, m in stack],
    )
    titles = ("1  インサートを圧入", "2  小基板を軸に沿って載せる", "3  ダイヤルを圧入", "4  基板2枚と押さえを入れる")
    notes = ("左右の座面から出さない", "25 mm下ろして耳をM2×5で固定", "押さえを下から支える", "3芯をつないだまま32 mm移動")
    for col, (scene, title, note) in enumerate(zip(scenes, titles, notes)):
        eye = card_r @ np.array([-0.18, 0.80, 0.58] if col < 3 else [0.30, -0.75, 0.55])
        x = 200 + 368 * col
        v.words(im, (x, 160), title, 21, anchor="mt")
        v.words(im, (x, 202), note, 18, anchor="mt")
        px = v.projection(im, scene, (x - 170, 245, x + 170, 730), eye, palette)
        if col < 2:
            for j in ears:
                v.dash(im, *px([j.origin, j.origin + zs * (6 if col == 0 else 25)]), "#b46b1b")
        if col == 3:
            for j in bars:
                v.dash(im, *px([j.origin, j.origin + into * 32]), "#b46b1b")
    v.words(im, (52, 753), "3の後に両基板を3芯でつなぎます。4で着座したら、基板押さえにM2×5を2本、エンコーダー押さえにM2×12を2本締めます。", 19)
    v.legend(im, {k: v for k, v in palette.items() if k != "bar_screws"}, 800)
    out["left_encoder_ears_assembly.png"] = im
    return out
