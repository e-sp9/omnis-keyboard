"""D-056 sheets of the left encoder: before and after, a section through the ear screws, and the assembly order."""

import numpy as np
from PIL import Image

from . import assembly, fasteners, geom, left_checks, shell, left_corner as c
from . import section_views as v
from .left_views import PALETTE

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
    old = left_checks.pose(p, before, {f.stem: f.name for f in before.glob("*.stl")}, read)
    r, o = shell.ball_cup_frame(p, lay)
    re, oe = c.encoder_transform(p)
    card_r, card_o = r @ re, r @ oe + o  # card frame to world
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
            (h, "A-5.7.8-35deg", ("encoder", "saddle", "wheel", "bar_screws", "ear_screws")))):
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
    im = v.sheet("エンコーダーまわりの組み立て順",
                 "1〜3は台の上で行い、4でモジュールに入れます。部品は取り付ける向きに離して描き、破線はネジの軸です。")
    into = r[:, 2]
    stack = [(k, h[k]) for k in ("saddle", "ear_inserts", "encoder", "ear_screws", "wheel")]
    scenes = (
        [("saddle", h["saddle"])] + [("ear_inserts", j.brass(p).translate(j.rotation[:, 2] * 6)) for j in ears],
        [("saddle", h["saddle"]), ("ear_inserts", h["ear_inserts"]), ("encoder", h["encoder"].translate(zs * 6))]
        + [("ear_screws", j.screw().translate(j.rotation[:, 2] * 12)) for j in ears],
        stack[:4] + [("wheel", h["wheel"].translate(zs * 9))],
        [("corner_module", h["corner_module"]), ("corner_pcb", h["corner_pcb"].translate(into * 18))]
        + [(k, m.translate(into * 18)) for k, m in stack]
        + [("bar_screws", j.screw().translate(into * 18 + j.rotation[:, 2] * 8)) for j in bars],
    )
    titles = ("1 押さえのボスにインサート", "2 小基板を載せ M2×5 を2本", "3 押さえを支えてダイヤルを圧入", "4 一式をモジュールへ、M2×12")
    eye = card_r @ np.array([0.25, -0.55, 0.80])
    for col, (scene, title) in enumerate(zip(scenes, titles)):
        x = 200 + 368 * col
        v.words(im, (x, 160), title, 21, anchor="mt")
        px = v.projection(im, scene, (x - 170, 200, x + 170, 740), eye, SECTION)
        if col == 1:
            for j in ears:
                v.dash(im, *px([j.origin, j.origin + j.rotation[:, 2] * 16]), "#c8812c")
        if col == 3:
            for j in bars:
                v.dash(im, *px([j.origin + into * 18, j.origin + into * 18 + j.rotation[:, 2] * 22]), "#c8812c")
    v.legend(im, SECTION, 790)
    out["left_encoder_ears_assembly.png"] = im
    return out
