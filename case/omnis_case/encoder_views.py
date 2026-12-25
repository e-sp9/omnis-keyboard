"""Encoder mounting sections and assembly order."""

import numpy as np

from . import assembly, fasteners, geom, left_checks, shell, left_corner as c
from . import section_views as v
from .left_views import PALETTE

SECTION = {
    "corner_module": PALETTE["corner_module"], "saddle": PALETTE["saddle"], "corner_pcb": PALETTE["corner_pcb"],
    "encoder": ("#a16a45", "エンコーダー小基板（模型）"), "wheel": PALETTE["wheel"],
    "ear_inserts": ("#c9a227", "インサート（M2）"), "ear_screws": ("#6f7c88", "M2×5（耳）"),
    "bar_screws": ("#9aa7b2", "M2×6（押さえ）"),
}


def render(p, stl, files, read):
    lay = assembly.layout(p, "left")
    h = left_checks.pose(p, stl, files, read)
    r, o = shell.ball_cup_frame(p, lay)
    re, oe = c.encoder_transform(p)
    card_r, card_o = r @ re, r @ oe + o  # card frame to world
    jobs = fasteners.joints(p, lay)
    ears = [j for j in jobs if j.group == "エンコーダー基板"]
    bars = [j for j in jobs if j.group == "押さえ"]
    h.update(ear_screws=geom.union_all(j.screw() for j in ears), ear_inserts=geom.union_all(j.brass(p) for j in ears),
             bar_screws=geom.union_all(j.screw() for j in bars))
    out = {}
    im = v.sheet("ドラムと小基板の断面",
                 f"左は軸の中心を通る断面、右は小基板のM2×5を2本通る断面（y = {p.encoder_ear_xy[1]:.2f}）。座標は小基板の E 座標。")
    xs, ys, zs = card_r.T
    v.slice_scene(im, h, card_o, (zs, ys), (60, 180, 700, 760), (-10.0, -27.0, 22.0, 17.0), SECTION)
    v.words(im, (380, 145), "A：軸の断面（上がケースの外、右が使う人の側）", 22, anchor="mt")
    y = p.encoder_ear_xy[1]
    v.slice_scene(im, h, card_r @ [0.0, y, 0.0] + card_o, (xs, zs), (740, 180, 1460, 760), (-20.0, -10.0, 20.0, 20.0), SECTION)
    v.words(im, (1100, 145), "B：耳のネジの断面（上が使う人の側）", 22, anchor="mt")
    v.legend(im, SECTION, 790)
    out["left_encoder_ears_section.png"] = im

    # Assembly order: three steps on the bench, then the stack goes into the module.
    im = v.sheet("左エンコーダーの組み立て順",
                 "台の上で組み、最後にモジュールの裏から入れます。8極線はよけ、スイッチ3個は外しておきます。破線は移動の軸です。")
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
    titles = ("1  インサートを圧入", "2  小基板を軸に沿って載せる", "3  ドラムを圧入", "4  基板2枚と押さえを入れる")
    notes = ("座面から出さない", "25 mm下ろしてM2×5で固定", "押さえを下から支える", "3芯をつないだまま32 mm移動")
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
    v.words(im, (52, 753), "3の後に両基板を3芯でつなぎます。4で着座したら、基板押さえにM2×5を2本、エンコーダー押さえにM2×6を2本締めます。", 19)
    v.legend(im, {k: v for k, v in palette.items() if k != "bar_screws"}, 800)
    out["left_encoder_ears_assembly.png"] = im
    return out
