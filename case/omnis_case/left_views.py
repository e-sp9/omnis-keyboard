"""Left-hand assembly and sections at the datums of the delivered STL set."""

import numpy as np
from PIL import ImageDraw

from . import alignment, section_views as v

PALETTE = {
    "base": ("#9cbfbb", "アッパーケース"),
    "foot": ("#63769d", "ボトムベース・支柱"),
    "plate": ("#807492", "左スイッチプレート"),
    "corner_module": ("#5e4f68", "コーナーモジュール"),
    "control_frame": ("#84718d", "操作部の八角枠"),
    "main_pcb": ("#287f70", "メイン基板"),
    "corner_pcb": ("#51a691", "コーナー基板"),
    "saddle": ("#bb7863", "左エンコーダー押さえ"),
    "encoder": ("#a16a45", "エンコーダー"),
    "journal": ("#4c9394", "手前の軸受"),
    "wheel": ("#424047", "スクロールドラム"),
    "voice_cap": ("#5485b0", "音声入力キー"),
    "click_caps": ("#555761", "クリックキー"),
    "sockets": ("#a87c4c", "ソケット"),
    "weights": ("#869cca", "ウエイト"),
    "battery": ("#739a53", "単三電池"),
    "wire": ("#e1a429", "配線"),
    "clamps": ("#43565f", "窓枠押さえ"),
    "corner_bridge": ("#b94466", "背当て板"),
    "corner_latch": ("#cc8021", "かんぬき"),
}


def main_pcb_thumb_view(p, lay, printed, out):
    # Turn the board model around the Y axis so the view is from the key side.
    board = printed.rotate((0, 180, 0))
    mid = -p.pcb_t / 2
    holes = sum(alignment.signed_area(loop) < 0 for loop in board.slice(mid).to_polygons())
    assert holes == 4 * len(lay.keys) + len(p.plate_screws) + len(p.plate_locators), f"Expected four holes per key, found {holes} holes"
    im = v.sheet(
        "左のメイン基板の親指キー",
        f"基板のモデルを板厚の中央で切り、キー側から見た図です。{len(lay.keys)}キーの脚穴と取付穴を合わせて{holes}穴あります。",
    )
    draw = ImageDraw.Draw(im)
    axes = (np.array([1, 0, 0]), np.array([0, 1, 0]))
    scene = {"main_pcb": board}
    bounds = board.bounding_box()
    space = lay.key("space")
    labels = {"space": f"内側 Space {p.enter_w:g}u", "thumb2": "第2キー 1u", "thumb3": "第3キー 1u"}
    v.words(im, (395, 166), "基板全体", 27, anchor="mt")
    v.words(im, (1100, 166), "親指キーの拡大", 27, anchor="mt")
    full = (bounds[0], bounds[1], bounds[3], bounds[4])
    centres = np.array([(key.u, key.v) for key in lay.thumbs])
    detail = (*centres.min(axis=0) - 13, *centres.max(axis=0) + 13)
    for zoom, (box, limits) in enumerate((((68, 231, 723, 748), full), ((786, 231, 1417, 748), detail))):
        pixel = v.slice_scene(im, scene, np.array([0, 0, mid]), axes, box, limits, PALETTE)
        for key in lay.thumbs:
            x, y = pixel((key.u, key.v))
            radius = abs(pixel((key.u + p.pcb_post_d / 2 + 0.26, key.v))[0] - x)
            draw.ellipse((x - radius, y - radius, x + radius, y + radius), outline="#f6c264", width=3)
            if key is space:
                label_x = x + radius + 6
                draw.line((x + radius, y, label_x, y, label_x, 782), fill="#aa611b", width=2)
            else:
                label_x = x
                draw.line((x, y + radius, x, 782), fill="#aa611b", width=2)
            v.words(im, (label_x, 800), labels[key.name], 20, anchor="mt")
    v.words(im, (786, 846), "Space のソケットは 349°。手前側の浅いくぼみが D23 の位置です。", 19)
    v.words(im, (786, 875), f"180° 反転する {len(p.left_flip_keys)} キーの凸矢印は省略しています。", 19)
    im.save(out / "left_main_pcb_thumb.png")
