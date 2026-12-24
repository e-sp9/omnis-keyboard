"""Removal sequence for the upper cases, shown in print orientation."""

from PIL import Image, ImageDraw

from .params import MODEL
from .section_views import BG, INK, words


def render():
    image = Image.new("RGB", (1500, 1380), BG)
    pen = ImageDraw.Draw(image)
    green, orange, body = "#087660", "#b44616", "#a5b6c7"
    bottom = "#283842"

    def text(x, y, label, size=26, color=INK, anchor="lm"):
        words(image, (x, y), label, size, color, anchor)

    def grid(x, y, w, h):
        pen.rectangle((x, y, x+w, y+h), "#e2f5ed", green, 4)
        for i in range(x+18, x+w, 18):
            pen.line((i, y, i, y+h), green, 2)
        for j in range(y+18, y+h, 18):
            pen.line((x, j, x+w, j), green, 2)

    def step(n, title, *lines):
        top = 144 + 300 * (n-1)
        pen.rounded_rectangle((44, top, 1456, top+280), 20, "white")
        pen.ellipse((76, top+32, 134, top+90), green)
        text(105, top+62, str(n), 31, "white", "mm")
        text(156, top+61, title, 32)
        for i, label in enumerate(lines):
            text(82, top+125+i*41, label)

    text(52, 55, "アッパーケースのサポートの外し方", 42)
    text(1440, 56, f"01a・01b   /   {MODEL}", 26, INK, "rm")
    text(54, 107, "緑はサポート、オレンジはブリムです。図は取り外す方向を示す模式図です。", 24)

    step(1, "冷めたらブリムを切る",
         "背面のサポートの両端より外側で切ります。",
         "左は窓下の幹の根元もブリムと重なります。",
         "引っ張らずにニッパーで切り離します。")
    text(1130, 190, "背面を上から見た図", 23, INK, "mm")
    # On the first layer the brim meets only the two outer trunks (4.37 mm short of the middle
    # one on 01a, 1.41 mm on 01b).
    for left, right in ((870, 1048), (1212, 1390)):
        pen.rectangle((left, 260, right, 324), "#fbd4ba", orange, 3)
    for x in (1030, 1130, 1230):
        pen.ellipse((x-44, 211, x+44, 299), "#e2f5ed", green, 4)
    for x in (940, 1320):
        pen.line((x, 249, x, 335), orange, 7)
        text(x, 364, "切る", 24, orange, "mm")
    text(1130, 364, "重なる部分", 23, green, "mm")
    pen.line((1016, 280, 1016, 344, 1244, 344, 1244, 280), green, 3)
    for x in (1016, 1244):
        pen.ellipse((x-6, 274, x+6, 286), green)

    step(2, "リブ横と屋根の下からサポートを外す",
         "左右とも太い幹を一度に引き抜かないでください。",
         "縦リブと屋根を支え、底からニッパーを入れて",
         "枝を小分けに切ります。左の爪の受けと右の窓裏の",
         "斜面に刃を当てないでください。")
    for x, label, y in ((990, "リブ横  59.40 mm", 536), (1270, "屋根下  73.56 mm", 510)):
        text(x, 481, label, 23, INK, "mm")
        pen.rectangle((x-92, y, x+92, y+21), body)
        pen.line((x, y+28, x, 606, 1130, 641, 1130, 694), green, 29)
        grid(x-45, y+26, 90, 17)
        pen.line((x-26, 592, x+26, 592), "white", 8)
    pen.rectangle((911, 545, 939, 605), body)

    def frame(top):
        pen.rectangle((888, top, 1372, top+160), body)
        pen.rectangle((927, top+28, 1333, top+160), "white")

    step(3, "背面のサポートを外す",
         "背面に残したブリムをサポートから切り離します。",
         "本体を支え、窓の上辺をてこにせずに",
         "3本の幹と上の接触面を外します。")
    text(1130, 785, "窓幅 29.66 mm　支持上端 Z = 10.00 mm", 23, INK, "mm")
    frame(817)
    for x in (1000, 1130, 1260):
        pen.line((x, 862, x, 966), green, 46)
    grid(942, 852, 376, 27)

    step(4, "ボトムベースに仮合わせする",
         "左は03a、右は03bを使います。浮きがないか、",
         "背面の目地がそろっているかを確認します。",
         "電源スライダーを左右の端まで動かしてみます。")
    text(1130, 1085, "背面の外側から見た図　目地 0.18 mm", 23, INK, "mm")
    frame(1117)
    pen.rectangle((932, 1150, 1328, 1277), bottom)
    pen.rectangle((888, 1282, 1372, 1298), bottom)
    for x, label, h in ((1035, "電源", 20), (1225, "USB-C", 33)):
        pen.rounded_rectangle((x-70, 1214-h, x+70, 1214+h), h//2, "white")
        text(x, 1214, label, 23, bottom, "mm")

    return image
