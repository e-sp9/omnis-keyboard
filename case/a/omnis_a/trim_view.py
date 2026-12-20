"""Removal sequence for the silver cases, shown in print orientation."""

from PIL import Image, ImageDraw

from .params import MODEL
from .section_views import BG, INK, words


def render():
    image = Image.new("RGB", (1500, 1550), BG)
    pen = ImageDraw.Draw(image)
    green, orange, metal = "#087660", "#b44616", "#a5b6c7"
    black = "#283842"

    def text(x, y, label, size=26, color=INK, anchor="lm"):
        words(image, (x, y), label, size, color, anchor)

    def grid(x, y, w, h):
        pen.rectangle((x, y, x+w, y+h), "#e2f5ed", green, 4)
        for i in range(x+18, x+w, 18):
            pen.line((i, y, i, y+h), green, 2)
        for j in range(y+18, y+h, 18):
            pen.line((x, j, x+w, j), green, 2)

    def down(x, y):
        pen.line((x, y, x, y+38), green, 8)
        pen.polygon([(x-16, y+32), (x, y+51), (x+16, y+32)], green)

    def step(n, title, *lines):
        top = 144 + 300 * (n-1)
        pen.rounded_rectangle((44, top, 1456, top+280), 20, "white")
        pen.ellipse((76, top+32, 134, top+90), green)
        text(105, top+62, str(n), 31, "white", "mm")
        text(156, top+61, title, 32)
        for i, label in enumerate(lines):
            text(82, top+125+i*41, label)

    text(52, 55, "銀ケースのサポートの外し方", 42)
    text(1440, 56, f"01a・01b   /   {MODEL}", 26, INK, "rm")
    text(54, 107, "緑はサポート、オレンジはブリムです。図は取り外す方向を示す模式図です。", 24)

    step(1, "冷めたらブリムを切る",
         "背面の緑のパッドとブリムは一部が重なります。",
         "パッドの両端より外側でブリムをニッパーで切り、",
         "背面以外のブリムをはがします。")
    text(1130, 190, "背面を上から見た図", 23, INK, "mm")
    pen.rectangle((870, 260, 1390, 324), "#fbd4ba", orange, 3)
    grid(986, 219, 288, 72)
    for x in (940, 1320):
        pen.line((x, 249, x, 335), orange, 7)
        text(x, 364, "切る", 24, orange, "mm")
    text(1130, 364, "重なる部分", 23, green, "mm")
    pen.line((1130, 347, 1130, 280), green, 3)

    step(2, "縦リブ横、次に小さい屋根の下の順に抜く",
         "柱の上端2層がリブの先に回り込んでいます。",
         "リブを指で支えて柱を真下へ抜きます。次に本体を",
         "支えて屋根下の格子柱も真下へ抜きます。",
         "どちらも横に倒さず、固ければ小分けにします。")
    for x, label, y in ((990, "リブ横  59.44 mm", 536), (1270, "屋根下  72.88 mm", 510)):
        text(x, 481, label, 23, INK, "mm")
        pen.rectangle((x-92, y, x+92, y+21), metal)
        grid(x-45, y+26, 90, 628-y-26)
        down(x, 638)
    pen.rectangle((911, 545, 939, 605), metal)

    def frame(top):
        pen.rectangle((888, top, 1372, top+160), metal)
        pen.rectangle((927, top+28, 1333, top+160), "white")

    step(3, "背面の格子を外す",
         "背面に残したブリムを格子から切り離します。",
         "本体を支え、窓の上辺をてこにせずに",
         "格子を1枚外します。")
    text(1130, 785, "窓幅 29.66 mm　格子上端 Z = 10.00 mm", 23, INK, "mm")
    frame(817)
    grid(942, 852, 376, 114)

    step(4, "新しい黒ベースに仮合わせする",
         "左は02c、右は02dを使います。浮きがないか、",
         "背面の目地がそろっているかを確認します。",
         "電源スライダーを左右の端まで動かしてみます。")
    text(1130, 1085, "背面の外側から見た図　目地 0.18 mm", 23, INK, "mm")
    frame(1117)
    pen.rectangle((932, 1150, 1328, 1277), black)
    pen.rectangle((888, 1282, 1372, 1298), black)
    for x, label, h in ((1035, "電源", 20), (1225, "USB-C", 33)):
        pen.rounded_rectangle((x-70, 1214-h, x+70, 1214+h), h//2, "white")
        text(x, 1214, label, 23, black, "mm")

    text(55, 1399, "試験片で確認できる範囲", 30)
    text(56, 1450, "07b は黒ベースと同じ開口、遮光段、ガイドを備えます。銀ケースとの目地は 02c・02d で確認してください。", 24)
    text(56, 1496, "07f は屋根の接合部、07g はリブ横の柱の上端 3.96 mm を再現します。柱の全高は 01a・01b で確認してください。", 24)
    return image
