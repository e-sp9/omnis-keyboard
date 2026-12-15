"""Removal diagram viewed from +Y. The two printed halves use the same rear PCB."""

from PIL import Image, ImageDraw

from . import rear
from .section_views import BG, INK, words


def render():
    image = Image.new("RGB", (1500, 1570), BG)
    pen = ImageDraw.Draw(image)
    green, orange, metal = "#087660", "#d65318", "#a8b7c8"
    words(image, (58, 37), "背面のサポートと底板", 39)
    words(image, (60, 106), "01a・01b 共通　　背面を外から見ると、電源は左、USB-C は右です。下の 2 図は上から見た模式図です。", 24)

    def x(u):
        return round(750 + (6.09 - u) * 43)

    def rect(a, b, top, bottom, color):
        pen.rectangle((x(b), top, x(a), bottom), fill=color)

    def label(u, y, text, size=24, color=INK):
        words(image, (x(u), y), text, size, color, "mm")

    usb, power = rear.OPENINGS
    a, b = usb[1], power[0]
    mid = (a + b) / 2
    words(image, (60, 178), "3　底板を残して支柱に指を添え、電源側のサポート線を先に切ります", 30, green)
    rect(-9, 21, 248, 626, metal)
    for (lo, hi), roof, name, z in ((usb, 331, "USB-C", "8.80"), (power, 291, "電源", "10.00")):
        rect(lo, hi, roof, 626, "#ffffff")
        if (lo, hi) == usb:
            rect(lo, lo + 0.8, roof, 475, metal)
            rect(hi - 0.8, hi, roof, 475, metal)
        rect(lo + 1, hi - 1, roof + 11, 609, "#ddf2e8")
        for u in range(13):
            left = lo + 1 + u * (hi - lo - 2) / 13
            pen.line((x(left), roof + 11, x(left), 609), "#87c6ae", 5)
        rect(lo + 1, hi - 1, roof + 11, roof + 20, green)
        rect(lo + 1, hi - 1, 406, 525, "#ddf2e8")
        center = (lo + hi) / 2
        label(center, 440, name, 33, green)
        label(center, 492, f"界面  Z = {z} mm", 23, green)
        rect(lo, hi, 610, 626, orange)
    label(mid, 380, "残す", 24)
    label(mid, 431, "支柱", 24)
    label(mid, 492, "2.52", 24)
    label(mid, 522, "mm", 21)

    # View from above, keeping the power opening on the left (+X).
    # The two arms sit at different Y positions, clear of the metal-coloured rib.
    pen.rounded_rectangle((60, 664, 1440, 1064), 20, fill="white", outline="#c6d1da", width=2)
    words(image, (96, 685), "支柱を上から見た拡大図　｜　電源側のサポートが支柱の端を前後から挟みます", 26)
    pen.line([(890, 788), (460, 788), (460, 934), (890, 934)], green, 24, joint="curve")
    pen.rectangle((735, 828, 1060, 894), fill=metal)
    words(image, (898, 860), "支柱を残す", 26, INK, "mm")
    words(image, (268, 861), "電源側", 29, green, "mm")
    words(image, (1220, 861), "USB-C 側", 26, INK, "mm")
    words(image, (540, 746), "ケース内側", 21, INK, "mm")
    words(image, (540, 978), "ケース外側", 21, INK, "mm")
    cut = "#b62541"
    for y in (788, 934):
        for slope in (-1, 1):
            pen.line((664, y - 18 * slope, 700, y + 18 * slope), "white", 12)
        for slope in (-1, 1):
            pen.line((664, y - 18 * slope, 700, y + 18 * slope), cut, 7)
    words(image, (750, 1021), "赤い × の 2 か所をニッパーで切ってから、両側のサポートと背面のブリムを外します。", 25, cut, "mm")

    words(image, (60, 1102), "4　オレンジの底板 2 枚だけを切り取ります（下 2 層、厚さ 0.40 mm）", 30, orange)
    for lo, hi in ((-9, usb[0]), (a, b), (power[1], 21)):
        rect(lo, hi, 1244, 1272, metal)
    for lo, hi in rear.OPENINGS:
        rect(lo, hi, 1244, 1272, orange)
        rect(lo + 0.2, hi - 0.2, 1198, 1318, orange)
        label((lo + hi) / 2, 1257, "切り取る", 28, "white")
        for u in (lo, hi):
            for y in range(1217, 1301, 12):
                pen.line((x(u), y, x(u), y + 7), INK, 4)
            label(u, 1337, "▲", 19)
    label(mid, 1199, "支柱", 23)
    words(image, (750, 1396), "▲ の 4 か所で壁と支柱に沿って切ります。側面の切り残しは各 0.15 mm 以下にします。", 25, INK, "mm")
    words(image, (750, 1438), "下端にサポートのバリや底板の薄皮が残っていないか、確かめてください。", 25, INK, "mm")
    words(image, (60, 1490), "5　黒ベース（左 02c・右 02d）に仮にはめ、浮きがないことを確認します", 30)
    page = Image.new("RGB", (1500, 2200), BG)
    page.paste(image, (0, 630))
    pen = ImageDraw.Draw(page)
    words(page, (58, 32), "銀ケースの取り外し手順　｜　01a・01b 共通", 39)
    for x in (60, 760):
        pen.rounded_rectangle((x, 108, x + 680, 534), 18, fill="white")
    words(page, (88, 130), "1　冷めたら背面以外のブリムをはがす", 28, orange)
    pen.rounded_rectangle((164, 227, 636, 398), 38, outline=orange, width=25)
    pen.rounded_rectangle((199, 262, 601, 363), 15, outline=metal, width=16)
    pen.rectangle((274, 227, 526, 251), fill="#f5bb77")
    for x in (332, 468):
        pen.rectangle((x - 43, 240, x + 43, 276), fill=green)
    words(page, (400, 193), "背面のブリムとパッドは残す", 22, green, "mm")
    for x in (260, 540):
        pen.line((x - 8, 257, x + 8, 220), "white", 12)
        pen.line((x - 8, 257, x + 8, 220), INK, 4)
        words(page, (x, 295), "切る", 19, INK, "mm")
    words(page, (400, 322), "外壁を底から見る", 23, INK, "mm")
    words(page, (400, 448), "背面開口の両脇でブリムをニッパーで切ります。", 22, INK, "mm")
    words(page, (400, 489), "背面のブリムは緑のパッドと重なります。引かずに残します。", 22, INK, "mm")
    words(page, (788, 130), "2　リブを支え、柱を真下へ抜く", 28, green)
    pen.polygon([(810, 215), (1070, 181), (1070, 216), (810, 250)], fill=metal)
    pen.rectangle((923, 224, 957, 290), fill=metal)
    pen.polygon([(855, 250), (912, 243), (912, 299), (968, 299), (968, 236),
                 (1025, 229), (1025, 386), (855, 386)], fill="#ddf2e8", outline=green, width=4)
    for x in range(865, 1024, 13):
        pen.line((x, 306 if 910 <= x <= 970 else 255, x, 382), green, 3)
    for y in range(309, 386, 19):
        pen.line((857, y, 1024, y), green, 3)
    pen.line((940, 364, 940, 425), INK, 7)
    pen.polygon([(924, 412), (956, 412), (940, 435)], fill=INK)
    words(page, (1100, 193), "縦リブは天井から下がり、", 22)
    words(page, (1100, 231), "柱の上端 2 層が先端を", 22)
    words(page, (1100, 269), "コの字に囲みます。", 22)
    words(page, (1100, 337), "緑の柱だけを外します。", 22, green)
    words(page, (1100, 377), "固いときは小分けにします。", 22, green)
    words(page, (1100, 481), "横に倒したり、ひねったりしないでください。", 24, cut, "mm")
    words(page, (750, 568), "07g は柱の上端 3.96 mm だけを再現します。くさび下面の垂れと柱の外しやすさを確認します。", 24, INK, "mm")
    words(page, (750, 610), "高さ 59.44 mm の柱が揺れたり倒れたりしないかは、本体を刷るときに確認してください。", 24, INK, "mm")
    return page
