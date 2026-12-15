"""Removal diagram viewed from +Y. The two printed halves use the same rear PCB."""

from PIL import Image, ImageDraw

from . import rear
from .section_views import BG, INK, words


def render():
    image = Image.new("RGB", (1500, 1140), BG)
    pen = ImageDraw.Draw(image)
    green, orange, metal = "#087660", "#d65318", "#a8b7c8"
    words(image, (58, 37), "銀ケースの背面　｜　造形後に取り外すもの", 39)
    words(image, (60, 106), "01a・01b 共通　　背面を外から見た模式図です。下の図では底板を上から見ています。", 24)

    def x(u):
        return round(750 + (6.09 - u) * 43)

    def rect(a, b, top, bottom, color):
        pen.rectangle((x(b), top, x(a), bottom), fill=color)

    def label(u, y, text, size=24, color=INK):
        words(image, (x(u), y), text, size, color, "mm")

    usb, power = rear.OPENINGS
    a, b = usb[1], power[0]
    mid = (a + b) / 2
    words(image, (60, 178), "1　底板を残したまま中央の支柱に指を添え、緑のサポートを片方ずつ外します", 30, green)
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

    words(image, (60, 672), "2　オレンジの底板 2 枚だけを切り取ります（下 2 層、厚さ 0.40 mm）", 30, orange)
    for lo, hi in ((-9, usb[0]), (a, b), (power[1], 21)):
        rect(lo, hi, 814, 842, metal)
    for lo, hi in rear.OPENINGS:
        rect(lo, hi, 814, 842, orange)
        rect(lo + 0.2, hi - 0.2, 768, 888, orange)
        label((lo + hi) / 2, 827, "切り取る", 28, "white")
        for u in (lo, hi):
            for y in range(787, 871, 12):
                pen.line((x(u), y, x(u), y + 7), INK, 4)
            label(u, 907, "▲", 19)
    label(mid, 769, "支柱", 23)
    words(image, (750, 966), "▲ の 4 か所で壁と支柱に沿って切ります。側面の切り残しは各 0.15 mm 以下にします。", 25, INK, "mm")
    words(image, (750, 1008), "下端にサポートのバリや底板の薄皮が残っていないか、確かめてください。", 25, INK, "mm")
    words(image, (60, 1060), "3　黒ベース（左 02c・右 02d）に仮にはめ、浮きがないことを確認します", 30)
    return image
