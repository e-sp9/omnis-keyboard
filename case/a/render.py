"""プレビュー画像を preview/ に出す。

    .venv/bin/python render.py              # すべての図
    .venv/bin/python render.py hero front   # 選んだ図だけ

    hero     参考画像と同じカメラ（手前のやや上から、左右を並べる）。compare.jpg も出す
    seat     座った目の高さから
    front    真正面（平行投影）
    trim     銀ケースのサポートの取り外し方
    rear     背面の開口とプラグを挿した姿（--compare-stl で前版と比較）
    side     内側の真横（平行投影）
    feet     左は黒ベースの底面、右はゴム足と底ネジを取り付けた状態
    layout   プレートを平らに置いて真上から
    bezel    八角ベゼルの取付・断面・清掃
    parts    印刷する部品を、印刷する向きのまま並べた図

    .venv/bin/python render.py --tilt 20 --slope 0   # 傾斜台を left_base_tilt20_slope0.stl などに替えた形
    .venv/bin/python render.py --stl ~/omnis-hole142  # 別の場所に出した一式

背面と内部の図では STL を読み、外観の図では build.py と同じ関数を使う。寸法は STL と同じ
場所の build.json（build.py が書く、作ったときの寸法とコードの版の記録）から読む。古い形式の
記録や、別の版のコードで作った STL は、同じ形を作り直せないので、描く前にそう知らせて止まる。
STL の中身が記録のハッシュと合わないとき（build.json を残して STL だけ差し替えた一式）も、
記録の寸法と同じ形か分からないので、描く前に止まる。

stl/ の一式は preview/ に、それ以外は使い捨ての置き場（環境変数 OMNIS_SCRATCH、なければ
~/.cache/omnis-case-a）に出す。描画用の一時ファイルは、使い捨ての置き場の下に実行のたびに
作る専用のフォルダー（render-＊）に書き、終わるときにそのフォルダーだけを消す。

キーキャップは、参考画像に近い丸みのある形で描く（parts.keycap_look）。印刷用のキャップ
（stl/keycap_*.stl）の形とは違い、描くだけのもの。部品の図（parts）だけは印刷用の形で描く。
"""

from __future__ import annotations

import argparse
import atexit
import math
import shutil
import sys
import tempfile
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import build  # noqa: E402
from omnis_a import assembly, geom, manifest, parts, shell, workdir  # noqa: E402
from omnis_a.params import MODEL, Params  # noqa: E402

PREVIEW = HERE / "preview"
_TEMP: Path | None = None


def _temp() -> Path:
    """この実行だけが使う一時フォルダー（描画用の PLY を書く）。

    使い捨ての置き場の下に、ほかと重ならない名前で作る。終わるときに消すのは、このフォルダー
    だけ。画像の出し先（--out）や、前からあるファイルを巻き込まない。
    """
    global _TEMP
    if _TEMP is None:
        root = workdir.scratch()
        root.mkdir(parents=True, exist_ok=True)
        _TEMP = Path(tempfile.mkdtemp(prefix="render-", dir=root))
        atexit.register(shutil.rmtree, _TEMP, ignore_errors=True)
    return _TEMP
REFERENCE = HERE / "reference" / "chamfer-inner-wheel.jpg"

# 参考画像に合わせたカメラ。参考画像のケースの角とキーの位置に、この形の同じ点が重なるように
# 求めた。近くから広い画角で撮った絵で、左右の間隔は足もとで gap。yaw は、左右をそれぞれ内側が
# 手前へ出る向きへ振る角度で、これも同じように求めた。
# 参考画像の手前の壁はカメラに正対していて、手前の壁の下端の線だけなら yaw = -1.6 で合う。
# ただ、そうすると上面の角と壁の下端の角 6 点のずれ（二乗平均）が 18 画素から 32 画素に増えるので、
# 3.0 のままにしてある（README の「参考画像との違い」）。
HERO = dict(gap=44.0, yaw=3.0, elevation=23.0, distance=355.0, fov=50.4, target=(0.0, 2.0, 38.0),
            size=(1500, 750), spp=512)
SEAT = dict(HERO, elevation=46.0, distance=490.0, fov=38.0, target=(0.0, 4.0, 34.0), size=(1500, 900))

MATERIALS = {
    "case": {"type": "principled", "base_color": {"type": "rgb", "value": [0.74, 0.73, 0.72]},
             "metallic": 1.0, "roughness": 0.60},
    "foot": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.010, 0.010, 0.010]}},
    "caps": {"type": "principled", "base_color": {"type": "rgb", "value": [0.022, 0.022, 0.023]},
             "roughness": 0.55, "specular": 0.5},
    "voice": {"type": "principled", "base_color": {"type": "rgb", "value": [0.78, 0.40, 0.25]},
              "metallic": 0.85, "roughness": 0.45},
    "pad": {"type": "principled", "base_color": {"type": "rgb", "value": [0.68, 0.32, 0.17]},
            "roughness": 0.47, "specular": 0.25},
    "ball": {"type": "principled", "base_color": {"type": "rgb", "value": [0.018, 0.018, 0.019]},
             "roughness": 0.40, "specular": 0.5},
    "wheel": {"type": "principled", "base_color": {"type": "rgb", "value": [0.05, 0.05, 0.055]},
              "metallic": 0.9, "roughness": 0.38},
    "switch": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.012, 0.012, 0.012]}},
    "desk": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.345, 0.285, 0.255]}},
    "bed": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.20, 0.20, 0.21]}},
}

GROUP_MATERIAL = {
    "plate": "case", "base": "case", "foot": "foot", "ball_cup": "caps", "ball_bezel": "caps", "caps": "caps", "voice_cap": "voice",
    "ball": "ball", "wheel": "wheel", "axle": "wheel", "switch_upper": "switch",
    "switch_lower": "switch", "switch_pins": "switch", "switch_leg": "switch", "stems": "switch",
}
GROUP_MATERIAL.update(slider="caps", main_pcb="voice", ball_pcb="voice", rear_pcb="voice", sockets="switch", battery="wheel", sensor_chip="switch")
GROUP_MATERIAL.update(
    control_frame="caps",
    corner_module="caps",
    corner_pcb="voice",
    encoder="switch",
    saddle="foot",
    clamps="foot", washer="foot",
    encoder_leads="switch",
    corner_sockets="switch",
    click_caps="caps",
    corner_switch="switch",
    corner_legs="switch",
)
SMOOTH = ()


# ---- Mitsuba -------------------------------------------------------------------

def _mi():
    import mitsuba as mi

    if mi.variant() is None:
        for variant in ("metal_ad_rgb", "llvm_ad_rgb", "scalar_rgb"):
            try:
                mi.set_variant(variant)
                break
            except Exception:      # その環境で使えない描画方式は飛ばす
                continue
        else:
            raise RuntimeError("Mitsuba の描画方式を選べませんでした。")
    return mi


def _shape(name: str, material: str, manifold, smooth: bool) -> dict:
    """形を Mitsuba に渡す。球は面で分けず、なめらかな球として渡す。"""
    if material == "ball":
        bb = manifold.bounding_box()
        centre = [(bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2, (bb[2] + bb[5]) / 2]
        shape = {"type": "sphere", "center": centre, "radius": (bb[3] - bb[0]) / 2}
    else:
        mesh = manifold.to_mesh()
        tm = trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3],
                             faces=np.asarray(mesh.tri_verts), process=False)
        path = _temp() / f"{name}.ply"
        tm.export(path)
        shape = {"type": "ply", "filename": str(path), "face_normals": not smooth}
    shape["bsdf"] = {"type": "ref", "id": f"mat_{material}"}
    return shape


def _lights(mi, scale: float, grazing: bool = False) -> dict:
    def panel(origin, target, w, h, radiance):
        to_world = mi.ScalarTransform4f().look_at(origin=origin, target=target, up=[0, 0, 1]) @ \
            mi.ScalarTransform4f().scale([w / 2.0, h / 2.0, 1.0])
        return {"type": "rectangle", "to_world": to_world,
                "emitter": {"type": "area", "radiance": {"type": "rgb", "value": radiance}}}

    k = scale
    if grazing:
        # 浅いくぼみの段差に影を落とし、ドームに細長い反射を入れる。
        return {
            "key": panel([-360, 100, 140], [0, 0, 52], 440, 78, [42*k, 41*k, 40*k]),
            "fill": panel([225, -320, 460], [0, 0, 52], 340, 420, [2.4*k, 2.5*k, 2.7*k]),
            "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [0.09*k]*3}},
        }
    return {
        "key": panel([-380, -480, 980], [0, 0, 20], 1100, 900, [5.6 * k, 5.5 * k, 5.4 * k]),
        "fill": panel([700, -520, 620], [0, 0, 20], 800, 600, [2.4 * k, 2.4 * k, 2.45 * k]),
        "rim": panel([150, 950, 650], [0, 0, 20], 900, 400, [2.2 * k, 2.2 * k, 2.2 * k]),
        "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [0.16 * k, 0.15 * k, 0.145 * k]}},
    }


def _tonemap(linear: np.ndarray, exposure: float) -> Image.Image:
    x = np.clip(linear[..., :3] * exposure, 0.0, None)
    x = x / (1.0 + 0.18 * x)                        # 明るい所をゆるく抑える
    srgb = np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)
    return Image.fromarray((np.clip(srgb, 0, 1) * 255 + 0.5).astype(np.uint8))


def shoot(items, origin, target, size, spp: int, fov: float = 20.0, ortho_width: float | None = None,
          desk: str = "desk", light: float = 1.0, exposure: float = 1.0, up=(0, 0, 1), grazing: bool = False) -> Image.Image:
    """(名前, 材質, 形) の一覧を、決めたカメラで描く。ortho_width を渡すと平行投影。"""
    mi = _mi()
    to_world = mi.ScalarTransform4f().look_at(origin=list(origin), target=list(target), up=list(up))
    film = {"type": "hdrfilm", "width": size[0], "height": size[1], "rfilter": {"type": "gaussian"}}
    if ortho_width is None:
        sensor = {"type": "perspective", "fov": fov, "fov_axis": "x", "to_world": to_world,
                  "film": film, "sampler": {"type": "independent"}}
    else:
        half = ortho_width / 2.0
        sensor = {"type": "orthographic",
                  "to_world": to_world @ mi.ScalarTransform4f().scale([half, half, 1.0]),
                  "film": film, "sampler": {"type": "independent"}}
    scene = {"type": "scene", "integrator": {"type": "path", "max_depth": 7}, "sensor": sensor}
    for name, bsdf in MATERIALS.items():
        scene[f"mat_{name}"] = dict(bsdf)
    scene["floor"] = {"type": "rectangle", "to_world": mi.ScalarTransform4f().scale([4000.0, 4000.0, 1.0]),
                      "bsdf": {"type": "ref", "id": f"mat_{desk}"}}
    scene.update(_lights(mi, light, grazing))
    for name, material, manifold in items:
        scene[name] = _shape(name, material, manifold, material in SMOOTH)
    loaded = mi.load_dict(scene)
    acc, done, seed = None, 0, 0
    while done < spp:          # 一度に描く回数を抑え、メモリを使い切らないようにする
        n = min(128, spp - done)
        img = np.array(mi.render(loaded, spp=n, seed=seed))
        acc = img * n if acc is None else acc + img * n
        done += n
        seed += 1
    return _tonemap(acc / spp, exposure)


# ---- 並べ方 ---------------------------------------------------------------------

def populated(p, side, **kw):
    from omnis_a import battery, battery_checks, fasteners, rear
    h = assembly.half(p, side, **kw)
    h["foot"] += battery.lid() + battery.roof() + battery_checks.bent(battery_checks.catch()(0) + .00005)
    h["battery"] += battery.screws() + geom.union_all(battery.contacts().values())
    frame = fasteners.rear_frame(p, assembly.layout(p, side))
    h["slider"] = geom.move(rear.slider().translate((p.switch_x, 0, 0)), *frame)
    return h


def pair(p: Params, gap: float, yaw: float = 0.0, look: bool = True) -> list[tuple[str, str, object]]:
    """左右を机の上に並べた状態。足もとの内側の手前の角どうしの間隔が gap。

    yaw を渡すと、その角を軸に、内側が手前へ出る向きへ左右をそれぞれ回す（度）。
    """
    out = []
    for side in assembly.SIDES:
        half = populated(p, side, look=look)
        foot = geom.polygons(shell.foot_main(p, assembly.layout(p, side)))[0]   # 傾斜台の下の黒ベース
        front = foot[foot[:, 1] < foot[:, 1].min() + 6.0]
        pivot = front[front[:, 0].argmax()]                 # 台の、内側の手前の角
        turn = geom.rot_z(-yaw)
        for group, m in half.items():
            m = geom.move(m.translate((-pivot[0], -pivot[1], 0.0)), turn, np.array([-gap / 2.0, pivot[1], 0.0]))
            if side == "right":
                m = m.mirror((1.0, 0.0, 0.0))
            out.append((f"{side}_{group}", GROUP_MATERIAL[group], m))
    return out


def _orbit(cfg: dict) -> tuple:
    e = math.radians(cfg["elevation"])
    tx, ty, tz = cfg["target"]
    return (tx, ty - cfg["distance"] * math.cos(e), tz + cfg["distance"] * math.sin(e))


def view(p: Params, cfg: dict) -> Image.Image:
    return shoot(pair(p, cfg["gap"], cfg.get("yaw", 0.0)), _orbit(cfg), cfg["target"], cfg["size"], cfg["spp"],
                 fov=cfg["fov"])


def _font(size: int) -> ImageFont.ImageFont:
    for path in ("/System/Library/Fonts/Helvetica.ttc", "/System/Library/Fonts/SFNS.ttf",
                 "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default()


def stack(top: Image.Image, bottom: Image.Image) -> Image.Image:
    """2枚を上下に並べる。幅は上の画像に合わせる。"""
    w = top.width
    low = bottom.resize((w, round(bottom.height * w / bottom.width)), Image.LANCZOS)
    out = Image.new("RGB", (w, top.height + low.height + 6), (255, 255, 255))
    out.paste(top, (0, 0))
    out.paste(low, (0, top.height + 6))
    return out


# ---- それぞれの図 -----------------------------------------------------------------

def hero(p: Params, spp: int | None = None) -> Image.Image:
    return view(p, dict(HERO, spp=spp or HERO["spp"]))


def seat(p: Params, spp: int | None = None) -> Image.Image:
    return view(p, dict(SEAT, spp=spp or SEAT["spp"]))


CASE = ("plate", "base", "foot")      # ケース（キーキャップ、球、ホイールを除く）


def _box(items, prefix: str = "", groups: tuple | None = None) -> tuple[np.ndarray, np.ndarray]:
    """描く形の外寸。名前が prefix で始まり、残りが groups に入るものだけを合わせる。

    寸法線は、ここで測った「実際に描く形」に合わせて引く。
    """
    boxes = [np.array(m.bounding_box()) for name, _material, m in items
             if name.startswith(prefix) and (groups is None or name[len(prefix):] in groups)]
    return np.min([b[:3] for b in boxes], axis=0), np.max([b[3:] for b in boxes], axis=0)


def _fit(size: tuple[int, int], width: float, centre_z: float, reach, top, bottom) -> tuple[tuple[int, int], float, float]:
    """平行投影の枠を、描く形と寸法線が収まるように決める。画像の大きさ、横幅（mm）、枠のまん中の高さを返す。

    size、width、centre_z は既定の枠（画素、横幅 mm、枠のまん中の高さ mm）。reach(scale) は、
    枠のまん中から左右に要る幅（mm）。top(scale) と bottom(scale) は、要る上端と下端の高さ（mm）。
    scale は 1 mm あたりの画素数。数字の大きさは画素で決まっているので、要る幅は縮尺で変わる。
    既定の枠に収まるなら、既定のまま返す。収まらなければ、縮尺を下げ、枠を上下に広げる。
    """
    scale = size[0] / width
    half = size[1] / 2.0 / scale                      # 既定の枠の、高さの半分（mm）
    for _ in range(8):
        need = 2.0 * reach(scale)
        if need <= width + 1e-9:
            break
        width = need
        scale = size[0] / width
    z_hi = max(centre_z + half, top(scale))
    z_lo = min(centre_z - half, bottom(scale))
    return (size[0], round((z_hi - z_lo) * scale)), width, (z_hi + z_lo) / 2.0


def _dimension(draw, a, b, text, font, ink=(40, 40, 40), side: str = "left") -> None:
    """2 点の間に寸法線を引き、数字を書く。縦の線では、side の側に数字を書く。"""
    draw.line([a, b], fill=ink, width=2)
    for x, y in (a, b):
        if abs(a[1] - b[1]) < 1:
            draw.line([x, y - 8, x, y + 8], fill=ink, width=2)
        else:
            draw.line([x - 8, y, x + 8, y], fill=ink, width=2)
    mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    if abs(a[1] - b[1]) < 1:
        draw.text((mid[0], mid[1] + 6), text, fill=ink, font=font, anchor="ma")
    elif side == "left":
        draw.text((mid[0] - 10, mid[1]), text, fill=ink, font=font, anchor="rm")
    else:
        draw.text((mid[0] + 10, mid[1]), text, fill=ink, font=font, anchor="lm")


def front(p: Params, spp: int | None = None) -> Image.Image:
    """真正面（平行投影）。幅と高さを書き込む。"""
    gap = 32.0
    wall = geom.box(-2000.0, 2000.0, 400.0, 410.0, 0.0, 2000.0)     # 背景の壁
    items = pair(p, gap)
    # 寸法線は、描いた形そのものの外寸に合わせる。高さは左右それぞれの上端で、左は左手の形すべて
    # （キーキャップまで。プレビュー用のキャップは印刷用より少し高い）、右は右手のケース。
    lo, hi = _box(items, "left_", CASE)
    _lo_l, hi_l = _box(items, "left_")
    lo_r, hi_r = _box(items, "right_", CASE)
    font = _font(26)
    # 枠は、形と寸法線、数字が収まるように決める（背の高い姿勢では、既定の枠より広げる）
    pad = 24.0 + max(font.getlength(f"{v:.2f} mm") for v in (hi_l[2], hi_r[2]))     # 寸法線から数字の端と余白まで（画素）
    size, width, centre_z = _fit((1500, 520), 290.0, 30.0,
                                 reach=lambda s: max(-lo[0], hi_r[0]) + 7.0 + pad / s,
                                 top=lambda s: hi[2] + 22.0 + 30.0 / s, bottom=lambda s: -7.0 - 42.0 / s)
    img = shoot(items + [("backdrop", "desk", wall)], (0.0, -900.0, centre_z),
                (0.0, 0.0, centre_z), size, spp or 256, ortho_width=width)
    scale = size[0] / width

    def px(x: float, z: float) -> tuple[float, float]:
        return (size[0] / 2 + x * scale, size[1] / 2 - (z - centre_z) * scale)

    draw = ImageDraw.Draw(img)
    _dimension(draw, px(lo[0], -7), px(hi[0], -7), f"{hi[0] - lo[0]:.1f} mm", font)
    _dimension(draw, px(lo_r[0], -7), px(hi_r[0], -7), f"{hi_r[0] - lo_r[0]:.1f} mm", font)
    _dimension(draw, px(lo[0] - 7, 0), px(lo[0] - 7, hi_l[2]), f"{hi_l[2]:.1f} mm", font)
    _dimension(draw, px(hi_r[0] + 7, 0), px(hi_r[0] + 7, hi_r[2]), f"{hi_r[2]:.2f} mm", font, side="right")
    from omnis_a.section_views import font as jp_font

    draw.text(
        px(lo[0] + 4, hi[2] + 22),
        f"キー面　左右 {p.tilt:g}°・前後 {p.slope:g}°　　高さは左が表示用キャップ込み、右がケースのみ",
        fill=(40, 40, 40),
        font=jp_font(24),
        anchor="lm",
    )
    return img


def side(p: Params, spp: int | None = None) -> Image.Image:
    """右のケースを、内側の真横から見た図（平行投影）。角のファセットのトラックボールと、奥行き・高さを示す。"""
    half = populated(p, "right", look=True)
    items = [(f"right_{group}", GROUP_MATERIAL[group], m) for group, m in half.items()]
    lo, hi = _box(items, "right_", CASE)
    _lo_all, hi_all = _box(items)
    mid_y = (lo[1] + hi[1]) / 2.0
    font = _font(26)
    pad = 24.0 + max(font.getlength(f"{v:.2f} mm") for v in (hi_all[2], hi[2]))
    size, width, centre_z = _fit((1500, 680), 200.0, 36.0,
                                 reach=lambda s: (hi[1] - lo[1]) / 2.0 + 7.0 + pad / s,
                                 top=lambda s: hi_all[2] + 28.0 / s, bottom=lambda s: -7.0 - 42.0 / s)
    backdrop = ("backdrop", "desk", geom.box(-410.0, -400.0, -2000.0, 2000.0, 0.0, 2000.0))
    img = shoot(items + [backdrop], (900.0, mid_y, centre_z), (0.0, mid_y, centre_z), size, spp or 256,
                ortho_width=width)
    scale = size[0] / width

    def px(y: float, z: float) -> tuple[float, float]:
        return (size[0] / 2 + (y - mid_y) * scale, size[1] / 2 - (z - centre_z) * scale)

    draw = ImageDraw.Draw(img)
    from omnis_a.section_views import font as jp_font

    _dimension(draw, px(lo[1], -7), px(hi[1], -7), f"{hi[1] - lo[1]:.2f} mm", jp_font(20))
    footer = "高さは左が表示用キャップ込み、右がケースのみ。底面からM2ネジで固定します。"
    _dimension(draw, px(lo[1] - 7, 0), px(lo[1] - 7, hi_all[2]), f"{hi_all[2]:.1f} mm", font)
    _dimension(draw, px(hi[1] + 7, 0), px(hi[1] + 7, hi[2]), f"{hi[2]:.2f} mm", font, side="right")
    framed = Image.new("RGB", (img.width, img.height + 53), (243, 242, 240))
    framed.paste(img, (0, 0))
    ImageDraw.Draw(framed).text(
        (img.width / 2, img.height + 26), footer, font=jp_font(24), fill=(40, 40, 40), anchor="mm"
    )
    return framed


def detail(p: Params, side: str, spp: int | None = None) -> Image.Image:
    """右手側だけを親指側の斜め手前からアップで描く（角のトラックボールと親指キーの位置関係の確認用）。"""
    half = populated(p, side, look=True)
    sign = -1 if side == "right" else 1
    items = [
        (f"{side}_{group}", GROUP_MATERIAL[group], m.mirror((1, 0, 0)) if sign < 0 else m)
        for group, m in half.items()
    ]
    lo, hi = _box(items)
    cx, cy, cz = (lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0
    target = (cx + sign * 8.0, cy - 8.0, cz + 2.0)
    origin = (cx + sign * 175.0, cy - 165.0, cz + 110.0)
    return shoot(items, origin, target, (1200, 900), spp or 256, fov=38.0)


def _flat_plate(p: Params, side_name: str) -> list[tuple[str, str, object]]:
    """プレートを平らに置き、スイッチとキーキャップを付けた状態（下面が z = 0）。"""
    lay = assembly.layout(p, side_name)
    lift = (0.0, 0.0, p.seat_t)
    items = [("plate", "case", assembly.plate_deck(p, side_name).translate(lift))]
    caps = housings = None
    upper = parts.switch(p)[0]
    for key in lay.keys:
        cap = parts.place_on_key(p, key, parts.keycap_look(p, key)).translate(lift)
        if key.kind == "voice":
            items.append(("voice", "voice", cap))
        else:
            caps = cap if caps is None else caps + cap
        h = parts.place_on_key(p, key, upper + parts.stem(p)).translate(lift)
        housings = h if housings is None else housings + h
    items += [("caps", "caps", caps), ("housings", "switch", housings)]
    if lay.wheel is not None:
        items.append(("wheel", "wheel", parts.wheel_in_place(p, lay).translate(lift)))
        items.append(("axle", "wheel", parts.axle_in_place(p, lay).translate(lift)))
    return items


def layout(p: Params, spp: int | None = None) -> Image.Image:
    """プレートを平らに置いて真上から見た配置。下が手前。"""
    gap = 26.0
    items = []
    for side_name in assembly.SIDES:
        lay = assembly.layout(p, side_name)
        shift = gap / 2.0 + lay.u_in
        for name, material, m in _flat_plate(p, side_name):
            if side_name == "left":
                m = m.translate((-shift, 0.0, 0.0))
            else:
                m = m.mirror((1.0, 0.0, 0.0)).translate((shift, 0.0, 0.0))
            items.append((f"{side_name}_{name}", material, m))
    decks = shoot(
        items, (0.0, 2.3, 900.0), (0.0, 2.3, 0.0), (1500, 720), spp or 256, ortho_width=236.0, up=(0, 1, 0)
    )
    from omnis_a import section_views as v, left_views

    im = Image.new("RGB", (1500, 1160), v.BG)
    im.paste(decks)
    for i, (side, label) in enumerate(
        (
            ("left", "左コーナー　ダイヤル・1.75uクリック2段・音声入力"),
            ("right", "右コーナー　55 mmトラックボール"),
        )
    ):
        h = assembly.half(p, side)
        r, _ = shell.ball_cup_frame(p, assembly.layout(p, side))
        names = (
            ("corner_module", "control_frame", "wheel", "voice_cap", "click_caps")
            if side == "left" else ("ball_cup", "ball_bezel", "ball")
        )
        palette = left_views.PALETTE if side == "left" else v.COLOURS
        v.projection(
            im, [(k, h[k]) for k in names], (180 + 750 * i, 750, 570 + 750 * i, 1076), -r[:, 2], palette
        )
        v.words(im, (375 + 750 * i, 1104), label, 22, anchor="mt")
    return im


def feet(p, stl, spp):
    """くぼみとざぐりを見比べる。右は貼り付け後のゴム足を色分けした。"""
    from check import load_manifold
    from manifold3d import Manifold
    from omnis_a import fasteners

    items = []
    for side, dx in (("left", -113), ("right", 113)):
        foot = load_manifold(stl / (side + "_foot.stl"))[1]
        from omnis_a import battery
        receiver = battery.roof()
        foot += receiver if side == "left" else receiver.mirror((1, 0, 0))
        foot += load_manifold(stl / (side + "_battery_cap.stl"))[1]
        items.append((side, "caps", foot.rotate((180, 0, 0)).translate((dx, 0, 52))))
        if side == "right":
            lay = assembly.layout(p, side)
            # SJ-5302の公称径と高さに合わせた半楕球。平面をくぼみの天井に合わせる。
            dome = Manifold.sphere(1, 128).trim_by_plane((0, 0, -1), 0)
            dome = dome.scale((p.pad_d / 2, p.pad_d / 2, p.pad_h))
            pads = geom.union_all(dome.translate((*c, p.pad_pocket_depth)) for c in shell.pad_centres(p, lay))
            socket = Manifold.cylinder(1.2, .866, .866, 6)
            bolts = geom.union_all(j.screw() - j.world(socket.translate((0, 0, j.grip + 1)))
                                   for j in fasteners.joints(p, lay) if j.group == "底面")
            # パーツは組立座標なので、右のSTLと同じ向きに鏡映してから裏返す。
            for name, material, m in (("pads", "pad", pads), ("screws", "case", bolts)):
                items.append((name, material, m.mirror((1, 0, 0)).rotate((180, 0, 0)).translate((dx, 0, 52))))
    return shoot(items, (0, -175, 440), (0, 4.8, 52), (1720, 790), spp or 192,
                 ortho_width=238, desk="bed", exposure=1.25, grazing=True)


def io_meshes(p, stl, side, old=False):
    from check import load_manifold

    def mesh(name):
        return load_manifold(stl / (name + ".stl"))[1]

    origin = np.array([50.0, 42.45, 7.8] if old else p.rear_origin)
    if side == "right":
        origin[0] *= -1
    stage = {
        "base": mesh(side + "_base").translate([0, 0, p.foot_h] - origin),
        "foot": mesh(side + "_foot").translate(-origin),
        "rear_pcb": mesh("rear_usb_pcb_mock"),
    }
    if not old:
        from omnis_a import rear as io

        stage["rear_pcb"] += io.metal(p)
        stage["slider"] = mesh("rear_switch_slider").rotate((180, 0, 0)).translate((p.switch_x, 0, 6.85))
    return stage


def rear_stage(h, old=False, plugged=False):
    from omnis_a import rear as io

    y = 0 if old else 1.60
    board = h["rear_pcb"]
    usb = board ^ geom.box(-5, 5, -8.6, 2, 1.601, 6)
    centre = 3.3 if old else 3.24
    cut = io.along_y(io.rounded(0, centre, 8.45, 2.64, 1.32), y - 7.15, y + 0.1)
    stage = [(k, GROUP_MATERIAL[k], m) for k, m in h.items() if k != "rear_pcb"]
    stage += [
        ("port", "case", usb - cut),
        ("tongue", "switch", geom.box(-3, 3, y - 7.25, y - 0.64, centre - 0.27, centre + 0.27)),
        ("board", "wheel", board - usb),
    ]
    if plugged:
        stage += [
            ("mould", "caps", io.along_y(io.rounded(0, centre, 12.6, 6.6, 2), y, y + 15)),
            (
                "lead",
                "foot",
                geom.Manifold.cylinder(30, 2, 2, 64).rotate((-90, 0, 0)).translate((0, y + 15, centre)),
            ),
        ]
    return stage


def rear(p, stl, spp, earlier=None):
    from omnis_a import section_views as v

    if earlier:
        title = "背面の開口とプラグの収まり"
        sub = "同じ縮尺で比べています。下段は幅 12.60 mm の USB-C プラグを挿した状態です。"
        panels = [
            ("A-5.7.0-35deg", io_meshes(p, earlier, "left", True)),
            (MODEL, io_meshes(p, stl, "left")),
        ]
    else:
        title = "USB-C と電源スライダー"
        sub = "黒ベースと一体のベゼルです。銀ケースとの目地は 0.18 mm、つまみの先端は外面から 0.15 mm 奥にあります。"
        panels = [("右手", io_meshes(p, stl, "right")), ("左手", io_meshes(p, stl, "left"))]
    out = v.sheet(title, sub)
    sections = v.sheet(
        "背面基板とケースの縦断面",
        "上段は USB-C の中心、下段は電源スイッチの中心で切りました。右がケースの外側です。",
    )
    for i, (label, h) in enumerate(panels):
        x = 40 + 725 * i
        old = "slider" not in h
        for img in (out, sections):
            v.words(img, (x + 347, 156), label, 25, anchor="mt")
        for j, offset in enumerate(((0, 180, 0), (65, 150, 37))):
            height = 7.8 if old else p.rear_origin[2]
            target = np.array([6.1, 1, 3.6 + height])
            stage = rear_stage(h, old, j == 1 and (earlier is not None or i == 1))
            stage = [(key, mat, m.translate((0, 0, height))) for key, mat, m in stage]
            view = shoot(
                stage, target + offset, target, (694, 324), spp or 256, ortho_width=38, exposure=2.15
            )
            out.paste(view, (x, 205 + 341 * j))
            z = 204 + 296 * j
            plane = (14.5 if old else p.switch_x) if j else 0
            v.slice_scene(
                sections,
                h if old else v.rear_section(h, p, np.eye(3), np.zeros(3)),
                np.array([plane, 0, 0]),
                np.eye(3)[1:],
                (x, z, x + 694, z + 234),
                (-11, -2.8, 5, 11),
            )
            text = (
                ("シェルと基板端が同じ位置", "横向きのつまみを想定")
                if old
                else ("基板端から 1.30 mm 張り出すシェル", "垂直の突起を左右から挟むフォーク")
            )[j]
            v.words(sections, (x + 347, z + 240), text, 19, anchor="mt")
    if earlier:
        v.legend(sections, {k: v.COLOURS[k] for k in ("base", "foot", "rear_pcb", "switch_lower", "slider")}, y0=836)
        sections.save(workdir.scratch("compare_a570_vs_a571_rear_section.png"))
        out.save(workdir.scratch("compare_a570_vs_a571_rear.jpg"), quality=96)
    return out


def parts_sheet(p: Params, spp: int | None = None) -> Image.Image:
    """Render every print orientation in its own panel, with a separate label."""
    from omnis_a import section_views as v
    from estimate import ORDER

    todo = build.all_parts(p)
    img = Image.new("RGB", (1560, 360 * (1 + (len(ORDER) - 2) // 5)), v.BG)
    for i, name in enumerate(ORDER):
        # Six large shell parts on the first row, then five items per row.
        row, col = divmod(i-1, 5) if i >= 6 else (0, i)
        x, y = (col*312+26 if row else col*260), row*360
        material = (
            "base"
            if "base" in name or name in ("roof_fit_test", "web_fit_test")
            else "foot"
            if "foot" in name or name in ("rear_switch_slider", "rear_fit_test")
            else "main_pcb"
            if "pcb" in name
            else "ball_cup"
            if "cup" in name or "bezel" in name
            else "battery"
            if "aa_" in name
            else "plate"
        )
        v.projection(img, [(material, todo[name])], (x + 15, y + 34, x + 245, y + 258), (1, -1, 1.2))
        labels = {
            "plate": "プレート",
            "plate_key": "段付きキー ×4",
            "base": "銀ケース",
            "foot": "黒ベース",
            "ball_cup": "ボールカップ",
            "ball_bezel": "八角ベゼル",
            "ball_bezel_fit_cup": "ベゼル試験カップ",
            "wheel": "ダイヤル",
            "corner_module": "操作モジュール",
            "control_frame": "操作部の八角枠",
            "main_pcb_mock": "仮メイン基板",
            "corner_pcb_mock": "仮コーナー基板",
            "ball_pcb_mock": "仮光学基板",
            "dial_fit_test": "ダイヤル嵌合試験片",
            "insert_fit_test": "圧入試験片",
            "rear_switch_slider": "電源スライダー ×2",
            "roof_fit_test": "角窓の屋根接合部",
            "web_fit_test": "縦リブ横のくさび",
            "latch_fit_test": "八角枠の爪",
            "landing_fit_test": "八角枠の受け",
            "light_fit_test": "親指キーの反射面",
            "crest_fit_test": "頂部の合わせ目",
            "rear_fit_test": "背面試験片",
            "rear_usb_pcb_mock": "背面基板 ×2",
            "corner_washer": "基板押さえ ×2",
            "corner_clamp": "窓枠押さえ ×2",
            "encoder_mock": "仮エンコーダー",
            "encoder_retainer": "エンコーダー押さえ",
            "aa_mock": "単三模型 ×2",
            "battery_cap": "電池蓋",
            "battery_leaf": "板ばね",
            "battery_roof": "電池受け",
            "battery_fit_test": "電池室の試験台",
            "sensor_mock": "センサー外形",
            "fit_test": "スイッチ試験片",
            "cap_fit_test": "キャップ嵌合試験片",
            "keycap_1u": "1uキャップ ×34",
            "keycap_space": "1.75uクリック×2",
            "keycap_enter": f"{p.enter_w:g}u 右Enter・左Space",
            "keycap_voice": "音声入力キャップ",
        }
        side = "左" if name.startswith("left_") else "右" if name.startswith("right_") else ""
        part = name.split("_", 1)[1] if side else name
        if part == "aa_mock":
            side = ""
        v.words(img, (x + 130, y + 281), side + labels[part], 19, anchor="mt")
        v.words(img,(x+130,y+313),name+".stl",15,anchor="mt")
    return img


MATERIALS["caps_flat"] = MATERIALS["caps"]      # 印刷用のキャップ（角のある形）は面で分けて描く
VIEWS = ("hero", "left", "right", "seat", "front", "rear", "side", "feet", "layout", "parts", "sections", "trim", "battery", "bezel", "ears")


def compare_previous(p, stl, files, earlier, spp):
    """Use the original print meshes for all changed visible parts in A-5.6."""
    from check import load_manifold
    from omnis_a import fasteners, fixture_checks, section_views as v

    def old(name):
        return load_manifold(earlier / ("right_" + name + ".stl"))[1]

    lay = assembly.layout(p, "right")
    h = fixture_checks.pose_parts(p, stl, files, load_manifold)
    pin = old("lock_pin").mirror((1, 0, 0))
    previous = dict(h)
    previous.update(base=old("base").mirror((1, 0, 0)).translate((0, 0, p.foot_h)),
                    foot=old("foot").mirror((1, 0, 0)),
                    plate=shell.to_world(p, lay, old("plate").mirror((1, 0, 0)).translate((0, 0, -3.2))),
                    main_pcb=shell.to_world(p, lay, old("main_pcb_mock").mirror((0, 0, 1)).translate((0, 0, -3.35))),
                    pins=pin.rotate((0, 0, 180)).translate((50, -47.05, 7.6)) + pin.translate((33, 45.1, 7.6)))
    jobs = fasteners.joints(p, lay)
    h["bolts"] = geom.union_all(j.screw() for j in jobs)
    h["brass"] = geom.union_all(j.brass(p) for j in jobs)
    material = GROUP_MATERIAL | {"pins": "foot", "brass": "voice", "bolts": "wheel", "main_pcb": "voice"}
    image = Image.new("RGB", (1840, 1410), v.BG)
    v.words(image, (50, 32), "右手の締結部とメイン基板の高さ", 40)
    r, o = shell.frame(p, lay)
    for i, (body, label) in enumerate(((previous, "A-5.6.0-35deg"), (h, MODEL))):
        x = 40 + 902*i
        v.words(image, (x+430, 110), label, 32, anchor="mt")
        parts = ("base", "plate", "caps", "switch_upper", "ball_cup", "ball", "foot", "pins")
        items = [(k, material[k], body[k].mirror((1, 0, 0))) for k in parts if k in body]
        image.paste(shoot(items, (8, -275, 98), (-54, -5, 44), (858, 576), spp,
                          ortho_width=161, exposure=1.08), (x, 165))
        # An identically framed detail lets the viewer see the former pin hole.
        detail = shoot(items, (-23, -260, 36), (-50, -45, 10), (858, 228), spp, ortho_width=70)
        image.paste(detail, (x, 745))
        v.words(image, (x+430, 989), ("手前の壁に割りピン" if i==0 else "側面の穴を廃止。底からネジ止め"), 23, anchor="mt")
        section = []
        for k in ("plate", "main_pcb", "brass", "bolts"):
            if k not in body:
                continue
            deck = geom.move(body[k], r.T, -r.T @ o)
            m = deck ^ geom.box(10, 54, -13, -4, -9, 7)
            if not m.is_empty():
                section.append((k, material[k], m.translate((0, 0, 10))))
        image.paste(shoot(section, (32, -165, 10), (32, -13, 9), (858, 278), spp,
                          ortho_width=47, desk="bed", exposure=1.12), (x, 1047))
        v.words(image, (x+430, 1344), "基板上面  " + ("−3.35 mm" if not i else "−2.20 mm    M2 × 5 mm"), 24, anchor="mt")
    image.save(workdir.scratch("compare_a560_vs_a571.png"))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("views", nargs="*", metavar="図", help=" ".join(VIEWS))
    ap.add_argument("--spp", type=int, help="1画素あたりの試行回数（粗く速く見たいときに小さくする）")
    ap.add_argument("--stl", type=Path, default=HERE / "stl", help="STL と build.json のある場所")
    ap.add_argument("--tilt", type=float, help="この左右の傾きで出した傾斜台の形で描く")
    ap.add_argument("--slope", type=float, help="この前後の傾きで出した傾斜台の形で描く")
    ap.add_argument("--out", type=Path, help="画像の出し先")
    ap.add_argument("--compare-stl", type=Path, help="A-5.7.0-35deg の背面または A-5.6.0-35deg の締結部と比較する")
    ap.add_argument("--ears-before", type=Path, help="ears の比較図で左に描く A-5.7.7-35deg（cb372be）の STL の置き場")
    args = ap.parse_args()
    wanted = args.views or [view for view in VIEWS if view != "ears"]
    unknown = [v for v in wanted if v not in VIEWS]
    if unknown:
        ap.error(f"知らない図です: {' '.join(unknown)}")
    stl = args.stl.expanduser().resolve()
    # 古い形式の記録、別の版のコードで作った一式、STL の中身が記録と合わない一式なら、ここで知らせて止まる
    # （記録の寸法のまま、別の形を描かない）
    _p_plate, p, _files = manifest.load_intact_set(stl, args.tilt, args.slope)
    if args.out is None:
        tag = manifest.posture_tag(args.tilt, args.slope)
        args.out = PREVIEW if (stl == HERE / "stl" and not tag) else workdir.scratch("preview", stl.name + tag)
    args.out.mkdir(parents=True, exist_ok=True)
    print(f"寸法は {stl / manifest.NAME} の記録から：モデルの版 {MODEL}、姿勢は左右 {p.tilt:g}°、前後 {p.slope:g}°、"
          f"{manifest.describe(p)}。出し先は {args.out}")
    reference = Image.open(REFERENCE).convert("RGB")

    def save(img: Image.Image, name: str) -> None:
        img.save(args.out / name, quality=90)
        print(f"  {name}  {img.width} × {img.height}")

    if args.compare_stl and (args.compare_stl / "rear_usb_pcb_mock.stl").exists():
        rear(p, stl, args.spp, args.compare_stl)
    elif args.compare_stl:
        compare_previous(p, stl, _files, args.compare_stl, args.spp or 128)
    for name in wanted:
        if name == "hero":
            img = hero(p, args.spp)
            save(img, "hero.jpg")
            save(stack(reference, img), "compare.jpg")
        elif name in ("left", "right"):
            save(detail(p, name, args.spp), f"{name}.jpg")
        elif name == "seat":
            save(seat(p, args.spp), "seat.jpg")
        elif name == "rear":
            save(rear(p, stl, args.spp), "rear.jpg")
        elif name == "front":
            save(front(p, args.spp), "front.jpg")
        elif name == "side":
            save(side(p, args.spp), "side.jpg")
        elif name == "feet":
            save(feet(p, stl, args.spp), "feet.jpg")
        elif name == "layout":
            save(layout(p, args.spp), "layout.jpg")
        elif name == "bezel":
            from omnis_a import bezel_views
            for sheet, file in bezel_views.render(populated(p, "right", look=True), shoot,
                                                  MATERIALS, GROUP_MATERIAL, args.spp or 128):
                save(sheet, file)
        elif name == "battery":
            from omnis_a import battery_views
            for file, sheet in battery_views.render(p, shoot, MATERIALS, args.spp or 96):
                save(sheet, file)
        elif name == "sections":
            from check import load_manifold
            from omnis_a import production_views
            production_views.render(p, stl, _files, args.out, load_manifold)
        elif name == "trim":
            from omnis_a import trim_view
            save(trim_view.render(), "rear_trim.png")
        elif name == "parts":
            save(parts_sheet(p, args.spp), "parts.jpg")
        elif name == "ears":
            if args.ears_before is None:
                ap.error("ears には --ears-before で A-5.7.7-35deg の STL の置き場を指定してください")
            from check import load_manifold
            from omnis_a import encoder_views
            sheets = encoder_views.render(p, stl, _files, args.ears_before.expanduser().resolve(), load_manifold,
                                          shoot, args.spp or 256)
            for file, img in sheets.items():
                save(img, file)


if __name__ == "__main__":
    main()
