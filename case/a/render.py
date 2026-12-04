"""プレビュー画像を preview/ に出す。

    .venv/bin/python render.py              # すべての図
    .venv/bin/python render.py hero front   # 選んだ図だけ

    hero     参考画像と同じカメラ（手前のやや上から、左右を並べる）。compare.jpg も出す
    seat     座った目の高さから
    front    真正面（平行投影）
    side     内側の真横（平行投影）
    layout   プレートを平らに置いて真上から
    parts    印刷する部品を、印刷する向きのまま並べた図

    .venv/bin/python render.py --tilt 20 --slope 0   # 傾斜台を left_base_tilt20_slope0.stl などに替えた形
    .venv/bin/python render.py --stl ~/omnis-hole142  # 別の場所に出した一式

形は STL を読むのではなく、build.py と同じ関数から直接作る。寸法は既定値ではなく、STL と同じ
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
    "ball": {"type": "principled", "base_color": {"type": "rgb", "value": [0.018, 0.018, 0.019]},
             "roughness": 0.40, "specular": 0.5},
    "wheel": {"type": "principled", "base_color": {"type": "rgb", "value": [0.05, 0.05, 0.055]},
              "metallic": 0.9, "roughness": 0.38},
    "switch": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.012, 0.012, 0.012]}},
    "desk": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.345, 0.285, 0.255]}},
    "bed": {"type": "diffuse", "reflectance": {"type": "rgb", "value": [0.20, 0.20, 0.21]}},
}

GROUP_MATERIAL = {
    "plate": "case", "base": "case", "foot": "foot", "ball_cup": "caps", "caps": "caps", "voice_cap": "voice",
    "ball": "ball", "wheel": "wheel", "axle": "wheel", "switch_upper": "switch",
    "switch_lower": "switch", "switch_pins": "switch", "switch_leg": "switch", "stems": "switch",
}
GROUP_MATERIAL.update(main_pcb="voice", ball_pcb="voice", lock_pins="foot", sockets="switch", battery="wheel", sensor_chip="switch")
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


def _lights(mi, scale: float) -> dict:
    def panel(origin, target, w, h, radiance):
        to_world = mi.ScalarTransform4f().look_at(origin=origin, target=target, up=[0, 0, 1]) @ \
            mi.ScalarTransform4f().scale([w / 2.0, h / 2.0, 1.0])
        return {"type": "rectangle", "to_world": to_world,
                "emitter": {"type": "area", "radiance": {"type": "rgb", "value": radiance}}}

    k = scale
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
          desk: str = "desk", light: float = 1.0, exposure: float = 1.0, up=(0, 0, 1)) -> Image.Image:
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
    scene.update(_lights(mi, light))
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

def pair(p: Params, gap: float, yaw: float = 0.0, look: bool = True) -> list[tuple[str, str, object]]:
    """左右を机の上に並べた状態。足もとの内側の手前の角どうしの間隔が gap。

    yaw を渡すと、その角を軸に、内側が手前へ出る向きへ左右をそれぞれ回す（度）。
    """
    out = []
    for side in assembly.SIDES:
        half = assembly.half(p, side, look=look)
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
    pad = 24.0 + max(font.getlength(f"{v:.1f} mm") for v in (hi_l[2], hi_r[2]))     # 寸法線から数字の端と余白まで（画素）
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
    _dimension(draw, px(hi_r[0] + 7, 0), px(hi_r[0] + 7, hi_r[2]), f"{hi_r[2]:.1f} mm", font, side="right")
    draw.text(px(lo[0] + 4, hi[2] + 22), f"tilt {p.tilt:g}° / slope {p.slope:g}°", fill=(40, 40, 40),
              font=_font(24), anchor="lm")
    return img


def side(p: Params, spp: int | None = None) -> Image.Image:
    """右のケースを、内側の真横から見た図（平行投影）。角のファセットのトラックボールと、奥行き・高さを示す。"""
    half = assembly.half(p, "right", look=True)
    items = [(f"right_{group}", GROUP_MATERIAL[group], m) for group, m in half.items()]
    lo, hi = _box(items, "right_", CASE)
    _lo_all, hi_all = _box(items)
    mid_y = (lo[1] + hi[1]) / 2.0
    font = _font(26)
    pad = 24.0 + max(font.getlength(f"{v:.1f} mm") for v in (hi_all[2], hi[2]))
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
    _dimension(draw, px(lo[1], -7), px(hi[1], -7), f"{hi[1] - lo[1]:.1f} mm", font)
    _dimension(draw, px(lo[1] - 7, 0), px(lo[1] - 7, hi_all[2]), f"{hi_all[2]:.1f} mm", font)
    _dimension(draw, px(hi[1] + 7, 0), px(hi[1] + 7, hi[2]), f"{hi[2]:.1f} mm", font, side="right")
    return img


def right_detail(p: Params, spp: int | None = None) -> Image.Image:
    """右手側だけを親指側の斜め手前からアップで描く（角のトラックボールと親指キーの位置関係の確認用）。"""
    half = assembly.half(p, "right", look=True)
    # 右手は X 反転（内側が -X、外側が +X）
    items = [(f"right_{group}", GROUP_MATERIAL[group], m.mirror((1.0, 0.0, 0.0))) for group, m in half.items()]
    lo, hi = _box(items)
    cx, cy, cz = (lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0
    target = (cx - 8.0, cy - 8.0, cz + 2.0)
    origin = (cx - 175.0, cy - 165.0, cz + 110.0)
    return shoot(items, origin, target, (1200, 900), spp or 256, fov=38.0)


def _flat_plate(p: Params, side_name: str) -> list[tuple[str, str, object]]:
    """プレートを平らに置き、スイッチとキーキャップを付けた状態（下面が z = 0）。"""
    lay = assembly.layout(p, side_name)
    lift = (0.0, 0.0, p.plate_t)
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
    return shoot(items, (0.0, 2.3, 900.0), (0.0, 2.3, 0.0), (1500, 720), spp or 256,
                 ortho_width=236.0, up=(0, 1, 0))


def parts_sheet(p: Params, spp: int | None = None) -> Image.Image:
    """印刷する部品を、印刷する向きのまま並べる。番号は README の表と同じ。"""
    todo = build.all_parts(p)
    # (番号, 名前, 置く位置 x, y)
    spots = [(1, "left_plate", -186, -86), (2, "right_plate", -66, -86),
             (3, "left_base", -192, 22), (4, "right_base", -72, 22),
             (5, "left_foot", -192, 204), (6, "right_foot", -72, 204),
             (7, "right_ball_cup", 64, 180),
             (8, "left_wheel", 64, -70), (9, "fit_test", 64, 30),
             (10, "keycap_1u", 92, -74), (11, "keycap_space", 126, -74),
             (12, "keycap_enter", 64, -22), (13, "keycap_voice", 104, -22),
             (14, "right_main_pcb_mock", 62, 75), (15, "right_ball_pcb_mock", 110, 25),
             (16, "right_lock_pin", 142, 25), (17, "right_aa_mock", 138, -22),
             (18, "right_sensor_mock", 165, 25)]
    items, labels = [], []
    for number, name, x, y in spots:
        m = todo[name]
        bb = m.bounding_box()
        m = m.translate((x - bb[0], y - bb[1], -bb[2]))
        material = "voice" if name == "keycap_voice" else "wheel" if name == "left_wheel" else \
            "foot" if name.endswith("_foot") else "caps" if (name.startswith("keycap") or name == "right_ball_cup") else "case"
        items.append((name, "caps_flat" if material == "caps" else material, m))
        # 黒フットは背の高い傾斜台の奥に並ぶので、番号は奥の縁に書く（手前の縁に書くと傾斜台に重なる）
        label_y = y + (bb[4] - bb[1]) + 9.0 if name.endswith("_foot") else y - 9.0
        labels.append((number, x + (bb[3] - bb[0]) / 2, label_y))
    target = (-12.0, 38.0, 22.0)
    cfg = dict(elevation=56.0, distance=1180.0, target=target)
    origin = _orbit(cfg)
    size, fov = (1500, 1080), 28.0
    img = shoot(items, origin, target, size, spp or 256, fov=fov, desk="bed", light=1.25)
    # 番号を、机の上の点をカメラに写した位置に書く
    eye, tgt = np.array(origin), np.array(target)
    fwd = (tgt - eye) / np.linalg.norm(tgt - eye)
    right = np.cross(fwd, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    upv = np.cross(right, fwd)
    focal = size[0] / 2 / math.tan(math.radians(fov) / 2)
    draw, font = ImageDraw.Draw(img), _font(30)
    for number, x, y in labels:
        d = np.array([x, y, 0.0]) - eye
        u, v, w = d @ right, d @ upv, d @ fwd
        cx, cy = size[0] / 2 + focal * u / w, size[1] / 2 - focal * v / w
        draw.ellipse([cx - 21, cy - 21, cx + 21, cy + 21], fill=(245, 245, 240))
        draw.text((cx, cy), str(number), fill=(20, 20, 20), font=font, anchor="mm")
    return img


MATERIALS["caps_flat"] = MATERIALS["caps"]      # 印刷用のキャップ（角のある形）は面で分けて描く
VIEWS = ("hero", "right", "seat", "front", "side", "layout", "parts", "sections")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("views", nargs="*", metavar="図", help=" ".join(VIEWS))
    ap.add_argument("--spp", type=int, help="1画素あたりの試行回数（粗く速く見たいときに小さくする）")
    ap.add_argument("--stl", type=Path, default=HERE / "stl", help="STL と build.json のある場所")
    ap.add_argument("--tilt", type=float, help="この左右の傾きで出した傾斜台の形で描く")
    ap.add_argument("--slope", type=float, help="この前後の傾きで出した傾斜台の形で描く")
    ap.add_argument("--out", type=Path, help="画像の出し先")
    args = ap.parse_args()
    wanted = args.views or list(VIEWS)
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

    for name in wanted:
        if name == "hero":
            img = hero(p, args.spp)
            save(img, "hero.jpg")
            save(stack(reference, img), "compare.jpg")
        elif name == "right":
            save(right_detail(p, args.spp), "right.jpg")
        elif name == "seat":
            save(seat(p, args.spp), "seat.jpg")
        elif name == "front":
            save(front(p, args.spp), "front.jpg")
        elif name == "side":
            save(side(p, args.spp), "side.jpg")
        elif name == "layout":
            save(layout(p, args.spp), "layout.jpg")
        elif name == "sections":
            from check import load_manifold
            from omnis_a import section_views
            section_views.render(p,stl,_files,args.out,load_manifold)
        elif name == "parts":
            save(parts_sheet(p, args.spp), "parts.jpg")


if __name__ == "__main__":
    main()
