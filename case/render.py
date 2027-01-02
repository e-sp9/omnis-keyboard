"""プレビュー画像を preview/ に出す。

    .venv/bin/python render.py              # すべての図
    .venv/bin/python render.py hero front   # 選んだ図だけ

    hero     左右を並べたブラックの外観
    hero_cotton_white    同じ配置のコットンホワイトの外観
    seat     座った目の高さから
    front    真正面（平行投影）
    trim     アッパーケースのサポートの取り外し方
    rear     背面の開口とプラグを挿した姿
    side     内側の真横（平行投影）
    feet     左はボトムベースの底面、右はゴム足と底ネジを取り付けた状態
    layout   プレートを平らに置いて真上から
    foam     左右のプレート裏とボトムベースに置いたフォーム
    bezel    八角ベゼルの取付・断面・清掃
    parts    造形部品31種類の一覧。キャップは支えを外した状態
    sections 内部、配線、断面と電池交換
    battery  電池の交換手順と電池室の断面
    ears     左エンコーダーの組み立て順と断面

    .venv/bin/python render.py --stl ~/omnis-hole142  # 別の場所に出した一式

背面と内部の図では STL を読み、外観の図では build.py と同じ関数を使う。寸法は STL と同じ
場所の build.json（build.py が書く、作ったときの寸法とコードの版の記録）から読む。古い形式の
記録や、別の版のコードで作った STL は、同じ形を作り直せないので、描く前にそう知らせて止まる。
STL の中身が記録のハッシュと合わないとき（build.json を残して STL だけ差し替えた一式）も、
記録の寸法と同じ形か分からないので、描く前に止まる。

stl/ の一式は preview/ に、それ以外は使い捨ての置き場（環境変数 OMNIS_SCRATCH、なければ
~/.cache/omnis-case）に出す。描画用の一時ファイルは、使い捨ての置き場の下に実行のたびに
作る専用のフォルダー（render-＊）に書き、終わるときにそのフォルダーだけを消す。

キーキャップは組立と同じ形を描く。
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
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import build  # noqa: E402
import scene_checks  # noqa: E402
import studio  # noqa: E402
from omnis_case import assembly, geom, manifest, parts, shell, workdir  # noqa: E402
from omnis_case.params import MODEL, Params  # noqa: E402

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


# 2色とも同じ位置から、長い焦点距離で撮る。
HERO = dict(gap=44.0, yaw=-6.0, elevation=24.0, distance=1500.0, fov=13.8, target=(0.0, 2.0, 33.0),
            size=(1600, 900), spp=4096)
# The seating coordinates also define the eye positions for the light audit.
SEAT = dict(gap=44.0, yaw=3.0, spp=2048, elevation=46.0, distance=490.0, fov=38.0, target=(0.0, 4.0, 34.0), size=(1500, 900))

MATERIALS = {
    **studio.FINISHES["black"],
    "pcb": studio.plastic([0.04, 0.085, 0.076], 0.6),
    "hardware": studio.plastic([0.34, 0.36, 0.38], 0.34) | {"metallic": 0.8},
    "pad": studio.plastic([0.20, 0.23, 0.26], 0.5),
    "foam": studio.plastic([0.01, 0.58, 0.42], 0.93),
    "desk": {"type": "diffuse", "reflectance": {"type": "rgb", "value": list(studio.WHITE)}},
}

GROUP_MATERIAL = {
    **dict.fromkeys(("plate", "base", "foot", "ball_cup", "ball_bezel", "ball_keeper", "caps", "voice_cap", "wheel",
                     "slider", "control_frame", "corner_module", "saddle", "journal", "clamps", "corner_bridge", "corner_latch", "click_caps"), "pla"),
    **dict.fromkeys(("switch_upper", "switch_lower", "switch_pins", "switch_leg", "stems", "sockets",
                     "sensor_chip", "encoder", "encoder_leads", "corner_sockets", "corner_switch", "corner_legs"), "switch"),
    **dict.fromkeys(("main_pcb", "ball_pcb", "rear_pcb", "corner_pcb"), "pcb"),
    "ball": "ball", "axle": "hardware", "battery": "hardware",
}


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


def _shape(name: str, material: str, manifold) -> dict:
    """形を Mitsuba に渡す。球は面で分けず、なめらかな球として渡す。"""
    if material == "ball":
        bb = manifold.bounding_box()
        centre = [(bb[0] + bb[3]) / 2, (bb[1] + bb[4]) / 2, (bb[2] + bb[5]) / 2]
        shape = {"type": "sphere", "center": centre, "radius": (bb[3] - bb[0]) / 2}
    else:
        mesh = manifold.to_mesh()
        path = _temp() / f"{name}.ply"
        studio.write_ply(path, *studio.corner_normals(np.asarray(mesh.vert_properties, float)[:, :3],
                                                      np.asarray(mesh.tri_verts), studio.crease(name)))
        shape = {"type": "ply", "filename": str(path)}
    shape["bsdf"] = {"type": "ref", "id": f"mat_{material}"}
    return shape


def _grazing_lights(mi, k: float, grazing: bool | str) -> dict:
    """浅いくぼみや刻印を見せる図の、低い位置からの光。"""
    def panel(origin, target, w, h, radiance):
        to_world = mi.ScalarTransform4f().look_at(origin=origin, target=target, up=[0, 0, 1]) @ \
            mi.ScalarTransform4f().scale([w / 2.0, h / 2.0, 1.0])
        return {"type": "rectangle", "to_world": to_world,
                "emitter": {"type": "area", "radiance": {"type": "rgb", "value": radiance}}}

    if grazing == "tray":
        return {
            "key": panel([-620, 330, 330], [0, 0, 0], 420, 300, [21*k]*3),
            "fill": panel([240, -640, 520], [0, 0, 0], 620, 420, [3.4*k]*3),
            "rim": panel([520, 420, 420], [0, 0, 0], 380, 260, [7*k]*3),
            "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [.24*k]*3}},
        }
    # 浅いくぼみの段差に影を落とし、ドームに細長い反射を入れる。
    return {
        "key": panel([-360, 100, 140], [0, 0, 52], 440, 78, [42*k, 41*k, 40*k]),
        "fill": panel([225, -320, 460], [0, 0, 52], 340, 420, [2.4*k, 2.5*k, 2.7*k]),
        "sky": {"type": "constant", "radiance": {"type": "rgb", "value": [0.09*k]*3}},
    }


def shoot(items, origin, target, size, spp: int, fov: float = 20.0, ortho_width: float | None = None,
          desk: str = "ground", light: float = 1.0, exposure: float = 1.0, up=(0, 0, 1), grazing: bool | str = False,
          finish: str = "black") -> Image.Image:
    """(名前, 材質, 形) の一覧を、決めたカメラで描く。ortho_width を渡すと平行投影。

    finish は樹脂の色と、その色に合わせた背景、灯り、露出の組。desk="paper" は
    組み立てと断面の説明図で、黒い樹脂の奥まで見えるように露出を上げる。
    """
    look = studio.SETS[finish]
    exposure *= look["exposure"] * (1.3 if desk == "paper" else 1.0)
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
    scene = {"type": "scene", "integrator": {"type": "path", "max_depth": 8}, "sensor": sensor}
    for name, bsdf in (MATERIALS | studio.FINISHES[finish]).items():
        scene[f"mat_{name}"] = dict(bsdf)
    scene["mat_ground"] = {"type": "diffuse", "reflectance": {"type": "rgb", "value": list(look["ground"])}}
    frame = studio.facing(mi, origin, target, up)
    # Keep the dimension labels and the underside views clear of the desk.
    if origin[2] > target[2]:
        scene["floor"] = studio.sweep(mi, _temp() / "sweep.ply", frame) | {"bsdf": {"type": "ref", "id": f"mat_{desk}"}}
    else:
        normal = geom.unit(np.array(origin) - target)
        centre = np.array(target) - normal * 250
        plane = mi.ScalarTransform4f().look_at(origin=list(centre), target=list(target), up=list(up))
        scene["paper"] = {"type": "rectangle", "to_world": plane @ mi.ScalarTransform4f().scale([500, 500, 1]),
                          "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [0.90, 0.90, 0.90]}}}
        if abs(origin[2] - target[2]) < 1e-6:       # 真横から見ると床は線になって写らない。照り返しだけを足す
            scene["floor"] = {"type": "rectangle", "to_world": frame @ mi.ScalarTransform4f().scale([700, 240, 1]),
                              "bsdf": {"type": "ref", "id": f"mat_{desk}"}}
        else:                                       # 下から見上げるときは、灯りも下へ回す
            frame = mi.ScalarTransform4f().translate([0, 0, 2 * float(target[2])]) @ frame @ \
                mi.ScalarTransform4f().rotate([0, 1, 0], 180)
    if grazing:
        scene.update(_grazing_lights(mi, light, grazing))
    else:
        scene.update(studio.lights(mi, frame, {k: v * light for k, v in look["gains"].items()}))
    for name, material, manifold in items:
        scene[name] = _shape(name, material, manifold)
    loaded = mi.load_dict(scene)
    acc, done, seed = None, 0, 0
    while done < spp:          # 一度に描く回数を抑え、メモリを使い切らないようにする
        n = min(128, spp - done)
        img = np.array(mi.render(loaded, spp=n, seed=seed))
        acc = img * n if acc is None else acc + img * n
        done += n
        seed += 1
    return Image.fromarray(studio.develop(acc / spp, exposure))


# ---- 並べ方 ---------------------------------------------------------------------

def exploded_items(p, side, half):
    """Keep the case, cell and their hardware separate for exploded views."""
    bare = scene_checks.loose_parts(p, side)
    plastic_parts = {"base", "foot", "battery_cap", "battery_roof", "battery_leaf"}
    items = [(name, "pla" if name in plastic_parts else "hardware", half.get(name, mesh))
             for name, mesh in bare.items()]
    scene_checks.check_items(items, bare)
    return items


def check_exploded(p, stl, files):
    """Check the same poses used by production_views.render without rendering images."""
    from check import load_manifold
    from omnis_case import fixture_checks, left_checks

    for side, pose in (("left", left_checks.pose), ("right", fixture_checks.pose_parts)):
        h = pose(p, stl, files, load_manifold)
        exploded_items(p, side, h)
        if side == "right":
            scene_checks.keeper_set(load_manifold(stl / files["right_ball_keeper"])[1], h["ball_cup"])


def populated(p, side, **kw):
    from omnis_case import battery, battery_checks, fasteners, rear
    h = assembly.half(p, side, **kw)
    if side == "right":
        from omnis_case import bezel, keeper
        h["ball_keeper"] = bezel.world(keeper.assembly(keeper.keeper()))
    h["foot"] += battery.lid(side) + battery.roof() + battery_checks.bent(battery_checks.catch()(0) + .00005)
    h["battery"] += battery.screws() + geom.union_all(battery.contacts().values())
    frame = fasteners.rear_frame(p, assembly.layout(p, side))
    h["slider"] = geom.move(rear.slider().translate((p.switch_x, 0, 0)), *frame)
    return h


def pair(p: Params, gap: float, yaw: float = 0.0, look: bool = True) -> list[tuple[str, str, object]]:
    """左右を机の上に並べた状態。足の底でいちばん内側にある角どうしの間隔が gap。

    yaw を渡すと、その角を軸に、内側が手前へ出る向きへ左右をそれぞれ回す（度）。
    """
    out = []
    for side in assembly.SIDES:
        half = populated(p, side, look=look)
        foot = geom.polygons(shell.foot_outline(p, assembly.layout(p, side)))[0]
        pivot = foot[foot[:, 0].argmax()]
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
                 fov=cfg["fov"], finish=cfg.get("finish", "black"))


def _font(size: int) -> ImageFont.ImageFont:
    for path in ("/System/Library/Fonts/Helvetica.ttc", "/System/Library/Fonts/SFNS.ttf",
                 "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default()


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
    items = pair(p, gap)
    # 寸法線は、描いた形そのものの外寸に合わせる。高さは左右それぞれの上端で、左は左手の形すべて
    # （キーキャップまで）、右は右手のケース。
    lo, hi = _box(items, "left_", CASE)
    _lo_l, hi_l = _box(items, "left_")
    lo_r, hi_r = _box(items, "right_", CASE)
    font = _font(26)
    # 枠は、形と寸法線、数字が収まるように決める（背の高い姿勢では、既定の枠より広げる）
    pad = 24.0 + max(font.getlength(f"{v:.2f} mm") for v in (hi_l[2], hi_r[2]))     # 寸法線から数字の端と余白まで（画素）
    size, width, centre_z = _fit((1500, 520), 290.0, 30.0,
                                 reach=lambda s: max(-lo[0], hi_r[0]) + 7.0 + pad / s,
                                 top=lambda s: hi[2] + 22.0 + 30.0 / s, bottom=lambda s: -7.0 - 42.0 / s)
    img = shoot(items, (0.0, -900.0, centre_z),
                (0.0, 0.0, centre_z), size, spp or 1024, ortho_width=width, exposure=1.25)
    scale = size[0] / width

    def px(x: float, z: float) -> tuple[float, float]:
        return (size[0] / 2 + x * scale, size[1] / 2 - (z - centre_z) * scale)

    draw = ImageDraw.Draw(img)
    _dimension(draw, px(lo[0], -7), px(hi[0], -7), f"{hi[0] - lo[0]:.1f} mm", font)
    _dimension(draw, px(lo_r[0], -7), px(hi_r[0], -7), f"{hi_r[0] - lo_r[0]:.1f} mm", font)
    _dimension(draw, px(lo[0] - 7, 0), px(lo[0] - 7, hi_l[2]), f"{hi_l[2]:.1f} mm", font)
    _dimension(draw, px(hi_r[0] + 7, 0), px(hi_r[0] + 7, hi_r[2]), f"{hi_r[2]:.2f} mm", font, side="right")
    from omnis_case.section_views import font as jp_font

    draw.text(
        px(lo[0] + 4, hi[2] + 22),
        f"キー面　左右 {p.tilt:g}°・前後 {p.slope:g}°　　高さは左がキーキャップ込み、右がケースのみ",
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
    img = shoot(items, (900.0, mid_y, centre_z), (0.0, mid_y, centre_z), size, spp or 1024,
                ortho_width=width, exposure=1.25)
    scale = size[0] / width

    def px(y: float, z: float) -> tuple[float, float]:
        return (size[0] / 2 + (y - mid_y) * scale, size[1] / 2 - (z - centre_z) * scale)

    draw = ImageDraw.Draw(img)
    from omnis_case.section_views import font as jp_font

    _dimension(draw, px(lo[1], -7), px(hi[1], -7), f"{hi[1] - lo[1]:.2f} mm", jp_font(20))
    footer = "高さは左がキーキャップ込み、右がケースのみ。底面からM2ネジで固定します。"
    _dimension(draw, px(lo[1] - 7, 0), px(lo[1] - 7, hi_all[2]), f"{hi_all[2]:.1f} mm", font)
    _dimension(draw, px(hi[1] + 7, 0), px(hi[1] + 7, hi[2]), f"{hi[2]:.2f} mm", font, side="right")
    framed = Image.new("RGB", (img.width, img.height + 53), img.getpixel((0, 0)))
    framed.paste(img, (0, 0))
    ImageDraw.Draw(framed).text(
        (img.width / 2, img.height + 26), footer, font=jp_font(24), fill=(40, 40, 40), anchor="mm"
    )
    return framed


def detail(p: Params, side: str, spp: int | None = None) -> Image.Image:
    """片側を親指側の斜め手前からアップで描く（角のトラックボールと親指キーの位置関係の確認用）。"""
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
    return shoot(items, origin, target, (1200, 900), spp or 1024, fov=38.0)


def _flat_plate(p: Params, side_name: str) -> list[tuple[str, str, object]]:
    """プレートを平らに置き、スイッチとキーキャップを付けた状態（下面が z = 0）。"""
    lay = assembly.layout(p, side_name)
    lift = (0.0, 0.0, p.seat_t)
    items = [("plate", "pla", assembly.plate_deck(p, side_name).translate(lift))]
    caps = housings = None
    upper = parts.switch(p)[0]
    for key in lay.keys:
        cap = parts.place_on_key(p, key, parts.keycap(p, key)).translate(lift)
        caps = cap if caps is None else caps + cap
        h = parts.place_on_key(p, key, upper + parts.stem(p)).translate(lift)
        housings = h if housings is None else housings + h
    items += [("caps", "pla", caps), ("housings", "switch", housings)]
    if lay.wheel is not None:
        items.append(("wheel", "pla", parts.wheel_in_place(p, lay).translate(lift)))
        items.append(("axle", "hardware", parts.axle_in_place(p, lay).translate(lift)))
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
        items, (0.0, 2.3, 900.0), (0.0, 2.3, 0.0), (1500, 720), spp or 1024, ortho_width=236.0, up=(0, 1, 0)
    )
    from omnis_case import section_views as v

    im = Image.new("RGB", (1500, 1160), v.BG)
    im.paste(decks)
    for i, (side, label) in enumerate(
        (
            ("left", "左コーナー　上下のクリック、ドラム、音声入力とマクロ"),
            ("right", "右コーナー　55 mmトラックボール"),
        )
    ):
        h = populated(p, side) if side == "right" else assembly.half(p, side)
        r, origin = shell.ball_cup_frame(p, assembly.layout(p, side))
        names = (
            ("corner_module", "control_frame", "wheel", "journal", "voice_cap", "click_caps", "corner_switch", "encoder")
            if side == "left" else ("ball_cup", "ball_keeper", "ball_bezel", "ball")
        )
        closeup = [(k, GROUP_MATERIAL[k], h[k]) for k in names]
        centre = sum(_box(closeup)) / 2
        if side == "left":
            # ドラムのすき間から見える基板やケースも、八角枠の範囲内で描く。
            view = geom.move(geom.prism(parts.ball_bezel_section(p), 0, 180), r, origin)
            for k, body in h.items():
                if k not in names:
                    visible = body ^ view
                    if not visible.is_empty():
                        closeup.append((k, GROUP_MATERIAL[k], visible))
        lift = np.array([0, 0, 200.0])          # 床に部品の影を落とさない
        closeup = [(k, material, body.translate(lift)) for k, material, body in closeup]
        centre = centre + lift
        image = shoot(closeup, centre - 300 * r[:, 2], centre, (524, 352), spp or 512,
                      ortho_width=126, up=r[:, 1], exposure=1.3)
        im.paste(image, (113 + i * 750, 740))
        v.words(im, (375 + 750 * i, 1104), label, 22, anchor="mt")
    return im


def feet(p, stl, spp):
    """くぼみとざぐりを見比べる。右は貼り付け後のゴム足を色分けした。"""
    from check import load_manifold
    from manifold3d import Manifold
    from omnis_case import fasteners

    items = []
    for side, dx in (("left", -113), ("right", 113)):
        foot = load_manifold(stl / (side + "_foot.stl"))[1]
        from omnis_case import battery
        receiver = battery.roof()
        foot += receiver if side == "left" else receiver.mirror((1, 0, 0))
        foot += load_manifold(stl / (side + "_battery_cap.stl"))[1]
        items.append((side, "pla", foot.rotate((180, 0, 0)).translate((dx, 0, 52))))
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
            for name, material, m in (("pads", "pad", pads), ("screws", "hardware", bolts)):
                items.append((name, material, m.mirror((1, 0, 0)).rotate((180, 0, 0)).translate((dx, 0, 52))))
    return shoot(items, (0, -175, 440), (0, 4.8, 52), (1720, 790), spp or 768,
                 ortho_width=238, exposure=1.6, grazing=True)


def io_meshes(p, stl, side):
    from omnis_case import fasteners, rear as io
    from check import load_manifold

    def mesh(name):
        return load_manifold(stl / (name + ".stl"))[1]

    origin = np.array(p.rear_origin)
    if side == "right":
        origin[0] *= -1
    stage = {
        "base": mesh(side + "_base").translate([0, 0, p.foot_h] - origin),
        "foot": mesh(side + "_foot").translate(-origin),
        "rear_pcb": fasteners.rear_board(p) + io.metal(p),
        "slider": mesh("rear_switch_slider").rotate((180, 0, 0)).translate((p.switch_x, 0, 6.85)),
    }
    return stage


def rear_stage(h, plugged=False):
    from omnis_case import rear as io

    y = 1.60
    board = h["rear_pcb"]
    usb = board ^ geom.box(-5, 5, -8.6, 2, 1.601, 6)
    centre = 3.24
    cut = io.along_y(io.rounded(0, centre, 8.45, 2.64, 1.32), y - 7.15, y + 0.1)
    stage = [(k, GROUP_MATERIAL[k], m) for k, m in h.items() if k != "rear_pcb"]
    stage += [
        ("port", "hardware", usb - cut),
        ("tongue", "switch", geom.box(-3, 3, y - 7.25, y - 0.64, centre - 0.27, centre + 0.27)),
        ("board", "pcb", board - usb),
    ]
    if plugged:
        stage += [
            ("mould", "switch", io.along_y(io.rounded(0, centre, 12.6, 6.6, 2), y, y + 15)),
            (
                "lead",
                "switch",
                geom.Manifold.cylinder(30, 2, 2, 64).rotate((-90, 0, 0)).translate((0, y + 15, centre)),
            ),
        ]
    return stage


def rear(p, stl, spp):
    from omnis_case import section_views as v

    out = v.sheet("USB-C と電源スライダー",
                  "ボトムベースと一体のベゼルです。アッパーケースとの目地は 0.18 mm、つまみの先端は外面から 0.15 mm 奥にあります。")
    for i, (side, label) in enumerate((("right", "右手"), ("left", "左手"))):
        x = 40 + 725 * i
        h = io_meshes(p, stl, side)
        v.words(out, (x + 347, 156), label, 25, anchor="mt")
        for j, offset in enumerate(((0, 180, 0), (65, 150, 37))):
            height = p.rear_origin[2]
            target = np.array([6.1, 1, 3.6 + height])
            stage = rear_stage(h, plugged=j == 1 and i == 1)
            stage = [(key, mat, m.translate((0, 0, height))) for key, mat, m in stage]
            view = shoot(
                stage, target + offset, target, (694, 324), spp or 1024, ortho_width=38, exposure=2.0
            )
            out.paste(view, (x, 205 + 341 * j))
    return out


def parts_items(p, stl, files):
    from check import load_manifold
    from estimate import ORDER

    todo = build.all_parts(p)
    items = [(name, "pla", todo[name]) for name in ORDER]
    scene_checks.check_items(items, {name: load_manifold(stl / files[name])[1] for name in ORDER})
    return items


def parts_sheet(p: Params, spp: int | None = None, *, stl=HERE / "stl", files=None) -> Image.Image:
    """Show each released STL, including the finished keys without print stands."""
    from omnis_case import section_views as v

    if files is None:
        _, _, files = manifest.load_intact_set(stl, None, None)
    items = parts_items(p, stl, files)
    img = Image.new("RGB", (1600, ((len(items) + 3) // 4) * 320), v.BG)
    labels = {
        "plate": "スイッチプレート",
        "plate_key": "段付きキー ×4",
        "base": "アッパーケース",
        "foot": "ボトムベース",
        "ball_cup": "ボールカップ",
        "ball_bezel": "八角ベゼル",
        "ball_keeper": "支持球カバー ×3",
        "wheel": "スクロールドラム",
        "wheel_journal": "ドラム手前の軸受",
        "corner_module": "操作モジュール",
        "control_frame": "操作部の八角枠",
        "rear_switch_slider": "電源スライダー ×2",
        "corner_bridge": "背当て板",
        "corner_latch": "かんぬき",
        "corner_clamp": "窓枠押さえ ×2",
        "encoder_retainer": "エンコーダー押さえ",
        "battery_cap": "電池蓋",
        "battery_leaf": "板ばね",
        "battery_roof": "電池受け",
        "keycap_1u": "4方向深皿 ×30",
        "keycap_home": "F・J ×2",
        "keycap_macro": "マクロキー ×1",
        "keycap_voice": "音声入力 ×1",
        "keycap_thumb_main": "右Enter・左Space ×2",
        "keycap_thumb_sub": "副親指キー ×4",
    }
    for i, (name, material, piece) in enumerate(items):
        row, col = divmod(i, 4)
        x, y = col * 400, row * 320
        if name == "right_ball_keeper":
            piece = geom.union_all(piece.translate((0, y, 0)) for y in (-9, 0, 9))
        bounds = np.array(piece.bounding_box()).reshape(2, 3)
        piece = piece.translate((0, 0, -bounds[0, 2]))
        centre = bounds.mean(0) - [0, 0, bounds[0, 2]]
        width = 1.65 * np.linalg.norm(np.ptp(bounds, axis=0))
        image = shoot([("piece", material, piece)], centre + np.array([220, -290, 290]), centre,
                      (388, 241), spp or 384, ortho_width=width)
        img.paste(image, (x + 6, y + 4))
        side = "左" if name.startswith("left_") else "右" if name.startswith("right_") else ""
        part = name.split("_", 1)[1] if side else name
        v.words(img, (x + 200, y + 253), side + labels[part], 21, anchor="mt")
        v.words(img, (x + 200, y + 285), name + ".stl", 16, anchor="mt")
    return img


def foam_sheet(p, stl, spp):
    from check import load_manifold
    from omnis_case import fixture_checks, foam, section_views as v

    page = Image.new("RGB", (1500, 1184), v.BG)
    for column, side in enumerate(assembly.SIDES):
        lay = assembly.layout(p, side)
        sign = 1 if side == "left" else -1
        for row, (kind, part) in enumerate((("plate", "plate"), ("floor", "foot"))):
            x, y = 24 + column * 738, 18 + row * 584
            body = load_manifold(stl / f"{side}_{part}.stl")[1]
            region = foam.read(side, kind)
            if kind == "plate":
                # Turn the printed plate over, keeping the thumb row at the front.
                pads = geom.prism(foam.footprint(region), 0, foam.GAP)
                if sign < 0:
                    pads = pads.mirror((1, 0, 0))
                objects = [("plate", "pla", body), ("pads", "foam", pads)]
                items = [(name, mat, m.rotate((0, 180, 0)).translate((0, 0, 9))) for name, mat, m in objects]
                centre, width = (-sign*32, 2, 6), 130
                caption = f"Plate underside    /    {len(region.geoms)} pads"
            else:
                pads = foam.installed(p, lay, kind, region)
                weights = fixture_checks.stack_solid(p, side)
                if sign < 0:
                    pads, weights = pads.mirror((1, 0, 0)), weights.mirror((1, 0, 0))
                items = [("foot", "pla", body), ("liner", "foam", pads), ("weights", "hardware", weights)]
                centre, width = (sign*52, 0, 10), 143
                caption = f"Base interior    /    {region.area:.0f} mm² taped"
            v.words(page, (x+350, y+16), f"{side.upper()}     /     {caption}", 24, anchor="mm")
            camera = np.array(centre) + (0, -26, 300)
            page.paste(shoot(items, camera, centre, (714, 518), spp or 512,
                             ortho_width=width, up=(0, 1, 0)), (x, y+44))
    return page


def tray_view(stl, spp):
    """Two copies at the same scale, with and without the finished keycaps."""
    import keycap_tray as tray
    import tray_checks

    board = tray_checks.load(stl)
    caps = tray_checks.caps(stl)
    items = [("empty", "pla", board.translate((64, 0, 0))), ("loaded", "pla", board.translate((-64, 0, 0)))]
    for i, place in enumerate(tray.seats()):
        items.append((f"cap_{i}", "pla", place.cap(caps[place.kind]).translate((-64, 0, 0))))
    return shoot(items, (0, -248, 294), (0, -6, 3), (2080, 1040), spp or 1024,
                 fov=40.5, exposure=1.2, grazing="tray")


VIEWS = ("keycap_tray", "hero", "hero_cotton_white", "left", "right", "seat", "front", "rear", "side", "feet", "layout", "foam", "parts", "sections", "trim", "battery", "bezel", "ears")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("views", nargs="*", metavar="図", help=" ".join(VIEWS))
    ap.add_argument("--spp", type=int, help="1画素あたりの試行回数（粗く速く見たいときに小さくする）")
    ap.add_argument("--stl", type=Path, default=HERE / "stl", help="STL と build.json のある場所")
    ap.add_argument("--tilt", type=float, help="この左右の傾きで出したアッパーケースの形で描く")
    ap.add_argument("--slope", type=float, help="この前後の傾きで出したアッパーケースの形で描く")
    ap.add_argument("--out", type=Path, help="画像の出し先")
    args = ap.parse_args()
    wanted = args.views or VIEWS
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

    def save(img: Image.Image, name: str) -> None:
        img.save(args.out / name, quality=95)
        print(f"  {name}  {img.width} × {img.height}")

    for name in wanted:
        if name in ("hero", "hero_cotton_white"):
            cfg = dict(HERO, spp=args.spp or HERO["spp"], finish="black" if name == "hero" else "cotton_white")
            save(view(p, cfg), f"{name}.jpg")
        elif name in ("left", "right"):
            save(detail(p, name, args.spp), f"{name}.jpg")
        elif name == "keycap_tray":
            save(tray_view(stl, args.spp), "keycap_tray.jpg")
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
            from omnis_case import bezel_views
            for sheet, file in bezel_views.render(populated(p, "right", look=True), shoot,
                                                  MATERIALS, GROUP_MATERIAL, args.spp or 512):
                save(sheet, file)
        elif name == "battery":
            from omnis_case import battery_views
            for file, sheet in battery_views.render(p, shoot, MATERIALS, args.spp or 384):
                save(sheet, file)
        elif name == "sections":
            from check import load_manifold
            from omnis_case import production_views
            check_exploded(p, stl, _files)
            production_views.render(p, stl, _files, args.out, load_manifold)
        elif name == "trim":
            from omnis_case import trim_view
            save(trim_view.render(), "rear_trim.png")
        elif name == "parts":
            save(parts_sheet(p, args.spp, stl=stl, files=_files), "parts.jpg")
        elif name == "foam":
            save(foam_sheet(p, stl, args.spp), "foam.jpg")
        elif name == "ears":
            from check import load_manifold
            from omnis_case import encoder_views
            sheets = encoder_views.render(p, stl, _files, load_manifold)
            for file, img in sheets.items():
                save(img, file)


if __name__ == "__main__":
    main()
