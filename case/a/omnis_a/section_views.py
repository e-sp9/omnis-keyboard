"""Dimensioned sections and assembly views, cut from the same manifolds as check.py."""

from pathlib import Path
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import assembly, fixtures, fixture_checks, geom, shell, workdir
from .params import MODEL

COLOURS = {
    "base": ("#b5bdc7", "銀ケース"),
    "foot": ("#32445a", "黒ベース・背面受け"),
    "plate": ("#71829a", "プレート"),
    "ball_cup": ("#84628e", "カップ"),
    "ball": ("#edcc88", "55 mm球"),
    "main_pcb": ("#238575", "メイン基板"),
    "ball_pcb": ("#cf5d52", "光学基板・レンズ"),
    "sensor_chip": ("#763c32", "センサー外形"),
    "sockets": ("#bc874b", "ソケット"),
    "switch_lower": ("#806c53", "スイッチ"),
    "battery": ("#7a9549", "単三ゲージ"),
    "weights": ("#829bc4", "ウエイト"),
    "wire": ("#db9a21", "配線"),
    "case_pins": ("#5492b2", "ケース固定ピン"),
    "card_pin": ("#5492b2", "基板固定ピン"),
}
BG = "#f8f9fa"
INK = "#243449"


def font(size):
    choices = list(Path("/System/Library/Fonts").glob("* W4.ttc"))
    for path in [*choices, Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")]:
        if path.is_file():
            return ImageFont.truetype(str(path), size)
    return ImageFont.load_default(size=size)


def words(im, xy, s, size=22, ink=INK, anchor=None):
    ImageDraw.Draw(im).text(xy, s, font=font(size), fill=ink, anchor=anchor)


def sheet(title, subtitle):
    im = Image.new("RGB", (1500, 920), BG)
    words(im, (52, 25), title, 38)
    words(im, (54, 87), subtitle, 21)
    ImageDraw.Draw(im).line((52, 133, 1448, 133), fill="#bfccd4", width=2)
    return im


def legend(im, palette=COLOURS):
    for i, (colour, label) in enumerate(palette.values()):
        x, y = 55 + (i % 5) * 288, 783 + (i // 5) * (32 if len(palette) > 15 else 39)
        ImageDraw.Draw(im).rectangle((x, y + 6, x + 19, y + 24), fill=colour)
        words(im, (x + 28, y), label, 18)


def slice_scene(im, h, origin, axes, box, ranges, palette=COLOURS):
    # An orthonormal right-handed frame whose third axis is the section normal.
    rot = np.stack([*axes, np.cross(*axes)], axis=1)
    x0, y0, x1, y1 = box
    u0, v0, u1, v1 = ranges
    scale = min((x1 - x0) / (u1 - u0), (y1 - y0) / (v1 - v0))

    def pixel(uv):
        u, v = uv[:2]
        return ((x0 + x1) / 2 + (u - (u0 + u1) / 2) * scale, (y0 + y1) / 2 - (v - (v0 + v1) / 2) * scale)

    for k in palette:
        if k not in h:
            continue
        m = geom.move(h[k], rot.T, -rot.T @ origin)
        if m.is_empty():
            continue
        polys = m.slice(0.0001).to_polygons()
        if not polys:
            continue
        alpha = Image.new("1", im.size)
        draw = ImageDraw.Draw(alpha)

        def area(poly):
            return np.sum(poly[:, 0] * np.roll(poly[:, 1], -1) - poly[:, 1] * np.roll(poly[:, 0], -1))

        for poly in sorted(polys, key=lambda row: -abs(area(row))):
            draw.polygon([pixel(pt) for pt in poly], fill=int(area(poly) > 0))
        # Clip each view to its own viewport.
        roi = tuple(map(int, box))
        im.paste(palette[k][0], roi, alpha.crop(roi))
    return pixel


def dash(im, a, b, ink="#586774"):
    a, b = np.array(a), np.array(b)
    d = np.linalg.norm(b - a)
    for t in np.arange(0, d, 13):
        ImageDraw.Draw(im).line(
            [tuple(a + (b - a) * t / d), tuple(a + (b - a) * min(t + 7, d) / d)], fill=ink, width=2
        )


def source_geometry(read):
    from .params import DEFAULT as p

    # The checked-in parent geometry is the comparison specimen. Extract into scratch.
    parent = "91135b23fcb76f68120d7210a6a05f18337214c4"
    lay = assembly.layout(p, "right")
    r, o = shell.ball_cup_frame(p, lay)
    # The specimen's ball sat at (76.5, -14.0, 43.5). Move its case with the ball so that both
    # sides of the comparison show the supports around the same ball.
    shift = tuple(shell.ball_centre(p) - np.array([76.5, -14.0, 43.5]))
    h = {}
    dest = workdir.scratch("reference", parent[:7])
    dest.mkdir(parents=True, exist_ok=True)
    for name in ("base", "foot", "ball_cup"):
        path = dest / f"right_{name}.stl"
        with path.open("wb") as stream:
            subprocess.run(
                ["git", "show", f"{parent}:case/a/stl/{path.name}"],
                cwd=Path(__file__).resolve().parent,
                stdout=stream,
                check=True,
            )
        m = read(path)[1]
        h[name] = geom.move(m, r, o) if name == "ball_cup" else m.mirror((1, 0, 0)).translate(shift)
        if name == "base":
            h[name] = h[name].translate((0, 0, p.foot_h))
    return h


def render(p, stl, files, out, read):
    h = fixture_checks.pose_parts(p, stl, files, read)
    c = shell.ball_centre(p)
    lay = assembly.layout(p, "right")
    r, o = shell.ball_cup_frame(p, lay)
    opt, _ = fixtures.optical_frame(p)
    vertical = np.array([0.0, 0.0, 1.0])
    back = geom.unit(np.r_[r[:2, 2], 0.0])
    face_x = geom.unit(np.cross(back, vertical))
    for name, title, axes, bounds in (
        (
            "section_horizontal",
            "球中心を通る水平断面",
            (np.array([1, 0, 0]), np.array([0, 1, 0])),
            (-80, -42, 38, 66),
        ),
        ("section_vertical", "球中心とファセット法線を通る垂直断面", (back, vertical), (-40, -47, 82, 48)),
    ):
        im = sheet(title, "右手・反転前の設計座標。右の拡大図では、光学基板の +x 側が右、背面が上です。")
        px = slice_scene(im, h, c, axes, (52, 172, 863, 741), bounds)
        a = px((0, 0))
        ImageDraw.Draw(im).ellipse((a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4), fill=INK)
        words(im, (a[0], a[1] + 12), "Ø 55", 20, anchor="mt")
        if name.endswith("horizontal"):
            pt = opt[:, 1] * (p.ball_d / 2 + p.working_distance + p.lens_height + 5)
            dash(im, a, px(pt[:2]))
            words(im, (64, 716), f"断面高さ  {p.ball_z:.1f} mm", 20)
        else:
            dash(im, px((0, -p.ball_z)), a)
            words(im, (64, 745), f"床から球中心まで  {p.ball_z:.1f} mm", 20)
        section_height = p.ball_z if name.endswith("horizontal") else fixtures.sensor_pin_origin(p)[2] + 1
        words(im, (920, 169), f"丸リブと後ろの壁　高さ {section_height:.1f} mm", 22)
        slice_scene(
            im,
            h,
            np.r_[c[:2], section_height],
            (opt[:, 0], opt[:, 1]),
            (909, 205, 1448, 505),
            (-17, 23, 15, 46.5),
        )
        words(im, (920, 520), f"R {p.rib_radius:g} mm　左右±{p.rib_angle:g}°　すき間 {p.stop_gap:.3f} mm", 18)
        words(im, (920, 552), f"球面 → レンズ   {p.working_distance:.1f} mm", 24)
        words(im, (920, 602), f"球面 → 基板       {p.working_distance + p.lens_height:.1f} mm", 24)
        words(im, (920, 659), f"光軸は水平。奥向き法線から平面上で{p.sensor_yaw_offset:g}°。", 17)
        words(im, (920, 692), "右のリブから奥まで黒ベースの壁が続きます。", 17)
        if name == "section_vertical":
            words(im, (920, 720), "ピン頭の右の小断面は通路の外壁で、上下で主壁につながります。", 16)
        legend(im)
        im.save(out / f"{name}.png")
    old = source_geometry(read)
    old.update({k: h[k] for k in ("ball", "plate", "switch_lower")})
    im = sheet(
        "背面の支持を旧版と比べる",
        "上段は球の高さで光学受けを通る水平断面。下段はカップ上側の耳を通る平行断面です。",
    )
    for i, (scene, label) in enumerate(((old, "A-5.3.2"), (h, MODEL.removesuffix("-35deg")))):
        left = 52 + 715 * i
        words(im, (left, 148), label, 27)
        slice_scene(im, scene, c, (face_x, back), (left, 206, left + 685, 450), (-17, 19, 17, 39))
        words(
            im,
            (left, 456),
            "32°挿入口へ 3.88 mm" if i == 0 else "左右対称の丸リブ、球との公称すき間0.275 mm",
            22,
        )
        slice_scene(
            im, scene, o + r[:, 1] * 6, (r[:, 0], r[:, 2]), (left, 515, left + 685, 692), (-38, 0, 38, 34)
        )
        words(
            im,
            (left, 701),
            "上側の耳と受けはありません。" if i == 0 else "左右の耳と黒ベースの支柱が向かい合います。",
            19,
        )
    legend(im)
    im.save(out / "retention_comparison.png")
    exploded(h, out)
    cut = sheet(
        "銀ケースの内側と配線",
        "左は組んだ状態で手前の壁とプレートの半分を取り除いた図。右は仮基板をプレート側から外した状態です。",
    )
    clip = geom.convex([geom.Plane((-0.6, -0.8, 0), -24)])
    scene = [
        (k, h[k])
        for k in (
            "foot",
            "battery",
            "weights",
            "ball_pcb",
            "sensor_chip",
            "card_pin",
            "wire",
            "case_pins",
            "ball_cup",
            "ball",
            "main_pcb",
        )
    ]
    scene.extend([(k, h[k] ^ clip) for k in ("base", "plate")])
    projection(cut, scene, (54, 217, 755, 703), (-1.2, -0.65, 0.93))
    words(cut, (55, 160), "ケースの切り欠きから見た組み付け", 25)
    deck, org = shell.frame(p, lay)
    underside = fixtures.main_datum(p) - p.pcb_t - 0.02
    gauges = h["main_pcb"] ^ geom.convex([geom.Plane.through(deck[:, 2], org + deck[:, 2] * underside)])
    board_scene = [("main_pcb", h["main_pcb"] - gauges), ("pcb_gauges", gauges)]
    projection(
        cut,
        board_scene + [(k, h[k]) for k in ("sockets", "wire", "ball_pcb", "sensor_chip")],
        (814, 232, 1443, 682),
        (1.15, 0.15, -0.9),
    )
    words(cut, (805, 160), f"透視　仮基板の裏から見た{len(lay.keys)}キーと配線", 23)
    words(cut, (820, 713), "薄緑は基板裏のマイコン・スイッチなどの占有領域です。", 17)
    legend(cut)
    cut.save(out / "internal_cutaway.png")
    im = sheet(
        "配線経路とウエイトの位置",
        "外径1.8 mmの線束を、基板裏のガイドに沿って折り返します。右はウエイトと配線の位置関係です。",
    )
    cable = h["wire"]
    bounds = cable.bounding_box()
    region = geom.box(
        bounds[0] - 7, bounds[3] + 7, bounds[1] - 9, bounds[4] + 9, bounds[2] - 6, bounds[5] + 6
    )
    scene = [(k, h[k] ^ region) for k in ("main_pcb", "ball_pcb", "sensor_chip", "sockets", "wire")]
    projection(im, scene, (60, 245, 730, 640), (-1.1, -0.7, -0.45))
    words(im, (55, 165), "コネクタ間の拡大図", 26)
    words(
        im,
        (55, 678),
        f"線束からスイッチの脚まで {min(cable.min_gap(h[k], 60) for k in ('switch_leg', 'switch_pins')):.2f} mm",
        21,
    )
    projection(
        im,
        [(k, h[k]) for k in ("foot", "weights", "battery", "ball_pcb", "wire")],
        (800, 240, 1445, 646),
        (-0.55, 0.80, 1.1),
    )
    words(im, (802, 165), "黒ベースを上から見る", 26)
    words(
        im,
        (802, 678),
        f"ウエイト{len(p.weight_cells)}か所・{sum(k[3] for k in p.weight_cells)}枚。線束まで {h['weights'].min_gap(cable, 80):.2f} mm",
        21,
    )
    legend(im)
    im.save(out / "wiring_weights.png")
    im = sheet(
        "右手の試刷り部品と印刷向き",
        "各部品の下面がベッド側。固定ピンは同じファイルを3本刷ります。各枠の縮尺は異なります。",
    )
    for i, (key, colour, label) in enumerate(
        (
            ("right_base", "base", "銀ケース"),
            ("right_foot", "foot", "黒ベース・背面受け"),
            ("right_ball_cup", "ball_cup", "カップ"),
            ("right_main_pcb_mock", "main_pcb", "メイン基板"),
            ("right_ball_pcb_mock", "ball_pcb", "光学基板"),
            ("right_sensor_mock", "sensor_chip", "センサー外形"),
            ("right_lock_pin", "case_pins", "固定ピン ×3"),
            ("right_aa_mock", "battery", "単三ゲージ"),
        )
    ):
        x, y = 54 + (i % 4) * 354, 157 + (i // 4) * 371
        projection(
            im, [(colour, read(stl / files[key])[1])], (x + 13, y + 56, x + 315, y + 255), (1.0, -0.85, 0.8)
        )
        words(im, (x, y), label, 24)
        words(im, (x, y + 275), key + ".stl", 17)
    im.save(out / "print_fixtures.png")


def projection(im, scene, box, eye, palette=COLOURS):
    # Orthographic triangle projection. Depth-sort faces and shade by face normal.
    ez = geom.unit(np.array(eye, dtype=float))
    ex = geom.unit(np.cross((0, 0, 1), ez))
    ey = np.cross(ez, ex)
    mesh = []
    for k, m in scene:
        raw = m.to_mesh()
        pts = np.asarray(raw.vert_properties, dtype=float)[:, :3]
        faces = np.asarray(raw.tri_verts)
        tris = pts[faces]
        normals = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        length = np.linalg.norm(normals, axis=1)
        good = normals @ ez > 1e-8
        shade = 0.68 + 0.30 * np.maximum(
            0.0, (normals[good] / length[good, None]) @ geom.unit(0.90 * ez + 0.45 * ey - 0.30 * ex)
        )
        colour = "#72b7a3" if k == "pcb_gauges" else palette[k][0]
        col = np.frombuffer(bytes.fromhex(colour[1:]), dtype=np.uint8)
        uv = pts @ np.column_stack((ex, ey))
        for t, d, factor in zip(uv[faces[good]], tris[good] @ ez, shade):
            mesh.append((d, t, tuple((col * factor).astype(int))))
    xyz = np.concatenate([row[1] for row in mesh])
    lo, hi = xyz.min(axis=0), xyz.max(axis=0)
    x0, y0, x1, y1 = box
    scale = min((x1 - x0) / (hi[0] - lo[0]), (y1 - y0) / (hi[1] - lo[1]))
    mid = (hi + lo) / 2
    # Interpolate depth inside each projected face. Sorting by a triangle's
    # centre gives stripes where a long planar face crosses a curved object.
    image = np.asarray(im.crop(box)).copy()
    depth = np.full(image.shape[:2], -np.inf)
    for z, tri, color in mesh:
        xy = (tri - mid) * [scale, -scale] + [(x1 - x0) / 2, (y1 - y0) / 2]
        low = np.maximum(0, np.floor(xy.min(axis=0)).astype(int))
        high = np.minimum([x1 - x0, y1 - y0], np.ceil(xy.max(axis=0)).astype(int) + 1)
        if np.any(low >= high):
            continue
        a, b, c = xy
        e = b - a
        f = c - a
        den = e[0] * f[1] - e[1] * f[0]
        if abs(den) < 1e-9:
            continue
        yy, xx = np.ogrid[low[1] : high[1], low[0] : high[0]]
        x = xx + 0.5 - a[0]
        y = yy + 0.5 - a[1]
        u = (x * f[1] - y * f[0]) / den
        v = (y * e[0] - x * e[1]) / den
        d = z[0] + u * (z[1] - z[0]) + v * (z[2] - z[0])
        region = np.s_[low[1] : high[1], low[0] : high[0]]
        visible = (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1.000001) & (d > depth[region])
        depth[region][visible] = d[visible]
        image[region][visible] = color
    im.paste(Image.fromarray(image), (x0, y0))

    def to_pixel(points):
        """Sheet pixel coordinates of 3D points in the same projection, for leader lines and arrows."""
        uv = np.atleast_2d(np.asarray(points, dtype=float)) @ np.column_stack((ex, ey))
        return (uv - mid) * [scale, -scale] + [(x1 + x0) / 2, (y1 + y0) / 2]

    return to_pixel


def exploded(h, out):
    im = sheet(
        "背面受けと基板の組み付け", "ケースを持ち上げると、光学基板と球の背面受けが黒ベース側に残ります。"
    )
    projection(
        im,
        [(k, h[k]) for k in ("foot", "battery", "weights", "ball_pcb", "sensor_chip", "card_pin")],
        (55, 232, 690, 691),
        (-0.9, -0.65, 1.3),
    )
    words(im, (56, 159), "1　黒ベース側", 27)
    words(im, (56, 711), "基板を溝に下ろし、基板の背面からピンで留めます。", 19)
    # Lift the key deck and shell independently to expose the registered datums.
    scene = []
    for k, offset in (
        ("foot", 0),
        ("battery", 0),
        ("weights", 0),
        ("ball_pcb", 0),
        ("sensor_chip", 0),
        ("wire", 0),
        ("ball_cup", 38),
        ("ball", 38),
        ("main_pcb", 93),
        ("sockets", 93),
        ("plate", 118),
    ):
        scene.append((k, h[k].translate((0, 0, offset))))
    projection(im, scene, (785, 205, 1430, 700), (-1.4, -0.55, 0.7))
    words(im, (779, 159), "2　カップ・基板・プレートの順に組む", 25)
    words(im, (779, 711), "右図は銀ケースを外した分解図。黄線は配線位置。", 18)
    legend(im)
    im.save(out / "internal_exploded.png")
