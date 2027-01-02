"""Dimensioned sections and assembly views, cut from the same manifolds as check.py."""

from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import geom

COLOURS = {
    "base": ("#9cbfbb", "アッパーケース"),
    "foot": ("#63769d", "ボトムベース・背面受け"),
    "plate": ("#807492", "スイッチプレート"),
    "ball_bezel": ("#de6b35", "八角ベゼル"),
    "ball_keeper": ("#008e85", "支持球カバー ×3"),
    "ball_cup": ("#84628e", "カップ"),
    "ball": ("#edcc88", "55 mm球"),
    "main_pcb": ("#238575", "メイン基板"),
    "ball_pcb": ("#cf5d52", "光学基板"),
    "sensor_chip": ("#763c32", "センサー・レンズ"),
    "sockets": ("#bc874b", "ソケット"),
    "switch_lower": ("#806c53", "スイッチ"),
    "battery": ("#7a9549", "単三電池"),
    "weights": ("#829bc4", "ウエイト"),
    "wire": ("#db9a21", "配線"),
    "slider": ("#ae5d29", "電源スライダー"),
    "rear_pcb": ("#36979e", "背面基板"),
    "screws": ("#28323a", "M2ネジ"),
    "inserts": ("#e39d24", "インサート"),
    "keys": ("#967fa9", "段付きキー"),
    "rear_wire": ("#da6475", "背面の線束"),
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


def legend(im, palette=COLOURS, y0=783):
    for i, (colour, label) in enumerate(palette.values()):
        x, y = 55 + (i % 5) * 288, y0 + (i // 5) * (32 if len(palette) > 15 else 39)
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


def projection(im, scene, box, eye, palette=COLOURS, shown=None):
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
            mesh.append((d, t, tuple((col * factor).astype(int)), k))
    xyz = np.concatenate([row[1] for row in mesh])
    lo, hi = xyz.min(axis=0), xyz.max(axis=0)
    x0, y0, x1, y1 = box
    scale = min((x1 - x0) / (hi[0] - lo[0]), (y1 - y0) / (hi[1] - lo[1]))
    mid = (hi + lo) / 2
    # Interpolate depth inside each projected face. Sorting by a triangle's
    # centre gives stripes where a long planar face crosses a curved object.
    image = np.asarray(im.crop(box)).copy()
    depth = np.full(image.shape[:2], -np.inf)
    owners = np.full(depth.shape, -1, dtype=int)
    labels = {k: i for i, k in enumerate(palette)}
    for z, tri, color, key in mesh:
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
        if shown is not None:
            owners[region][visible] = labels[key]
    if shown is not None:
        shown.update(k for k, i in labels.items() if np.count_nonzero(owners == i) >= 10)
    im.paste(Image.fromarray(image), (x0, y0))

    def to_pixel(points):
        """Sheet pixel coordinates of 3D points in the same projection, for leader lines and arrows."""
        uv = np.atleast_2d(np.asarray(points, dtype=float)) @ np.column_stack((ex, ey))
        return (uv - mid) * [scale, -scale] + [(x1 + x0) / 2, (y1 + y0) / 2]

    return to_pixel


def rear_section(parts, p, rotation, origin):
    """Show the installed shell and separate the switch from the board colour."""
    from . import rear

    scene = parts.copy()
    body = geom.move(geom.box(8, 18, -5, -1, 1.6001, 8), rotation, origin)
    scene["switch_lower"] = (scene["rear_pcb"] ^ body) + scene.get("switch_lower", geom.Manifold())
    scene["rear_pcb"] = (scene["rear_pcb"] - body) + geom.move(rear.metal(p), rotation, origin)
    return scene
