"""STL と、組んだ形を確かめて表にする。

    .venv/bin/python check.py                       # stl/ の一式
    .venv/bin/python check.py --tilt 20 --slope 0   # 傾斜台を left_base_tilt20_slope0.stl などに替えて確かめる（版 A-5.3 から作れない）
    .venv/bin/python check.py --stl ~/omnis-hole142  # 別の場所に出した一式

寸法は既定値ではなく、STL と同じ場所の build.json（build.py が書く、作ったときの寸法とコードの版の記録）
から読む。古い形式の記録や、別の版のコードで作った STL は、同じ形を作り直せないので、確かめる前に
そう知らせて止まる。
確かめること：STL が記録どおりの寸法の形か、閉じた形か、外寸、底の台と上面の角の形、スイッチ穴と爪の掛かり、
姿勢と壁の向き、部品どうしの当たり（キャップを押し切ったときの余裕は、STL を積層に切った形でも測る）、
プレートを差し込む向き、右手のトラックボール（ファセットの向き、ファセットの面より外に銀ケースとプレートが
出ないこと、内側の壁を立てた面、銀ケースの外形が凸か、スカートの傾き、窓の枠、球の裏の余白、プレートとスイッチを
付けたままのカップの着脱の道すじ、背面ロック支柱の設計すき間、窓の屋根の橋の裏のすき間、配線のすき間、球の逃げ、
納める right_ball_cup.stl そのもので測る 3 点支持、梁の裏のスリットとボウルの壁、梁の上端の裏の逃げ、片持ちの梁の
回りながらのたわみ（有限要素法。爪の下の端を基準に、押し込むときのスリットの閉じ量と、外すときの爪の引っ込み）、
受け溝と傾斜台の壁の内面の間の壁、爪の面の傾き、傾きの保持、スライスした G-code の 1 層めのスリットと受け溝の壁の
線）、傾斜台の壁の厚み、支えなしで印刷できるか、倒れにくさ
（傾斜台と黒ベースを固定したときと、載せただけのとき）。
どれかが設計値から外れていたら終了コード 1 で終わる。表は画面に出し、使い捨ての置き場にも書く。
"""

from __future__ import annotations

import argparse
import itertools
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold, Mesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import build  # noqa: E402
from omnis_a import analysis, assembly, geom, manifest, parts, plate as plate_mod, shell, snapfem, workdir  # noqa: E402
from omnis_a.layout import Key  # noqa: E402
from omnis_a.params import MODEL, Params  # noqa: E402

PRINTED = manifest.PARTS
JP = {"left": "左", "right": "右"}
BRIDGE_MAX = 10.0       # 支えなしで渡してよい橋の長さ（mm）
CANTILEVER_MAX = 0.8    # 支えなしで張り出してよい量（mm）。0.42 mm の線 2 本ぶんまで
RIM_MIN = 0.7           # プレートの差し込み部の側面に残す壁の厚み（mm）
HOOK_MIN = 0.005        # 爪が板に掛かる幅がこれ以下なら、届いていないとみなす（mm）
TOL = 1e-4              # 余裕を測るときの、測り方の細かさ（mm）。これより大きい不足は不合格にする
GAP_TOL = 1e-3          # すき間を測るときの、形の座標の丸めぶん（mm）
KINK_MAX = 10.0         # 上面の外周で許す折れ角（度）。丸めた角は、これより細かい折れの並びになる
QUARTER_JP = ("奥", "外側", "手前", "内側")     # 挿す向き 0〜3 で、まん中寄りの端子が来る側


class Report:
    def __init__(self) -> None:
        self.lines: list[str] = []
        self.failures: list[str] = []

    def add(self, text: str = "") -> None:
        self.lines.append(text)

    def table(self, head: list[str], rows: list[list]) -> None:
        self.add("| " + " | ".join(head) + " |")
        self.add("| " + " | ".join("---" for _ in head) + " |")
        for row in rows:
            self.add("| " + " | ".join(str(c) for c in row) + " |")
        self.add()

    def expect(self, ok: bool, what: str) -> None:
        if not ok:
            self.failures.append(what)


def load_manifold(path: Path) -> tuple[trimesh.Trimesh, Manifold]:
    mesh = trimesh.load(path)
    m = Manifold(Mesh(vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
                      tri_verts=np.asarray(mesh.faces, dtype=np.uint32)))
    return mesh, m


def span(values) -> str:
    lo, hi = min(values), max(values)
    return f"{lo:.2f}" if hi - lo < 0.005 else f"{lo:.2f}〜{hi:.2f}"


# ---- 1. 形と外寸 ----------------------------------------------------------------

def shapes(rep: Report, stl: Path, files: dict, p_plate: Params, p: Params) -> dict:
    rep.add("## 各 STL の形と外寸")
    rep.add()
    rep.add("「記録どおりの形」は、build.json に記録された寸法から形を作り直し、STL の体積と外寸が")
    rep.add("それと合うか、STL が build.py の書いたままか（ハッシュ）を見たもの。")
    rep.add()
    expected = build.all_parts(p_plate)
    expected.update(build.base_parts(p))
    rows, meshes = [], {}
    for name in PRINTED:
        mesh, solid = load_manifold(stl / files[name])
        meshes[name] = mesh
        closed = bool(mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0)
        pieces = len(solid.decompose())
        size = mesh.bounds[1] - mesh.bounds[0]
        want = expected[name]
        box = np.array(want.bounding_box())
        same = (abs(want.volume() - mesh.volume) <= 1e-4 * want.volume() + 0.05
                and np.abs(box - np.concatenate(mesh.bounds)).max() < 5e-3
                and manifest.intact(stl, files[name]))
        rows.append([f"`{files[name]}`", "はい" if closed else "いいえ", pieces,
                     f"{size[0]:.1f} × {size[1]:.1f} × {size[2]:.1f}",
                     f"{mesh.volume / 1000:.1f}", len(mesh.faces), "はい" if same else "いいえ"])
        rep.expect(closed, f"{files[name]} が閉じた形でない")
        rep.expect(pieces == 1, f"{files[name]} が {pieces} 個に分かれている")
        rep.expect(same, f"{files[name]} が、記録された寸法から作り直した形と合わない（build.py で出し直す）")
    rep.table(["ファイル", "閉じた形", "かたまりの数", "外寸 X × Y × Z（mm）", "体積（cm³）", "三角形の数",
               "記録どおりの形"], rows)
    return meshes


def _outer(cs) -> np.ndarray:
    """輪郭のいちばん外の多角形（穴は捨てる）。"""
    return max(geom.polygons(cs), key=lambda poly: abs(_signed_area(poly)))


def _to_segments(points: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """点の集まりから、多角形の辺までの距離。"""
    a, b = poly, np.roll(poly, -1, axis=0)
    e = b - a
    t = np.einsum("pki,ki->pk", points[:, None, :] - a[None], e) / np.einsum("ki,ki->k", e, e)
    near = a[None] + np.clip(t, 0.0, 1.0)[..., None] * e[None]
    return np.linalg.norm(points[:, None, :] - near, axis=2).min(axis=1)


def foot_profile(base: Manifold, foot: Manifold, flat: np.ndarray, at: np.ndarray, p: Params) -> dict:
    """傾斜台（印刷向きを机座標へ戻したもの）と別体黒ベースから、段差と底板の厚みを測る。"""
    band = geom.box(5.0, 35.0, -geom.BIG, geom.BIG, -1.0, 60.0)    # 壁の外側寄り（右手のファセットのまわりの張り出しを避ける）

    def reach(solid: Manifold, z: float) -> float:
        return float(max((poly @ flat).max() for poly in geom.polygons((solid ^ band).slice(z))))

    wall = reach(base, max(p.foot_h + 0.2, p.front_under_z + 0.5))
    riser = reach(foot, 0.5)
    height = float(base.bounding_box()[2])
    column = foot ^ geom.box(at[0] - 0.5, at[0] + 0.5, at[1] - 0.5, at[1] + 0.5, -1.0, p.foot_h + 1.0)
    return {"height": height, "step": wall - riser, "inset": wall - riser,
            "riser": float(foot.bounding_box()[5] - foot.bounding_box()[2]),
            "floor": float(column.bounding_box()[5])}


def top_corners(plate: Manifold, p: Params) -> dict:
    """プレートの STL（印刷する向き）の上面のすぐ下で、外周の折れ角と、丸めた角の半径を測る。

    外周は、輪郭を囲む凸多角形で見る。球の穴のふちが外周の帯にかかって欠けている所は、角ではないので
    数えない。まっすぐ続く辺（折れ角 0.3° 未満）はひと続きにまとめ、長さ 1.5 mm を超える辺を「直線の辺」、
    その間の短い辺の並びを「丸めた角」と数える。
    """
    poly = analysis.hull(_outer(plate.slice(p.plate_t + p.top - 0.02)))

    def turns(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        d = np.roll(pts, -1, axis=0) - pts
        heading = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
        return np.linalg.norm(d, axis=1), (heading - np.roll(heading, 1) + 180.0) % 360.0 - 180.0

    for _ in range(3):                                # まっすぐ続く辺をまとめる
        _length, turn = turns(poly)
        poly = poly[np.abs(turn) >= 0.3]
    length, turn = turns(poly)
    n = len(poly)
    long_edge = length > 1.5
    radii = []
    starts = [i for i in range(n) if long_edge[i - 1] and not long_edge[i]]
    for i in starts:                                  # 直線と直線の間の、短い辺の並び
        j, arc, swept = i, 0.0, abs(turn[i])
        while not long_edge[j % n]:
            arc += length[j % n]
            j += 1
            swept += abs(turn[j % n])
        edges = j - i                                 # 短い辺は、円に外から接する折れ線。辺 1 本の長さは 2r·tan(折れ角/2)
        radii.append(arc / edges / (2.0 * math.tan(math.radians(swept / (edges + 1)) / 2.0)))
    sharp = sum(1 for i in range(n) if long_edge[i - 1] and long_edge[i])     # 直線どうしがじかにつながる角
    return {"kink": float(np.abs(turn).max()), "straight": int(long_edge.sum()), "rounded": len(starts),
            "sharp": sharp, "radius": (min(radii), max(radii)) if radii else (0.0, 0.0)}


def seam_step(plate: Manifold, base: Manifold, p: Params, lay) -> float:
    """合わせ目で、プレートの外面と傾斜台の外面がずれている量の最大（mm）。

    plate は印刷する向きの STL、base は机の座標の STL（どちらも左右の反転を戻したもの）。
    キー面の座標にそろえ、合わせ目のすぐ上とすぐ下の輪郭を比べる。
    """
    rot, trans = shell.frame(p, lay)
    deck = plate.translate((0.0, 0.0, -p.plate_t))
    stand = geom.move(base, rot.T, -rot.T @ trans)
    w = p.top - p.seam
    a, b = _outer(deck.slice(w + 0.01)), _outer(stand.slice(w - 0.01))
    return float(max(_to_segments(a, b).max(), _to_segments(b, a).max()))


def assembled(rep: Report, p: Params, stl: Path, files: dict) -> None:
    rep.add("## 組んだときの外寸（片手）")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        half = assembly.half(p, side, knurl=False)
        case = half["plate"] + half["base"] + half["foot"]
        full = case + half["caps"]
        for extra in ("voice_cap", "ball_cup", "ball", "wheel"):
            if extra in half:
                full += half[extra]
        for label, m in (("ケースだけ", case), ("キーキャップと球まで", full)):
            bb = m.bounding_box()
            rows.append([JP[side], label, f"{bb[3] - bb[0]:.1f}", f"{bb[4] - bb[1]:.1f}", f"{bb[5]:.1f}"])
    rep.table(["側", "範囲", "幅 X（mm）", "奥行き Y（mm）", "高さ Z（mm）"], rows)
    rep.add(f"底は厚さ {p.floor_top:.1f} mm の板で閉じている。開口は奥の壁のケーブルの窓だけ：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        foot = assembly.foot_world(p, side)
        floor = foot.slice(min(0.8, (p.foot_h - p.weight_bay_d) / 2.0 + 0.2))
        holes = sum(1 for poly in geom.polygons(floor) if _signed_area(poly) < 0)
        marks = foot.slice(p.pad_mark_depth / 2.0)
        closed_area = floor.area()
        window = shell.cable_window(p, lay) ^ shell.body(p, lay)
        bb = window.bounding_box()
        rows.append([JP[side], f"{closed_area:.0f}", holes, f"{floor.area() - marks.area():.0f}",
                     f"{bb[3] - bb[0]:.1f} × {bb[5] - bb[2]:.1f}", f"{bb[2] - p.floor_top:.1f}"])
        rep.expect(holes == 0, f"{side} のフットの底に穴がある")
        rep.expect(abs((bb[3] - bb[0]) - p.cable_w) < 0.01 and abs((bb[5] - bb[2]) - p.cable_h) < 0.01,
                   f"{side} のケーブルの窓が設計値と違う")
    rep.table(["側", "底の台の面積（mm²）", "底を貫く穴の数", "ゴム足の目印の溝の面積（mm²）",
               "ケーブルの窓 幅 × 高さ（mm）", "底の板の上面から窓の下端まで（mm）"], rows)
    rep.add("別体黒フットの引っ込みと、傾斜台の底板の厚みは、STL を測った。段差は外側寄りの x = 5〜35 mm で、"
            "左手は手前の壁、右手は奥の壁で測る（右手の銀ケースと黒ベースは、ファセットのまわりの凸包に合わせた形になる）。"
            f"設計値は、左手が {p.foot_inset:g} mm、右手が {p.seat_inset:g} mm（銀ケースの底の壁が黒ベースの平らな上面に"
            "載るよう、右手だけ小さくした）。底の板の厚みは、ウエイトの溝の外側 8 mm で測る：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        _mesh, base = load_manifold(stl / files[f"{side}_base"])
        _mesh_f, foot = load_manifold(stl / files[f"{side}_foot"])
        if side == "right":
            base, foot = base.mirror((1.0, 0.0, 0.0)), foot.mirror((1.0, 0.0, 0.0))
        base = base.translate((0.0, 0.0, p.foot_h))
        wall = dict(shell._world_sides(p, lay))["back" if lay.has_side_ball else "front"]
        flat, _dist = shell._reach(wall, p.foot_h)
        # 底の厚みはウエイトの溝の外側で測る（右手は位置決めのリブが内側の壁ぎわを通るので、壁から離す）
        wing_pt = np.array([max(b[1] for b in shell.weight_bays(p, lay)) + 8.0, 0.0])
        got = foot_profile(base, foot, flat[:2], wing_pt, p)
        rows.append([JP[side], f"{got['height']:.2f}", f"{got['step']:.2f}", f"{got['inset']:.2f}",
                     f"{got['riser']:.2f}", f"{got['floor']:.2f}"])
        inset = p.seat_inset if lay.has_side_ball else p.foot_inset
        step = p.seat_inset if lay.has_side_ball else p.foot_step
        for key, want, label in (("height", p.foot_h, "底の台の高さ"), ("step", step, "底の台の水平な段差"),
                                 ("inset", inset, "底の台の引っ込み"),
                                 ("floor", p.floor_t, "底の板の厚み")):
            rep.expect(abs(got[key] - want) < 0.02, f"{side} の傾斜台：{label}が {got[key]:.2f} mm（設計値 {want:.2f}）")
    rep.table(["側", "台の高さ＝壁の下端（mm）", "水平な段差（mm）", "まっすぐな側面の引っ込み（mm）",
               "フット全高（ボス含む、mm）", "底の板の厚み（mm）"], rows)
    rep.add("傾斜台（銀ケース）の壁の厚み。外形（右手は凸包）と空洞のいちばん近い所の距離で、"
            "窓・ケーブルの窓・プレートの座ぐりのように壁を貫く切り欠きと、底の縁（黒フットに載る面）、"
            "上の縁（プレートの座ぐりの斜面）は除いた：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        rot, trans = shell.frame(p, lay)
        seam = geom.Plane((0.0, 0.0, 1.0), p.top - p.seam - p.wall).moved(rot, trans)
        keep = geom.convex([seam, geom.Plane((0.0, 0.0, -1.0), -(p.foot_h + 0.5))])
        outside = geom.box(-60.0, 200.0, -150.0, 150.0, p.foot_h + 0.5, 120.0) - shell.monolith(p, lay)
        thin = outside.min_gap(shell.cavity(p, lay) ^ keep, 5.0)
        rows.append([JP[side], f"{thin:.2f}"])
        rep.expect(thin >= p.wall - 0.01, f"{side} の傾斜台の壁が {thin:.2f} mm しかない（{p.wall:.1f} mm のはず）")
    rep.table(["側", "壁のいちばん薄い所（mm）"], rows)
    rep.add("上面の外周と、合わせ目での外面のずれを STL から測った：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        _mesh, plate = load_manifold(stl / files[f"{side}_plate"])
        _mesh, base = load_manifold(stl / files[f"{side}_base"])
        if side == "right":
            plate, base = plate.mirror((1.0, 0.0, 0.0)), base.mirror((1.0, 0.0, 0.0))
        base = base.translate((0.0, 0.0, p.foot_h))
        got = top_corners(plate, p)
        step = seam_step(plate, base, p, lay)
        rows.append([JP[side], got["straight"], got["rounded"], f"{got['kink']:.1f}°",
                     f"{got['radius'][0]:.1f}〜{got['radius'][1]:.1f}", f"{step:.4f}"])
        if p.corner_blend > 0.0:
            rep.expect(got["kink"] <= KINK_MAX, f"{side} のプレート：上面の外周に {got['kink']:.1f}° の折れ角がある")
            rep.expect(got["sharp"] == 0 and got["rounded"] == got["straight"],
                       f"{side} のプレート：上面の外周の角のうち、丸めていないものがある")
        rep.expect(step < 0.03, f"{side}：合わせ目で、プレートと傾斜台の外面が {step:.3f} mm ずれている")
    rep.table(["側", "上面の外周の直線の辺", "丸めた角", "折れ角の最大", "丸めた角の半径（mm）",
               "合わせ目での外面のずれの最大（mm）"], rows)
    rep.add("プレートの差し込み部の側面と、スイッチ穴、爪の逃げ、キーのくぼみ、球の穴、ホイールの窓の間に残る壁の、"
            f"いちばん薄い所の厚みも測った。{RIM_MIN:.1f} mm 以上あればよいとした：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        plug, deck = shell.plug_solid(p, lay), assembly.plate_deck(p, side)
        lo, hi = 0.0, 3.0                      # 側面から内へ、どこまで肉が途切れずに続くか
        for _ in range(14):
            mid = (lo + hi) / 2.0
            if ((plug - shell.plug_solid(p, lay, shrink=mid)) - deck).volume() > 0.02:
                hi = mid
            else:
                lo = mid
        opened = sum(len(plate_mod.open_sides(p, key, plug)) for key in lay.keys)
        rows.append([JP[side], f"{lo:.2f}", opened])
        rep.expect(lo >= RIM_MIN - 0.005 or opened > 0, f"{side} のプレートで、差し込み部の側面の壁が {lo:.2f} mm しかない")
    rep.table(["側", "いちばん薄い壁の厚み（mm）", "側面まで抜いた爪の逃げの数"], rows)


def _signed_area(poly: np.ndarray) -> float:
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


# ---- 2. スイッチ穴 --------------------------------------------------------------

def _first_hit(solid: Manifold, origin: np.ndarray, angle: float, length: float, z: float) -> float | None:
    """origin から angle（度）の向きへ、高さ z で細い棒を伸ばし、最初に肉に当たるまでの距離。"""
    bar = geom.box(0.0, length, -0.05, 0.05, z - 0.05, z + 0.05)
    bar = geom.move(bar, geom.rot_z(angle), np.array([origin[0], origin[1], 0.0]))
    hit = bar ^ solid
    if hit.volume() < 1e-9:
        return None
    verts = np.asarray(hit.to_mesh().vert_properties)[:, :2]
    a = math.radians(angle)
    return float(((verts - origin) @ np.array([math.cos(a), math.sin(a)])).min())


def _column(solid: Manifold, at: np.ndarray, z_top: float) -> tuple[float, float] | None:
    """at を通る細い柱と形の重なりのうち、上端が z_top にあるものの上下の範囲。"""
    col = geom.box(at[0] - 0.05, at[0] + 0.05, at[1] - 0.05, at[1] + 0.05, -5.0, 60.0) ^ solid
    for piece in col.decompose():
        bb = piece.bounding_box()
        if abs(bb[5] - z_top) < 0.01:
            return bb[2], bb[5]
    return None


def measure_hole(solid: Manifold, centre: np.ndarray, rot: float, z_top: float, thick: float, p: Params,
                 size: float) -> dict:
    """STL の穴ひとつを測る。solid は印刷する向き、z_top はスイッチが載る面の高さ、thick は板の厚みの設計値。"""
    local = solid ^ geom.box(centre[0] - 14.0, centre[0] + 14.0, centre[1] - 14.0, centre[1] + 14.0, -1.0, 60.0)
    h = size / 2.0
    out = {"size": [], "ledge": [], "width": [], "depth": [], "open": 0, "reliefs": 0}
    z_under = z_top - thick
    for i in range(4):
        ang = rot + 90.0 * i
        a = math.radians(ang)
        normal = np.array([math.cos(a), math.sin(a)])
        r = _first_hit(local, centre, ang, h + 3.0, z_top - thick / 2.0)        # 板の厚みの中ほどで、穴のふちまで
        out["size"].append(None if r is None else r)
        col = _column(local, centre + normal * (h + p.clip_d / 2.0), z_top)       # 逃げの真上の板
        out["ledge"].append(None if col is None else col[1] - col[0])
        if z_under < 0.05:
            continue                                                             # 板の下面がそのまま爪を受ける
        z_mid = z_under / 2.0
        back = _first_hit(local, centre, ang, h + p.clip_d + 1.5, z_mid)          # 逃げの奥の壁まで
        if back is None:
            out["open"] += 1
        else:
            out["depth"].append(back - h)
        mid = centre + normal * (h + p.clip_d / 2.0)
        left = _first_hit(local, mid, ang + 90.0, p.clip_w, z_mid)
        right = _first_hit(local, mid, ang - 90.0, p.clip_w, z_mid)
        if left is not None and right is not None:
            out["width"].append(left + right)
            out["reliefs"] += 1
    return out


def latch_grip(solid: Manifold, placed: list, play: float, p: Params) -> tuple[float, float, bool]:
    """爪の形を穴に置き、爪の肩から板までのすき間、爪が板に掛かる幅、引き上げたときに掛かるかを見る。

    placed は、挿す向き 2 通りぶんの爪（印刷する向きの座標。向かい合う 2 本でひと組）。play は設計上の遊び。
    掛かる幅は、遊びより over だけ多く引き上げた爪が板に食い込む体積から出す（体積 ÷ over ÷ 爪の幅）。
    爪が穴のふちより外へ出ていなければ、食い込む体積は 0 で、掛かる幅も 0 になる。
    どの向きでも、2 本とも HOOK_MIN より広く掛かって、はじめて「掛かる」とする。
    """
    over = 0.05                                                    # 遊びより多く引き上げる量
    gap, hook, caught = math.inf, math.inf, True
    for pair in placed:
        gap = min(gap, solid.min_gap(pair, 5.0))
        free = (solid ^ pair.translate((0.0, 0.0, play - 0.03))).volume()
        caught = caught and free < 1e-6                              # 遊びの中では板に当たらない
        for one in pair.decompose():                                 # 向かい合う 2 本を 1 本ずつ
            held = (solid ^ one.translate((0.0, 0.0, play + over))).volume()
            hook = min(hook, held / (over * p.sw_clip_w))
    return gap, hook, caught and hook > HOOK_MIN


def holes(rep: Report, p: Params, stl: Path) -> None:
    rep.add("## スイッチ穴と、爪を受ける板")
    rep.add()
    rep.add(f"穴の設計値は {p.hole:.2f} mm 角（Choc V2 の下ハウジング {p.sw_body:.2f} mm に "
            f"{p.hole - p.sw_body:.2f} mm のすき間）。")
    rep.add(f"Choc V2 の爪の肩は、図面（CPG135301D03）でつばの下面から {p.sw_clip:.2f} mm 下にある。穴のふちは厚み "
            f"{p.clip_t:.2f} mm の平らな板で、その下は各辺の中央を幅 {p.clip_w:.1f} × 奥行き {p.clip_d:.1f} mm だけ"
            "外へ広げてある（爪の逃げ）。")
    rest = p.plate_t - p.voice_sink
    rep.add(f"音声入力キーは、スイッチを {p.voice_sink:.2f} mm 沈めてある。スイッチが載る面からプレートの下面までの残りは "
            f"{rest:.2f} mm。" + (f"板の厚み clip_t（{p.clip_t:.2f} mm）のほうが薄いので、差の {rest - p.clip_t:.2f} mm だけ"
                                  "下面から逃げを彫ってある。" if rest - p.clip_t > 0.05 else
                                  "これが板の厚み clip_t 以下なので、逃げは彫らず、板の下面がそのまま爪を受ける。")
            + "clip_t を変えても、スイッチが載る面は動かさない。")
    rep.add("STL を測った。穴は板の厚みの中ほど、板の厚みは逃げの真上、逃げは板の下面と逃げの天井の中ほどで測っている。"
            "「スイッチが載る面」は、板の上面を見つけた高さ（設計値の高さに板の上面がなければ、不合格になる）。")
    rep.add("「爪の肩から板まで」は、図面から起こした爪の形（幅 "
            f"{p.sw_clip_w:.1f}、出 {p.sw_clip_out:.1f} mm）を穴に置いて測ったすき間で、スイッチが上下に動ける量になる。")
    rep.add("「爪が板に掛かる幅」は、その爪を遊びより 0.05 mm 多く引き上げたときに板に食い込む体積から出した、"
            "爪が穴のふちより外へ出ている幅。向かい合う 2 本のうち狭いほうを書く。設計値は "
            f"{p.sw_body / 2.0 + p.sw_clip_out - p.hole / 2.0:.3f} mm"
            f"（爪の外の幅 {p.sw_body + 2 * p.sw_clip_out:.2f} mm と穴 {p.hole:.2f} mm の差の半分）。")
    rep.add("「引き上げると掛かる」は、2 本とも板に掛かること。掛かる幅が 0（爪が穴のふちに届かない）なら不合格にする。"
            "スイッチをどの向きに挿しても掛かるよう、90° 回した向きでも確かめた。")
    rep.add()
    rows, worst = [], 0.0
    pitches_u, pitches_v = [], []
    labels = {"alpha": "文字キー", "thumb": "親指キー", "voice": "音声入力キー"}
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        _mesh, m = load_manifold(stl / f"{side}_plate.stl")
        sign = 1.0 if side == "left" else -1.0
        groups: dict[str, dict] = {}
        centres = {}
        for key in lay.keys:
            centre = np.array([sign * key.u, key.v])
            z_top = p.plate_t - key.sink
            thick = parts.ledge(p, key)
            got = measure_hole(m, centre, sign * key.rot, z_top, thick, p, p.hole)
            if any(v is None for v in got["size"]) or any(v is None for v in got["ledge"]):
                rep.expect(False, f"{side} {key.name} の穴か、爪を受ける板が見つからない")
                continue
            g = groups.setdefault(key.kind, {"n": 0, "u": [], "v": [], "ledge": [], "width": [], "depth": [],
                                             "open": 0, "reliefs": 0, "need": 0, "gap": [], "hook": [],
                                             "caught": True, "want": thick, "seat": z_top})
            if z_top - thick > 0.05:
                g["need"] += 4                                     # 板より下に肉がある穴は、4 辺に逃げが要る
            r = got["size"]
            g["n"] += 1
            g["u"].append(r[0] + r[2])
            g["v"].append(r[1] + r[3])
            g["ledge"] += got["ledge"]
            g["width"] += got["width"]
            g["depth"] += got["depth"]
            g["open"] += got["open"]
            g["reliefs"] += got["reliefs"]
            # 穴の中心。向かい合うふちまでの距離の差の半分だけ、置いた位置からずれている
            a = math.radians(sign * key.rot)
            shift = np.array([(r[0] - r[2]) / 2.0, (r[1] - r[3]) / 2.0])
            turn = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
            centres[key.name] = (centre + turn @ shift) * np.array([sign, 1.0])
            worst = max(worst, abs(r[0] + r[2] - p.hole), abs(r[1] + r[3] - p.hole))
            placed = []
            for quarter in (0, 1):
                latch = parts.place_on_key(p, key, parts.latch(p, quarter)).translate((0.0, 0.0, p.plate_t))
                placed.append(latch if side == "left" else latch.mirror((1.0, 0.0, 0.0)))
            gap, hook, caught = latch_grip(m, placed, p.sw_clip - thick, p)
            g["gap"].append(gap)
            g["hook"].append(hook)
            g["caught"] = g["caught"] and caught
        for kind, g in groups.items():
            relief = "なし（板の下面で受ける）"
            if g["reliefs"]:
                relief = f"{g['reliefs']} か所、幅 {span(g['width'])}"
                if g["depth"]:
                    relief += f"、奥行き {span(g['depth'])}"
                if g["open"]:
                    relief += f"（うち {g['open']} か所は外へ抜ける）"
            rows.append([JP[side], labels[kind], g["n"], span(g["u"]), span(g["v"]), f"{g['seat']:.2f}",
                         span(g["ledge"]), relief, span(g["gap"]), span(g["hook"]), "はい" if g["caught"] else "いいえ"])
            rep.expect(max(abs(v - g["want"]) for v in g["ledge"]) < 0.01,
                       f"{side} {labels[kind]}：爪を受ける板の厚みが {span(g['ledge'])} mm（設計値 {g['want']:.2f}）")
            rep.expect(max(abs(v - (p.sw_clip - g["want"])) for v in g["gap"]) < 0.01,
                       f"{side} {labels[kind]}：爪の肩から板まで {span(g['gap'])} mm")
            rep.expect(g["caught"], f"{side} {labels[kind]}：引き上げても爪が板に掛からない穴がある"
                                    f"（爪が板に掛かる幅 {min(g['hook']):.3f} mm）")
            rep.expect(p.sw_clip - p.sw_height_tol - g["want"] > 1e-9,
                       f"{side} {labels[kind]}：板の厚み {g['want']:.2f} mm では、爪の肩が公差の下限"
                       f"（{p.sw_clip - p.sw_height_tol:.2f} mm）のスイッチで爪が開かない")
            rep.expect(g["reliefs"] == g["need"],
                       f"{side} {labels[kind]}：爪の逃げが {g['reliefs']} か所（要るのは {g['need']} か所）")
            rep.expect(all(abs(v - p.clip_w) < 0.01 for v in g["width"])
                       and all(abs(v - p.clip_d) < 0.01 for v in g["depth"]),
                       f"{side} {labels[kind]}：爪の逃げの寸法が設計値と違う")
        cols = len(p.stagger)
        for c in range(cols):
            for r in range(p.rows - 1):
                a, b = centres.get(f"c{c}r{r}"), centres.get(f"c{c}r{r + 1}")
                if a is not None and b is not None:
                    pitches_v.append(float(b[1] - a[1]))
        for c in range(cols - 1):
            a, b = centres.get(f"c{c}r0"), centres.get(f"c{c + 1}r0")
            if a is not None and b is not None:
                pitches_u.append(float(b[0] - a[0]))
    rep.table(["側", "キー", "穴の数", "穴の幅 u（mm）", "穴の奥行き v（mm）", "スイッチが載る面（プレートの下面から、mm）",
               "爪を受ける板の厚み（mm）", "爪の逃げ（mm）", "爪の肩から板まで（mm）", "爪が板に掛かる幅（mm）",
               "引き上げると掛かる"], rows)
    rep.add(f"穴の設計値からのずれは最大 {worst:.3f} mm。列のピッチは {span(pitches_u)} mm、"
            f"段のピッチは {span(pitches_v)} mm。")
    rep.add(f"爪の肩の寸法の公差は ±{p.sw_height_tol:.2f} mm で、下限の {p.sw_clip - p.sw_height_tol:.2f} mm でも"
            "板の下面より下に来ることも確かめている。")
    rep.add("逃げの天井は下に支えのない所へ渡す線なので、刷り上がりでは少し垂れる。垂れたぶん、この遊びは減る。")
    rep.add()
    rep.expect(worst < 0.01, f"スイッチ穴が設計値から {worst:.3f} mm ずれている")
    rep.expect(all(abs(v - p.pitch) < 0.01 for v in pitches_u + pitches_v), "ピッチが設計値と違う")

    _mesh, m = load_manifold(stl / "fit_test.stl")
    sizes, ledges = parts.fit_grid(p)
    rep.add("試し刷りの小片 `fit_test.stl`。穴の大きさは手前の辺の刻みの数で見分ける。刻みのある手前の列が本番の"
            f"プレートと同じ断面で、奥の列は板の厚みを {p.clip_alt:.1f} mm にしてある：")
    rep.add()
    rows = []
    for j, thick in enumerate(ledges):
        for i, size in enumerate(sizes):
            centre = np.array(parts.fit_centre(i, j))
            got = measure_hole(m, centre, 0.0, p.plate_t, thick, p, size)
            if any(v is None for v in got["size"] + got["ledge"]) or got["reliefs"] != 4 or got["open"]:
                rep.expect(False, f"fit_test.stl の穴（列 {j + 1}、刻み {i + 1}）が設計どおりでない")
                continue
            r = got["size"]
            key = Key("t", "alpha", centre[0], centre[1])
            placed = [parts.place_on_key(p, key, parts.latch(p, q)).translate((0.0, 0.0, p.plate_t)) for q in (0, 1)]
            gap, hook, caught = latch_grip(m, placed, p.sw_clip - thick, p)
            rows.append(["手前" if j == 0 else "奥", i + 1, f"{size:.2f}", f"{r[0] + r[2]:.2f} × {r[1] + r[3]:.2f}",
                         f"{thick:.2f}", span(got["ledge"]), f"{span(got['width'])} × {span(got['depth'])}",
                         f"{gap:.2f}", f"{hook:.2f}", "はい" if caught else "いいえ"])
            rep.expect(abs(r[0] + r[2] - size) < 0.01 and abs(r[1] + r[3] - size) < 0.01
                       and max(abs(v - thick) for v in got["ledge"]) < 0.01 and caught,
                       f"fit_test.stl の穴（列 {j + 1}、刻み {i + 1}）が設計値と違う")
    rep.table(["列", "刻みの数", "穴の設計値（mm）", "測った穴（mm）", "板の厚みの設計値（mm）", "測った板の厚み（mm）",
               "爪の逃げ 幅 × 奥行き（mm）", "爪の肩から板まで（mm）", "爪が板に掛かる幅（mm）", "引き上げると掛かる"], rows)
    rep.expect(len(rows) == len(sizes) * len(ledges), "fit_test.stl の穴の数が設計と違う")


# ---- 3. 姿勢 --------------------------------------------------------------------

def _wall_faces(mesh: trimesh.Trimesh, normal: np.ndarray, offset: float) -> np.ndarray:
    """メッシュの面のうち、決めた平面（外向きの単位ベクトル normal、normal·点 = offset）の上にあるもの。"""
    on_plane = np.abs(mesh.triangles_center @ normal - offset) < 2e-3
    return np.flatnonzero((mesh.face_normals @ normal > 0.99999) & on_plane)


def _top_edge(mesh: trimesh.Trimesh, faces: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """壁の面の上の縁の両端（低い方、高い方）。いちばん高い頂点と、そこから離れた側でいちばん高い頂点。"""
    pts = mesh.vertices[np.unique(mesh.faces[faces])]
    high = pts[pts[:, 2].argmax()]
    far = pts[np.linalg.norm(pts[:, :2] - high[:2], axis=1) > 0.5 * np.ptp(pts[:, :2], axis=0).max()]
    return far[far[:, 2].argmax()], high


def _rise(a: np.ndarray, b: np.ndarray) -> float:
    return math.degrees(math.atan2(b[2] - a[2], math.hypot(b[0] - a[0], b[1] - a[1])))


def posture(rep: Report, p: Params, meshes: dict) -> None:
    rep.add("## 姿勢と壁の向き")
    rep.add()
    rep.add("傾斜台の STL を測った。プレートが載る面は、手前の壁の上の縁と外側の壁の上の縁を通る。")
    rep.add("手前の壁の上の縁が水平から上がる角度が左右の傾き、外側の壁の上の縁が上がる角度が前後の傾き。")
    rep.add("合わせた傾きは、その 2 本の縁が張る面と水平のなす角。壁の寝かせは、壁の外面と鉛直のなす角。")
    rep.add(f"設計値は左右 {p.tilt:.1f}°、前後 {p.slope:.1f}°、合わせて {shell.steepest(p):.1f}°。")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        mesh = meshes[f"{side}_base"].copy()
        mesh.apply_translation([0.0, 0.0, p.foot_h])
        lay = assembly.layout(p, side)
        rot, trans = shell.frame(p, lay)
        want = shell.wall_leans(p, lay)
        flip = np.array([1.0 if side == "left" else -1.0, 1.0, 1.0])
        found, lean = {}, {}
        # 右手の銀ケースは凸包なので、ファセットの凸包に覆われて残らない壁（内側の壁）がある
        kept = {name for name, _pl in shell.hull_planes(p, lay)} if lay.has_side_ball else set(shell.MAINS)
        for name, pl in shell.walls(p, lay):
            if name not in shell.MAINS:
                continue
            world = pl.moved(rot, trans)
            faces = _wall_faces(mesh, world.n * flip, world.d)
            if len(faces) == 0:
                rep.expect(name not in kept, f"{side} の傾斜台で、{name} の壁の面が見つからない")
                continue
            found[name] = faces
            normal = (mesh.face_normals[faces] * mesh.area_faces[faces][:, None]).sum(axis=0)
            lean[name] = math.degrees(math.asin(normal[2] / np.linalg.norm(normal)))
        if not all(k in found for k in ("outer", "back")) or ("front" not in found and not lay.has_side_ball):
            rep.expect(False, f"{side} の傾斜台で、姿勢を測る壁の面が見つからない")
            continue
        # 右手は手前の壁が凸包の面に置き換わるので、手前の壁と平行な奥の壁の上の縁で左右の傾きを測る
        a0, b0 = _top_edge(mesh, found["front" if "front" in found else "back"])
        a1, b1 = _top_edge(mesh, found["outer"])
        tilt, slope = _rise(a0, b0), _rise(a1, b1)
        normal = np.cross(b0 - a0, b1 - a1)
        both = math.degrees(math.acos(abs(normal[2]) / np.linalg.norm(normal)))
        rows.append([JP[side], f"{tilt:.2f}°", f"{slope:.2f}°", f"{both:.2f}°"]
                    + [f"{lean[k]:.2f}°" if k in lean else "なし（凸包に覆われる）" for k in ("front", "outer", "cheek", "back")])
        rep.expect(abs(tilt - p.tilt) < 0.02 and abs(slope - p.slope) < 0.02,
                   f"{side} の傾斜台の姿勢が、左右 {tilt:.2f}°、前後 {slope:.2f}°")
        rep.expect(abs(both - shell.steepest(p)) < 0.02, f"{side} の傾斜台の合わせた傾きが {both:.2f}°")
        rep.expect(all(abs(lean[k] - want[k]) < 0.02 for k in lean),
                   f"{side} の傾斜台の壁の寝かせが設計値と違う")
    rep.table(["側", "左右の傾き", "前後の傾き", "合わせた傾き", "手前の壁の寝かせ", "外側の壁の寝かせ",
               "内側の壁の寝かせ", "奥の壁の寝かせ"], rows)
    rep.add("右手の銀ケースは、傾斜台とファセットの枠の凸包なので、内側の壁（下の 38° のくびれと、下のほうを立てた面を"
            "含む）は、ファセットへ向かう凸包の面に置き換わって残らない（表では「なし」）。手前の壁は、内側寄りがファセットの"
            "面で切られるが、外側寄りは左手と同じ向きのまま残るので、左右の傾きは手前の壁の上の縁で測った。")
    rep.add()
    lay = assembly.layout(p, "left")
    corners = {"外側の手前": (lay.u_out, lay.v_front), "内側の手前": (lay.u_in, lay.v_front),
               "内側の奥": (lay.u_in, lay.v_back), "外側の奥": (lay.u_out, lay.v_back)}
    rep.add("上面の四隅が机から上がる高さ（面取りをする前の角の位置）："
            + "、".join(f"{k} {shell.world_point(p, lay, (u, v, p.top))[2]:.1f} mm" for k, (u, v) in corners.items()) + "。")
    rep.add()


# ---- 4. 当たり ------------------------------------------------------------------

KEY_JP = {"space": "親指キー（Space）", "enter": "親指キー（Enter）", "thumb2": "親指キー（外側）", "voice": "音声入力キー"}


def key_label(name: str) -> str:
    """キーの呼び名。文字キーは、小指側から数えた列と、手前から数えた段。"""
    if name in KEY_JP:
        return KEY_JP[name]
    col, row = name[1:].split("r")
    return f"{int(col) + 1} 列めの {int(row) + 1} 段め"


def as_printed(solid: Manifold, layer: float) -> Manifold:
    """印刷する向きの形を、スライサーが切るとおりの層の重なりに直した形。

    スライサーは、層ごとに、その層のまん中の高さで形を切った断面を、層の厚みぶん積む。
    面が層の途中にあると、刷り上がりでは、その面が上か下の層の境目へずれる。
    面がちょうど層のまん中の高さにあるときは、まん中のすぐ下で切ったのと同じ結果になる
    （BambuStudio 2.9.1 が出した G-code の層と突き合わせて確かめた）ので、ここでもそう切る。
    """
    bb = solid.bounding_box()
    out = None
    for i in range(math.ceil((bb[5] - bb[2]) / layer - 1e-6)):
        cs = solid.slice(bb[2] + (i + 0.5) * layer - 1e-4)
        if cs.area() < 1e-9:
            continue
        slab = cs.extrude(layer).translate((0.0, 0.0, bb[2] + i * layer))
        out = slab if out is None else out + slab
    return out


def cap_stl(key) -> str:
    """そのキーに付ける印刷用のキャップの部品の名前。"""
    if key.kind == "voice":
        return "keycap_voice"
    return {"space": "keycap_space", "enter": "keycap_enter"}.get(key.name, "keycap_1u")


def off_grid(value: float, layer: float) -> float:
    """高さが、積層の境目（layer の整数倍）からどれだけ外れているか。"""
    return abs(value - round(value / layer) * layer)


def clearances(rep: Report, p: Params, stl: Path, files: dict) -> None:
    rep.add("## 部品どうしの当たり")
    rep.add()
    rep.add("組んだ位置での重なりの体積と、いちばん近い所のすき間。重なりが 0 なら食い込んでいない。")
    rep.add(f"キーキャップは印刷する場合の形（外形 {p.cap:.1f} mm 角）で確かめた。すき間 0.00 は、そこで触れて載っていることを表す。")
    rep.add(f"「公差の端」は、図面の公差のうちキャップにいちばん厳しい組み合わせ：ストローク {p.travel_max:.2f} mm"
            f"（{p.sw_travel:.1f}＋{p.sw_travel_tol:.2f}）、ハウジングの高さ＋{p.sw_height_tol:.2f} mm、"
            f"キャップが座る軸の先端の高さ {p.stem_low:.2f} mm（{p.sw_stem:.2f}−{p.sw_stem_tol:.2f}）。"
            "軸の先端が低いぶん、キャップも低い位置に座る。")
    rep.add("スイッチの脚（電気の端子 2 本と、端子でない脚 1 本）は、挿せる 4 つの向きを重ねた形で確かめた。")
    rep.add()
    rows, spare = [], []
    printed = {}                                      # 印刷用のキャップの STL を、積層に切った形に直したもの
    for name in ("keycap_1u", "keycap_space", "keycap_enter", "keycap_voice"):
        _mesh, cap = load_manifold(stl / files[name])
        printed[name] = as_printed(cap, p.layer)
    for side in assembly.SIDES:
        jp = JP[side]
        rest = assembly.half(p, side, knurl=False)
        down = assembly.half(p, side, press=p.sw_travel, knurl=False)
        edge = assembly.half(p, side, press=p.travel_max + p.sw_stem_tol, knurl=False, tall=p.sw_height_tol)
        lay = assembly.layout(p, side)
        rot, _trans = shell.frame(p, lay)
        push = rot @ np.array([0.0, 0.0, -1.0])
        body_only = None      # スイッチのうち、穴に入る下ハウジングだけ
        for key in lay.keys:
            b = parts.place_on_key(p, key, geom.prism(geom.rect(0, 0, p.sw_body, p.sw_body), -p.sw_below, 0.0))
            body_only = b if body_only is None else body_only + b
        body_only = shell.to_world(p, lay, body_only)

        def caps_of(half: dict) -> Manifold:
            return half["caps"] + half["voice_cap"] if "voice_cap" in half else half["caps"]

        base = rest["base"] + rest["foot"]
        pairs = [
            ("押していないとき", "傾斜台 と 黒フット", rest["base"], rest["foot"], 0.0),
            ("押していないとき", "傾斜台 と プレート", base, rest["plate"], 0.0),
            ("押していないとき", "傾斜台 と スイッチの下ハウジング・中央の柱", base, rest["switch_lower"], 0.5),
            ("押していないとき", "傾斜台 と スイッチの電気の端子（4 つの向き）", base, rest["switch_pins"], 0.5),
            ("押していないとき", "傾斜台 と スイッチの端子でない脚（4 つの向き）", base, rest["switch_leg"], 0.5),
            ("押していないとき", "プレート と スイッチの脚（4 つの向き）", rest["plate"],
             rest["switch_pins"] + rest["switch_leg"], 0.05),
            ("押していないとき", "プレート と スイッチの下ハウジング", rest["plate"], body_only, 0.05),
            ("押していないとき", "プレート と キーキャップ", rest["plate"], caps_of(rest), 0.3),
            ("押し切ったとき", "プレート と キーキャップ", rest["plate"], caps_of(down), 0.3),
            ("押し切ったとき", "スイッチのハウジング と キーキャップ", rest["switch_upper"], caps_of(down), 0.2),
            ("公差の端で押し切ったとき", "プレート と キーキャップ", rest["plate"], caps_of(edge), 0.3),
            ("公差の端で押し切ったとき", "スイッチのハウジング と キーキャップ", edge["switch_upper"], caps_of(edge), 0.2),
        ]
        # 押し切った位置から、キャップがハウジングに当たるまでに、あとどれだけ下がれるか
        def spare_travel(housing: Manifold, caps: Manifold) -> float:
            lo, hi = 0.0, 3.0
            for _ in range(26):
                mid = (lo + hi) / 2.0
                if (housing ^ caps.translate(tuple(push * mid))).volume() > 1e-7:
                    hi = mid
                else:
                    lo = mid
            return hi                                  # 当たり始める位置（測り方の細かさは 3 / 2^26 mm）

        # STL を積層に切った形のキャップを、公差の端で押し切った位置に置く
        sliced = {"caps": None, "voice_cap": None}
        for key in lay.keys:
            _z0, z1 = parts.cap_heights(p, key)
            cap = geom.move(printed[cap_stl(key)], geom.rot_x(180.0), np.array([0.0, 0.0, z1]))   # 印刷の向きから戻す
            cap = parts.place_on_key(p, key, cap, p.travel_max + p.sw_stem_tol)
            group = "voice_cap" if key.kind == "voice" else "caps"
            sliced[group] = cap if sliced[group] is None else sliced[group] + cap
        for label, group in (("文字キーと親指キーのキャップ", "caps"), ("音声入力キーのキャップ", "voice_cap")):
            if group not in rest:
                continue
            cells = [spare_travel(half["switch_upper"], half[group]) for half in (down, edge)]
            cells.append(spare_travel(edge["switch_upper"], shell.to_world(p, lay, sliced[group])))
            spare.append([jp, label] + [f"{c:.3f}" for c in cells])
            rep.expect(cells[1] >= p.cap_margin - TOL,
                       f"{side}: {label}は、公差の端のスイッチを押し切ると、ハウジングまで {cells[1]:.3f} mm しか残らない"
                       f"（要るのは {p.cap_margin:.2f} mm 以上）")
            rep.expect(cells[2] >= p.cap_margin - TOL,
                       f"{side}: {label}は、STL を {p.layer:.2f} mm の積層に切った形では、公差の端のスイッチを押し切ると、"
                       f"ハウジングまで {cells[2]:.3f} mm しか残らない（要るのは {p.cap_margin:.2f} mm 以上）")
        if "wheel" in rest:
            pairs += [
                ("押していないとき", "プレート と ホイール（窓のまん中）", rest["plate"], rest["wheel"], p.wheel_play),
                ("押していないとき", "傾斜台 と ホイール", base, rest["wheel"], 0.5),
                ("公差の端で押し切ったとき", "キーキャップ と ホイール", caps_of(edge), rest["wheel"], 0.5),
            ]
        if "ball" in rest:
            pairs += [
                ("押していないとき", "トラックボールカップ と 球", rest["ball_cup"], rest["ball"], 0.0),
                ("押していないとき", "トラックボールカップ と 傾斜台（銀）", rest["ball_cup"], rest["base"], 0.0),
                ("押していないとき", "トラックボールカップ と 黒フット（背面ロック支柱）", rest["ball_cup"], rest["foot"],
                 shell.LOCK_GAP),
                ("押していないとき", "トラックボールカップ と プレート", rest["ball_cup"], rest["plate"], 0.5),
                ("押していないとき", "トラックボールカップ と スイッチの下ハウジング", rest["ball_cup"], rest["switch_lower"], 0.5),
                ("押していないとき", "トラックボールカップ と スイッチの脚（4 つの向き）", rest["ball_cup"],
                 rest["switch_pins"] + rest["switch_leg"], 0.5),
                ("公差の端で押し切ったとき", "トラックボールカップ と キーキャップ", rest["ball_cup"], caps_of(edge), 0.5),
                ("押していないとき", "傾斜台・黒フット と 球", base, rest["ball"], 0.5),
                ("押していないとき", "プレート・スイッチ と 球", rest["plate"] + rest["switch_lower"]
                 + rest["switch_pins"] + rest["switch_leg"], rest["ball"], 0.5),
                ("公差の端で押し切ったとき", "キーキャップ と 球", caps_of(edge), rest["ball"], 0.5),
                ("公差の端で押し切ったとき", "キーキャップ と 傾斜台（銀ケース）", caps_of(edge), rest["base"], 0.5),
            ]
        for state, label, a, b, need in pairs:
            overlap = (a ^ b).volume()
            gap = a.min_gap(b, 10.0)
            rows.append([jp, state, label, f"{overlap:.3f}", f"{gap:.2f}"])
            rep.expect(overlap < 0.05, f"{side}: {label}（{state}）が {overlap:.3f} mm³ 重なっている")
            rep.expect(gap >= need - GAP_TOL, f"{side}: {label}（{state}）のすき間が {gap:.3f} mm（要るのは {need:.2f} mm 以上）")
    rep.table(["側", "状態", "組み合わせ", "重なり（mm³）", "すき間（mm）"], rows)
    rep.add("上の表の「スイッチのハウジング と キーキャップ」は、キャップの内側の角とハウジングの角の、横のすき間。")
    rep.add("押し切ったキャップの下端がハウジングに当たるまでの残りは、キャップをさらに押し下げて測った。"
            f"公差の端でも {p.cap_margin:.2f} mm 以上が残るように、キャップの下端の高さを決めている。"
            f"{p.cap_margin:.2f} mm に少しでも足りなければ不合格にする（測り方の細かさ {TOL:g} mm までは見ない）。")
    rep.add(f"キャップは上面を造形面に置いて、{p.layer:.2f} mm の積層で印刷する。スライサーは層のまん中の高さで形を切るので、"
            "面が層の途中にあると、刷り上がりは 1 層ぶん丸められる。右の列は、印刷用のキャップの STL を、その切り方で"
            "層の重なりに直した形で測った残り。")
    rep.add()
    rep.table(["側", "キャップ", f"公称の寸法（ストローク {p.sw_travel:.1f} mm、軸の先端 {p.sw_stem:.2f} mm）で押し切ったあとの残り（mm）",
               f"公差の端（ストローク {p.travel_max:.2f} mm、ハウジング＋{p.sw_height_tol:.2f} mm、軸の先端 {p.stem_low:.2f} mm）"
               "で押し切ったあとの残り（mm）", f"同じ公差の端で、STL を {p.layer:.2f} mm の積層に切った形での残り（mm）"], spare)
    rep.add("キャップの、印刷の向きに効く面の高さ（上面を造形面に置いたときの、造形面からの高さ）。どれも積層の境目に"
            "載っていれば、刷り上がりの高さは STL と同じになる：")
    rep.add()
    rows_grid = []
    seen = set()
    for side in assembly.SIDES:
        for key in assembly.layout(p, side).keys:
            name = cap_stl(key)
            if name in seen:
                continue
            seen.add(name)
            z0, z1 = parts.cap_heights(p, key)
            faces = {"下端": z1 - z0, "十字の穴の底": z1 - p.sw_stem, "筒の先": z1 - (p.sw_stem - p.stem_depth),
                     "天井の下面": p.cap_roof}
            worst = max(off_grid(v, p.layer) for v in faces.values())
            rows_grid.append([f"`{files[name]}`"] + [f"{v:.2f}" for v in faces.values()]
                             + ["はい" if worst < 1e-6 else f"いいえ（{worst:.2f} mm ずれている）"])
            rep.expect(worst < 1e-6, f"{files[name]}：印刷の向きに効く面が、{p.layer:.2f} mm の積層の境目から {worst:.2f} mm "
                                     "ずれている（刷り上がりの余裕が、スライサーの丸め方で変わる）")
    rep.table(["ファイル", "下端（mm）", "十字の穴の底（mm）", "筒の先（mm）", "天井の下面（mm）", "積層の境目に載っているか"],
              rows_grid)

    rep.add("配線のすき間。スイッチは 4 つの向きに挿せるので、向きごとに、脚から傾斜台（壁、底の隅の斜面、底の板）までの"
            "いちばん狭い所を測った。向きは、スイッチのまん中寄りの端子が来る側で呼ぶ。配線に使えるのは、電気の端子のまわりのすき間：")
    rep.add()
    rows, tight = [], {}
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        base = assembly.base_world(p, side)
        for q in parts.QUARTERS:
            pins, leg = parts.legs(p, q, mirror=side == "right")
            best = {}
            for label, shape in (("pins", pins), ("leg", leg)):
                gaps = {key.name: base.min_gap(shell.to_world(p, lay, parts.place_on_key(p, key, shape)), 20.0)
                        for key in lay.keys}
                name = min(gaps, key=gaps.get)
                best[label] = (gaps[name], name)
                if label not in tight or gaps[name] < tight[label][0]:
                    tight[label] = (gaps[name], JP[side], name, QUARTER_JP[q])
            rows.append([JP[side], f"{QUARTER_JP[q]}（{90 * q}°）", f"{best['pins'][0]:.2f}", key_label(best["pins"][1]),
                         f"{best['leg'][0]:.2f}", key_label(best["leg"][1])])
    rep.table(["側", "挿す向き", "電気の端子から傾斜台まで（mm）", "いちばん近いキー",
               "端子でない脚から傾斜台まで（mm）", "いちばん近いキー"], rows)
    g, jp, name, q = tight["pins"]
    rep.add(f"電気の端子から傾斜台までのすき間は、いちばん狭い向きで {g:.2f} mm（{jp}、{key_label(name)}、まん中寄りの端子が"
            f"{q}に来る向き）。端子でない脚は {tight['leg'][0]:.2f} mm（{tight['leg'][1]}、{key_label(tight['leg'][2])}、"
            f"{tight['leg'][3]}の向き）。")
    rep.add()

    lay = assembly.layout(p, "left")
    if lay.wheel is not None:
        rep.add("ホイールの軸もキー面と一緒に傾くので、ホイールは低い側（外側）へ寄る。窓の両端の壁には、軸の下だけを "
                f"{p.wheel_pad:.1f} mm 出した当たりがあり、寄ったホイールの端面はそこで止まる。")
        rep.add()
        deck = assembly.plate_deck(p, "left")
        pads = plate_mod.wheel_pads(p, lay)
        walls = deck - pads              # 当たりを除いた、窓の壁
        wheel = parts.wheel_in_place(p, lay, knurl=False)
        rows = []
        for label, sign in (("低い側（外側）", -1.0), ("高い側（内側）", 1.0)):
            # 寄せていき、当たりに触れる位置を探す
            lo, hi = 0.0, p.wheel_play + p.wheel_pad + 0.5
            for _ in range(24):
                mid = (lo + hi) / 2.0
                if (deck ^ wheel.translate((sign * mid, 0.0, 0.0))).volume() > 1e-7:
                    hi = mid
                else:
                    lo = mid
            touch = lo
            moved = wheel.translate((sign * touch, 0.0, 0.0))
            pad_gap = pads.min_gap(moved, 5.0)
            wall_gap = walls.min_gap(moved, 5.0)
            rows.append([label, f"{touch:.2f}", f"{wall_gap:.2f}"])
            rep.expect(abs(touch - p.wheel_play) < 0.02, f"ホイールが{label}へ {touch:.2f} mm 動く（設計値 {p.wheel_play:.2f}）")
            rep.expect(pad_gap < 0.02, f"ホイールを{label}へ寄せても当たりに触れない")
            rep.expect(wall_gap >= 0.3, f"ホイールを{label}へ寄せると、窓の壁とのすき間が {wall_gap:.2f} mm")
        rep.table(["寄せる向き", "当たりに触れるまでに動く量（mm）", "そのときの、ホイールと窓の壁のすき間（mm）"], rows)


# ---- 5. 差し込む向き ------------------------------------------------------------

def insertion(rep: Report, p: Params) -> None:
    rep.add("## プレートを差し込む向き")
    rep.add()
    rep.add("スイッチ（脚は 4 つの向きを重ねた形）、ホイール、球を付けたプレートを、載せる位置から離して、傾斜台と重なる体積を見た。")
    rep.add("傾斜面（キー面）に垂直な向きなら、どの距離でも重ならない。真上へ持ち上げると、プレートの差し込み部が、"
            "寝ている壁（キー面が高い側の壁）に食い込む。")
    rep.add()
    lifts = (0.5, 1.0, 2.0, 5.0, 10.0, 20.0)
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        half = assembly.half(p, side, knurl=False)
        base = half["base"] + half["foot"]
        moving = half["plate"] + half["switch_lower"] + half["switch_pins"] + half["switch_leg"]
        if "wheel" in half:
            moving += half["wheel"]
        base_fixed = base + half["ball_cup"] + half["ball"] if "ball_cup" in half else base
        rot, _trans = shell.frame(p, lay)
        for label, direction, must_clear in (("傾斜面に垂直", rot @ np.array([0.0, 0.0, 1.0]), True),
                                             ("真上", np.array([0.0, 0.0, 1.0]), False)):
            volumes = [(base_fixed ^ moving.translate(tuple(direction * d))).volume() for d in lifts]
            rows.append([JP[side], label] + [f"{v:.1f}" for v in volumes])
            if must_clear:
                rep.expect(max(volumes) < 0.05, f"{side}: 傾斜面に垂直に差し込んでも {max(volumes):.1f} mm³ 重なる")
    rep.table(["側", "離す向き"] + [f"{d:g} mm（mm³）" for d in lifts], rows)


# ---- 6. 右手のトラックボール ------------------------------------------------------

SENSOR_MIN = 14.0       # 球の裏に要る、光学センサー基板を収める余白（mm）
SENSOR_R = 10.0         # 余白を測る円柱の半径（mm）。幅 20 mm の基板が入るか
SENSOR_TILT = 15.0      # 余白を、法線の逆向きから真下の側へこの角度だけ傾けた向きでも測る（度）
NUB_PROBE = 0.08        # カップのボウルの面（球のすき間の外側）から、この深さより球の側へ出ている所を支持突起とみる（mm）
NUB_REACH = (-0.10, 0.05)  # 支持突起の先と球の面の距離の範囲（mm、負は球に食い込む）。この範囲なら球に届いている
NUB_ANGLE = 2.0         # 支持突起の先の向きと、設計の向きのずれの上限（度。球の面の上で約 1 mm）
PLAY_MAX = 0.40         # 球を押し込んだとき、カップが奥へ動ける量の上限（mm）
ROOF_GAP_MIN = 0.28     # 窓の屋根の橋の裏と、カップのベゼルの上の縁の縦のすき間の下限（mm）
WIRE_NEAR = 10.0        # 球やカップの道すじから、この距離より近いスイッチを配線の注意として表に出す（mm）


def _right_world(stl: Path, files: dict, p: Params) -> tuple[Manifold, Manifold, Manifold]:
    """右手の傾斜台・黒フット・カップの STL を、組んだ位置（机の座標、反転する前）へ戻す。"""
    lay = assembly.layout(p, "right")
    _m, base = load_manifold(stl / files["right_base"])
    _m, foot = load_manifold(stl / files["right_foot"])
    _m, cup = load_manifold(stl / files["right_ball_cup"])
    base = base.mirror((1.0, 0.0, 0.0)).translate((0.0, 0.0, p.foot_h))
    foot = foot.mirror((1.0, 0.0, 0.0))
    rot_cup, origin = shell.ball_cup_frame(p, lay)
    return base, foot, geom.move(cup, rot_cup, origin)


def _free_length(blocks: Manifold, start: np.ndarray, direction: np.ndarray, radius: float, limit: float = 150.0) -> float:
    """start から direction へ伸ばした半径 radius の円柱が、blocks に触れずに伸びられる長さ（mm）。"""
    d = geom.unit(direction)
    # 円柱は z 軸向きに作り、z 軸を d へ回す
    axis = np.cross([0.0, 0.0, 1.0], d)
    if np.linalg.norm(axis) < 1e-9:
        rot = np.eye(3)
    else:
        axis = geom.unit(axis)
        ang = math.acos(float(np.clip(d[2], -1.0, 1.0)))
        k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
        rot = np.eye(3) + math.sin(ang) * k + (1.0 - math.cos(ang)) * (k @ k)
    lo, hi = 0.0, limit
    for _ in range(22):
        mid = (lo + hi) / 2.0
        rod = geom.move(Manifold.cylinder(mid, radius, radius, 48), rot, start)
        if (rod ^ blocks).volume() > 1e-4:
            hi = mid
        else:
            lo = mid
    return lo


def _in_cone(down: np.ndarray, dirs: list) -> float:
    """down が 3 つの向きの作る錐の内側にあれば、いちばん近い面までの角度（度、正）。外側なら負。"""
    margin = math.inf
    for i in range(3):
        a, b, other = dirs[i], dirs[(i + 1) % 3], dirs[(i + 2) % 3]
        n = geom.unit(np.cross(a, b))
        if n @ other < 0.0:
            n = -n
        margin = min(margin, math.degrees(math.asin(float(np.clip(n @ geom.unit(down), -1.0, 1.0)))))
    return margin


FLEX_WALL_MIN = 0.8     # カップの弾性スリットとボウルの空洞の間に残す壁の厚みの下限（mm。0.4 mm ノズルの壁 2 本ぶん）


def flex_voids(p: Params) -> tuple[Manifold, Manifold]:
    """カップの座標での、爪の片持ちの梁の裏の弾性スリット、上端の切れ目、フランジより奥の梁の裏の逃げ（左右。
    parts.flex_slot_cutters）と、球を入れるボウルの空洞（球の空洞、背面の挿入口、背面の穴）。"""
    r_hole = p.ball_d / 2.0 + p.ball_gap
    cz = parts.ball_cup_centre_z(p)
    bowl = Manifold.sphere(r_hole, 96).translate((0.0, 0.0, cz))
    bowl += geom.move(Manifold.cylinder(45.0, r_hole, r_hole, 64), geom.rot_x(-parts.ENTRY_DEG), np.array([0.0, 0.0, cz]))
    r_back, _r_out = parts.ball_cup_ring(p)
    bowl += Manifold.cylinder(parts.ball_cup_back_z(p) + 2.0 - cz, r_back, r_back, 64).translate((0.0, 0.0, cz))
    return parts.flex_slot_cutters(p), bowl


def nub_contacts(cup_local: Manifold, p: Params) -> list[tuple[np.ndarray, float, float]]:
    """カップの STL（印刷の向き＝カップの座標）で、ボウルの面から球の側へ出ている所（支持突起）を測る。

    球のすき間の外側の面（半径 = 球の半径 + ball_gap）から NUB_PROBE より内側にあるカップの形を、
    かたまりごとに分ける。かたまりごとに、球の中心からいちばん近い頂点への向き、その距離、体積を返す。
    設計の関数ではなく、納める STL そのものを測るので、突起を削った STL では数が減る。
    """
    centre = np.array([0.0, 0.0, parts.ball_cup_centre_z(p)])
    r_hole = p.ball_d / 2.0 + p.ball_gap
    probe = Manifold.sphere(r_hole - NUB_PROBE, 192).translate(tuple(centre))
    out = []
    for piece in (cup_local ^ probe).decompose():
        v = np.asarray(piece.to_mesh().vert_properties)[:, :3] - centre
        r = np.linalg.norm(v, axis=1)
        i = int(r.argmin())
        out.append((v[i] / r[i], float(r[i]), piece.volume()))
    return out


TILT_DEGS = (2.0, 4.0)       # 傾きの保持を確かめる角度（度）
TILT_STEP = 0.25             # 傾ける角度の刻み（度）
TILT_HOLD_MIN = 0.3          # その傾きで、爪が受け溝の肩から外れるのに要る梁のたわみの下限（mm）
FIRST_LAYER_OPEN = 0.3       # スライスした 1 層めで、スリットと切れ目が開いて残る幅の下限（mm）
SLOT_MARGIN = 0.1            # 押し込むとき、スリットが閉じる量の最大と、スリットの幅の差の下限（mm）
SNAP_FEM_H = 0.25            # check.py で梁を解く要素の一辺（mm。snapfit.py は 0.2 mm）
BACK_PROBE = (0.05, 0.5)     # 梁の裏の逃げに肉がないかを見る高さ（フランジの奥の面から奥へ、mm）
GROOVE_WALL_MIN = 0.75       # 窓の縁の受け溝と、傾斜台の壁の内面の間に残す壁の厚みの下限（mm）
GROOVE_LINES_MIN = 2         # その壁を横切る、スライスした押し出しの線の数の下限（外周の線 2 本）
GROOVE_PROBE = 0.35          # その線を数える所の、窓の縁から外への距離（mm。受け溝は窓の縁から ball_snap + 0.1 mm）


def _axis_rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def groove_walls(base: Manifold, p: Params) -> list[float]:
    """傾斜台（机の座標）の窓の縁の受け溝と、傾斜台の壁の内面（カップの座標の z = wall より奥の空き）の間に残る
    壁のいちばん薄い所（左右、mm）。窓の縁より外（|x| >= ball_win_hw）の、壁の厚みの中の空き（受け溝）と、壁の内面
    より奥の空きの、いちばん近い距離で測る。"""
    lay = assembly.layout(p, "right")
    rot_cup, origin = shell.ball_cup_frame(p, lay)
    local = geom.move(base.translate(tuple(-origin)), rot_cup.T, np.zeros(3))
    hw, c = p.ball_win_hw, 0.8
    y0, y1 = parts.SNAP_Y[0] - c - 0.3, parts.SNAP_Y[1] + c + 0.3
    out = []
    for sx in (-1.0, 1.0):
        def region(xa: float, xb: float, za: float, zb: float) -> Manifold:
            return geom.box(min(sx * xa, sx * xb), max(sx * xa, sx * xb), y0, y1, za, zb)

        groove = region(hw, hw + 2.0, 0.1, p.wall - 1e-3) - local
        behind = region(hw - 1.0, hw + 2.0, p.wall, p.wall + 1.0) - local
        out.append(groove.min_gap(behind, 3.0) if groove.volume() > 1e-3 else math.inf)
    return out


def _gcode_lines(threemf: Path) -> tuple[list, dict] | None:
    """3MF の G-code の押し出しの線：[(層の上面の高さ, 機能, x0, y0, x1, y1)]と、設定の行（"; key = value"）。

    BambuStudio は円弧を G2/G3 で書く（enable_arc_fitting）ので、円弧は 5° 以下の短い線に分けて入れる。
    相対の座標（G91）の間の動きは読まない（終わりの処理だけ）。
    """
    import re
    import zipfile
    try:
        with zipfile.ZipFile(threemf) as z:
            gcode = z.read("Metadata/plate_1.gcode").decode(errors="replace").splitlines()
    except (OSError, KeyError, zipfile.BadZipFile):
        return None
    lines, conf, zh, feature, x, y, relative = [], {}, 0.0, "", None, None, False
    for line in gcode:
        if line.startswith("; Z_HEIGHT:"):
            zh = float(line.split(":")[1])
        elif line.startswith("; FEATURE:"):
            feature = line.split(":", 1)[1].strip()
        elif line.startswith("; ") and " = " in line:
            key, _eq, value = line[2:].partition(" = ")
            conf.setdefault(key.strip(), value.strip())
        code = line.split(";")[0].split()
        if not code:
            continue
        if code[0] in ("G90", "G91"):
            relative = code[0] == "G91"
            continue
        if code[0] not in ("G0", "G1", "G2", "G3") or relative:
            continue
        m = {k: float(v) for k, v in re.findall(r"([XYIJE])(-?[\d.]+)", " ".join(code[1:]))}
        nx, ny = m.get("X", x), m.get("Y", y)
        if x is None or nx is None or ny is None:
            x, y = nx, ny
            continue
        if m.get("E", 0.0) > 0.0 and ("X" in m or "Y" in m):
            if code[0] in ("G2", "G3"):
                cx, cy = x + m.get("I", 0.0), y + m.get("J", 0.0)
                a0, a1 = math.atan2(y - cy, x - cx), math.atan2(ny - cy, nx - cx)
                sweep = (a1 - a0) % (2.0 * math.pi) if code[0] == "G3" else -((a0 - a1) % (2.0 * math.pi))
                rad = math.hypot(x - cx, y - cy)
                n = max(1, int(math.ceil(abs(sweep) / math.radians(5.0))))
                px, py = x, y
                for i in range(1, n + 1):
                    t = a0 + sweep * i / n
                    qx, qy = (cx + rad * math.cos(t), cy + rad * math.sin(t)) if i < n else (nx, ny)
                    lines.append((zh, feature, px, py, qx, qy))
                    px, py = qx, qy
            else:
                lines.append((zh, feature, x, y, nx, ny))
        x, y = nx, ny
    return lines, conf


def _fresh_3mf(stl: Path, files: dict, name: str) -> Path | None:
    """estimate.py が同じ一式をスライスした 3MF（使い捨ての置き場の estimate.json の指紋が合うときだけ）。"""
    import json
    summary, threemf = workdir.scratch("estimate.json"), workdir.scratch("estimate", f"{Path(files[name]).stem}.3mf")
    try:
        if json.loads(summary.read_text()).get("fingerprint") != manifest.fingerprint(stl, files) or not threemf.exists():
            return None
    except (OSError, ValueError):
        return None
    return threemf


def _segments_cross(p0: np.ndarray, p1: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """線分 p0–p1 と、線分の並び a–b が交わるか。"""
    def side(o, q, r):
        return (q[..., 0] - o[..., 0]) * (r[..., 1] - o[..., 1]) - (q[..., 1] - o[..., 1]) * (r[..., 0] - o[..., 0])
    d1, d2 = side(p0, p1, a), side(p0, p1, b)
    d3, d4 = side(a, b, p0), side(a, b, p1)
    return (d1 * d2 < 0.0) & (d3 * d4 < 0.0)


def groove_wall_lines(stl: Path, files: dict, p: Params) -> list[tuple] | None:
    """estimate.py がスライスした傾斜台の 3MF で、窓の縁の受け溝と壁の内面の間の壁を横切る押し出しの線を数える。

    左右の受け溝の y（カップの座標）の 3 か所の、窓の縁から GROOVE_PROBE 外で、受け溝の奥の面と壁の内面の間のまん中の
    点を通る、カップの z の向きを
    水平にした線を引き、その点の高さの層の STL の断面で、その点を含む肉の区間（壁を横切る区間）を出す。G-code の
    その層の押し出しの線のうち、この区間を横切るものを数える。G-code の座標は、1 層めの外周の線の外接長方形の
    まん中を、STL の z = 層の半分の断面の外接長方形のまん中に合わせて戻す。3MF がないか古ければ None。
    戻り値：[(左右, y, 層の上面の高さ, 区間の長さ, 横切る線の数, 機能ごとの数)]。
    """
    threemf = _fresh_3mf(stl, files, "right_base")
    got = _gcode_lines(threemf) if threemf else None
    if not got:
        return None
    lines, conf = got
    layer_h = float(conf.get("layer_height", p.layer))
    first = float(conf.get("initial_layer_print_height", layer_h))
    _m, base_stl = load_manifold(stl / files["right_base"])
    arr = np.asarray([ln[2:] for ln in lines])
    zs = np.asarray([ln[0] for ln in lines])
    feats = [ln[1] for ln in lines]
    outer1 = np.asarray([ln[2:] for ln in lines if abs(ln[0] - first) < 1e-6 and ln[1] == "Outer wall"])
    if not len(outer1):
        return None
    ends = np.concatenate([outer1[:, :2], outer1[:, 2:]])
    section = np.concatenate(geom.polygons(base_stl.slice(first / 2.0)))
    shift = (section.min(0) + section.max(0)) / 2.0 - (ends.min(0) + ends.max(0)) / 2.0

    lay = assembly.layout(p, "right")
    rot_cup, origin = shell.ball_cup_frame(p, lay)
    hw = p.ball_win_hw
    w = hw - p.ball_cup_gap
    z_back = parts.SNAP_Z[3] + 0.1 * 0.4       # 受け溝（shell.ball_window の expand 0.10）の奥の面の、ベゼルの縁での高さ
    out = []
    for sx in (-1.0, 1.0):
        for yc in np.linspace(parts.SNAP_Y[0] + 0.5, parts.SNAP_Y[1] - 0.5, 3):
            # 窓の縁から GROOVE_PROBE 外（受け溝の深さの中ほど）。窓の縁のすぐ外では、窓の縁に沿って回る外周の線と
            # 平行になって数えられない
            x_c = sx * (hw + GROOVE_PROBE)
            # 受け溝の奥の面は、ベゼルの縁 (w, z_back) から爪の先 (w + depth, zp1) へ下がる。その x での高さ
            depth = p.ball_cup_gap + p.ball_snap + 0.1
            zp1 = parts.SNAP_Z[2] + 0.04
            z_g = z_back + (zp1 - z_back) * (hw + GROOVE_PROBE - w) / depth
            world = origin + rot_cup @ np.array([x_c, yc, (z_g + p.wall) / 2.0])
            pt = np.array([-world[0], world[1], world[2] - p.foot_h])      # STL の座標（反転して、黒ベースの高さを引く）
            n = max(1, int(math.ceil((pt[2] - first) / layer_h - 1e-9)) + 1) if pt[2] > first else 1
            top = first + (n - 1) * layer_h
            sec = geom.polygons(base_stl.slice(top - layer_h / 2.0))
            d = rot_cup[:, 2].copy()
            d = geom.unit(np.array([-d[0], d[1]]))
            q = pt[:2]
            ts = []
            for poly in sec:
                a, b = poly, np.roll(poly, -1, axis=0)
                e = b - a
                den = e[:, 0] * d[1] - e[:, 1] * d[0]
                ok = np.abs(den) > 1e-12
                t = ((a[:, 0] - q[0]) * e[:, 1] - (a[:, 1] - q[1]) * e[:, 0])[ok] / -den[ok]
                s_ = ((a[:, 0] - q[0]) * d[1] - (a[:, 1] - q[1]) * d[0])[ok] / -den[ok]
                ts += list(t[(s_ >= 0.0) & (s_ <= 1.0)])
            ts = np.sort(np.asarray(ts))
            below, above = ts[ts <= 0.0], ts[ts > 0.0]
            if len(below) % 2 == 0 or not len(above):
                out.append((sx, yc, top, 0.0, 0, {}))
                continue
            p0, p1 = q + below.max() * d, q + above.min() * d
            pick = np.abs(zs - top) < 1e-6
            seg = arr[pick]
            a_ = seg[:, :2] + shift
            b_ = seg[:, 2:] + shift
            hit = _segments_cross(p0, p1, a_, b_)
            kinds: dict = {}
            names = [feats[i] for i in np.flatnonzero(pick)]
            for k in np.flatnonzero(hit):
                kinds[names[k]] = kinds.get(names[k], 0) + 1
            out.append((sx, yc, top, float(np.linalg.norm(p1 - p0)), int(hit.sum()), kinds))
    return out


def first_layer_slits(stl: Path, files: dict, p: Params) -> tuple[float, float, float] | None:
    """estimate.py が同じ一式をスライスした 3MF から、カップの 1 層めの押し出しの線を読み、梁の裏のスリットと上端の
    切れ目の、まん中の線からいちばん近い押し出しの線のまん中までの距離（左右の小さいほう）と、1 層めの線幅を返す。

    使い捨ての置き場の estimate.json の指紋がこの一式と違うか、3MF がなければ None。G-code の座標は、1 層めの
    押し出しの線の外接長方形のまん中を、STL の z = 層の半分の断面の外接長方形のまん中に合わせて戻す。
    """
    threemf = _fresh_3mf(stl, files, "right_ball_cup")
    got = _gcode_lines(threemf) if threemf else None
    if not got:
        return None
    lines, conf = got
    first = float(conf.get("initial_layer_print_height", p.layer))
    width = float(conf.get("initial_layer_line_width", 0.5))
    segs = [ln[2:] for ln in lines if abs(ln[0] - first) < 1e-6]
    if not segs:
        return None
    segs = np.asarray(segs)
    _m, cup = load_manifold(stl / files["right_ball_cup"])
    section = np.concatenate(geom.polygons(cup.slice(p.layer / 2.0)))
    ends = np.concatenate([segs[:, :2], segs[:, 2:]])
    shift = (section.min(0) + section.max(0)) / 2.0 - (ends.min(0) + ends.max(0)) / 2.0
    a, b = segs[:, :2] + shift, segs[:, 2:] + shift
    e = b - a

    def nearest(q: np.ndarray) -> float:
        t = np.clip(((q - a) * e).sum(1) / np.maximum((e * e).sum(1), 1e-12), 0.0, 1.0)
        return float(np.linalg.norm(a + t[:, None] * e - q, axis=1).min())

    w = p.ball_win_hw - p.ball_cup_gap
    y_tip = parts.FLEX_Y[1] + parts.FLEX_TIP_CUT / 2.0
    slit = tip = math.inf
    for sx in (-1.0, 1.0):
        xc = sx * (w - parts.FLEX_BEAM - parts.FLEX_SLOT / 2.0)
        for yy in np.arange(parts.FLEX_Y[0] + parts.FLEX_SLOT / 2.0, parts.FLEX_Y[1] + parts.FLEX_TIP_CUT - 0.3, 0.1):
            slit = min(slit, nearest(np.array([xc, yy])))
        for xx in np.arange(w - parts.FLEX_BEAM - parts.FLEX_SLOT / 2.0, w + 0.05, 0.1):
            tip = min(tip, nearest(np.array([sx * xx, y_tip])))
    return slit, tip, width


def trackball(rep: Report, p: Params, stl: Path, files: dict) -> None:
    rep.add("## 右手のトラックボール（内側の壁の手前寄りのファセット）")
    rep.add()
    lay = assembly.layout(p, "right")
    sides = dict(shell._world_sides(p, lay))
    n_f = shell.facet_normal(p, lay)
    rot_cup, origin = shell.ball_cup_frame(p, lay)
    c = shell.ball_centre(p)
    r = p.ball_d / 2.0
    half = assembly.half(p, "right", knurl=False)
    base, foot, cup = _right_world(stl, files, p)
    ball = half["ball"]
    enter = lay.key("enter")
    enter_top = shell.world_point(p, lay, (enter.u, enter.v, parts.cap_heights(p, enter)[1]))
    home = lay.key("c4r1")
    home_top = shell.world_point(p, lay, (home.u, home.v, parts.cap_heights(p, home)[1]))
    case_top = float(half["plate"].bounding_box()[5])
    base_bb = base.bounding_box()
    tent_bb = shell.body(p, lay).bounding_box()
    yaw = math.degrees(math.atan2(-float(n_f[1]), float(n_f[0])))
    rise = math.degrees(math.asin(float(n_f[2])))
    ridge = float(shell.world_point(p, lay, (lay.u_in, lay.v_front, p.top))[2])
    apex = c + r * n_f                     # 球の頂点（露出した球面のまん中。ファセットの法線の向きへ半径）
    top = c + np.array([0.0, 0.0, r])      # 球の上端
    rep.add("球（直径 {:.0f} mm）は、内側の壁の手前寄りに設けた平らなファセットに、カップごと面一で嵌める。".format(p.ball_d)
            + "座標は、右手を反転する前の机の座標（内側が +x、手前が -y）。ファセットの外向きの法線は、上から見て +x（内側）から"
            f"手前へ facet_yaw（{p.facet_yaw:g}°）振り、水平から上へ facet_elev（{p.facet_elev:g}°）起こした向き。"
            "ファセットは窓より広いので、合わせ目で切った傾斜台、ファセットの八角形の枠、枠から黒ベースへ下りるスカートの"
            "凸包をファセットの面で切ったものを、右手の銀ケースにしてある（凹みのない凸多面体）。右手の傾斜台は、内側の壁を"
            f"高さ {p.base_cheek_knee:g} mm で折り、その下を {p.base_cheek_lean:g}° まで立ててある（プレートは左手と同じ寝かせのまま）。"
            "球の頂点は、球の中心からファセットの法線の向きへ半径ぶん出た点（露出した球面のまん中）。")
    rep.add()
    # ファセットの向きは、STL の面のうち、ファセットの外面（窓のまわりの枠）に載る面から測る
    mesh = trimesh.Trimesh(vertices=np.asarray(base.to_mesh().vert_properties)[:, :3],
                           faces=np.asarray(base.to_mesh().tri_verts), process=False)
    plane = shell.facet_plane(p, lay)
    on = np.flatnonzero((np.abs(mesh.triangles_center @ plane.n - plane.d) < 2e-3) & (mesh.face_normals @ plane.n > 0.999))
    got = (mesh.face_normals[on] * mesh.area_faces[on][:, None]).sum(axis=0)
    got_yaw = math.degrees(math.atan2(-float(got[1]), float(got[0]))) if len(on) else float("nan")
    got_rise = math.degrees(math.asin(float(got[2] / np.linalg.norm(got)))) if len(on) else float("nan")
    rows = [["球の中心（x, y, z）", f"{c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f} mm"],
            ["球の中心と、手前壁・内側壁の面の距離（外側を正）",
             f"{float(c @ sides['front'].n - sides['front'].d):+.2f} mm、{float(c @ sides['cheek'].n - sides['cheek'].d):+.2f} mm"],
            ["球の上端の高さ", f"{top[2]:.1f} mm（Enter のキャップの天面 {enter_top[2]:.1f} mm との差 {top[2] - enter_top[2]:+.1f} mm）"],
            ["球の頂点（x, y, z）", f"{apex[0]:.1f}, {apex[1]:.1f}, {apex[2]:.1f} mm"],
            ["ホーム行（5 列めの 2 段め、c4r1）のキャップの天面のまん中から、球の頂点 / 球の上端まで",
             f"{np.linalg.norm(apex - home_top):.1f} mm / {np.linalg.norm(top - home_top):.1f} mm"],
            ["Enter のキャップの天面のまん中から、球の頂点 / 球の上端まで",
             f"{np.linalg.norm(apex - enter_top):.1f} mm / {np.linalg.norm(top - enter_top):.1f} mm"],
            ["ファセットの法線の向き（STL の面から測った値）",
             f"上から見て内側から手前へ {got_yaw:.2f}°、水平から上へ {got_rise:.2f}°（面積 {mesh.area_faces[on].sum():.0f} mm²）"],
            ["ファセットの外面から球の中心まで", f"{parts.ball_cup_centre_z(p):.1f} mm（球の露出 {p.ball_prot:.1f} mm）"],
            ["銀ケースのいちばん上（STL）", f"{base_bb[5]:.2f} mm（プレートの上面のいちばん上 {case_top:.2f} mm、"
                                          f"面取りする前の天面の稜線 {ridge:.2f} mm）"],
            ["銀ケースの奥行き（STL）と、手前壁より手前へ出る量", f"{base_bb[4] - base_bb[1]:.2f} mm、{tent_bb[1] - base_bb[1]:+.2f} mm"],
            ["銀ケースが内側壁の下端より内側へ出る量", f"{base_bb[3] - tent_bb[3]:.1f} mm"]]
    rep.table(["項目", "値"], rows)
    rep.expect(len(on) > 0 and abs(got_yaw - p.facet_yaw) < 0.05 and abs(got_rise - p.facet_elev) < 0.05,
               f"ファセットの外面の向きが {got_yaw:.2f}°、{got_rise:.2f}°（facet_yaw {p.facet_yaw:g}°、"
               f"facet_elev {p.facet_elev:g}° のはず。面が見つからなければ nan）")
    rep.expect(abs(yaw - p.facet_yaw) < 1e-6 and abs(rise - p.facet_elev) < 1e-6,
               f"facet_normal の向きが {yaw:.3f}°、{rise:.3f}°（facet_yaw、facet_elev と合わない）")
    rep.expect(base_bb[5] <= ridge + 0.01,
               f"右の銀ケースの上端 {base_bb[5]:.2f} mm が、天面の稜線 {ridge:.2f} mm より高い")
    rep.expect(base_bb[1] >= tent_bb[1] - 0.01,
               f"右の銀ケースが手前壁より {tent_bb[1] - base_bb[1]:.2f} mm 手前へ出ている")
    rep.expect(top[2] <= case_top, f"球の上端 {top[2]:.1f} mm が、プレートの上面のいちばん上 {case_top:.1f} mm より高い")

    # ファセットの面より外：銀ケースとプレートが出ていないか、ベゼルの前に何も被っていないか
    rep.add()
    plate_v = np.asarray(half["plate"].to_mesh().vert_properties)[:, :3]
    base_v = np.asarray(base.to_mesh().vert_properties)[:, :3]
    beyond_base = float((base_v @ plane.n).max() - plane.d)
    beyond_plate = float((plate_v @ plane.n).max() - plane.d)
    front_room = geom.move(geom.prism(parts.ball_cup_outline(p), -40.0, -0.001), rot_cup, origin)   # ベゼルの前（外）
    cover = {name: (m ^ front_room).volume() for name, m in (("銀ケース", base), ("プレート", half["plate"]),
                                                              ("黒ベース", foot))}
    rep.add("ファセットの面より外。銀ケースはファセットの外面の平面で切ってあるので、どの頂点もこの平面より外へ出ない。"
            "プレートは変えていないので、ファセットの平面までの余白を測った。「ベゼルの前」は、カップのいちばん外の輪郭"
            "（左右と下はフランジ、屋根側は窓の輪郭）を、ファセットの外面の 0.001 mm 外から 40 mm 外まで押し出した柱：")
    rep.add()
    rep.table(["確かめたこと", "結果"],
              [["銀ケースの頂点が、ファセットの平面より外へ出る量の最大", f"{beyond_base:+.3f} mm"],
               ["プレートの頂点が、ファセットの平面より外へ出る量の最大（負は内側に残る余白）", f"{beyond_plate:+.2f} mm"],
               ["ベゼルの前の柱と、銀ケース / プレート / 黒ベースの重なり",
                " / ".join(f"{v:.3f}" for v in cover.values()) + " mm³"]])
    rep.expect(beyond_base <= 1e-3, f"右の銀ケースが、ファセットの平面より {beyond_base:.3f} mm 外へ出ている")
    rep.expect(beyond_plate < 0.0, f"プレートが、ファセットの平面より {beyond_plate:.2f} mm 外へ出ている")
    for name, v in cover.items():
        rep.expect(v < 1e-3, f"ベゼルの前に、{name}が {v:.3f} mm³ 被っている")

    # 右手の傾斜台の内側の壁の、折れ目より下（cheek_low）。外から見える面は凸包の面に覆われるので、奥の壁の輪郭で測る
    low = shell.cheek_low_plane(p, lay)
    back_wall = sides["back"]
    on_back = base_v[np.abs(base_v @ back_wall.n - back_wall.d) < 1e-3]
    to_xz = np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]])          # (x, y, z) -> (x, z, -y)

    def inner_x(solid: Manifold, z: float) -> float:
        """奥の壁から 0.05 mm 内の断面で、高さ z の内側の端の x。"""
        best = -math.inf
        for poly in geom.polygons(geom.move(solid, to_xz, np.zeros(3)).slice(-(back_wall.d - 0.05))):
            a, b = poly, np.roll(poly, -1, axis=0)
            cross = (a[:, 1] - z) * (b[:, 1] - z) <= 0.0
            for (x0, z0), (x1, z1) in zip(a[cross], b[cross]):
                best = max(best, x0 if abs(z1 - z0) < 1e-9 else x0 + (x1 - x0) * (z - z0) / (z1 - z0))
        return best

    left_tent = shell.body(p, assembly.layout(p, "left"))       # 左手の傾斜台（30° の壁と 38° のくびれ）。反転する前は同じ向き
    rows = []
    for z in (p.base_cheek_knee, 40.0, p.cheek_under_z, p.foot_h + 0.05):
        rows.append([f"{z:.1f}", f"{inner_x(base, z):.2f}", f"{(low.d - low.n[2] * z) / low.n[0]:.2f}",
                     f"{inner_x(left_tent, z):.2f}"])
    over_low = float((on_back @ low.n).max() - low.d) if len(on_back) else float("nan")
    rep.add()
    rep.add(f"右手の傾斜台の内側の壁は、高さ {p.base_cheek_knee:g} mm の折れ目から下を {p.base_cheek_lean:g}° まで立てた面（cheek_low）で"
            "切ってある。外から見える内側の面は、ファセットの枠から奥の壁へ向かう凸包の面に覆われるので、奥の壁の面（STL の"
            "奥の壁から 0.05 mm 内）で切った断面の内側の端を測った。下は 38° のくびれ。左手の傾斜台（30° の壁）の同じ断面も並べた：")
    rep.add()
    rep.table(["高さ z（mm）", "STL の奥の壁の内側の端 x（mm）", f"{p.base_cheek_lean:g}° の面の x（mm）",
               "左手の傾斜台なら（反転する前、mm）"], rows)
    rep.add(f"奥の壁の頂点が、{p.base_cheek_lean:g}° の面より外へ出る量の最大は {over_low:+.3f} mm。")
    rep.expect(len(on_back) > 0 and over_low <= 1e-3,
               f"右手の傾斜台の奥の壁が、内側の壁の下のほうの {p.base_cheek_lean:g}° の面より {over_low:.3f} mm 外へ出ている")

    # 外形が凸か、スカートと下向きの外面の傾き、ファセットの窓のまわりの枠
    rep.add()
    cuts = (shell.cavity(p, lay) + shell.to_world(p, lay, shell.seat_cone(p, lay)) + shell.cable_window(p, lay)
            + shell.ball_window(p, lay))
    filled = base + cuts
    dent = (Manifold.hull_points(np.asarray(base.to_mesh().vert_properties)[:, :3]) - filled).volume()
    f = shell.facet_frame(p, lay)
    low = f[np.argsort(f[:, 2])[:2]]
    down, skirt = [], []
    for _name, pl in shell.hull_planes(p, lay):
        if pl.n[2] < -0.05 and pl.n[2] > -0.99:
            ang = math.degrees(math.asin(-float(pl.n[2])))
            down.append(ang)
            if np.abs(low @ pl.n - pl.d).max() < 0.05:
                skirt.append(ang)
    local = geom.move(base, rot_cup.T, -rot_cup.T @ origin).slice(p.wall / 2.0)
    polys = geom.polygons(local)
    outer = max(polys, key=lambda poly: abs(_signed_area(poly)))
    holes = [poly for poly in polys if _signed_area(poly) < 0]
    window = max(holes, key=lambda poly: abs(_signed_area(poly))) if holes else None
    frame = {}
    if window is not None:
        roof = p.ball_win_top_half + 0.05                      # 屋根の水平な辺は、両端の角にしか頂点がない
        for label, pick in (("左右", lambda q: np.abs(q[:, 1]) < 6.0), ("屋根", lambda q: (np.abs(q[:, 0]) < roof) & (q[:, 1] > 0)),
                            ("下", lambda q: (np.abs(q[:, 0]) < 3.0) & (q[:, 1] < 0))):
            pts = window[pick(window)]
            frame[label] = float(_to_segments(pts, outer).min()) if len(pts) else float("nan")
        frame["いちばん細い所"] = float(min(_to_segments(window, outer).min(), _to_segments(outer, window).min()))
    rep.add("右の銀ケースの外形。「凹み」は、STL の頂点の凸包から、STL と、設計で抜いた所（空洞、ファセットの窓、"
            "プレートの座ぐり、ケーブルの窓）を除いた残りの体積で、0 なら外形に凹みや段差がない。下向きの外面の傾きは"
            "凸包の面から、窓のまわりの枠の幅はファセットの壁の厚みの中ほど（外面から "
            f"{p.wall / 2.0:.1f} mm）で切った STL の断面から測った（カップの爪の受け溝を含む）：")
    rep.add()
    rep.table(["凹み（mm³）", "スカートの実オーバーハング", "下向きの外面の最大", "窓の枠：左右", "窓の枠：屋根の上",
               "窓の枠：下", "窓の枠：いちばん細い所"],
              [[f"{dent:.2f}", " / ".join(f"{k:.1f}°" for k in skirt) or "なし", f"{max(down):.1f}°"]
               + [f"{frame.get(k, float('nan')):.2f} mm" for k in ("左右", "屋根", "下", "いちばん細い所")]])
    rep.expect(dent < 1.0, f"右の銀ケースの外形に {dent:.1f} mm³ の凹みがある")
    rep.expect(len(skirt) >= 1 and all(36.0 <= k <= 38.0 for k in skirt),
               f"スカートの斜面が {', '.join(f'{k:.1f}°' for k in skirt) or '見つからない'}（36〜38° のはず）")
    rep.expect(max(down) <= 42.0, f"右の銀ケースの下向きの外面が {max(down):.1f}°（42° まで）")
    rep.expect(window is not None and all(math.isfinite(v) for v in frame.values())
               and frame["いちばん細い所"] >= p.wall - 0.01,
               f"ファセットの窓のまわりの枠が {frame.get('いちばん細い所', 0.0):.2f} mm しかない（{p.wall:.1f} mm 以上）")

    # 球の裏の、光学センサー基板の余白
    blocks = (base + foot + cup + half["plate"] + half["switch_lower"] + half["switch_pins"] + half["switch_leg"])
    back = c - r * n_f
    axis_len = _free_length(blocks, back, -n_f, 0.5)
    rod_len = _free_length(blocks, back, -n_f, SENSOR_R)
    # 法線の逆向きから、真下の側へ SENSOR_TILT 傾けた向き（基板を球の裏の下寄りに置く場合）
    across = geom.unit(np.cross(-n_f, [0.0, 0.0, 1.0]))
    rise_dir = geom.unit(np.cross(across, -n_f))
    tilt_rad = math.radians(SENSOR_TILT)
    low_dir = geom.unit(math.cos(tilt_rad) * -n_f - math.sin(tilt_rad) * rise_dir)
    low_axis = _free_length(blocks, c + r * low_dir, low_dir, 0.5)
    low_rod = _free_length(blocks, c + r * low_dir, low_dir, SENSOR_R)
    rep.add()
    rep.add("球の裏の余白。球のいちばん奥の点（中心からファセットの法線の逆向きへ半径ぶん）から、さらに同じ向きへ、"
            "傾斜台・黒フット（背面ロック支柱を含む）・カップ・プレート・スイッチのどれかに触れるまでの長さを測った。"
            f"右の列は、向きを真下の側へ {SENSOR_TILT:g}° 傾け、球の面のその向きの点から測った長さ（カップの背面の穴の中を通る）。"
            f"光学センサー（PMW3360 や PMW3610 など）の基板を、球の裏に置くための空き：")
    rep.add()
    rep.table(["測り方", "法線の逆向き（mm）", f"そこから {SENSOR_TILT:g}° 下へ傾けた向き（mm）"],
              [["中心の軸（太さ 1 mm の棒）", f"{axis_len:.1f}", f"{low_axis:.1f}"],
               [f"半径 {SENSOR_R:.0f} mm の円柱（幅 {2 * SENSOR_R:.0f} mm の基板が入る範囲）", f"{rod_len:.1f}", f"{low_rod:.1f}"]])
    rep.expect(rod_len >= SENSOR_MIN, f"球の裏の余白が {rod_len:.1f} mm しかない（{SENSOR_MIN:.0f} mm 以上要る）")

    # カップの着脱の道すじ、持ち上げ、押し込み
    moving = cup + ball
    upper = (half["plate"] + half["switch_upper"] + half["switch_lower"] + half["switch_pins"]
             + half["switch_leg"])

    snap_end = math.ceil((parts.snap_clear_travel(p) + 0.05) * 10.0) / 10.0     # 爪が窓の縁を過ぎるまで引く長さ

    def sweep(pull: float, tilt: float, step: float = 1.0) -> list:
        """カップと球を、法線に沿って pull 奥へ引き、そこから tilt の向きに銀ケースの底より下まで動かした位置。"""
        poses = [-n_f * t for t in np.arange(snap_end, pull + 1e-9, 0.5)]
        start, d = -n_f * pull, shell.cup_exit_direction(p, lay, tilt)
        s = 0.0
        while moving.translate(tuple(start + d * s)).bounding_box()[5] > p.foot_h - 0.5:
            s += step
            poses.append(start + d * s)
        return poses

    def worst(poses: list, block: Manifold) -> float:
        return max((block ^ moving.translate(tuple(v))).volume() for v in poses)

    # 爪が窓の縁を乗り越える所：0.01 mm 刻みで、爪ごと（重なりの最大）と、爪を除いたカップ（重なってはいけない）
    lugs = geom.move(parts.ball_snap_detents(p, expand=0.3), rot_cup, origin)
    rigid = (cup - lugs) + ball
    snap_steps = np.arange(0.0, snap_end + 1e-9, 0.01)
    snap = [(t, (base ^ moving.translate(tuple(-n_f * t))).volume()) for t in snap_steps]
    snap_t, snap_max = max(snap, key=lambda row: row[1])
    snap_rigid = max((base ^ rigid.translate(tuple(-n_f * t))).volume() for t in snap_steps)
    main = sweep(shell.CUP_PULL, shell.CUP_TILT)
    main_base, main_upper = worst(main, base), worst(main, upper)
    corners = []
    for pull in shell.CUP_PULL_RANGE:
        for tilt in shell.CUP_TILT_RANGE:
            poses = sweep(pull, tilt, step=2.0)
            corners.append((pull, tilt, worst(poses, base), worst(poses, upper)))
    straight = sweep(shell.CUP_SLIDE, 0.0, step=2.0)
    straight_base, straight_upper = worst(straight, base), worst(straight, upper)
    lifts = (0.5, 1.0, 2.0, 5.0, 10.0, 20.0)
    lift = [((base + moving).translate((0.0, 0.0, d)) ^ foot).volume() for d in lifts]

    def travel(body: Manifold, block: Manifold, d: np.ndarray, hi: float = 3.0) -> float:
        lo = 0.0
        for _ in range(24):
            mid = (lo + hi) / 2.0
            if (body.translate(tuple(d * mid)) ^ block).volume() > 1e-6:
                hi = mid
            else:
                lo = mid
        return hi

    play = travel(cup, foot, -n_f, 2.0)
    push_lug = travel(cup, base, -n_f, 2.0)            # 押し込むと、まず爪が窓の縁の受け溝の奥の斜面に当たる
    # 窓の屋根の水平な橋の裏とベゼルの上の縁：橋の下だけを切り出して、カップを真上へ動かせる量を測る
    th, y_top = p.ball_win_top_half, parts.ball_window_top(p)
    column = geom.move(geom.box(-(th - 0.3), th - 0.3, y_top - 3.0, y_top + 3.0, -1.0, p.wall + 0.5), rot_cup, origin)
    roof_gap = travel(cup ^ column, base ^ column, np.array([0.0, 0.0, 1.0]), 2.0)
    rep.add()
    rep.add("カップ（球を入れたまま）の着脱の道すじと、外すとき・押したときの当たり。銀ケースを黒ベースから外した状態で、"
            f"カップを窓からファセットの法線に沿って {shell.CUP_PULL:g} mm 奥へ引き（爪が窓の縁から外れる）、そこから、真下から"
            f"カップの奥の向きへ {shell.CUP_TILT:g}° 傾けた向きに、銀ケースの底より下まで動かす。付けるときはこの逆。プレートと"
            "スイッチ（端子と脚は 4 つの向き）を付けたまま、法線に沿って引く所は 0.5 mm おき、下ろす所は 1 mm おきに"
            f"重なりを測った。引く長さと角度を {shell.CUP_PULL_RANGE[0]:g} mm と {shell.CUP_PULL_RANGE[1]:g} mm、"
            f"{shell.CUP_TILT_RANGE[0]:g}° と {shell.CUP_TILT_RANGE[1]:g}° に変えた 4 つの組み合わせも、下ろす所は 2 mm おきに測った。"
            f"窓から {snap_end:g} mm 奥までは、カップの左右の爪が窓の縁を乗り越える（爪を載せた梁がたわんで逃げる）。法線に沿って"
            f"引く所は、爪が窓の縁を過ぎた {snap_end:g} mm から測った：")
    rep.add()
    rows = [[f"窓から 0〜{snap_end:g} mm 奥へ 0.01 mm 刻みで動かしたときの、爪と窓の縁の重なりの最大（爪を載せた梁がたわむ量）",
             f"{snap_max:.2f} mm³（{snap_t:.2f} mm 奥）"],
            ["同じ道すじで、爪を除いたカップと球が銀ケースと重なる体積の最大", f"{snap_rigid:.3f} mm³"],
            [f"{shell.CUP_PULL:g} mm 引いて {shell.CUP_TILT:g}° の向きに下ろす：銀ケースとの重なりの最大", f"{main_base:.3f} mm³"],
            [f"同じ道すじ：プレート・スイッチとの重なりの最大", f"{main_upper:.3f} mm³"]]
    for pull, tilt, vb, vu in corners:
        rows.append([f"{pull:g} mm 引いて {tilt:g}° の向きに下ろす：銀ケース / プレート・スイッチとの重なりの最大",
                     f"{vb:.3f} / {vu:.3f} mm³"])
    rows += [[f"プレートを外してから、{shell.CUP_SLIDE:g} mm 引いて真下へ下ろす：銀ケースとの重なりの最大", f"{straight_base:.3f} mm³"],
             [f"（参考）プレートを付けたまま同じ道すじ：プレート・スイッチとの重なりの最大", f"{straight_upper:.1f} mm³"],
             ["銀ケースをカップ・球ごと真上へ持ち上げたときの、黒フットとの重なり（" + "、".join(f"{d:g}" for d in lifts) + " mm）",
              " / ".join(f"{v:.2f}" for v in lift) + " mm³"],
             ["球を押し込んだとき、爪が窓の縁の受け溝の奥の斜面に当たるまでに、カップが法線に沿って動く量", f"{push_lug:.2f} mm"],
             ["さらに押し込んで爪を載せた梁がたわんだとき、カップのボウルの後ろの端の面が背面ロック支柱に当たるまでに動く量"
              "（設計すき間）", f"{play:.2f} mm"],
             ["窓の屋根の水平な橋の裏と、カップのベゼルの上の縁の縦のすき間", f"{roof_gap:.2f} mm"]]
    rep.table(["確かめたこと", "結果"], rows)
    rep.expect(snap_rigid < 0.05, f"爪を除いたカップが、窓に嵌めるときに銀ケースと {snap_rigid:.2f} mm³ 重なる")
    rep.expect(main_base < 0.05 and main_upper < 0.05,
               f"カップを外す道すじで、銀ケースと {main_base:.2f} mm³、プレート・スイッチと {main_upper:.2f} mm³ 重なる")
    for pull, tilt, vb, vu in corners:
        rep.expect(vb < 0.05 and vu < 0.05, f"カップを {pull:g} mm 引いて {tilt:g}° の向きに下ろすと、"
                                            f"銀ケースと {vb:.2f} mm³、プレート・スイッチと {vu:.2f} mm³ 重なる")
    rep.expect(straight_base < 0.05, f"プレートを外してカップを真下へ下ろす道すじで、銀ケースと {straight_base:.2f} mm³ 重なる")
    rep.expect(max(lift) < 0.05, f"銀ケースを真上へ持ち上げると、黒フットと {max(lift):.2f} mm³ 重なる")
    rep.expect(abs(play - shell.LOCK_GAP) < 0.03 and play <= PLAY_MAX,
               f"球を押し込むと、カップが {play:.2f} mm 奥へ動く（設計すき間 {shell.LOCK_GAP:.2f} mm、{PLAY_MAX:.2f} mm まで）")
    rep.expect(roof_gap >= ROOF_GAP_MIN, f"窓の屋根の橋の裏とカップの縦のすき間が {roof_gap:.2f} mm（{ROOF_GAP_MIN:.2f} mm 以上）")

    # 配線の注意：回る球と、着脱の道すじの近くにあるスイッチ
    _sw_u, sw_l = parts.switch(p)
    legs = [parts.legs(p, q, True) for q in parts.QUARTERS]
    sw_p, sw_g = geom.union_all(a for a, _b in legs), geom.union_all(b for _a, b in legs)
    near = []
    for key in lay.keys:
        bottom = shell.to_world(p, lay, parts.place_on_key(p, key, sw_l + sw_p + sw_g))
        seated = ball.min_gap(bottom, 20.0)
        path = min(moving.translate(tuple(v)).min_gap(bottom, 20.0) for v in [np.zeros(3)] + main)
        if min(seated, path) < WIRE_NEAR:
            near.append((min(seated, path), key, seated, path))
    near.sort(key=lambda row: row[0])
    rep.add()
    rep.add("配線のすき間。スイッチの下ハウジングと端子・脚（4 つの向き）から、回る球と、上の着脱の道すじで動くカップ・球"
            f"までのいちばん近い距離。{WIRE_NEAR:g} mm より近いスイッチだけを書く。表の値は形から測ったすき間で、"
            "スイッチの下に通す線は、線材やはんだの太りを見込んで、この値より小さい作業の上限に収める（README を参照）：")
    rep.add()
    rep.table(["キー", "球まで（mm）", "着脱の道すじのカップ・球まで（mm）"],
              [[key_label(key.name), f"{seated:.2f}", f"{path:.2f}"] for _m, key, seated, path in near])

    # 球の逃げ：カップの背面の 32° の挿入口の向きへ、球が動ける量
    entry = rot_cup @ (geom.rot_x(-parts.ENTRY_DEG) @ np.array([0.0, 0.0, 1.0]))
    escape = {name: travel(ball, block, entry, 40.0)
              for name, block in (("銀ケース", base), ("黒フット", foot), ("プレート・スイッチ", upper))}
    stop = min(escape, key=escape.get)
    rep.add()
    rep.add(f"球の逃げ。カップの背面の {parts.ENTRY_DEG:g}° の挿入口の向きへ、球だけを動かしたときに、ほかの部品に"
            f"当たるまでの長さは {escape[stop]:.2f} mm（{stop}に当たる）。ケースを逆さにしたり振ったりすると、球はこの分だけ"
            "支持突起から離れて動く。")

    # 3 点支持：納める right_ball_cup.stl そのものを測る
    _m, cup_local = load_manifold(stl / files["right_ball_cup"])
    down = shell.ball_cup_down(p, lay)
    found = nub_contacts(cup_local, p)
    r_ball = p.ball_d / 2.0
    rep.add()
    rep.add(f"カップの中の 3 点支持の突起。`{files['right_ball_cup']}` を読み、ボウルの面（球のすき間の外側）から "
            f"{NUB_PROBE:g} mm より球の側へ出ている所を、かたまりごとに数えた。それぞれの先（球の中心にいちばん近い所）の"
            "向きと、球の面までの距離を測り、設計の 3 つの向きと 1 対 1 に対応づけて（ずれの合計がいちばん小さい組み合わせ）、"
            f"向きのずれが {NUB_ANGLE:g}° 以内かを見た。組んだ姿勢での重力の向きが、3 つの先の向きが作る錐の内側にあれば、"
            "球は 3 点に載って落ち着く：")
    rep.add()
    # 見つけた突起を、設計の 3 つの向きと 1 対 1 に対応づける（ずれの合計がいちばん小さい組み合わせ）
    design = parts.nub_directions(down)

    def angle(a: np.ndarray, b: np.ndarray) -> float:
        return math.degrees(math.acos(float(np.clip(a @ b, -1.0, 1.0))))

    pairs = []
    if len(found) == 3:
        best = min(itertools.permutations(range(3)),
                   key=lambda order: sum(angle(found[j][0], design[i]) for i, j in enumerate(order)))
        pairs = [(i, found[j], angle(found[j][0], design[i])) for i, j in enumerate(best)]
    rows = []
    for i, (d, dist, vol), dev in pairs:
        el = math.degrees(math.asin(float(d[2])))
        az = math.degrees(math.atan2(float(d[1]), float(d[0])))
        rows.append([i + 1, f"{az:.1f}°", f"{el:.1f}°", f"{dev:.2f}°（{math.radians(dev) * r_ball:.2f} mm）",
                     f"{dist - r_ball:+.3f}", f"{p.ball_d / 2.0 + p.ball_gap - dist:.2f}", f"{vol:.2f}"])
    rep.table(["突起", "カップの面内の向き（x 軸から）", "奥への傾き", "設計の向きとのずれ（球の面の上の長さ）",
               "先と球の面の距離（mm、負は食い込み）", "ボウルの面からの出（mm）", "出ている所の体積（mm³）"], rows)
    margin = _in_cone(down, [d for d, _r, _v in found]) if len(found) == 3 else -math.inf
    rep.add(f"重力の向きは、カップの面内で {math.degrees(math.atan2(down[1], down[0])):.0f}°、奥へ "
            f"{math.degrees(math.asin(float(down[2]))):.1f}°。"
            + (f"3 点の錐の面までの余裕は {margin:.1f}°。" if len(found) == 3 else ""))
    rep.add()
    rep.expect(len(found) == 3, f"{files['right_ball_cup']} の支持突起が {len(found)} 個（3 個のはず）")
    for i, _f, dev in pairs:
        rep.expect(dev <= NUB_ANGLE, f"支持突起 {i + 1} の向きが設計から {dev:.1f}° ずれている（{NUB_ANGLE:g}° まで）")
    for d, dist, _v in found:
        rep.expect(NUB_REACH[0] <= dist - r_ball <= NUB_REACH[1],
                   f"支持突起の先が球の面から {dist - r_ball:+.3f} mm（{NUB_REACH[0]:+.2f}〜{NUB_REACH[1]:+.2f} mm のはず）")
    rep.expect(margin > 2.0, f"重力の向きが 3 点支持の内側に入っていない（余裕 {margin:.1f}°）")

    # 爪の梁の裏の弾性スリットと、ボウルの空洞の間の壁
    slots, bowl = flex_voids(p)
    flex_wall = slots.min_gap(bowl, 5.0)
    in_slot = (cup_local ^ slots).volume()
    rep.add(f"カップの爪を載せた梁（厚み {parts.FLEX_BEAM:g} mm）の裏の弾性スリット（幅 {parts.FLEX_SLOT:g} mm、"
            f"y = {parts.FLEX_Y[0]:g}〜{parts.FLEX_Y[1]:g} mm、下の端は半径 {parts.FLEX_SLOT / 2:g} mm の半円）と、ボウルの空洞"
            "（球の空洞、背面の挿入口と穴）の間に残る壁のいちばん薄い所は "
            f"{flex_wall:.2f} mm（{FLEX_WALL_MIN:g} mm 以上）。`{files['right_ball_cup']}` のスリット、上端の切れ目、フランジより"
            f"奥の梁の裏の逃げの中に残る肉は {in_slot:.3f} mm³。")
    rep.add()
    rep.expect(flex_wall >= FLEX_WALL_MIN, f"カップの弾性スリットとボウルの空洞の間の壁が {flex_wall:.2f} mm しかない"
                                           f"（{FLEX_WALL_MIN:g} mm 以上）")
    rep.expect(in_slot < 0.01, f"{files['right_ball_cup']} の弾性スリットの中に {in_slot:.3f} mm³ の肉がある")

    # 梁の上端の裏：フランジの奥の面より奥で、梁とスリットの範囲に肉がないか（STL の断面）
    z_top = parts.ball_cup_flange_top_z(p)
    w_fl = p.ball_win_hw + p.ball_flange
    y_tip = parts.FLEX_Y[1] + parts.FLEX_TIP_CUT - 0.01     # 逃げの箱（parts.flex_slot_cutters）の範囲
    back = []
    for dz in BACK_PROBE:
        sec = cup_local.slice(z_top + dz)
        area = 0.0
        for sx in (-1.0, 1.0):
            a, b = sx * (w_fl - parts.FLEX_BEAM - parts.FLEX_SLOT - 0.01), sx * (w_fl + 1.0)
            area += (sec ^ geom.section([(min(a, b), parts.FLEX_Y[0]), (max(a, b), parts.FLEX_Y[0]),
                                         (max(a, b), y_tip), (min(a, b), y_tip)])).area()
        back.append(area)
    rep.add("梁の上端の裏。フランジの奥の面（z = {:.1f} mm）より {} mm 奥で `{}` を切り、梁とスリットの裏の逃げの範囲（左右、"
            "y = {:g}〜{:g} mm）に残る肉の面積は {} mm²（0 なら、梁は下端だけでカップにつながる）。".format(
                z_top, " mm と ".join(f"{dz:g}" for dz in BACK_PROBE), files['right_ball_cup'], parts.FLEX_Y[0], y_tip,
                " と ".join(f"{a:.3f}" for a in back)))
    rep.add()
    rep.expect(max(back) < 1e-3, f"梁の上端の裏が、フランジより奥でカップにつながっている（{max(back):.3f} mm²）")

    # 片持ちの梁が回りながらたわむ余裕：爪の下の端を基準に、3 次元の有限要素法で解く
    fem = snapfem.snap_margins(cup_local, p, SNAP_FEM_H)
    ins, tool = fem["insert"], fem["tool"]
    rep.add(f"片持ちの梁の回りながらのたわみ（`{files['right_ball_cup']}` の梁のまわりを一辺 {SNAP_FEM_H:g} mm の要素に分けた"
            "3 次元の有限要素法、線形弾性。片側）。梁は根もとから遠いほど大きくたわむので、いちばんたわまない爪の下の端"
            f"（y = {parts.SNAP_Y[0]:g} mm）が掛かり（ball_snap {p.ball_snap:g} mm）のぶん引っ込むまでに、梁の上端が"
            f"スリット（幅 {parts.FLEX_SLOT:g} mm）の奥の壁に当たらないかを見る：")
    rep.add()
    rep.table(["荷重", "確かめたこと", "結果"], [
        ["押し込む（窓の縁が爪の下の端を押す）", f"爪の下の端が {p.ball_snap:g} mm 引っ込んだときの、スリットの閉じ量の最大",
         f"{ins['closure']:.2f} mm（y = {ins['at'][0]:.1f} mm、z = {ins['at'][1]:.1f} mm。横の力 {ins['force']:.1f} N）"],
        ["外す（フレアの外面 z = {:g}〜{:g} mm の、梁の上端から {:g} mm を押す）".format(*snapfem.TOOL_Z, snapfem.TOOL_Y),
         f"スリットのどこかが {parts.FLEX_SLOT:g} mm 閉じるまでに、爪の下の端が引っ込む量",
         f"{tool['low_at_close']:.2f} mm（そのときの力 {tool['force_at_close']:.1f} N）"],
    ])
    rep.expect(ins["closure"] <= parts.FLEX_SLOT - SLOT_MARGIN,
               f"押し込むと、爪の下の端が引っ込みきる前に、梁がスリットを {ins['closure']:.2f} mm 閉じる"
               f"（{parts.FLEX_SLOT - SLOT_MARGIN:g} mm 以下のはず）")
    rep.expect(tool["low_at_close"] >= p.ball_snap,
               f"フレアを押して外すとき、スリットが閉じるまでに爪の下の端が {tool['low_at_close']:.2f} mm しか引っ込まない"
               f"（{p.ball_snap:g} mm 以上のはず）")

    # 受け溝と傾斜台の壁の内面の間の壁（STL）
    walls = groove_walls(base, p)
    rep.add(f"窓の縁の受け溝と、傾斜台の壁の内面の間に残る壁（カップを受ける側）のいちばん薄い所は、左右で "
            f"{walls[0]:.2f} mm と {walls[1]:.2f} mm（{GROOVE_WALL_MIN:g} mm 以上。窓の縁より外の受け溝と、壁の内面より奥の空きの"
            "いちばん近い距離を、`{}` で測った）。".format(files['right_base']))
    rep.add()
    rep.expect(min(walls) >= GROOVE_WALL_MIN, f"受け溝と壁の内面の間の壁が {min(walls):.2f} mm しかない"
                                              f"（{GROOVE_WALL_MIN:g} mm 以上のはず）")

    # 爪の向き：手前のリードインと奥の肩が、カップを差し込む向き（カップの座標の z）となす角
    lug = max(geom.move(parts.ball_snap_detents(p), np.eye(3), np.zeros(3)).decompose(), key=lambda m: m.bounding_box()[3])
    lv = np.asarray(lug.to_mesh().vert_properties)[:, :3]
    lv = lv[lv[:, 0] >= p.ball_win_hw - p.ball_cup_gap - 0.02]          # ベゼルの縁（の 0.01 mm 内）から外の くさび
    x_in, x_out = lv[:, 0].min(), lv[:, 0].max()
    z_in, z_out = lv[np.abs(lv[:, 0] - x_in) < 1e-6, 2], lv[np.abs(lv[:, 0] - x_out) < 1e-6, 2]
    lead = math.degrees(math.atan2(x_out - x_in, z_out.min() - z_in.min()))
    shoulder = math.degrees(math.atan2(x_out - x_in, z_in.max() - z_out.max()))
    rep.add(f"爪（のこぎり歯）の面の向き。前の斜面（カップを窓へ押し込むと窓の縁に当たる面）は、差し込む向きから "
            f"{lead:.1f}°、奥の肩（カップが内へ引かれると受け溝の肩に当たる面）は {shoulder:.1f}° 傾く。肩の傾きに摩擦角を足して "
            "90° を超えると、くさびのモデルでは、軸の向きに引くだけでは滑らない（摩擦係数 0.3 なら摩擦角 16.7°）。")
    rep.add()
    rep.expect(shoulder > lead + 10.0, f"爪の奥の肩（{shoulder:.1f}°）が、手前のリードイン（{lead:.1f}°）より急になっていない")

    # 傾きの保持：球の重さでカップの上が内へ傾いたとき、爪が受け溝の肩に掛かるか（窓の下の縁を軸に回す）
    axis_pt = origin + rot_cup @ np.array([0.0, -p.ball_win_hw, p.wall])
    axis_dir = geom.unit(rot_cup @ np.array([1.0, 0.0, 0.0]))
    lugs_w = geom.move(parts.ball_snap_detents(p), rot_cup, origin)
    rest_w = cup - lugs_w
    def escape_need(deg: float) -> tuple[float, float, float]:
        """カップを deg 度回したときの、爪と肩の重なり、爪が外れるのに要る梁のたわみ（左右の小さいほう）、爪を除いた
        カップと銀ケースの重なり。"""
        rot = _axis_rotation(axis_dir, math.radians(deg))
        moved = lambda m: geom.move(m.translate(tuple(-axis_pt)), rot, axis_pt)
        need = []
        for one in moved(lugs_w).decompose():
            centre = np.asarray(one.to_mesh().vert_properties)[:, :3].mean(axis=0)
            inward = -math.copysign(1.0, float((centre - origin) @ (rot_cup @ [1.0, 0.0, 0.0]))) * (rot_cup @ np.array([1.0, 0.0, 0.0]))
            lo, hi = 0.0, 1.5
            for _ in range(16):
                mid = (lo + hi) / 2.0
                if (base ^ one.translate(tuple(inward * mid))).volume() > 1e-4:
                    lo = mid
                else:
                    hi = mid
            need.append(hi if lo > 0.0 or (base ^ one).volume() > 1e-4 else 0.0)
        return (base ^ moved(lugs_w)).volume(), min(need), (base ^ moved(rest_w)).volume()

    sweep = {round(d, 2): escape_need(d) for d in np.arange(TILT_STEP, max(TILT_DEGS) + 1e-9, TILT_STEP)}
    rows = []
    for deg in TILT_DEGS:
        upto = [v for a, v in sweep.items() if a <= deg + 1e-9]
        need_max = max(v[1] for v in upto)
        rows.append([f"+{deg:g}°", f"{sweep[round(deg, 2)][0]:.2f}", f"{sweep[round(deg, 2)][1]:.2f}", f"{need_max:.2f}",
                     f"{max(v[2] for v in upto):.3f}"])
        rep.expect(need_max >= TILT_HOLD_MIN, f"カップを {deg:g}° まで内へ傾ける間に、爪の梁が {need_max:.2f} mm たわむだけで"
                                              f"受け溝の肩から外れる（{TILT_HOLD_MIN:g} mm 以上のはず）")
    rep.add("傾きの保持。球の重さ（重心はファセットの外面から奥へ "
            f"{parts.ball_cup_centre_z(p):.1f} mm）で、カップの上の縁が内へ倒れる向きに、窓の下の縁（ファセットの壁の奥の面）を"
            f"軸にカップだけを回した（{TILT_STEP:g}° おき）。爪が受け溝の肩に食い込む体積と、爪が肩から外れるのに要る梁のたわみ"
            "（爪を内へ寄せて肩と重ならなくなる量）を測った。その角度まで傾ける間のたわみの最大が爪の掛かり（ball_snap）に"
            "近いほど、梁を押し縮めないかぎり傾かない：")
    rep.add()
    rep.table(["傾き", "その角度での爪と受け溝の肩の重なり（mm³）", "その角度で爪が外れるのに要るたわみ（mm）",
               "その角度まで傾ける間に要るたわみの最大（mm、左右の小さいほう）", "爪を除いたカップと銀ケースの重なりの最大（mm³）"], rows)

    # 1 層め：スライスした G-code で、梁の裏のスリットと上端の切れ目が開いているか
    gap = first_layer_slits(stl, files, p)
    if gap is None:
        rep.add("スライスした G-code の 1 層めのスリットは、この一式の estimate.py の結果がないので見ていない"
                "（estimate.py を流したあとに check.py をもう一度流すと見る）。")
    else:
        slit, tip, width = gap
        rep.add(f"スライスした G-code（estimate.py の 3MF、1 層めの線幅 {width:g} mm）の 1 層めで、梁の裏のスリットのまん中の線から"
                f"いちばん近い押し出しの線のまん中までは {slit:.2f} mm（スリットが開いて残る幅の見込み {2 * (slit - width / 2):.2f} mm）、"
                f"上端の切れ目では {tip:.2f} mm（同じく {2 * (tip - width / 2):.2f} mm）。")
        rep.expect(slit - width / 2 >= FIRST_LAYER_OPEN / 2 and tip - width / 2 >= FIRST_LAYER_OPEN / 2,
                   f"1 層めで、カップのスリットか切れ目が {FIRST_LAYER_OPEN:g} mm より狭くなる")
    rep.add()
    crossing = groove_wall_lines(stl, files, p)
    if crossing is None:
        rep.add("スライスした G-code の、受け溝と壁の内面の間の壁の線は、この一式の estimate.py の結果がないので見ていない。")
        rep.add()
    else:
        rep.add(f"スライスした G-code（estimate.py の `{files['right_base']}` の 3MF）で、受け溝と傾斜台の壁の内面の間の壁を"
                "横切る押し出しの線。左右の受け溝の 3 か所で、受け溝の奥の面と壁の内面のまん中を通り、カップの奥の向きを水平に"
                "した線を引き、その高さの層で、壁を横切る区間と交わる押し出しの線を数えた：")
        rep.add()
        rows = []
        for sx, yc, top, length, count, kinds in crossing:
            rows.append(["内側の爪" if sx > 0 else "外側の爪", f"{yc:.2f}", f"{top:.1f}", f"{length:.2f}", str(count),
                         "、".join(f"{k} {v}" for k, v in sorted(kinds.items())) or "なし"])
            rep.expect(count >= GROOVE_LINES_MIN, f"受け溝と壁の内面の間の壁が、y = {yc:.2f} mm で押し出しの線 {count} 本で"
                                                  f"刷られる（{GROOVE_LINES_MIN} 本以上のはず）")
        rep.table(["受け溝", "カップの座標の y（mm）", "層の上面の高さ（mm）", "壁を横切る区間（mm）", "横切る線の数",
                   "線の種類（G-code の FEATURE）"], rows)

    rep.add("球を押したときの倒れにくさ（ゴム足と、傾斜台を黒ベースに固定する前提は「倒れにくさの目安」と同じ）。"
            "右の列は、傾斜台を黒ベースに載せただけのとき、傾斜台が黒ベースから浮き始める力の概算：")
    rep.add()
    rows = []
    loose = analysis.ball_push(p, "right", "seat")
    for label, (force, over) in analysis.ball_push(p, "right").items():
        rows.append([label, f"{over:.1f}" if over > 0 else "内側", _force(force), _force(loose[label][0])])
        rep.expect(force > 4.0, f"球を「{label}」と、{force:.1f} N で倒れ始める")
        rep.expect(loose[label][0] > SEAT_MIN_FORCE,
                   f"傾斜台を黒ベースに載せただけのとき、球を「{label}」と、{loose[label][0]:.1f} N で浮き始める"
                   f"（{SEAT_MIN_FORCE:g} N より大きいはず）")
    rep.table(["押し方", "力の向きが支えの外に出る量（mm）", "倒れ始める力（固定したとき）",
               "浮き始める力（載せただけのとき）"], rows)


# ---- 7. 印刷 --------------------------------------------------------------------

def printing(rep: Report, meshes: dict, files: dict) -> None:
    rep.add("## 支えなしで印刷できるか")
    rep.add()
    rep.add("STL の向き（印刷する向き）のまま、下を向いた面を調べた。角度は垂直の壁を 0°、天井を 90° として測る。")
    rep.add("天井は、ひとつながりの面ごとに縁を調べた。縁の下に壁が立ち上がっていれば、そこが支えになる。")
    rep.add("「橋」は両側の支えの間に渡す天井で、支えから支えまでの間隔を測る。「張り出し」は片側にしか支えのない天井で、")
    rep.add(f"支えからの距離を測る。橋は {BRIDGE_MAX:g} mm、張り出しは {CANTILEVER_MAX:g} mm までを支えなしで印刷できるとした。")
    rep.add()
    rows = []
    for name in PRINTED:
        oh = analysis.overhang(meshes[name])
        rows.append([f"`{files[name]}`", f"{oh.steepest:.0f}°", f"{oh.over_limit:.0f}", f"{oh.ceiling:.0f}",
                     f"{oh.bridge:.1f}" if oh.bridge > 0 else "なし",
                     f"{oh.cantilever:.2f}" if oh.cantilever > 0 else "なし"])
        rep.expect(oh.bridge <= BRIDGE_MAX + 1e-6, f"{files[name]} に {oh.bridge:.1f} mm の橋がある")
        rep.expect(oh.cantilever <= CANTILEVER_MAX + 1e-6, f"{files[name]} に {oh.cantilever:.2f} mm の張り出しがある")
        rep.expect(oh.over_limit <= 20.0, f"{files[name]} に 47.5° を超える斜面が {oh.over_limit:.0f} mm² ある")
    rep.table(["ファイル", "下向きの斜面の最大（天井を除く）", "47.5° を超える斜面（mm²）", "天井の面積（mm²）",
               "橋の長さの最大（mm）", "張り出しの最大（mm）"], rows)


# ---- 8. 倒れにくさ --------------------------------------------------------------

def _force(value: float) -> str:
    if math.isinf(value):
        return "倒れない"
    if value <= 0.0:
        return "自重で傾く（重心が支えの外）"
    return f"{value:.1f} N（約 {value / 9.81e-3:.0f} gf）"


SEAT_MIN_FORCE = 1.0     # 右手で、傾斜台を黒ベースに載せただけのときに浮き始める力の下限（N）
SEAT_BEARING_MIN = 0.9   # 右手で、銀ケースの底の壁が黒ベースの平らな上面に載る幅の下限（mm）
STRIP_W = 0.05           # 載る幅を測る帯の幅（mm）。帯の面積をこの幅で割る


def seat_from_stl(stl: Path, files: dict, p: Params, side: str) -> tuple[Manifold, dict]:
    """傾斜台と黒ベースの STL を組んだ位置に戻し、傾斜台の底の壁が黒ベースの平らな上面に載っている所を測る。

    返すのは、載っている所の断面と、外側・手前・奥の壁の下で載っている幅（壁を横切る細い帯で測った長さ、mm）。
    """
    _m, base = load_manifold(stl / files[f"{side}_base"])
    _m, foot = load_manifold(stl / files[f"{side}_foot"])
    if side == "right":
        base, foot = base.mirror((1.0, 0.0, 0.0)), foot.mirror((1.0, 0.0, 0.0))
    base = base.translate((0.0, 0.0, p.foot_h))
    contact = base.slice(p.foot_h + analysis.SEAT_PROBE) ^ foot.slice(p.foot_h - analysis.SEAT_PROBE)
    widths = {}
    for label, (a, b) in (("外側", ((-6.0, 0.0), (25.0, 0.0))), ("手前", ((30.0, -46.0), (30.0, -20.0))),
                          ("奥", ((30.0, 50.0), (30.0, 20.0)))):
        a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        across = geom.unit(np.array([b[1] - a[1], a[0] - b[0]])) * (STRIP_W / 2.0)    # 帯の幅の半分（測線に垂直）
        strip = CrossSection.hull_points(np.array([a - across, b - across, b + across, a + across]))
        widths[label] = (contact ^ strip).area() / STRIP_W
    return contact, widths


def tipping(rep: Report, p: Params, stl: Path, files: dict) -> None:
    rep.add("## 倒れにくさの目安")
    rep.add()
    rep.add("各キーの中央を、キー面に垂直に押したとする。押す力の向きを机まで延ばした点が支えの内側にあれば、")
    rep.add("どれだけ強く押しても倒れない。外側にあるときは、支えの縁を支点にして倒れ始める力を出した。")
    rep.add("押す位置がキーの中央からずれると、力の向きが机に届く点もずれる。キャップの端を押した場合は、下の別の表に書く。")
    rep.add("傾斜台と黒ベースは、両面テープなどで固定して一体になっているとした（黒ベースの溝のウエイトも一緒に動く）。"
            "載せただけのときの値は、この節の最後の表に書く。")
    count = "、".join(f"{JP[side]} {len(shell.pad_centres(p, assembly.layout(p, side)))} 枚" for side in assembly.SIDES)
    rep.add(f"支えは、黒ベースの底の目印（輪の溝）に貼った平らなゴム足（{count}、直径 {p.pad_d:g} mm、厚み {p.pad_h:g} mm）とした。"
            "右手は、球のファセットに平行な黒ベースの辺の両端にも貼る。"
            f"ゴム足の縁は台の縁から {p.pad_edge:g} mm 内側に来る。ゴム足の厚みのぶんケースが浮き、"
            "力の向きが机に届く点はそのぶん、キー面が高い側へずれる。")
    for side in assembly.SIDES:
        centres = np.array(shell.pad_centres(p, assembly.layout(p, side)))
        gaps = np.linalg.norm(centres[:, None] - centres[None], axis=2) + np.eye(len(centres)) * 1e9
        rep.add(f"{JP[side]}のゴム足の中心（反転する前の机の座標）："
                + "、".join(f"({c[0]:.1f}, {c[1]:.1f})" for c in centres)
                + f"。中心どうしのいちばん近い間隔は {gaps.min():.1f} mm（ゴム足の縁と縁の間 {gaps.min() - p.pad_d:.1f} mm）。")
        if side == "right":
            rep.expect(len(centres) == 5 and gaps.min() - p.pad_d >= shell.PAD_GAP - 1e-6,
                       f"右手のゴム足どうしの縁と縁の間が {gaps.min() - p.pad_d:.1f} mm しかない（{shell.PAD_GAP:g} mm 以上）")
    rep.add()
    rep.add(f"重さは、印刷物を PLA（1.24 g/cm³）の体積に、スライスした重さとの比（プレート "
            f"{analysis.FILL['plate']}、傾斜台 {analysis.FILL['base']}）を掛け、スイッチを 1 個 "
            f"{analysis.SWITCH_G} g として見積もった。")
    rep.add()
    rows, notes = [], []
    for side in assembly.SIDES:
        st = analysis.stability(p, side)
        jp = JP[side]
        for col in range(len(p.stagger)):
            names = [f"c{col}r{r}" for r in range(p.rows)]
            force = min(st.tip_force[n] for n in names)
            over = max(st.landing[n] for n in names)
            rows.append([jp, f"{col + 1} 列め", f"{over:.1f}" if over > 0 else "内側", _force(force)])
        for key in assembly.layout(p, side).keys:
            if key.kind == "alpha":
                continue
            rows.append([jp, KEY_JP[key.name], f"{st.landing[key.name]:.1f}" if st.landing[key.name] > 0 else "内側",
                         _force(st.tip_force[key.name])])
        worst = min(st.tip_force.values())
        rep.expect(worst > 4.0, f"{side}: 各キーの中央を押して、{worst:.1f} N で倒れ始める")
        notes.append(f"{jp}：重さの見積もり {st.mass:.0f} g、重心は外側の手前の角から {st.cg[0]:.1f} mm 内側、"
                     f"{st.cg[1] - assembly.layout(p, side).v_front:.1f} mm 奥、底から {st.cg[2]:.1f} mm の高さ。")
    rep.table(["側", "キー（列は小指側から数える）", "力の向きが支えの外に出る量（mm）",
               "倒れ始める力（各キーの中央を押した場合）"], rows)
    for note in notes:
        rep.add(note)
    rep.add()

    rep.add("押す位置を変えたとき（いちばん倒れやすいキー。ゴム足は上と同じ）。「平らな上面の縁」は、印刷用のキャップの"
            "平らな上面の、各辺のまん中と丸めた四隅のうち、いちばん倒れやすい所を押した場合。指で押せる範囲の端に当たる。"
            "「キャップを囲む長方形の角」は、キャップの外形を囲む長方形の四隅と各辺のまん中で見積もった下限。"
            "キャップは上へ向かって絞ってあり、角も丸いので、この角そのものは押せない：")
    rep.add()
    rows = []
    for label, spot in (("各キーの中央", "centre"), ("平らな上面の縁", "top"), ("キャップを囲む長方形の角（下限）", "box")):
        cells = []
        for side in assembly.SIDES:
            st = analysis.stability(p, side, spot=spot)
            worst = min(st.tip_force, key=st.tip_force.get)
            cells += [key_label(worst) if st.landing[worst] > 0 else "なし",
                      f"{st.landing[worst]:.1f}" if st.landing[worst] > 0 else "内側", _force(st.tip_force[worst])]
        rows.append([label] + cells)
    rep.table(["押す位置", "左：いちばん倒れやすいキー", "左：支えの外に出る量（mm）", "左：倒れ始める力",
               "右：いちばん倒れやすいキー", "右：支えの外に出る量（mm）", "右：倒れ始める力"], rows)

    rep.add("ゴム足の貼り方を変えたとき（いちばん倒れやすいキー。各キーの中央を押した場合）：")
    rep.add()
    rows = []
    for label, support in ((f"平らなゴム足（直径 {p.pad_d:g}、厚み {p.pad_h:g} mm）を目印の位置に貼る", "pads"),
                           ("同じ位置に、中心だけで机に触れるゴム足（半球形など）を貼る", "centres"),
                           ("ゴム足を貼らず、台をじかに机に置く", "foot")):
        cells = []
        for side in assembly.SIDES:
            st = analysis.stability(p, side, support)
            worst = min(st.tip_force, key=st.tip_force.get)
            cells += [f"{st.landing[worst]:.1f}" if st.landing[worst] > 0 else "内側", _force(st.tip_force[worst])]
        rows.append([label] + cells)
    rep.table(["支え", "左：支えの外に出る量（mm）", "左：倒れ始める力", "右：支えの外に出る量（mm）", "右：倒れ始める力"], rows)

    rep.add("傾斜台を黒ベースに載せただけ（固定しない）のとき。黒ベースとウエイトは机に残り、傾斜台から上（プレート、スイッチ、"
            "キーキャップ、カップ、球）だけが、傾斜台が黒ベースに載っている範囲の縁を支点にして浮き始める。載っている範囲は、"
            "傾斜台と黒ベースの STL を組んだ位置に戻し、傾斜台の底の面のすぐ上と黒ベースの上面のすぐ下"
            f"（z = {p.foot_h:g} mm から ±{analysis.SEAT_PROBE:g} mm）で切った断面の重なり（底の壁が黒ベースの平らな上面に"
            "実際に載っている所）で測った。中身の詰まった外形では測らない。重心の余裕は、浮き上がる側の重心を真下へ"
            "下ろした点が、載っている所を囲む多角形の内側に入っている量（負なら、押さなくても自重で傾く）。"
            "外側・手前・奥の壁の下で載っている幅は、壁を横切る細い帯で測った（右手は外側 y = 0、手前と奥 x = 30 mm）：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        contact, widths = seat_from_stl(stl, files, p, side)
        design = analysis.seat_contact(p, lay)
        pts = np.concatenate(geom.polygons(contact)) if contact.area() > 0.0 else np.zeros((0, 2))
        poly = analysis.hull(pts) if len(pts) >= 3 else None
        mass, cg = analysis.mass_and_cg(p, side, loose=True)
        margin = analysis.cg_margin(cg, poly) if poly is not None else -math.inf
        st = analysis.stability(p, side, "seat")
        worst = min(st.tip_force, key=st.tip_force.get)
        span = (f"x {pts[:, 0].min():.1f}〜{pts[:, 0].max():.1f}、y {pts[:, 1].min():.1f}〜{pts[:, 1].max():.1f}"
                if len(pts) else "なし")
        rows.append([JP[side], f"{contact.area():.1f}", span, " / ".join(f"{widths[k]:.2f}" for k in ("外側", "手前", "奥")),
                     f"{mass:.0f}", f"{margin:+.2f}", key_label(worst), _force(st.tip_force[worst])])
        rep.expect(abs(contact.area() - design.area()) < 0.5,
                   f"{side}: 傾斜台が黒ベースに載っている所の面積が、STL（{contact.area():.1f} mm²）と設計（{design.area():.1f} mm²）で違う")
        if lay.has_side_ball:
            rep.expect(margin > 0.0, f"右手の傾斜台を黒ベースに載せただけのとき、重心が支えの外にある（余裕 {margin:+.2f} mm）")
            rep.expect(st.tip_force[worst] > SEAT_MIN_FORCE,
                       f"右手の傾斜台を黒ベースに載せただけのとき、{key_label(worst)}を {st.tip_force[worst]:.1f} N で押すと浮き始める"
                       f"（{SEAT_MIN_FORCE:g} N より大きいはず）")
            for label, width in widths.items():
                rep.expect(width >= SEAT_BEARING_MIN, f"右手の銀ケースの{label}の壁が、黒ベースの平らな上面に {width:.2f} mm しか載っていない"
                                                      f"（{SEAT_BEARING_MIN:g} mm 以上）")
    rep.table(["側", "載っている所の面積（STL、mm²）", "載っている所の範囲（反転する前の机の座標、mm）",
               "外側 / 手前 / 奥の壁の下で載っている幅（mm）", "浮き上がる側の重さの見積もり（g）", "重心の余裕（mm）",
               "いちばん浮きやすいキー", "浮き始める力（各キーの中央）"], rows)
    rep.add(f"左手は版 A-5.3 から変えていない（STL もバイト単位で同じ）。左手の黒ベースは引っ込み {p.foot_inset:g} mm と上縁の C 面 "
            f"{p.foot_bevel:g} mm のため、外側・手前・奥の銀ケースの底の壁が平らな上面に載らず、内側のくびれの下だけで載る。"
            "左手は、両面テープなどで傾斜台と黒ベースを固定して使う。")
    rep.add()

    rep.add("傾斜台だけを別の姿勢で作ったとき（プレートは同じ。左、ゴム足は上と同じ）：")
    rep.add()
    rows = []
    seen = []
    for t, sl in ((p.tilt, p.slope), (20.0, 0.0), (43.0, 0.0)):
        if (t, sl) in seen:
            continue
        seen.append((t, sl))
        q = p.with_(tilt=t, slope=sl)
        lay = assembly.layout(q, "left")
        st, top_edge, box = (analysis.stability(q, "left", spot=spot) for spot in analysis.SPOTS)
        leans = shell.wall_leans(q, lay)
        bb = assembly.base_world(q, "left").bounding_box()
        top = max(shell.world_point(q, lay, (lay.u_in, v, q.top))[2] for v in (lay.v_front, lay.v_back))
        rows.append([f"左右 {t:g}°、前後 {sl:g}°" + ("（この一式）" if (t, sl) == (p.tilt, p.slope) else ""),
                     f"{shell.steepest(q):.1f}°", f"{leans['cheek']:.0f}°", f"{leans['back']:.0f}°",
                     f"{bb[3] - bb[0]:.0f} × {bb[4] - bb[1]:.0f}", f"{top:.0f}",
                     _force(min(st.tip_force.values())), _force(min(top_edge.tip_force.values())),
                     _force(min(box.tip_force.values()))])
    rep.table(["姿勢", "合わせた傾き", "内側の壁の寝かせ", "奥の壁の寝かせ", "足もとの幅 × 奥行き（mm）",
               "上面のいちばん高い角（mm）", "倒れ始める力（各キーの中央）", "倒れ始める力（平らな上面の縁）",
               "倒れ始める力（キャップを囲む長方形の角。下限）"], rows)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stl", type=Path, default=HERE / "stl", help="STL と build.json のある場所")
    ap.add_argument("--tilt", type=float, help="この左右の傾きで出した傾斜台（left_base_tilt20_slope0.stl など）を確かめる")
    ap.add_argument("--slope", type=float, help="この前後の傾きで出した傾斜台を確かめる")
    ap.add_argument("--report", type=Path, help="表を書くファイル（既定は使い捨ての置き場）")
    args = ap.parse_args()
    stl = args.stl.expanduser().resolve()
    tag = manifest.posture_tag(args.tilt, args.slope)
    report = args.report or workdir.scratch(f"check-report{tag}.md")

    p_plate, p, files = manifest.load_set(stl, args.tilt, args.slope)     # 古い記録や別の版なら、ここで知らせて止まる
    rep = Report()
    rep.add(f"確かめた場所は `{stl}`。寸法は `{manifest.NAME}` の記録から読んだ：モデルの版は {MODEL}、"
            f"プレートの一式は{manifest.describe(p_plate)}、傾斜台の姿勢は左右 {p.tilt:g}°、前後 {p.slope:g}°。")
    rep.add(f"一式の指紋（部品 {len(files)} 個の STL のハッシュをまとめたもの）は `{manifest.fingerprint(stl, files)}`。"
            "estimate.py の出力と同じなら、同じ一式を見ている。")
    rep.add()
    meshes = shapes(rep, stl, files, p_plate, p)
    assembled(rep, p, stl, files)
    holes(rep, p, stl)
    posture(rep, p, meshes)
    clearances(rep, p, stl, files)
    insertion(rep, p)
    trackball(rep, p, stl, files)
    printing(rep, meshes, files)
    tipping(rep, p, stl, files)

    rep.add("## 結果")
    rep.add()
    if rep.failures:
        rep.add("設計値から外れた所がある：")
        rep.add()
        for f in rep.failures:
            rep.add(f"- {f}")
    else:
        rep.add("すべての項目が設計値どおりだった。")
    others = [t for t in manifest.variants(stl) if t != tag]
    if others:
        rep.add()
        rep.add("この場所には、姿勢だけ変えた傾斜台もある。確かめるには "
                + "、".join(f"`check.py {manifest.tag_options(t)}`" for t in others) + "。")
    text = "\n".join(rep.lines) + "\n"
    print(text)
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(text)
    print(f"表を書いた場所: {report}")
    sys.exit(1 if rep.failures else 0)


if __name__ == "__main__":
    main()
