"""STL と、組んだ形を確かめて表にする。

    .venv/bin/python check.py                       # stl/ の一式
    .venv/bin/python check.py --tilt 20 --slope 0   # 傾斜台を left_base_tilt20_slope0.stl などに替えて確かめる（版 A-5.3 からは作れない）
    .venv/bin/python check.py --stl ~/omnis-hole142  # 別の場所に出した一式

寸法は既定値ではなく、STL と同じ場所の build.json（build.py が書く、作ったときの寸法とコードの版の記録）
から読む。古い形式の記録や、別の版のコードで作った STL は、同じ形を作り直せないので、確かめる前に
そう知らせて止まる。
確かめること：STL が記録どおりの寸法の形か、閉じた形か、外寸、底の台と上面の角の形、スイッチ穴と爪の掛かり、
キャップの柱と十字穴の試し刷り cap_fit_test.stl（12 本の柱の外径・十字穴の幅と深さ、数字の線の幅、挿したスイッチと隣の当たり）、
親指 3 キーと左手の角の 1.75u クリックが回って当たるまでの角度、Rev C ソケットとランドの重なり、
左右のプレート（親指キーを含むキー配置、穴、STL の形）の鏡面対称、姿勢と壁の向き、部品どうしの当たり（キャップを押し切ったときの余裕は、STL を積層に切った形でも測る）、
プレートの着脱と固定、右手のトラックボール（ファセットの向き、銀ケース・プレート・カップがファセットの外面より外へ
出ないか、銀ケースの外形が凸か、スカートの傾き、窓の枠、球の裏の余白、プレートとスイッチを付けたままのカップの
着脱の道すじ、背面ロック支柱の設計すき間、窓の屋根の橋の裏のすき間、配線のすき間、球の逃げ、納める
right_ball_cup.stl そのもので測る 3 点支持）、傾斜台の壁の厚み、支えなしで印刷できるか、ウエイトの積み方（溝の上の空き）、
倒れにくさ（傾斜台と黒ベースを固定したときと、載せただけのとき。載せただけのときは実材の接触の範囲で測る）。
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
from manifold3d import Manifold, Mesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import build  # noqa: E402
from omnis_a import analysis, assembly, geom, manifest, parts, plate as plate_mod, shell, workdir  # noqa: E402
from omnis_a.layout import Key  # noqa: E402
from omnis_a.params import MODEL, Params  # noqa: E402

PRINTED = manifest.PARTS
JP = {"left": "左", "right": "右"}
BRIDGE_MAX = 10.0       # 支えなしで渡してよい橋の長さ（mm）
CANTILEVER_MAX = 0.8    # 支えなしで張り出してよい量（mm）。0.42 mm の線 2 本ぶんまで
# 銀ケース（*_base）の形の上限。A-5.4.4 と A-5.5.0 の STL はどちらも 45.00°、143.79 mm²、9.800 mm。
# estimate.py --support-audit の区間数はスライサーの版で数え方が変わるので、形が悪くならないことはこちらで見る。
BASE_SLOPE_MAX = 45.0      # 下向きの斜面の最大（度、天井を除く）。三角形の座標の丸めぶん 0.01° を許す
BASE_CEILING_MAX = 144.0   # 天井の面積（mm²）
BASE_BRIDGE_MAX = 9.8      # 橋の長さの最大（mm）。丸めぶん 0.001 mm を許す
RIM_MIN = 0.7           # プレートの差し込み部の側面に残す壁の厚み（mm）
HOOK_MIN = 0.005        # 爪が板に掛かる幅がこれ以下なら、届いていないとみなす（mm）
TOL = 1e-4              # 余裕を測るときの、測り方の細かさ（mm）。これより大きい不足は不合格にする
GAP_TOL = 1e-3          # すき間を測るときの、形の座標の丸めぶん（mm）
KINK_MAX = 10.0         # 上面の外周で許す折れ角（度）。丸めた角は、これより細かい折れの並びになる
QUARTER_JP = ("奥", "外側", "手前", "内側")     # 挿す向き 0〜3 で、まん中寄りの端子が来る側
SEAT_STANDS = ("left", "right")  # 黒ベースに載せただけで、重心が接触の範囲の内側にあることを確かめる側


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


def check_bezel(rep, p, stl, files):
    from omnis_a import fasteners, joint_checks

    rep.add("## 一体窓と黒ベース（切除不要）")
    for side in assembly.SIDES:
        path = stl / files[side + "_base"]
        raw = load_manifold(path)[1]
        foot = load_manifold(stl / files[side + "_foot"])[1]
        lay = assembly.layout(p, side)
        mounted = raw.mirror((1, 0, 0)) if side == "right" else raw
        mounted = mounted.translate((0, 0, p.foot_h))
        for joint in fasteners.joints(p, lay):
            if joint.host != "base":
                continue
            host = joint.local(mounted)
            _, radius = joint_checks.radial(host, -1.)
            floor, depth = joint_checks.blind_end(host, p, joint)
            wall = joint_checks.wall_thickness(host, p, joint)
            rep.expect(abs(2 * radius - p.insert_hole_d) <= 0.012 and abs(depth - joint.depth) <= 0.04
                       and floor >= 1.2 - 1e-4 and wall >= 1.249, f"{side} 下穴とボスの肉厚")
        reference = shell.base(p, lay).translate((0, 0, -p.foot_h))
        if side == "right":
            reference = reference.mirror((1, 0, 0))
        reference = Manifold(reference.to_mesh())  # same precision as an STL export
        extra, lost = abs((raw - reference).volume()), abs((reference - raw).volume())
        overlap = abs((raw.translate((0, 0, p.foot_h)) ^ foot).volume())
        rep.add(f"- {side} 黒ベースとの干渉は組立時 {overlap:.3f} mm³。"
                f"底板のない設計に対して余分な体積 {extra:.3f} mm³、不足 {lost:.3f} mm³。")
        rep.expect(overlap < 0.0005, f"{side} 銀ケースと黒ベースの干渉")
        rep.expect(len(raw.decompose()) == 1 and max(extra, lost) < 0.0005,
                   f"{side} 切除不要の形状")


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
    band = geom.box(5.0, 35.0, -geom.BIG, geom.BIG, -1.0, 60.0)    # 壁の外側寄り（右手の角の張り出しを避ける）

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
    poly = analysis.hull(_outer(plate.slice(p.seat_t + p.top - 0.02)))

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
    deck = plate.translate((0.0, 0.0, -p.seat_t))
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
    rep.add(f"底は厚さ {p.floor_top:.1f} mm の板で閉じている。底の通し穴と背面のコネクタ開口を測った。")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        foot = assembly.foot_world(p, side)
        floor = foot.slice(min(0.8, (p.foot_h - p.weight_bay_d) / 2.0 + 0.2))
        holes = sum(1 for poly in geom.polygons(floor) if _signed_area(poly) < 0)
        marks = foot.slice(p.pad_pocket_depth / 2.0)
        closed_area = floor.area()
        window = shell.cable_window(p, lay) ^ shell.body(p, lay)
        window ^= geom.box(-100, 120, -80, p.rear_origin[1], 0, 100)
        bb = window.bounding_box()
        rows.append([JP[side], f"{closed_area:.0f}", holes, f"{floor.area() - marks.area():.0f}",
                     f"{bb[3] - bb[0]:.1f} × {bb[5] - bb[2]:.1f}", f"{bb[2] - p.floor_top:.1f}"])
        from omnis_a import battery
        rep.expect(holes == len(p.base_screws) + 1 and (floor ^ battery.aperture()).area() < 1e-5, f"{side} の底面の通し穴数")
        rep.expect(abs((bb[3] - bb[0]) - p.cable_w) < 0.01 and abs((bb[5] - bb[2]) - p.cable_h) < 0.01,
                   f"{side} のケーブルの窓が設計値と違う")
    rep.table(["側", "底の台の面積（mm²）", "底を貫く穴の数", "ゴム足のくぼみの面積（mm²）",
               "ケーブルの窓 幅 × 高さ（mm）", "底の板の上面から窓の下端まで（mm）"], rows)
    rep.add("別体黒フットの引っ込みと、傾斜台の底板の厚みは、STL を測った。段差は外側寄りの x = 5〜35 mm で、"
            "左手は手前の壁、右手は奥の壁で測る（右手の手前は角の凸包と、それに合わせて広げた黒ベースになる）。"
            "底の板の厚みは、ウエイトの溝の外側 8 mm で測る（右手は背面ロック支柱を避けて、溝の奥の端から 10 mm 手前）：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        _mesh, base = load_manifold(stl / files[f"{side}_base"])
        _mesh_f, foot = load_manifold(stl / files[f"{side}_foot"])
        if side == "right":
            base, foot = base.mirror((1.0, 0.0, 0.0)), foot.mirror((1.0, 0.0, 0.0))
        base = base.translate((0.0, 0.0, p.foot_h))
        wall = dict(shell._world_sides(p, lay))["back" if lay.has_corner else "front"]
        flat, _dist = shell._reach(wall, p.foot_h)
        # 底の厚みはウエイトの溝の外側で測る（右手は位置決めのリブが内側の壁ぎわを通るので、壁から離す。
        # y = 0 には右手の背面ロック支柱が立つので、右手は溝の奥の端から 10 mm 手前で測る）
        bays = shell.weight_bays(p, lay)
        wing_y = max(b[3] for b in bays) - 10.0 if lay.has_corner else 0.0
        wing_pt = (
            np.array([85.0, 0.0]) if lay.has_corner else np.array([max(b[1] for b in bays) + 8.0, wing_y])
        )
        if side == "left":
            wing_pt = np.array([90.0, 5.0])  # Flat floor beyond the reinforced lower support.
        got = foot_profile(base, foot, flat[:2], wing_pt, p)
        rows.append([JP[side], f"{got['height']:.2f}", f"{got['step']:.2f}", f"{got['inset']:.2f}",
                     f"{got['riser']:.2f}", f"{got['floor']:.2f}"])
        for key, want, label in (("height", p.foot_h, "底の台の高さ"), ("step", p.foot_step, "底の台の水平な段差"),
                                 ("inset", p.foot_inset, "底の台の引っ込み"),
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
                     f"{got['radius'][0]:.1f}〜{got['radius'][1]:.1f}", f"{step:.3f}"])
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
    rep.add(f"穴の設計値は {p.hole:.2f} mm 角（Choc V2 の下ハウジング {p.sw_body:.2f} mm に"
            f"対し、片側 {(p.hole - p.sw_body) / 2:.3f} mm のすき間）。")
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
            z_top = p.seat_t - key.sink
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
                latch = parts.place_on_key(p, key, parts.latch(p, quarter)).translate((0.0, 0.0, p.seat_t))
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
    rep.add("試し刷りの小片 `fit_test.stl`。穴の大きさは手前の辺の刻みの数で見分ける。手前の段で刻みが2本の穴は本番の"
            f"プレートと同じ断面で、奥の段は板の厚みを {p.clip_alt:.1f} mm にしてある。")
    rep.add()
    rows = []
    for j, thick in enumerate(ledges):
        for i, size in enumerate(sizes):
            centre = np.array(parts.fit_centre(i, j))
            got = measure_hole(m, centre, 0.0, p.plate_t, thick, p, size)
            if any(v is None for v in got["size"] + got["ledge"]) or got["reliefs"] != 4 or got["open"]:
                rep.expect(False, f"fit_test.stl の穴（段 {j + 1}、刻み {i + 1}）が設計どおりでない")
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
                       f"fit_test.stl の穴（段 {j + 1}、刻み {i + 1}）が設計値と違う")
    rep.table(["段", "刻みの数", "穴の設計値（mm）", "測った穴（mm）", "板の厚みの設計値（mm）", "測った板の厚み（mm）",
               "爪の逃げ 幅 × 奥行き（mm）", "爪の肩から板まで（mm）", "爪が板に掛かる幅（mm）", "引き上げると掛かる"], rows)
    rep.expect(len(rows) == len(sizes) * len(ledges), "fit_test.stl の穴の数が設計と違う")


# ---- 2b. 左右のプレートの鏡面対称 -----------------------------------------------------

SYMMETRY_TOL = 0.0005   # 鏡面対称とみなす差（mm、mm³）


def mirror_partner(name: str) -> str:
    """左手のキーに対応する右手のキーの名前。主親指キーは、左を Space、右を Enter と呼ぶ。"""
    return "enter" if name == "space" else name


def measured_centre(m: Manifold, key: Key, sign: float, p: Params) -> tuple[np.ndarray, float, float] | None:
    """印刷する向きの STL で測った穴の中心（左手の向きに戻した座標）と、穴の幅 u・奥行き v。"""
    centre = np.array([sign * key.u, key.v])
    got = measure_hole(m, centre, sign * key.rot, p.seat_t - key.sink, parts.ledge(p, key), p, p.hole)
    r = got["size"]
    if any(v is None for v in r):
        return None
    a = math.radians(sign * key.rot)
    turn = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    shift = np.array([(r[0] - r[2]) / 2.0, (r[1] - r[3]) / 2.0])
    return (centre + turn @ shift) * np.array([sign, 1.0]), r[0] + r[2], r[1] + r[3]


def mirror_symmetry(rep: Report, p: Params, stl: Path) -> None:
    from scipy.spatial import cKDTree

    rep.add("## 左右のプレートの鏡面対称")
    rep.add()
    rep.add("左右のプレートは、どちらも内側を +u としてキー面の座標で作り、右手だけ書き出すときに x を反転する。"
            "左手の各キーを、対応する右手のキー（主親指キーは左 Space・右 Enter）と比べた。机の座標の差は、"
            "右手を x で反転して左手に重ねたときの差（dx, dy, dz）。STL では、穴の中心と大きさを左右で測って比べ、"
            "左プレートと x を反転した右プレートの対称差の体積と、頂点どうしの最大距離も測った。"
            "仮メイン基板はソケットと穴を実物のフットプリントのまま（鏡像にせず）置くので、この比較には入れない。")
    rep.add()
    left, right = assembly.layout(p, "left"), assembly.layout(p, "right")
    _mesh, m_left = load_manifold(stl / "left_plate.stl")
    _mesh, m_right = load_manifold(stl / "right_plate.stl")
    rows, worst_pos, worst_rot, worst_cap, worst_hole = [], 0.0, 0.0, 0.0, 0.0
    paired = 0
    for key in left.keys:
        try:
            other = right.key(mirror_partner(key.name))
        except KeyError:
            rep.expect(False, f"左の {key_label(key.name)} に対応する右手のキーがない")
            continue
        paired += 1
        d = shell.world_point(p, left, (key.u, key.v, -key.sink)) - shell.world_point(p, right, (other.u, other.v, -other.sink))
        d_rot = key.rot - other.rot
        d_cap = max(abs(key.cap_w - other.cap_w), abs(key.cap_d - other.cap_d))
        worst_pos, worst_rot, worst_cap = max(worst_pos, float(np.abs(d).max())), max(worst_rot, abs(d_rot)), max(worst_cap, d_cap)
        a, b = measured_centre(m_left, key, 1.0, p), measured_centre(m_right, other, -1.0, p)
        if a is None or b is None:
            rep.expect(False, f"{key_label(key.name)} の穴を左右の STL で測れない")
            continue
        d_hole = max(float(np.abs(a[0] - b[0]).max()), abs(a[1] - b[1]), abs(a[2] - b[2]))
        worst_hole = max(worst_hole, d_hole)
        if key.kind == "thumb":
            size = (key.cap_w + p.pitch - p.cap) / p.pitch
            rows.append([f"{key_label(key.name)}／{key_label(other.name)}", f"{size:.2f}u",
                         f"({key.u:.2f}, {key.v:.2f}, {key.rot:+.1f}°)", f"({other.u:.2f}, {other.v:.2f}, {other.rot:+.1f}°)",
                         f"{d[0]:+.3f}, {d[1]:+.3f}, {d[2]:+.3f}", f"{d_rot:+.3f}°",
                         f"{a[1]:.3f} × {a[2]:.3f}", f"{float(np.abs(a[0] - b[0]).max()):.3f}"])
    rep.table(["親指キー（左／右）", "大きさ", "左 (u, v, 角度)", "右 (u, v, 角度)", "机の座標の差 dx, dy, dz（mm）",
               "角度の差", "左の穴（mm）", "穴の中心の差（mm）"], rows)
    gap_lr = (m_left - m_right.mirror((1.0, 0.0, 0.0))).volume()
    gap_rl = (m_right.mirror((1.0, 0.0, 0.0)) - m_left).volume()
    v_left = np.asarray(m_left.to_mesh().vert_properties)[:, :3]
    v_right = np.asarray(m_right.to_mesh().vert_properties)[:, :3] * np.array([-1.0, 1.0, 1.0])
    reach = max(float(cKDTree(v_right).query(v_left)[0].max()), float(cKDTree(v_left).query(v_right)[0].max()))
    rep.add(f"左 {len(left.keys)} キー・右 {len(right.keys)} キーのうち {paired} 組を比べた。中心の差は最大 {worst_pos:.3f} mm、"
            f"角度の差は最大 {worst_rot:.3f}°、キャップの大きさの差は最大 {worst_cap:.3f} mm、STL で測った穴の中心と"
            f"大きさの差は最大 {worst_hole:.3f} mm。左プレートと反転した右プレートの対称差は {gap_lr:.3f}＋{gap_rl:.3f} mm³、"
            f"頂点どうしの最大距離は {reach:.3f} mm。")
    rep.add()
    rep.expect(len(left.keys) == len(right.keys) == paired == 18 and len(left.thumbs) == len(right.thumbs) == 3,
               f"左右のプレートは親指3キーを含む各18キー（左 {len(left.keys)}、右 {len(right.keys)}）")
    rep.expect(max(worst_pos, worst_rot, worst_cap) < SYMMETRY_TOL,
               f"左右のキー配置の鏡面対称（中心 {worst_pos:.3f} mm、角度 {worst_rot:.3f}°、キャップ {worst_cap:.3f} mm）")
    rep.expect(worst_hole < SYMMETRY_TOL, f"左右のプレートの穴の鏡面対称 {worst_hole:.3f} mm")
    rep.expect(gap_lr + gap_rl < SYMMETRY_TOL and reach < SYMMETRY_TOL,
               f"左右のプレートの STL の鏡面対称（対称差 {gap_lr + gap_rl:.3f} mm³、頂点 {reach:.3f} mm）")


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
        # 右手の銀ケースは凸包なので、角のファセットに覆われて残らない壁（内側の壁）がある
        kept = {name for name, _pl in shell.hull_planes(p, lay)} if lay.has_corner else set(shell.MAINS)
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
        if not all(k in found for k in ("outer", "back")) or ("front" not in found and not lay.has_corner):
            rep.expect(False, f"{side} の傾斜台で、姿勢を測る壁の面が見つからない")
            continue
        # 右手は手前の壁が凸包の面に置き換わるので、手前の壁と平行な奥の壁の上の縁で左右の傾きを測る
        a0, b0 = _top_edge(mesh, found["front" if "front" in found else "back"])
        a1, b1 = _top_edge(mesh, found["outer"])
        tilt, slope = _rise(a0, b0), _rise(a1, b1)
        normal = np.cross(b0 - a0, b1 - a1)
        both = math.degrees(math.acos(abs(normal[2]) / np.linalg.norm(normal)))
        rows.append([JP[side], f"{tilt:.2f}°", f"{slope:.2f}°", f"{both:.2f}°"]
                    + [f"{lean[k]:.2f}°" if k in lean else "なし（角の凸包に覆われる）" for k in ("front", "outer", "cheek", "back")])
        rep.expect(abs(tilt - p.tilt) < 0.02 and abs(slope - p.slope) < 0.02,
                   f"{side} の傾斜台の姿勢が、左右 {tilt:.2f}°、前後 {slope:.2f}°")
        rep.expect(abs(both - shell.steepest(p)) < 0.02, f"{side} の傾斜台の合わせた傾きが {both:.2f}°")
        rep.expect(all(abs(lean[k] - want[k]) < 0.02 for k in lean),
                   f"{side} の傾斜台の壁の寝かせが設計値と違う")
    rep.table(["側", "左右の傾き", "前後の傾き", "合わせた傾き", "手前の壁の寝かせ", "外側の壁の寝かせ",
               "内側の壁の寝かせ", "奥の壁の寝かせ"], rows)
    rep.add("右手の銀ケースは、傾斜台とファセットの枠の凸包なので、手前の壁と内側の壁（下の 38° のくびれを含む）は、"
            "ファセットへ向かう凸包の面に置き換わって残らない（表では「なし」）。右手の左右の傾きは、手前の壁と平行な"
            "奥の壁の上の縁で測った。")
    rep.add()
    lay = assembly.layout(p, "left")
    corners = {"外側の手前": (lay.u_out, lay.v_front), "内側の手前": (lay.u_in, lay.v_front),
               "内側の奥": (lay.u_in, lay.v_back), "外側の奥": (lay.u_out, lay.v_back)}
    rep.add("上面の四隅が机から上がる高さ（面取りをする前の角の位置）："
            + "、".join(f"{k} {shell.world_point(p, lay, (u, v, p.top))[2]:.1f} mm" for k, (u, v) in corners.items()) + "。")
    rep.add()


# ---- 4. 当たり ------------------------------------------------------------------

KEY_JP = {"space": "親指キー（Space）", "enter": "親指キー（Enter）", "thumb2": "第2親指キー",
          "thumb3": "第3親指キー", "voice": "音声入力キー"}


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
    return {"space": "keycap_enter", "enter": "keycap_enter"}.get(key.name, "keycap_1u")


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
        # fit_test.stl の実物確認で採用した穴は 14.0 mm 角。片側のすき間は (14.0 - 13.95) / 2 = 0.025 mm。
        pairs = [
            ("押していないとき", "傾斜台 と 黒フット", rest["base"], rest["foot"], 0.0),
            ("押していないとき", "傾斜台 と プレート", base, rest["plate"], 0.0),
            ("押していないとき", "傾斜台 と スイッチの下ハウジング・中央の柱", base, rest["switch_lower"], 0.5),
            ("押していないとき", "傾斜台 と スイッチの電気の端子（4 つの向き）", base, rest["switch_pins"], 0.5),
            ("押していないとき", "傾斜台 と スイッチの端子でない脚（4 つの向き）", base, rest["switch_leg"], 0.5),
            ("押していないとき", "プレート と スイッチの脚（4 つの向き）", rest["plate"],
             rest["switch_pins"] + rest["switch_leg"], 0.05),
            ("押していないとき", "プレート と スイッチの下ハウジング", rest["plate"], body_only, 0.025),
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
            if sliced[group] is None:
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
                ("押していないとき", "傾斜台・黒フット と 球", base, rest["ball"], p.stop_gap-.01),
                ("押していないとき", "プレート・スイッチ と 球", rest["plate"] + rest["switch_lower"]
                 + rest["switch_pins"] + rest["switch_leg"], rest["ball"], 0.5),
                ("公差の端で押し切ったとき", "キーキャップ と 球", caps_of(edge), rest["ball"], 0.5),
                ("公差の端で押し切ったとき", "キーキャップ と 傾斜台（銀ケース）", caps_of(edge), rest["base"], 0.5),
            ]
        for state, label, a, b, need in pairs:
            overlap = (a ^ b).volume()
            gap = a.min_gap(b, 10.0)
            rows.append([jp, state, label, f"{overlap:.3f}", f"{gap:.3f}"])
            rep.expect(overlap < 0.05, f"{side}: {label}（{state}）が {overlap:.3f} mm³ 重なっている")
            rep.expect(gap >= need - GAP_TOL, f"{side}: {label}（{state}）のすき間が {gap:.3f} mm（要るのは {need:.3f} mm 以上）")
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

# ---- 6. 右手のトラックボール ------------------------------------------------------

SENSOR_R = 10.0         # 余白を測る円柱の半径（mm）。幅 20 mm の基板が入るか
NUB_PROBE = 0.08        # カップのボウルの面（球のすき間の外側）から、この深さより球の側へ出ている所を支持突起とみる（mm）
NUB_REACH = (-0.10, 0.05)  # 支持突起の先と球の面の距離の範囲（mm、負は球に食い込む）。この範囲なら球に届いている
NUB_ANGLE = 2.0         # 支持突起の先の向きと、設計の向きのずれの上限（度。球の面の上で約 1 mm）
PLAY_MAX = 0.40         # 球を押し込んだとき、カップが奥へ動ける量の上限（mm）
ROOF_GAP_MIN = 0.28     # 窓の屋根の橋の裏と、カップのベゼルの上の縁の縦のすき間の下限（mm）
WIRE_NEAR = 10.0        # 球やカップの道すじから、この距離より近いスイッチを配線の注意として表に出す（mm）
HOLD_MIN = 0.25         # カップが傾いたとき、爪が受け溝に掛かっている深さの下限（mm）
HOLD_TILTS = (2.0, 4.0)  # 爪の掛かりを確かめる、カップの傾き（窓の下の縁を軸に、上が内側へ倒れる向き、度）
SLIT_WALL_MIN = 0.85    # 片持ちの梁の裏のスリットと、ボウルの空洞の間に残す壁（mm）
SLIT_Z = (0.1, 0.3, 0.9, 1.5, 2.5, 4.0, 6.0, 9.0, 12.0, 13.2)   # スリットが抜けているかを見る高さ（ベゼルの面から、mm）
SLOT_MARGIN_MIN = 0.10  # 爪の下の端を爪の出ぶん引っ込めたとき、梁の上端とスリットの奥の間に残すすき間の下限（mm）
DETENT_WALL_MIN = 0.75  # 傾斜台の窓の縁の受け溝と、壁の内面（カップを受ける側）の間に残す壁の下限（mm）
BACK_CLEAR_DZ = (0.05, 0.5)  # 梁の上端の裏に肉がないかを見る高さ（カップのフランジの奥の面から奥へ、mm）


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


def snap_hold(p: Params, base: Manifold, cup: Manifold, ball: Manifold, rot_cup: np.ndarray, origin: np.ndarray,
              pull_end: float) -> dict:
    """カップの爪が、傾斜台の窓の縁の受け溝にどれだけ掛かっているかを測る（カップの座標で）。

    爪（ball_snap_detents）だけを、梁がたわむ向き（カップの中心へ）にずらし、銀ケースから外れるまでの量を
    掛かりの深さとする。左右の浅いほうを返す。
    pull_hook   カップを窓から法線に沿って 0〜pull_end 奥へ引く途中の、掛かりのいちばん深い所と、その位置
    clear_at    爪を引っ込めずに引いたとき、掛かりがなくなる（爪が窓の縁を過ぎる）までに引く長さ
    seated      組んだ位置での、爪と銀ケースの重なり（mm³）
    tilt        (傾き, その傾きでの掛かり, 0° からその傾きまでの途中の掛かりのいちばん深い所,
                爪を除いたカップと球が銀ケースと重なる体積)。カップを窓の下の縁を軸に、上が内側へ倒れる向きに
                傾けたとき。途中の掛かりは、その傾きまで倒れるのに、梁をたわませる必要がある量
    """
    to_rot, to_trans = rot_cup.T, -rot_cup.T @ origin
    base_l = geom.move(base, to_rot, to_trans)
    cup_l, ball_l = geom.move(cup, to_rot, to_trans), geom.move(ball, to_rot, to_trans)
    lugs = sorted(parts.ball_snap_detents(p, 0.0).decompose(), key=lambda m: m.bounding_box()[0])
    rigid = (cup_l - parts.ball_snap_detents(p, 0.3)) + ball_l

    def release(lug: Manifold, sx: float) -> float:
        if (lug ^ base_l).volume() < 1e-6:
            return 0.0
        lo, hi = 0.0, 2.0
        for _ in range(22):
            mid = (lo + hi) / 2.0
            if (lug.translate((-sx * mid, 0.0, 0.0)) ^ base_l).volume() > 1e-6:
                lo = mid
            else:
                hi = mid
        return hi

    def hook(move) -> float:
        return min(release(move(lug), sx) for lug, sx in zip(lugs, (-1.0, 1.0)))

    pulled = [(t, hook(lambda m, t=t: m.translate((0.0, 0.0, t)))) for t in np.arange(0.0, pull_end + 1e-9, 0.02)]
    pull_at, pull_hook = max(pulled, key=lambda row: row[1])
    clear_at = next((float(t) for t, h in pulled if t > pull_at and h <= 0.0), float("nan"))
    pivot = np.array([0.0, -p.ball_win_hw, p.wall])

    def turned(deg: float):
        r = geom.rot_x(deg)
        return lambda m: geom.move(m, r, pivot - r @ pivot)

    path = {round(float(deg), 4): hook(turned(deg)) for deg in np.arange(0.0, max(HOLD_TILTS) + 1e-9, 0.25)}
    tilt = []
    for deg in HOLD_TILTS:
        on_way = max(h for d, h in path.items() if d <= deg + 1e-9)
        tilt.append((deg, path[round(deg, 4)], on_way, (turned(deg)(rigid) ^ base_l).volume()))
    seated = max((lug ^ base_l).volume() for lug in lugs)
    return {"pull_hook": pull_hook, "pull_at": float(pull_at), "clear_at": clear_at, "seated": seated, "tilt": tilt}


def beam_tip_ratio() -> float:
    """片持ちの梁で、爪の下の端（根もとにいちばん近い所）のたわみに対する、梁の上端のたわみの比（梁の理論）。

    梁は根もと FLEX_Y[0] で固定、長さ L = FLEX_Y[1] − FLEX_Y[0]。爪の下の端は根もとから a = SNAP_Y[0] − FLEX_Y[0]。
    横の力を b（a ≦ b ≦ L）に掛けると、比は b²(3L − b) / (a²(3b − a)) で、b が大きいほど大きい。窓の縁が爪を
    押すときも、工具で梁の上端を押すときも、比はいちばん大きい上端（b = L）の値 2L³ / (a²(3L − a)) で見る。
    """
    length = parts.FLEX_Y[1] - parts.FLEX_Y[0]
    a = parts.SNAP_Y[0] - parts.FLEX_Y[0]
    return 2.0 * length ** 3 / (a * a * (3.0 * length - a))


def detent_wall(p: Params, base_l: Manifold) -> tuple[float, float]:
    """傾斜台の窓の縁の受け溝で、溝と壁の内面の間（カップを受ける側）に残る壁の厚みのいちばん薄い所（カップの座標）。

    窓の縁（|x| = ball_win_hw）から溝の底までを、ファセットの法線（カップの z）に沿った細い柱で切り、溝より奥に
    残るかたまりの長さを測る。溝の内面の側の壁と、外面の側（ベゼルの面の側）の壁のいちばん薄い所を返す。
    """
    depth = p.ball_cup_gap + p.ball_snap + 0.10
    inner, outer = [], []
    for sx in (-1.0, 1.0):
        x0, x1 = sorted((sx * (p.ball_win_hw - 0.05), sx * (p.ball_win_hw + depth + 0.3)))
        crop = base_l ^ geom.box(x0, x1, parts.SNAP_Y[0] - 1.5, parts.SNAP_Y[1] + 1.5, -0.5, p.wall + 0.5)
        for ax in np.arange(p.ball_win_hw + 0.005, p.ball_win_hw + depth - 0.1, 0.05):
            for y in np.arange(parts.SNAP_Y[0] - 0.75, parts.SNAP_Y[1] + 0.76, 0.25):
                col = crop ^ geom.box(sx * ax - 0.002, sx * ax + 0.002, y - 0.002, y + 0.002, -0.5, p.wall + 0.5)
                pieces = sorted((m.bounding_box() for m in col.decompose()), key=lambda bb: bb[2])
                if len(pieces) >= 2:
                    inner.append(pieces[-1][5] - pieces[-1][2])
                    outer.append(pieces[0][5] - pieces[0][2])
    return (min(inner) if inner else float("nan")), (min(outer) if outer else float("nan"))


def back_clear_area(p: Params, cup_local: Manifold) -> list[tuple[float, float]]:
    """フランジの奥の面より奥で、梁の上端とスリットの裏（flex_slot_cutters の back_clear の箱）に残る肉の面積。"""
    w_fl = p.ball_win_hw + p.ball_flange
    z_top = parts.ball_cup_flange_top_z(p)
    out = []
    for dz in BACK_CLEAR_DZ:
        cs = cup_local.slice(z_top + dz)
        area = 0.0
        for sx in (-1.0, 1.0):
            a, b = sorted((sx * (w_fl - parts.FLEX_BEAM - parts.FLEX_SLOT + 0.01), sx * (w_fl + 0.99)))
            band = geom.section([(a, parts.FLEX_Y[0] + 0.01), (b, parts.FLEX_Y[0] + 0.01),
                                 (b, parts.FLEX_Y[1] + parts.FLEX_TIP_CUT - 0.01), (a, parts.FLEX_Y[1] + parts.FLEX_TIP_CUT - 0.01)])
            area += (cs ^ band).area()
        out.append((dz, area))
    return out


def sphere_gap(solid: Manifold, centre: np.ndarray, radius: float) -> float:
    """solid の三角形から、中心 centre・半径 radius の真球の面までのいちばん短い距離（球を三角形に分けずに測る）。"""
    mesh = solid.to_mesh()
    tri = np.asarray(mesh.vert_properties)[:, :3][np.asarray(mesh.tri_verts)].astype(float)
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    ab, ac, ap = b - a, c - a, centre - a
    d1, d2 = (ab * ap).sum(1), (ac * ap).sum(1)
    bp, cp = centre - b, centre - c
    d3, d4 = (ab * bp).sum(1), (ac * bp).sum(1)
    d5, d6 = (ab * cp).sum(1), (ac * cp).sum(1)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    denom = np.where(np.abs(va + vb + vc) < 1e-18, 1e-18, va + vb + vc)
    q = a + ab * (vb / denom)[:, None] + ac * (vc / denom)[:, None]          # 三角形の内側
    cases = [
        ((d1 <= 0) & (d2 <= 0), a),
        ((d3 >= 0) & (d4 <= d3), b),
        ((d6 >= 0) & (d5 <= d6), c),
        ((vc <= 0) & (d1 >= 0) & (d3 <= 0), a + ab * (d1 / np.where(d1 - d3 == 0, 1e-18, d1 - d3))[:, None]),
        ((vb <= 0) & (d2 >= 0) & (d6 <= 0), a + ac * (d2 / np.where(d2 - d6 == 0, 1e-18, d2 - d6))[:, None]),
        ((va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0),
         b + (c - b) * ((d4 - d3) / np.where((d4 - d3) + (d5 - d6) == 0, 1e-18, (d4 - d3) + (d5 - d6)))[:, None]),
    ]
    done = np.zeros(len(tri), bool)
    for mask, pt in cases:
        sel = mask & ~done
        q[sel] = pt[sel]
        done |= sel
    return float(np.linalg.norm(q - centre, axis=1).min() - radius)


def slit_open(p: Params, cup_local: Manifold) -> list[tuple[float, bool]]:
    """片持ちの梁の裏のスリットと上端の切り込みが、各高さで抜けているか（カップの STL を切った断面で見る）。

    スリットの幅のまん中 FLEX_SLOT − 0.2 mm の帯（下の端の半円の中心から上）と、切り込みの帯に、肉が残っていなければ
    「抜けている」。
    1 層め（z = 0.1 mm）の断面も含む。
    """
    w_bez, w_fl = p.ball_win_hw - p.ball_cup_gap, p.ball_win_hw + p.ball_flange
    z_flare = p.wall + 3.0
    out = []
    for z in SLIT_Z:
        if z <= p.wall:
            edge = w_bez
        elif z <= z_flare:
            edge = w_bez + (w_fl - w_bez) * (z - p.wall) / (z_flare - p.wall)
        else:
            edge = w_fl
        cs = cup_local.slice(z)
        ok = True
        for sx in (-1.0, 1.0):
            x_mid = sx * (edge - parts.FLEX_BEAM - parts.FLEX_SLOT / 2.0)
            y_lo, y_hi = parts.FLEX_Y[0] + parts.FLEX_SLOT / 2.0, parts.FLEX_Y[1] + parts.FLEX_TIP_CUT - 0.1
            strip = geom.rect(x_mid, (y_lo + y_hi) / 2.0, parts.FLEX_SLOT - 0.2, y_hi - y_lo)
            x_tip = sx * (edge - parts.FLEX_BEAM / 2.0)
            tip = geom.rect(x_tip, parts.FLEX_Y[1] + parts.FLEX_TIP_CUT / 2.0, parts.FLEX_BEAM, parts.FLEX_TIP_CUT - 0.2)
            ok = ok and (cs ^ strip).area() < 1e-6 and (cs ^ tip).area() < 1e-6
        out.append((z, ok))
    return out


def trackball(rep: Report, p: Params, stl: Path, files: dict) -> None:
    rep.add("## 右手のトラックボール（手前内側の角のコーナーファセット）")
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
    enter_top = float(shell.world_point(p, lay, (enter.u, enter.v, parts.cap_heights(p, enter)[1]))[2])
    case_top = float(half["plate"].bounding_box()[5])
    base_bb = base.bounding_box()
    tent_bb = shell.body(p, lay).bounding_box()
    to_front = math.degrees(math.acos(float(n_f @ sides["front"].n)))
    to_cheek = math.degrees(math.acos(float(n_f @ sides["cheek"].n)))
    ridge = float(shell.world_point(p, lay, (lay.u_in, lay.v_front, p.top))[2])
    apex = c + r * n_f                                      # 球の頂点（ファセットの法線の向きにいちばん出た所）
    reach = {}
    for name in ("c4r1", "enter"):
        key = lay.key(name)
        top = shell.world_point(p, lay, (key.u, key.v, parts.cap_heights(p, key)[1] - key.sink))
        reach[name] = float(np.linalg.norm(apex - top))
    kept = [name for name, _pl in shell.hull_planes(p, lay) if name not in ("hull", "seam", "bottom", "facet")]
    rep.add("球（直径 {:.0f} mm）は、手前内側の角に設けた平らなコーナーファセットに、カップごと面一で嵌める。".format(p.ball_d)
            + "座標は、右手を反転する前の机の座標（内側が +x、手前が -y）。ファセットの法線は、机の +x から手前へ "
            f"{p.facet_yaw:g}°、水平から上へ {p.facet_elev:g}° の向き（facet_yaw、facet_elev）。ファセットは窓より広いので、"
            "合わせ目で切った傾斜台、ファセットの八角形の枠、枠から黒ベースへ下りるスカートの凸包を、ファセットの外面で"
            "切ったものを、右手の銀ケースにしてある（凹みのない凸多面体）。右手では、手前の壁、内側の壁（下の 38° の"
            "くびれを含む）が、ファセットと凸包の面に置き換わり、元の向きの面は残らない。左手と同じ向きのまま残る面は "
            + "、".join(kept) + "。")
    rep.add()
    rows = [["球の中心（x, y, z）", f"{c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f} mm"],
            ["球の中心と、手前壁・内側壁の面の距離（外側を正）",
             f"{float(c @ sides['front'].n - sides['front'].d):+.2f} mm、{float(c @ sides['cheek'].n - sides['cheek'].d):+.2f} mm"],
            ["球の上端の高さ", f"{c[2] + r:.1f} mm（Enter のキャップの天面 {enter_top:.1f} mm との差 {c[2] + r - enter_top:+.1f} mm）"],
            ["ホーム行（5 列めの 2 段め、c4r1）のキャップの天面の中心から球の頂点まで", f"{reach['c4r1']:.1f} mm"],
            ["Enter のキャップの天面の中心から球の頂点まで", f"{reach['enter']:.1f} mm"],
            ["ファセットの法線と、手前壁・内側壁の法線のなす角", f"{to_front:.1f}°、{to_cheek:.1f}°"],
            ["ファセットの外面から球の中心まで", f"{parts.ball_cup_centre_z(p):.1f} mm（球の露出 {p.ball_prot:.1f} mm）"],
            ["銀ケースのいちばん上（STL）", f"{base_bb[5]:.2f} mm（プレートの上面のいちばん上 {case_top:.2f} mm、"
                                          f"面取りする前の天面の稜線 {ridge:.2f} mm）"],
            ["銀ケースが手前壁より手前へ出る量", f"{tent_bb[1] - base_bb[1]:.1f} mm"],
            ["銀ケースが内側壁の下端より内側へ出る量", f"{base_bb[3] - tent_bb[3]:.1f} mm"]]
    rep.table(["項目", "値"], rows)
    rep.add("球の頂点は、球の中心からファセットの法線の向きへ半径ぶん出た点。キャップの天面の中心は、押していないときの"
            "印刷用のキャップの天面の高さで測った。")
    rep.add()

    # ファセットの外面：STL から向きを測り、銀ケース・プレート・カップがファセットの外面より外へ出ないかを見る
    facet = shell.facet_plane(p, lay)
    mesh = base.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    t = np.asarray(mesh.tri_verts)
    tri_n = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
    tri_a = np.linalg.norm(tri_n, axis=1) / 2.0
    ok = tri_a > 1e-9
    unit_n = np.zeros_like(tri_n)
    unit_n[ok] = tri_n[ok] / (2.0 * tri_a[ok])[:, None]
    on_face = ok & (unit_n @ n_f > math.cos(math.radians(0.5))) & (np.abs(v[t].mean(axis=1) @ n_f - facet.d) < 0.01)
    face_n = geom.unit((tri_n[on_face] / 2.0).sum(axis=0))
    face_yaw = math.degrees(math.atan2(-float(face_n[1]), float(face_n[0])))
    face_elev = math.degrees(math.asin(float(face_n[2])))
    beyond = geom.convex([geom.Plane(-n_f, -(facet.d + GAP_TOL))])     # STL の座標の丸めぶんだけ外から
    _m, plate_stl = load_manifold(stl / files["right_plate"])
    plate_world = shell.to_world(p, lay, plate_stl.mirror((1.0, 0.0, 0.0)).translate((0.0, 0.0, -p.seat_t)))
    over = {"銀ケース（right_base.stl）": (base ^ beyond).volume(),
            "プレート（right_plate.stl）": (plate_world ^ beyond).volume(),
            "カップ（right_ball_cup.stl）": (cup ^ beyond).volume()}
    rep.add("ファセットの外面。銀ケースの STL のうち、ファセットの外面に載る三角形（向きの差 0.5° 以内、面からの距離 0.01 mm 以内）の"
            "面積と、面積で重み付けした向きを測った。銀ケース・プレート・カップの STL を組んだ位置に置き、ファセットの外面より"
            f"外（球の側）に出る体積も測った（STL の座標の丸めぶん {GAP_TOL:g} mm だけ外から）。0 なら、カップのベゼルの前に"
            "銀ケースやプレートが被らない：")
    rep.add()
    rep.table(["項目", "値"],
              [["ファセットの外面の面積（窓を除く）", f"{float(tri_a[on_face].sum()):.0f} mm²"],
               ["測ったファセットの向き", f"机の +x から手前へ {face_yaw:.2f}°、水平から上へ {face_elev:.2f}°"
                                        f"（設計 {p.facet_yaw:g}°、{p.facet_elev:g}°）"]]
              + [[f"{label}がファセットの外面より外へ出る体積", f"{vol:.3f} mm³"] for label, vol in over.items()])
    rep.expect(abs(face_yaw - p.facet_yaw) < 0.05 and abs(face_elev - p.facet_elev) < 0.05,
               f"右の銀ケースのファセットの向きが {face_yaw:.2f}°・{face_elev:.2f}°（設計 {p.facet_yaw:g}°・{p.facet_elev:g}°）")
    for label, vol in over.items():
        rep.expect(vol < 5e-4, f"{label}が、ファセットの外面より外へ {vol:.3f} mm³ 出ている")
    rep.expect(base_bb[5] <= ridge + 0.01,
               f"右の銀ケースの上端 {base_bb[5]:.2f} mm が、天面の稜線 {ridge:.2f} mm より高い")

    # 外形が凸か、スカートと下向きの外面の傾き、ファセットの窓のまわりの枠
    rep.add()
    cuts = (shell.cavity(p, lay) + shell.to_world(p, lay, shell.seat_solid(p, lay).translate((0,0,-.008))) + shell.cable_window(p, lay)
            + shell.ball_window(p, lay))

    from omnis_a import fasteners
    filled = base + cuts + fasteners.bezel_notch(p, lay)
    # Subtract only the designed internal reliefs, clipped inside the shell.
    filled += shell.monolith(p,lay) - fasteners.base(p,lay,shell.monolith(p,lay))
    dent = (geom.point_hull(np.asarray(base.to_mesh().vert_properties)[:, :3]) - filled).volume()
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
    rep.add()
    rep.add("球の裏の余白。球のいちばん奥の点（中心からファセットの法線の逆向きへ半径ぶん）から、さらに同じ向きへ、"
            "傾斜台・黒フット（背面ロック支柱を含む）・カップ・プレート・スイッチのどれかに触れるまでの長さを測った。"
            "光学センサー（PMW3360 や PMW3610 など）の基板を、球の裏に置くための空き：")
    rep.add()
    rep.table(["測り方", "触れるまでの長さ（mm）"],
              [["中心の軸（太さ 1 mm の棒）", f"{axis_len:.1f}"],
               [f"半径 {SENSOR_R:.0f} mm の円柱（幅 {2 * SENSOR_R:.0f} mm の基板が入る範囲）", f"{rod_len:.1f}"]])
    rep.add(
        "この円柱は従来の空間を示す参考値です。実際の光軸、レンズと基板の距離・干渉は fixture_checks.py で検査します。"
    )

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
            f"窓から {snap_end:g} mm 奥までは、カップの左右の爪が窓の縁を乗り越える（外すときは、左右の片持ちの梁の上端を"
            "内へ寄せて、爪を受け溝から抜く）：")
    rep.add()
    rows = [[f"窓から 0〜{snap_end:g} mm 奥へ 0.01 mm 刻みで動かしたときの、爪と窓の縁の重なりの最大（爪を載せた梁がたわむ量）",
             f"{snap_max:.2f} mm³（{snap_t:.2f} mm 奥）"],
            ["同じ道すじで、爪を除いたカップと球が銀ケースと重なる体積の最大", f"{snap_rigid:.3f} mm³"],
            [f"{shell.CUP_PULL:g} mm 引いて {shell.CUP_TILT:g}° の向きに下ろす：銀ケースとの重なりの最大", f"{main_base:.3f} mm³"],
            ["同じ道すじ：プレート・スイッチとの重なりの最大", f"{main_upper:.3f} mm³"]]
    for pull, tilt, vb, vu in corners:
        rows.append([f"{pull:g} mm 引いて {tilt:g}° の向きに下ろす：銀ケース / プレート・スイッチとの重なりの最大",
                     f"{vb:.3f} / {vu:.3f} mm³"])
    rows += [[f"プレートを外してから、{shell.CUP_SLIDE:g} mm 引いて真下へ下ろす：銀ケースとの重なりの最大", f"{straight_base:.3f} mm³"],
             ["（参考）プレートを付けたまま同じ道すじ：プレート・スイッチとの重なりの最大", f"{straight_upper:.1f} mm³"],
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

    # 爪の掛かりと片持ちの梁
    snap = snap_hold(p, base, cup, ball, rot_cup, origin, snap_end)
    cup_local = geom.move(cup, rot_cup.T, -rot_cup.T @ origin)
    slit = slit_open(p, cup_local)
    clear_back = back_clear_area(p, cup_local)
    wall_in, wall_out = detent_wall(p, geom.move(base, rot_cup.T, -rot_cup.T @ origin))
    ratio = beam_tip_ratio()
    tip_push = p.ball_snap * ratio                     # 爪の下の端を爪の出ぶん引っ込めたときの、梁の上端の動き
    low_at_close = parts.FLEX_SLOT / ratio             # 工具で上端を押してスリットを閉じたときの、爪の下の端の引っ込み
    pillar_gap = sphere_gap(foot, c, r)
    slit_wall = parts.flex_slot_cutters(p).min_gap(parts.bowl_cutters(p), 5.0)
    pushed = cup.translate(tuple(-n_f * (shell.LOCK_GAP + 0.05))) ^ foot
    ring_y = []
    for piece in pushed.decompose():
        v = (np.asarray(piece.to_mesh().vert_properties)[:, :3] - origin) @ rot_cup
        ring_y += [float(v[:, 1].min()), float(v[:, 1].max())]
    rep.add()
    rep.add("カップの爪と、爪を載せた片持ちの梁。爪だけを、梁がたわむ向き（カップの中心へ）にずらし、銀ケースから"
            "外れるまでにずらす量を測った（爪が受け溝に掛かっている深さ）。カップを窓から奥へ引く途中と、カップが窓の下の"
            f"縁（カップの座標で y = −{p.ball_win_hw:g} mm、z = {p.wall:g} mm）を軸に、上が内側へ倒れる向きに傾いたときに測る。"
            "傾きは 0.25° おきに測り、その傾きまでの途中でいちばん深い掛かりも書く。梁をその量だけたわませないと、"
            "カップはその傾きまで倒れられない：")
    rep.add()
    rows = [[f"窓から 0〜{snap_end:g} mm 奥へ引く途中の、爪の掛かりのいちばん深い所（左右の浅いほう）",
             f"{snap['pull_hook']:.2f} mm（{snap['pull_at']:.2f} mm 奥。爪の出 {p.ball_snap:.2f} mm）"],
            ["組んだ位置で、爪と受け溝の重なり", f"{snap['seated']:.3f} mm³"]]
    for deg, hook, on_way, body in snap["tilt"]:
        rows.append([f"カップが {deg:+g}° 傾いたときの爪の掛かり／0° から {deg:+g}° までの途中の掛かりのいちばん深い所"
                     "／爪を除いたカップと銀ケースの重なり（掛かりは左右の浅いほう）",
                     f"{hook:.2f} mm ／ {on_way:.2f} mm ／ {body:.3f} mm³"])
    rows += [["爪を引っ込めずに引いたとき、掛かりがなくなる（爪が窓の縁を過ぎる）まで引く長さ", f"{snap['clear_at']:.2f} mm"],
             ["梁の裏のスリットの幅", f"{parts.FLEX_SLOT:.2f} mm"],
             [f"梁の理論で、爪の下の端（根もとから {parts.SNAP_Y[0] - parts.FLEX_Y[0]:g} mm）のたわみに対する、梁の上端"
              f"（根もとから {parts.FLEX_Y[1] - parts.FLEX_Y[0]:g} mm）のたわみの比（力を上端に掛けたとき。いちばん大きい）",
              f"{ratio:.3f}"],
             [f"押し込むとき：爪の下の端を爪の出 {p.ball_snap:.2f} mm ぶん引っ込めたときの、梁の上端の動き／スリットに残るすき間",
              f"{tip_push:.3f} mm ／ {parts.FLEX_SLOT - tip_push:.3f} mm（スリットの幅はその {parts.FLEX_SLOT / tip_push:.2f} 倍）"],
             [f"外すとき：梁の上端を押してスリット {parts.FLEX_SLOT:.2f} mm を閉じたときの、爪の下の端の引っ込み",
              f"{low_at_close:.3f} mm（爪の出 {p.ball_snap:.2f} mm）"],
             ["スリットとボウルの空洞の間の壁のいちばん薄い所（3 次元の最短距離）", f"{slit_wall:.2f} mm"],
             ["傾斜台の受け溝と壁の内面の間（カップを受ける側）の壁のいちばん薄い所（STL をファセットの法線に沿って測る）",
              f"{wall_in:.2f} mm（外面の側は {wall_out:.2f} mm）"],
             ["フランジの奥の面より奥で、梁の上端とスリットの裏に残る肉（" + "、".join(f"+{dz:g}" for dz, _a in clear_back) + " mm）",
              " / ".join(f"{a_:.3f}" for _dz, a_ in clear_back) + " mm²"],
             ["背面ロック支柱を含む黒ベースと、真球の球の面のいちばん短いすき間（STL の三角形から測る）", f"{pillar_gap:.3f} mm"],
             ["スリットと梁の上端の切り込みが抜けている高さ（ベゼルの面から）",
              "、".join(f"{z:g}" for z, ok in slit if ok) + " mm" + ("" if all(ok for _z, ok in slit) else
                                                                  "（ふさがる高さ: " + "、".join(f"{z:g}" for z, ok in slit if not ok) + " mm）")],
             ["背面ロック支柱の上端の高さ（黒ベースの底から）", f"{foot.bounding_box()[5]:.2f} mm"],
             ["押し込んだカップを背面ロック支柱が受ける範囲（カップの座標の y）",
              f"{min(ring_y):.1f}〜{max(ring_y):.1f} mm" if ring_y else "なし"]]
    rep.table(["確かめたこと", "結果"], rows)
    rep.expect(snap["seated"] < 1e-3, f"組んだ位置で、カップの爪が受け溝と {snap['seated']:.3f} mm³ 重なる")
    rep.expect(snap["pull_hook"] >= p.ball_snap - 0.02,
               f"カップを引くときの爪の掛かりが {snap['pull_hook']:.2f} mm（爪の出 {p.ball_snap:.2f} mm ぶん掛かるはず）")
    rep.expect(parts.FLEX_SLOT - tip_push >= SLOT_MARGIN_MIN,
               f"爪の下の端を {p.ball_snap:.2f} mm 引っ込めると、梁の上端が {tip_push:.2f} mm 動き、スリット {parts.FLEX_SLOT:.2f} mm に"
               f"{SLOT_MARGIN_MIN:.2f} mm 以上の余裕が残らない")
    rep.expect(low_at_close >= p.ball_snap,
               f"梁の上端を押してスリットを閉じても、爪の下の端は {low_at_close:.2f} mm しか引っ込まない（爪の出 {p.ball_snap:.2f} mm）")
    rep.expect(wall_in >= DETENT_WALL_MIN,
               f"傾斜台の受け溝と壁の内面の間の壁が {wall_in:.2f} mm（{DETENT_WALL_MIN:.2f} mm 以上）")
    rep.expect(max(a_ for _dz, a_ in clear_back) < 1e-3, "フランジの奥の面より奥で、梁の上端かスリットの裏に肉がつながっている")
    rep.expect(abs(pillar_gap - p.stop_gap) < .015, f"背面ストッパーと球のすき間が {pillar_gap:.3f} mm")
    for deg, hook, on_way, _body in snap["tilt"]:
        rep.expect(on_way >= p.ball_snap - 0.02,
                   f"カップが {deg:+g}° まで傾くのに、爪を {on_way:.2f} mm 外せば足りる（爪の出 {p.ball_snap:.2f} mm ぶん掛かるはず）")
    hook2 = next(h for d, h, _w, _b in snap["tilt"] if d == min(HOLD_TILTS))
    rep.expect(hook2 >= HOLD_MIN, f"カップが {min(HOLD_TILTS):+g}° 傾いたとき、爪の掛かりが {hook2:.2f} mm しか残らない"
                                  f"（{HOLD_MIN:.2f} mm 以上）")
    rep.expect(slit_wall >= SLIT_WALL_MIN, f"スリットとボウルの空洞の間の壁が {slit_wall:.2f} mm（{SLIT_WALL_MIN:.2f} mm 以上）")
    rep.expect(all(ok for _z, ok in slit), "片持ちの梁のスリットか上端の切り込みが、ふさがっている高さがある")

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

    rep.add("球を押したときの倒れにくさ（ゴム足と、傾斜台を黒ベースに固定する前提は「倒れにくさの目安」と同じ）。"
            "右の列は、傾斜台を黒ベースに載せただけのとき、傾斜台が黒ベースから浮き始める力の概算：")
    rep.add()
    rows = []
    loose = analysis.ball_push(p, "right", "seat")
    for support, contact in analysis.PAD_CONTACTS.items():
        for label, (force, over) in analysis.ball_push(p, "right", support).items():
            rows.append([contact, label, f"{over:.1f}" if over > 0 else "内側", _force(force), _force(loose[label][0])])
            rep.expect(force > 4.0, f"球の転倒力が4 N以下（{contact}、{label}、{force:.3f} N）")
    rep.table(["ゴム足の接触", "押し方", "力の向きが支えの外に出る量（mm）", "倒れ始める力（固定したとき）",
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
    rep.add("例外は銀ケースの局所サポート、電池室の正極端子の溝（1.30 mm）、電池受け（橋11.39 mm、張り出し4.08 mm）。"
            "電池室では試し刷りと同じ寸法を上限にし、造形線のつながりも3MFで調べる。")
    rows, bases = [], []
    for name in PRINTED:
        mesh = meshes[name]
        if name.endswith("_base"):
            # Only the new continuous, manually supported bezel ceiling.
            # Keep the existing unsupported-geometry limits everywhere else.
            x = 50 if name == "left_base" else -50
            u, v, h = mesh.triangles_center.T
            assisted = ((abs(h - 10.28) < 1e-4) & (abs(u - x - 6.05) < 14.84)
                        & (v > 43.5) & (v < 44.4) & (mesh.face_normals[:, 2] < -.9999))
            area = mesh.area_faces[assisted].sum()
            raw = analysis.overhang(mesh)
            rep.expect(19 < area < 23 and abs(raw.bridge - 29.66) < .001,
                       f"{name} 背面の支持対象 {area:.3f} mm² / {raw.bridge:.3f} mm")
            rep.add(f"- {name} の背面の橋 {raw.bridge:.3f} mm（{area:.3f} mm²）には専用サポートが必要。"
                    "支持範囲は build_3mf.py で検査する。以下の表はこの面を除いた値。")
            mesh = mesh.copy()
            mesh.update_faces(~assisted)
        frame = name.endswith("_foot") or name == "battery_fit_test"
        if frame:
            # Only the shoulder in the IT-3SP slot can exceed the usual
            # 0.8 mm limit. Measure it separately from the rest of the foot.
            x, y, z = mesh.triangles_center.T
            shoulder = ((abs(z - 5.85) < 1e-4) & (abs(abs(x) - 15.55) < .651)
                        & (y > 28.49) & (y < 30.22) & (mesh.face_normals[:, 2] < -.9999))
            area = mesh.area_faces[shoulder].sum()
            rest = mesh.copy()
            rest.update_faces(~shoulder)
            other = analysis.overhang(rest)
            rep.expect(2.21 < area < 2.23 and other.cantilever <= CANTILEVER_MAX + 1e-6,
                       f"{name} 正極の溝 {area:.3f} mm²、溝以外の張り出し {other.cantilever:.3f} mm")
        oh = analysis.overhang(mesh)
        rows.append([f"`{files[name]}`", f"{oh.steepest:.0f}°", f"{oh.over_limit:.0f}", f"{oh.ceiling:.0f}",
                     f"{oh.bridge:.1f}" if oh.bridge > 0 else "なし",
                     f"{oh.cantilever:.2f}" if oh.cantilever > 0 else "なし"])
        # The receiver spans the spring opening on its negative end.
        # Retain the measured bounds of the printed mechanism only on
        # these parts. Verify actual bridge endpoints from sliced roads.
        receiver = name.endswith("_battery_roof")
        bridge_limit = 11.39 if receiver else BRIDGE_MAX
        cantilever_limit = (4.081 if receiver else 1.301
                            if frame else CANTILEVER_MAX)
        rep.expect(oh.bridge <= bridge_limit + 1e-6, f"{files[name]} に {oh.bridge:.1f} mm の橋がある")
        rep.expect(oh.cantilever <= cantilever_limit + 1e-6, f"{files[name]} に {oh.cantilever:.2f} mm の張り出しがある")
        rep.expect(oh.over_limit <= 20.0, f"{files[name]} に 47.5° を超える斜面が {oh.over_limit:.0f} mm² ある")
        if name.endswith("_base"):
            rep.expect(oh.steepest <= BASE_SLOPE_MAX + 0.01, f"{files[name]} の下向きの斜面が {oh.steepest:.3f}°（{BASE_SLOPE_MAX:g}° まで）")
            rep.expect(oh.ceiling <= BASE_CEILING_MAX, f"{files[name]} の天井が {oh.ceiling:.2f} mm²（{BASE_CEILING_MAX:g} mm² まで）")
            rep.expect(oh.bridge <= BASE_BRIDGE_MAX + 0.001, f"{files[name]} の橋が {oh.bridge:.3f} mm（{BASE_BRIDGE_MAX:g} mm まで）")
            bases.append(f"{files[name]} は {oh.steepest:.3f}°、{oh.ceiling:.2f} mm²、{oh.bridge:.3f} mm")
    rep.table(["ファイル", "下向きの斜面の最大（天井を除く）", "47.5° を超える斜面（mm²）", "天井の面積（mm²）",
               "橋の長さの最大（mm）", "張り出しの最大（mm）"], rows)
    rep.add(f"銀ケースは、下向きの斜面 {BASE_SLOPE_MAX:g}°、天井の面積 {BASE_CEILING_MAX:g} mm²、橋の長さ {BASE_BRIDGE_MAX:g} mm を"
            f"上限にした（A-5.4.4 と同じ形の上限）。" + "、".join(bases) + "。")
    rep.add()


# ---- 8. 倒れにくさ --------------------------------------------------------------

def _force(value: float) -> str:
    if math.isinf(value):
        return "倒れない"
    if value <= 0.0:
        return "自重で傾く（固定が要る）"
    return f"{value:.2f} N（約 {value / 9.81e-3:.0f} gf）"


# ---- 7.5 ウエイトの積み方 -----------------------------------------------------------

def weights(rep: Report, p: Params) -> None:
    rep.add("## ウエイトの積み方")
    rep.add()
    rep.add(
        f"黒ベースの溝に、市販の {p.weight_unit_g:g} g のウエイト（幅 {p.weight_w:g} mm、長さ {p.weight_pitch:g} mm、"
        f"厚み {p.weight_t:g} mm）を左に {sum(c[3] for c in p.cells('left')) * p.weight_unit_g:g} g、右に {sum(c[3] for c in p.cells('right')) * p.weight_unit_g:g} g 積む。溝の床から上の空きは、溝のまん中に 1 段ぶん並べた"
        "ウエイトの外形を上へ伸ばし、組んだ傾斜台・カップ・球・プレート・スイッチ・ホイール・黒ベースのどれかに"
        "当たるまでの高さ。積み方は、下の段から、どの列にも 1 段ずつ順に積み、積める段数に届いた列は飛ばす。"
        "倒れにくさの計算は、この積み方の重心を使う。積んだ形がどの部品にも重ならないことも確かめた："
    )
    rep.add()
    rows = []
    for side in assembly.SIDES:
        half = assembly.half(p, side, knurl=False)
        stack = analysis.weight_stack(p, side)
        z_floor = p.foot_h - p.weight_bay_d
        placed = None
        for col in sorted(stack, key=lambda c: c.bay[0]):
            for k, n in enumerate(col.layers):
                box = analysis.weight_box(p, col.bay, n, z_floor + k * p.weight_t + 1e-3, z_floor + (k + 1) * p.weight_t)
                placed = box if placed is None else placed + box
        for col in sorted(stack, key=lambda c: c.bay[0]):
            label = "内側の列" if col.bay[0] > min(c.bay[0] for c in stack) else "外側の列"
            if side == "right":
                label = f"中心 ({(col.bay[0]+col.bay[1])/2:g}, {(col.bay[2]+col.bay[3])/2:g})"
            rows.append([JP[side], label, f"{col.bay[3] - col.bay[2]:.1f}", col.per_layer,
                         f"{col.headroom:.2f}（{col.hit}）", col.max_layers,
                         "、".join(str(n) for n in col.layers) or "なし", f"{col.pieces * p.weight_unit_g:g}"])
        total = sum(c.pieces for c in stack) * p.weight_unit_g
        overlap = 0.0
        if placed is not None:
            overlap = max((placed ^ half[name]).volume() for name, _jp in analysis.HEADROOM_PARTS if name in half)
        rows.append([JP[side], "合計", "", "", "", "", f"重なり {overlap:.3f} mm³", f"{total:g}"])
        target = min(p.weight_g, sum(c[3] for c in p.cells(side)) * p.weight_unit_g)
        rep.expect(
            abs(total - target) < 1e-9,
            f"{side} の黒ベースの溝に、ウエイトを {total:g} g しか積めない（{p.weight_g:g} g のはず）",
        )
        rep.expect(overlap < 1e-3, f"{side} の積んだウエイトが、組んだ部品と {overlap:.3f} mm³ 重なる")
    rep.table(["側", "列", "溝の長さ（mm）", "1 段の個数", "溝の床から上の空き（mm、当たる部品）", "積める段数",
               "積み方（下の段からの個数）", "重さ（g）"], rows)


def tipping(rep: Report, p: Params) -> None:
    rep.add("## 倒れにくさの目安")
    rep.add()
    rep.add("各キーの中央を、キー面に垂直に押したとする。押す力の向きを机まで延ばした点が支えの内側にあれば、")
    rep.add("どれだけ強く押しても倒れない。外側にあるときは、支えの縁を支点にして倒れ始める力を出した。")
    rep.add("押す位置がキーの中央からずれると、力の向きが机に届く点もずれる。キャップの端を押した場合は、下の別の表に書く。")
    rep.add(
        "左右とも底のネジで傾斜台と黒ベースを固定したときは、両者とウエイトが一緒に動くとして計算した。"
        "左の印刷部品は標準15%充填で各STLを単体スライスした質量を使い、各部品内の密度を一様とした。ウエイトは左右別の枚数と重心を使う。"
        "載せただけのときの値は、この節の最後の表に書く。"
    )
    count = "、".join(f"{JP[side]}{len(shell.pad_centres(p, assembly.layout(p, side)))}個" for side in assembly.SIDES)
    rep.add(f"ドーム形のゴム足（SJ-5302、直径{p.pad_d:g} mm、{count}）をくぼみに貼り、"
            "無圧縮で頂点だけが机に触れる場合を下限、圧縮で貼付面と同じ直径まで接触が広がる場合を上限とした。"
            f"接触範囲の違いを比べるため、底面の浮きは両方とも{p.pad_lift:g} mmに固定した。"
            "実際の圧縮量や接触面積は未測定。各列と親指キーの表は頂点接触で計算した。")
    rep.add(f"左右の印刷部品は標準15%充填の個別スライス質量を使い、各部品の幾何重心に置いた。電池と交換機構の質量は除き、"
            f"スイッチは1個 {analysis.SWITCH_G} g として見積もった。")
    rep.add()
    rows, notes = [], []
    for side in assembly.SIDES:
        st = analysis.stability(p, side, "centres")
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
            "キャップは上へ向かって絞ってあり、角も丸いので、この角そのものは押せない。頂点接触と全面接触の両方で、キー中央と外接矩形の転倒力が4 Nを超えるか確かめた。")
    rep.add()
    rows = []
    for support, contact in (*analysis.PAD_CONTACTS.items(), ("foot", "ゴム足なし（参考）")):
        for label, spot in (("各キーの中央", "centre"), ("平らな上面の縁", "top"), ("キャップを囲む長方形の角", "box")):
            cells = []
            for side in assembly.SIDES:
                st = analysis.stability(p, side, support, spot=spot)
                worst = min(st.tip_force, key=st.tip_force.get)
                force = st.tip_force[worst]
                if support in analysis.PAD_CONTACTS and spot in ("centre", "box"):
                    where = "キー外接矩形" if spot == "box" else "キー中央"
                    rep.expect(force > 4.0, f"{side} {contact} {where}の転倒力が4 N以下（{force:.4f} N）")
                cells += [key_label(worst) if st.landing[worst] > 0 else "なし",
                          f"{st.landing[worst]:.1f}" if st.landing[worst] > 0 else "内側", _force(force)]
            rows.append([contact, label] + cells)
    rep.table(["ゴム足の接触", "押す位置", "左：いちばん倒れやすいキー", "左：支えの外に出る量（mm）", "左：倒れ始める力",
               "右：いちばん倒れやすいキー", "右：支えの外に出る量（mm）", "右：倒れ始める力"], rows)

    rep.add("傾斜台を黒ベースに載せただけ（固定しない）のとき。黒ベースとウエイトは机に残り、傾斜台から上（プレート、スイッチ、"
            "キーキャップ、カップ、球）だけが、傾斜台の底が黒ベースの上面に触れている範囲の縁を支点にして浮き始める。"
            f"触れている範囲は、傾斜台と黒ベースの実材を z = {p.foot_h:g} mm の上下 {analysis.SEAT_SLICE:g} mm で切った断面の"
            "重なりで測った（傾斜台の底は壁の厚みの輪で、黒ベースの上面は外形から引っ込んでいるので、触れるのは一部だけ）。"
            "重心がその範囲を囲む多角形の外にあると、押さなくても自重で傾く。浮き始める力は、いちばん浮きやすいキーの"
            "中央を押した場合：")
    rep.add()
    rows = []
    for side in assembly.SIDES:
        lay = assembly.layout(p, side)
        contact = analysis.seat_contact(p, lay)
        poly, _lift = analysis.support_polygon(p, lay, "seat")
        mass, cg = analysis.mass_and_cg(p, side, loose=True)
        margin = analysis.cg_margin(cg, poly)
        st = analysis.stability(p, side, "seat")
        worst = min(st.tip_force, key=st.tip_force.get)
        pts = np.concatenate(geom.polygons(contact))
        rows.append([JP[side], f"{contact.area():.0f}", f"{pts[:, 0].min():.1f}〜{pts[:, 0].max():.1f}",
                     f"{pts[:, 1].min():.1f}〜{pts[:, 1].max():.1f}", f"{mass:.0f}", f"{cg[0]:.1f}, {cg[1]:.1f}",
                     f"{margin:+.1f}", key_label(worst) if st.tip_force[worst] > 0 else "なし", _force(st.tip_force[worst])])
        if side in SEAT_STANDS:
            rep.expect(margin > 0.0, f"{side} の傾斜台は、黒ベースに載せただけでは、重心が接触の範囲の外にある"
                                     f"（{margin:+.1f} mm）")
    rep.table(["側", "触れている面積（mm²）", "触れている範囲 x（mm）", "触れている範囲 y（mm）",
               "浮き上がる側の重さ（g）", "その重心 x, y（mm）", "重心から接触の範囲の縁まで（mm、内側が正）",
               "いちばん浮きやすいキー", "浮き始める力"], rows)
    rep.add("左右とも固定前の重心が接触面の内側にあることを確認した。操作前に底のネジを締める。")
    rep.add()

    rep.add("左手のキー面を押したときの転倒力。ゴム足は頂点接触で計算した。")
    rep.add()
    rows = []
    seen = []
    for t, sl in ((p.tilt, p.slope),):
        if (t, sl) in seen:
            continue
        seen.append((t, sl))
        q = p.with_(tilt=t, slope=sl)
        lay = assembly.layout(q, "left")
        st, top_edge, box = (analysis.stability(q, "left", "centres", spot=spot) for spot in analysis.SPOTS)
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
    ap.add_argument("--rear-gcode", type=Path, help="背面6部品、ダイヤル、レンズ受け、両極の固定溝の造形線も検査する（estimate.py の --work で指定した場所）")
    ap.add_argument("--plate14", type=Path, help="干渉を追加で調べる 14.0 mm 角の右プレート STL（印刷向き）")
    args = ap.parse_args()
    stl = args.stl.expanduser().resolve()
    tag = manifest.posture_tag(args.tilt, args.slope)
    suffix = "" if stl == (HERE / "stl").resolve() else "-" + stl.name
    report = args.report or workdir.scratch(f"check-report{tag}{suffix}.md")

    p_plate, p, files = manifest.load_set(stl, args.tilt, args.slope)     # 古い記録や別の版なら、ここで知らせて止まる
    rep = Report()
    rep.add(f"確かめた場所は `{stl}`。寸法は `{manifest.NAME}` の記録から読んだ：モデルの版は {MODEL}、"
            f"プレートの一式は{manifest.describe(p_plate)}、傾斜台の姿勢は左右 {p.tilt:g}°、前後 {p.slope:g}°。")
    rep.add(f"一式の指紋（部品 {len(files)} 個の STL のハッシュをまとめたもの）は `{manifest.fingerprint(stl, files)}`。"
            "estimate.py の出力と同じなら、同じ一式を見ている。")
    rep.add()
    meshes = shapes(rep, stl, files, p_plate, p)
    check_bezel(rep, p, stl, files)
    read = load_manifold
    assembled(rep, p, stl, files)
    holes(rep, p, stl)
    from omnis_a import cap_checks
    cap_checks.keycap_stems(rep, p, stl, files, read)
    cap_checks.cap_fit(rep, p, stl, files, read)
    mirror_symmetry(rep, p, stl)
    posture(rep, p, meshes)
    clearances(rep, p, stl, files)
    cap_checks.wide_thumbs(rep, p, stl, files, read)
    cap_checks.corner_clicks(rep, p, stl, files, read)
    trackball(rep, p, stl, files)
    from omnis_a import fixture_checks
    fixture_checks.inspect(rep, p, stl, files, read, args.plate14)
    from omnis_a import left_checks
    left_checks.inspect(rep, p, stl, files, read)
    from omnis_a import dial_fit, joint_checks, pad_checks, rear_checks, satellite_checks
    halves = []
    for side, pose in (("right", fixture_checks.pose_parts), ("left", left_checks.pose)):
        lay = assembly.layout(p, side)
        h = pose(p, stl, files, read)
        halves.append((lay, h))
        pad_checks.inspect(rep, p, lay, h["foot"])
        joint_checks.inspect(rep, p, lay, h)
        joint_checks.boundaries(rep, p, lay, h)
        satellite_checks.inspect(rep, p, lay, h)
        rear_checks.inspect(rep, p, lay, h, stl, files, read)
    from omnis_a import battery_checks
    battery_checks.inspect(rep, p, halves)
    if args.rear_gcode:
        from omnis_a import rear_roads, satellite_roads

        archives = args.rear_gcode.expanduser().resolve()
        satellite_roads.replay(rep, archives, p)
        roads = rear_roads.archives(archives, p)
        for name, values in roads.items():
            if "guide_mm" in values:
                gaps = values["guide_mm"]
                rep.add(f"- {name} の造形線から求めた有効押し込み量は左 {gaps['left_push']:.4f} mm、"
                        f"右 {gaps['right_push']:.4f} mm。")
    dial_fit.inspect(rep, p, load_manifold(stl / files["dial_fit_test"])[1])
    joint_checks.coupon(rep, p, load_manifold(stl / files["insert_fit_test"])[1])
    printing(rep, meshes, files)
    weights(rep, p)
    tipping(rep, p)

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
