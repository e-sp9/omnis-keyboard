"""形から計算で確かめること。重心と倒れにくさ、印刷の向きでの張り出し。"""

from __future__ import annotations

import math
import json
from pathlib import Path
from dataclasses import dataclass
from functools import lru_cache

import numpy as np
from manifold3d import CrossSection

from . import assembly, geom, parts, shell
from .params import Params

PLA = 1.24e-3        # g/mm³
SWITCH_G = 1.8       # Choc V2 1個のおおよその重さ
BALL_DENSITY = 1.35e-3
# 印刷物は中が粗く埋まるので、体積から出した重さより軽い。BambuStudio の見積もり
# （0.20mm Standard、圧入部品と左エンコーダー押さえは壁5本、充填15%）と体積の比から決めた。
FILL = {"plate": 0.67, "base": 0.83, "foot": 0.83}
# Normalize the printed parts to solid PLA. The loose keys are counted separately.
RIGHT_FILL = {
    "plate": 0.8495711,
    "base": 0.8793138,
    "foot": 0.6569467,
    "ball_cup": 0.6859185,
    "main_pcb": 0.9817748,
    "ball_pcb": 1.0740753,
    "rear_pcb": 0.9181720,
    "battery": 0.3541564,
    "sensor_chip": 0.9326461
}

# [grams, volume in mm³] from the standard 0.20 mm / 15% individual-part slices.
LEFT_PRINT_MASSES = json.loads(Path(__file__).with_name("left_print_masses.json").read_text())
LEFT_STL = {"plate": "left_plate", "base": "left_base", "foot": "left_foot", "wheel": "left_wheel",
            "main_pcb": "left_main_pcb_mock", "corner_module": "left_corner_module",
            "corner_pcb": "left_corner_pcb_mock", "encoder": "left_encoder_mock", "saddle": "left_encoder_retainer",
            "clamps": "left_corner_clamp", "washer": "left_corner_washer", "rear_pcb": "rear_usb_pcb_mock",
            "battery": "right_aa_mock", "click_caps": "keycap_space", "voice_cap": "keycap_voice"}


def centroid(manifold) -> tuple[np.ndarray, float]:
    """重心と体積。"""
    mesh = manifold.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    vol = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    return ((a + b + c) / 4.0 * vol[:, None]).sum(0) / vol.sum(), float(vol.sum())


# ---- 倒れにくさ -----------------------------------------------------------------

PAD_CONTACTS = {"centres": "頂点接触（下限）", "pads": "全面接触（上限）"}
SUPPORTS = ("pads", "centres", "foot")
SPOTS = ("centre", "top", "box")


def hull(points: np.ndarray) -> np.ndarray:
    """点の集まりを囲む凸多角形（反時計回り）。"""
    pts = sorted(map(tuple, np.round(points, 9)))

    def half(seq):
        out: list = []
        for q in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (q[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (q[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(q)
        return out[:-1]

    return np.array(half(pts) + half(reversed(pts)), dtype=float)


def support_polygon(p: Params, lay, support: str = "pads") -> tuple[np.ndarray, float]:
    """机に触れている範囲を囲む多角形と、ケースが机から浮く高さ。

    pads     ドームが圧縮され、貼付面と同じ直径で机に触れると仮定した上限
    centres  無圧縮のドームの頂点だけで机に触れると仮定した下限
    foot     ゴム足を貼らず、底の台をじかに机に置いたとき。支点は台の縁
    seat     傾斜台を黒ベースに載せただけのとき、傾斜台の底の実材が黒ベースの上面に触れている範囲
             （seat_contact）。支点はその縁で、高さは黒ベースの上面（戻す「浮く高さ」は負）
    """
    if support == "seat":
        polys = geom.polygons(seat_contact(p, lay))
        if not polys:
            raise ValueError(f"{lay.side} の傾斜台の底が、黒ベースの上面に触れていません")
        return hull(np.concatenate(polys)), -p.foot_h
    from .slide import DROP
    if support == "foot":
        return hull(geom.polygons(shell.foot_outline(p, lay))[0]), DROP
    centres = np.array(shell.pad_centres(p, lay))
    if support == "centres":
        return hull(centres), p.pad_lift + DROP
    if support != "pads":
        raise ValueError(support)
    ring = np.array([[math.cos(a), math.sin(a)] for a in np.linspace(0.0, 2.0 * math.pi, 48, endpoint=False)])
    return hull(np.concatenate([c + p.pad_d / 2.0 * ring for c in centres])), p.pad_lift + DROP


@dataclass(frozen=True)
class Stability:
    mass: float                 # g
    cg: np.ndarray              # 机の座標（ケースの底から測った高さ）
    foot_x: tuple[float, float]  # 机に触れている範囲の、外側の端と内側の端
    tip_force: dict             # キーの名前 -> 倒れ始める力（N）。inf は倒れない
    landing: dict               # キーの名前 -> 押す力の向きが机に届く点が、支えの外に出る量（mm）


def mass_and_cg(p: Params, side: str, loose: bool = False) -> tuple[float, np.ndarray]:
    """片手ぶんの重さ（g）と重心（机の座標）。

    loose = True は、傾斜台を黒ベースに載せただけ（固定しない）とき、黒ベースから浮き上がる側の重さ。
    黒ベースと、黒ベースの溝に入れたウエイトを除く。
    """
    lay = assembly.layout(p, side)
    half = assembly.half(p, side, knurl=False)
    items = []
    for name, density in (("plate", PLA * FILL["plate"]), ("base", PLA * FILL["base"]),
                          ("foot", PLA * FILL["foot"]), ("ball_cup", PLA), ("caps", PLA),
                          ("voice_cap", PLA), ("wheel", PLA), ("ball", BALL_DENSITY),
                          ("main_pcb", PLA), ("ball_pcb", PLA), ("rear_pcb", PLA),
                          ("corner_module", PLA), ("click_caps", PLA), ("corner_pcb", PLA), ("clamps", PLA),
                          ("encoder", PLA), ("saddle", PLA), ("washer", PLA), ("battery", PLA * FILL["foot"]), ("sensor_chip", PLA)):
        if name == "caps":
            for key in lay.keys:
                m = shell.to_world(p, lay, parts.place_on_key(p, key, parts.keycap(p, key)))
                c, vol = centroid(m)
                grams, nominal = LEFT_PRINT_MASSES["keycap_enter" if key.name in ("space", "enter") else "keycap_1u"]
                items.append((grams * vol / nominal, c))
            continue
        if name in half and not (loose and name in ("foot", "ball_pcb", "rear_pcb", "battery", "sensor_chip")):
            c, vol = centroid(half[name])
            if side == "right" and name in RIGHT_FILL:
                density = PLA * RIGHT_FILL[name]
            if side == "left":
                grams, nominal = LEFT_PRINT_MASSES[LEFT_STL[name]]
                density = grams / nominal
            if name == "foot":
                # S prototype, standalone A1 mini slices with concentric top.
                from . import slide
                items.append((slide.FOOT_GRAMS[side], c))
                door_cg, _ = centroid(slide.lid())
                items.append((2.58, door_cg + [*p.aa_xy, slide.REST - slide.DROP]))
                for station in slide.PINS:
                    centre, _ = centroid(slide.pin(p, station))
                    items.append((.20, centre))
                centre, _ = centroid(slide.threshold(p))
                items.append((.26, centre))
            else:
                items.append((vol * density, c))
    from . import fasteners, rear
    if not loose:
        slider = geom.move(rear.slider().translate((p.switch_x, 0, 0)), *fasteners.rear_frame(p, lay))
        c, vol = centroid(slider)
        grams, nominal = LEFT_PRINT_MASSES["rear_switch_slider"]
        items.append((grams * vol / nominal, c))
    register=shell.to_world(p,lay,fasteners.keys_in_place(p,fasteners.key_blank(p)))
    c,vol=centroid(register)
    gram,nominal=LEFT_PRINT_MASSES["plate_key"]
    items.append((gram*vol/nominal,c))
    if "corner_switch" in half:
        from . import left_corner
        c, _ = centroid(half["corner_switch"])
        items.append((len(left_corner.keys(p)) * SWITCH_G, c))
    c, _ = centroid(half["switch_upper"])
    items.append((SWITCH_G * len(lay.keys), c))
    if getattr(p, "weight_g", 0.0) > 0.0 and not loose:
        stack = weight_stack(p, side)
        items.append((sum(col.pieces for col in stack) * p.weight_unit_g, weight_centroid(p, side)))
    mass = sum(m for m, _ in items)
    return mass, sum(m * c for m, c in items) / mass


# ---- ウエイトの積み方 -------------------------------------------------------------

@dataclass(frozen=True)
class WeightColumn:
    bay: tuple                  # 溝 (x0, x1, y0, y1)
    per_layer: int              # 1 段に並ぶ個数
    headroom: float             # 溝の床から、組んだ部品に当たるまでの高さ（mm）
    hit: str                    # 当たる部品
    max_layers: int             # 積める段数
    layers: tuple[int, ...]     # 使う段ごとの個数（下から）

    @property
    def pieces(self) -> int:
        return sum(self.layers)


HEADROOM_PARTS = (("ball_cup", "カップ"), ("ball", "球"), ("base", "傾斜台"), ("plate", "プレート"),
                  ("switch_lower", "スイッチ"), ("switch_pins", "スイッチの端子"), ("switch_leg", "スイッチの脚"),
                  ("wheel", "ホイール"), ("foot", "黒ベース"), ("main_pcb", "仮メイン基板"),
                  ("ball_pcb", "仮トラボ基板"), ("sockets", "ソケット"), ("battery", "単三ゲージ"),
                  ("corner_module", "モジュール"), ("encoder", "エンコーダー"), ("corner_sockets", "コーナーソケット"),
                  ("corner_pcb", "コーナー基板"), ("rear_pcb", "背面基板"), ("clamps", "窓枠押さえ"), ("sensor_chip", "センサー外形"))


def weight_box(p: Params, bay: tuple, count: int, z0: float, z1: float):
    """溝の中に count 個並べたウエイトの外形（幅 weight_w を溝のまん中に、長さ方向も溝のまん中に）。"""
    x0, x1, y0, y1 = bay
    xm, ym = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    if x1-x0 < p.weight_w:
        return geom.box(xm-p.weight_pitch/2, xm+p.weight_pitch/2, ym-p.weight_w/2, ym+p.weight_w/2, z0, z1)
    half_l = count * p.weight_pitch / 2.0
    return geom.box(xm - p.weight_w / 2.0, xm + p.weight_w / 2.0, ym - half_l, ym + half_l, z0, z1)


@lru_cache(maxsize=8)
def weight_stack(p: Params, side: str) -> tuple[WeightColumn, ...]:
    """weight_g のウエイトを、黒ベースの溝に積む積み方。

    列ごとに、1 段に並ぶ個数（溝の長さ ÷ weight_pitch）と、溝の床から上の空き（組んだ傾斜台・カップ・球・
    プレート・スイッチなどに当たるまで）を測り、積める段数を出す。下の段から、どの列にも 1 段ずつ順に
    積み、積める段数に届いた列は飛ばす。積みきれなければ、積めた分だけを返す。
    """
    lay = assembly.layout(p, side)
    half = assembly.half(p, side, knurl=False)
    z_floor = p.foot_h - p.weight_bay_d
    cols = []
    bays = shell.weight_bays(p, lay)

    for index, bay in enumerate(bays):
        per_layer = int((bay[3] - bay[2]+1e-6) / p.weight_pitch)
        lo, hi = 0.0, 80.0
        for _ in range(30):
            mid = (lo + hi) / 2.0
            box = weight_box(p, bay, per_layer, z_floor + 1e-3, z_floor + mid)
            if any((box ^ half[name]).volume() > 1e-6 for name, _jp in HEADROOM_PARTS if name in half):
                hi = mid
            else:
                lo = mid
        probe = weight_box(p, bay, per_layer, z_floor + 1e-3, z_floor + hi + 0.05)
        hit = next((jp for name, jp in HEADROOM_PARTS if name in half and (probe ^ half[name]).volume() > 1e-6), "なし")
        cap = int(lo / p.weight_t + 1e-9)
        if lay.has_corner:
            cap = min(cap, p.cells(side)[index][3])
        cols.append([bay, per_layer, lo, hit, cap, []])
    left = round(p.weight_g / p.weight_unit_g)
    level = 0
    while left > 0 and any(level < c[4] for c in cols):
        for c in cols:
            if left > 0 and level < c[4]:
                n = min(c[1], left)
                c[5].append(n)
                left -= n
        level += 1
    return tuple(WeightColumn(c[0], c[1], c[2], c[3], c[4], tuple(c[5])) for c in cols)


def weight_centroid(p: Params, side: str) -> np.ndarray:
    """weight_stack の積み方で積んだウエイトの重心（机の座標）。"""
    z_floor = p.foot_h - p.weight_bay_d
    total, moment = 0.0, np.zeros(3)
    for col in weight_stack(p, side):
        x0, x1, y0, y1 = col.bay
        for k, n in enumerate(col.layers):
            c = np.array([(x0 + x1) / 2.0, (y0 + y1) / 2.0, z_floor + (k + 0.5) * p.weight_t])
            total += n
            moment += n * c
    if total == 0:
        raise ValueError("ウエイトを 1 個も積めません")
    return moment / total


# ---- 傾斜台を黒ベースに載せただけのときの接触 ------------------------------------------

SEAT_SLICE = 1e-3    # 傾斜台の底と黒ベースの上面の接触を、z = foot_h の上下この量で切った断面の重なりで測る


def seat_contact(p: Params, lay) -> CrossSection:
    """傾斜台を黒ベースに載せたとき、傾斜台の底の実材と、黒ベースの上面が触れる範囲（机の上から見た形）。

    傾斜台の底は壁の厚みの輪（中は空洞）で、黒ベースの上面は外形から foot_inset と C 面のぶん内側にある。
    どちらも実材の断面で重ねる（中実の外形で重ねると、空洞の上まで接触があることになる）。
    """
    base = assembly.base_world(p, lay.side)
    foot = assembly.foot_world(p, lay.side)
    return base.slice(p.foot_h + SEAT_SLICE) ^ foot.slice(p.foot_h - SEAT_SLICE)


def cg_margin(cg: np.ndarray, ground_poly: np.ndarray) -> float:
    """重心を真下へ下ろした点から、支えの多角形のいちばん近い縁までの距離（内側を正、外側を負）。"""
    worst = math.inf
    for i in range(len(ground_poly)):
        a, b = ground_poly[i], ground_poly[(i + 1) % len(ground_poly)]
        edge = b - a
        out = np.array([edge[1], -edge[0]]) / np.linalg.norm(edge)
        worst = min(worst, -float((cg[:2] - a) @ out))
    return worst


def tip_force(point, push, mass: float, cg: np.ndarray, ground_poly: np.ndarray, lift: float) -> tuple[float, float]:
    """point を push の向きに押したときに倒れ始める力（N）と、力の向きが支えの外に出る量（mm）。

    支持多角形の各辺に対して重力と押す力の三次元モーメントを求め、最初に釣り合う力を返す。
    すべての辺で押す力が姿勢を安定させる場合は (inf, 0) を返す。
    重心が支えの外にあるときは、押さなくても傾くので (0, 0) を返す。
    """
    directions = np.atleast_2d(np.asarray(push, dtype=float))
    forces, arms, idx = edge_moments(point, directions, mass, cg, ground_poly, lift)
    force = float(forces[0, idx[0]])
    arm = float(arms[0, idx[0]])
    # Preserve the legacy projected distance for downward pushes.
    beyond = arm / -directions[0, 2] if directions[0, 2] < -1e-9 else arm
    return force, max(0.0, beyond) if np.isfinite(force) else 0.0


def edge_moments(point, directions, mass, cg, polygon, lift):
    """The 3-D moment about each CCW support edge, positive when the load lifts the opposite feet."""
    point = np.asarray(point)
    directions = np.atleast_2d(directions)
    edge = np.roll(polygon, -1, axis=0) - polygon
    normals = edge[:, [1, 0]] * [1, -1] / np.linalg.norm(edge, axis=1)[:, None]
    weight_arms = np.sum((polygon - cg[:2]) * normals, axis=1)
    point_arms = np.sum((point[:2] - polygon) * normals, axis=1)
    arms = (point[2] + lift) * (directions[:, :2] @ normals.T) - directions[:, 2, None] * point_arms
    forces = np.divide(mass * 9.81e-3 * weight_arms, arms, out=np.full_like(arms, np.inf), where=arms > 1e-9)
    if min(weight_arms) < 0:
        forces[:] = 0
    return forces, arms, np.argmin(forces, axis=1)


def min_tip(point, directions, mass, cg, polygon, lift):
    return float(np.min(edge_moments(point, directions, mass, cg, polygon, lift)[0]))


BALL_PUSHES = (("ファセットの法線に沿って球の頂点を押し込む", "normal"),
               ("球のいちばん上を真下へ押す", "down"),
               ("球の頂点を、ファセット面内で下へ転がす向きに押す", "slide"))


def ball_push(p: Params, side: str, support: str = "pads") -> dict:
    """右手の球を押したときの倒れにくさ。押し方の名前 -> (倒れ始める力 N, 支えの外に出る量 mm)。

    support = "seat" は、傾斜台を黒ベースに載せただけのとき（黒ベースとウエイトは動かない）。
    """
    lay = assembly.layout(p, side)
    if not lay.has_side_ball:
        return {}
    mass, cg = mass_and_cg(p, side, loose=support == "seat")
    ground_poly, lift = support_polygon(p, lay, support)
    rot_cup, _origin = shell.ball_cup_frame(p, lay)
    c = shell.ball_centre(p)
    r = p.ball_d / 2.0
    n_f = shell.facet_normal(p, lay)
    down_in_plane = -rot_cup[:, 1]
    loads = {"normal": (c + r * n_f, -n_f),
             "down": (c + np.array([0.0, 0.0, r]), np.array([0.0, 0.0, -1.0])),
             "slide": (c + r * n_f, down_in_plane)}
    return {label: tip_force(*loads[key], mass, cg, ground_poly, lift) for label, key in BALL_PUSHES}


def stability(p: Params, side: str, support: str = "pads", spot: str = "centre") -> Stability:
    """キーを、キー面に垂直に押したときの倒れにくさ。

    押す力の向きを机まで延ばした点が支えの内側なら、どれだけ強く押しても倒れない。
    外側なら、支えの縁を支点にして、力のモーメントが自重のモーメントを超えると倒れ始める。
    ゴム足を貼るとケースがくぼみからの突出分だけ浮き、力の向きが机に届く点はさらに内側へずれる。

    押す位置は spot で選ぶ。どれも、候補のうち、いちばん倒れやすい所を取る。
    "centre"  各キーの中央
    "top"     印刷用のキャップの平らな上面の縁（各辺のまん中と、丸めた四隅）。指で押せる範囲の端
    "box"     キャップを囲む長方形の四隅と各辺のまん中。丸みのあるキャップでは押せない角まで含む、
              下限の見積もり
    """
    if spot not in SPOTS:
        raise ValueError(spot)
    lay = assembly.layout(p, side)
    mass, cg = mass_and_cg(p, side, loose=support == "seat")

    ground_poly, lift = support_polygon(p, lay, support)
    rot, trans = shell.frame(p, lay)
    push = rot @ np.array([0.0, 0.0, -1.0])
    tip, landing = {}, {}
    for key in lay.keys:
        _z0, z1 = parts.cap_heights(p, key)
        if spot == "centre":
            offsets = [(0.0, 0.0)]
        elif spot == "box":
            offsets = [(i * key.cap_w / 2.0, j * key.cap_d / 2.0) for i in (-1, 0, 1) for j in (-1, 0, 1) if (i, j) != (0, 0)]
        else:
            half_w, half_d, r = parts.cap_flat(p, key)
            corner = r - r / math.sqrt(2.0)                  # 丸めた角が、とがった角から引っ込む量
            offsets = [(i * half_w, 0.0) for i in (-1, 1)] + [(0.0, j * half_d) for j in (-1, 1)]
            offsets += [(i * (half_w - corner), j * (half_d - corner)) for i in (-1, 1) for j in (-1, 1)]
        best, beyond = math.inf, 0.0
        for du, dv in offsets:
            du, dv, _ = geom.rot_z(key.rot) @ np.array([du, dv, 0.0])
            point = rot @ np.array([key.u + du, key.v + dv, z1 - key.sink]) + trans
            force, over = tip_force(point, push, mass, cg, ground_poly, lift)
            if force < best:
                best, beyond = force, over
        tip[key.name] = best
        landing[key.name] = beyond
    return Stability(mass, cg, (float(ground_poly[:, 0].min()), float(ground_poly[:, 0].max())), tip, landing)


# ---- 張り出し -------------------------------------------------------------------

@dataclass(frozen=True)
class Overhang:
    steepest: float        # 下を向いた斜面の、垂直からの角度の最大（度）。天井は含めない
    over_limit: float      # limit を超える斜面の面積（mm²）。天井は含めない
    ceiling: float         # 天井（85° 以上）の面積（mm²）
    bridge: float          # 両端に支えのある天井で、支えから支えまでの間隔の最大（mm）
    cantilever: float      # 片側にしか支えのない天井で、支えからの張り出しの最大（mm）


def _span(tris: np.ndarray, seg_a: np.ndarray, seg_b: np.ndarray, held: np.ndarray) -> tuple[float, float]:
    """天井ひとつぶんの、橋の長さと張り出し。

    tris は天井の三角形（上から見た頂点）、seg_a と seg_b は天井の縁の線分の両端、
    held は、その線分の下に壁があって支えになるかどうか。
    三角形の中心を通る直線を、向きを変えながら引く。両側とも支えのある縁に届く向きが
    あれば、そこは橋として渡せる。その点での橋の長さは、届く向きのうちいちばん短い長さ。
    どの向きでも片側が支えのない縁に出るなら、そこは張り出しで、支えのある縁までの距離を測る。
    """
    if not held.any():
        return 0.0, math.inf           # どこにも支えがない
    edge = seg_b - seg_a
    # 5° 刻みの向きと、縁に平行な向き
    along = np.degrees(np.arctan2(edge[:, 1], edge[:, 0])) % 180.0
    angles = np.radians(np.unique(np.round(np.concatenate([np.arange(0.0, 180.0, 5.0), along]) * 2.0) / 2.0))
    dirs = np.stack([np.cos(angles), np.sin(angles)], axis=1)

    def reach(pts: np.ndarray) -> float:
        """点の集まりから、支えのある縁までの距離の最大。"""
        a, e = seg_a[held], edge[held]
        t = np.einsum("pki,ki->pk", pts[:, None, :] - a[None], e) / np.einsum("ki,ki->k", e, e)
        near = a[None] + np.clip(t, 0.0, 1.0)[..., None] * e[None]
        return float(np.linalg.norm(pts[:, None, :] - near, axis=2).min(axis=1).max())

    bridge = cantilever = 0.0
    for corners in tris:
        pt = corners.mean(axis=0)
        rel = seg_a - pt
        best = math.inf
        for d in dirs:
            denom = d[0] * edge[:, 1] - d[1] * edge[:, 0]
            ok = np.abs(denom) > 1e-12
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (rel[:, 0] * edge[:, 1] - rel[:, 1] * edge[:, 0]) / denom     # 直線に沿った位置
                s = (rel[:, 0] * d[1] - rel[:, 1] * d[0]) / denom                 # 線分の中での位置
            hit = ok & (s >= -1e-9) & (s <= 1.0 + 1e-9)
            fwd, back = hit & (t > 1e-9), hit & (t < -1e-9)
            if not fwd.any() or not back.any():
                continue
            t_f = np.where(fwd, t, np.inf)
            t_b = np.where(back, -t, np.inf)
            i, j = int(t_f.argmin()), int(t_b.argmin())
            # 同じ距離に支えのない縁もあれば（角を通る直線）、支えがないものとして扱う
            free_f = fwd & ~held & (t_f <= t_f[i] + 1e-6)
            free_b = back & ~held & (t_b <= t_b[j] + 1e-6)
            if held[i] and held[j] and not free_f.any() and not free_b.any():
                best = min(best, float(t_f[i] + t_b[j]))
        if math.isfinite(best):
            bridge = max(bridge, best)
        else:
            # 張り出しがいちばん大きくなるのは縁の上なので、三角形の頂点でも測る
            cantilever = max(cantilever, reach(np.vstack([corners, pt[None]])))
    return bridge, cantilever


def overhang(mesh, limit: float = 47.5, min_area: float = 0.02) -> Overhang:
    """印刷する向きのメッシュ（trimesh）で、下に支えがない面を調べる。

    天井（ほぼ水平で下を向いた面）は、ひとつながりの面ごとに縁を調べる。縁の先の面が下へ
    続いていれば、そこには下から立ち上がる壁があり、天井の支えになる。上へ続いていれば、
    天井はそこで終わっていて支えがない。
    """
    normals = mesh.face_normals
    areas = mesh.area_faces
    tri = mesh.triangles
    z_min = float(mesh.bounds[0][2])
    on_bed = tri[:, :, 2].max(axis=1) < z_min + 0.01
    down = (-normals[:, 2]).clip(0.0, 1.0)
    angle = np.degrees(np.arcsin(down))
    faces = (~on_bed) & (areas > min_area) & (angle > 0.5)
    slope_all = faces & (angle < 85.0)
    steepest = float(angle[slope_all].max()) if slope_all.any() else 0.0
    slope = slope_all & (angle > limit)
    roof = (~on_bed) & (angle >= 85.0)

    bridge = cantilever = 0.0
    if roof.any():
        idx = np.flatnonzero(roof)
        parent = {int(i): int(i) for i in idx}

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i

        for a, b in mesh.face_adjacency:
            a, b = int(a), int(b)
            if a in parent and b in parent:
                parent[find(a)] = find(b)
        groups: dict[int, list[int]] = {}
        for i in parent:
            groups.setdefault(find(i), []).append(i)

        # 縁の先の面を引けるよう、辺 -> その辺を持つ面 の表を作る
        owners: dict[tuple[int, int], list[int]] = {}
        for fi, face in enumerate(mesh.faces):
            for k in range(3):
                e = (int(face[k]), int(face[(k + 1) % 3]))
                owners.setdefault((min(e), max(e)), []).append(fi)

        verts = mesh.vertices
        for members in groups.values():
            if float(areas[members].sum()) < 0.5:
                continue
            inside = set(members)
            seg_a, seg_b, held = [], [], []
            for fi in members:
                face = mesh.faces[fi]
                for k in range(3):
                    e = (int(face[k]), int(face[(k + 1) % 3]))
                    others = [o for o in owners[(min(e), max(e))] if o not in inside]
                    if not others:
                        continue
                    third = [int(v) for v in mesh.faces[others[0]] if int(v) not in e][0]
                    z_edge = min(verts[e[0]][2], verts[e[1]][2])
                    seg_a.append(verts[e[0]][:2])
                    seg_b.append(verts[e[1]][:2])
                    held.append(bool(verts[third][2] < z_edge - 1e-6))
            if not seg_a:
                continue
            b, c = _span(tri[members][:, :, :2], np.array(seg_a), np.array(seg_b), np.array(held))
            bridge, cantilever = max(bridge, b), max(cantilever, c)
    return Overhang(steepest, float(areas[slope].sum()), float(areas[roof].sum()), bridge, cantilever)
