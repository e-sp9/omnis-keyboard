"""銀ケースと黒ベースが1つの多面体に見えるかを、2つのSTLから測る。

合わせ目に上を向いた棚がないこと、合わせ目の上下で面の傾きがそろうこと、机ぎわが最大幅より
引っ込むことの3つを、輪郭の辺ごとに確かめる。右手のSTLは鏡映を戻した机座標で渡す。
"""

import math

import numpy as np
from manifold3d import CrossSection

from . import geom

OVERHANG = 45.0     # 支えなしで印刷できる傾き（鉛直から、度）
SAME_PLANE = 0.10   # 合わせ目の上下を同じ平面とみなす傾きの差（度）
MIN_TUCK = 1.5      # 机ぎわを、真上から見た外形より引っ込める量の下限（mm）
SHELF = 1e-3        # 上から見える棚の面積の上限。STLの丸めぶん（mm²）
SKIN = 0.01         # 合わせ目のすぐ上とすぐ下で切る高さ（mm）


def outline(solid, z) -> np.ndarray:
    """高さ z の断面を囲む凸多角形。まっすぐ続く辺は1本にまとめる。"""
    points = np.concatenate(geom.polygons(solid.slice(z)))
    return geom.polygons(CrossSection.hull_points(points).simplify(geom.TINY))[0]


def reach(solid, z, flat) -> float:
    return float(max((loop @ flat).max() for loop in geom.polygons(solid.slice(z))))


def lean(solid, flat, low, high) -> float:
    """low から high までの間で、向き flat の外面が鉛直から外へ開く角度（度）。"""
    return math.degrees(math.atan2(reach(solid, high, flat) - reach(solid, low, flat), high - low))


def shelf(base, foot, p) -> float:
    """真上から見て、合わせ目より下の黒ベースが上側の外形からはみ出す面積（mm²）。"""
    slab = foot.trim_by_plane((0, 0, -1), -p.foot_h)
    cover = geom.section(outline(base, p.foot_h + SKIN)) + foot.slice(p.foot_h + SKIN)
    return (slab.project() - cover).area()


def measure(base, foot, p) -> list[dict]:
    """銀ケースの下端の辺ごとの値。長さ1 mm未満の辺は、角を丸める面なので除く。"""
    ring = outline(base, p.foot_h + SKIN)
    shadow = base.project() + foot.project()
    ends = np.roll(ring, -1, axis=0)
    rows = []
    for a, b in zip(ring, ends):
        edge = b - a
        length = float(np.linalg.norm(edge))
        if length < 1.0:
            continue
        flat = np.array([edge[1], -edge[0]]) / length
        above = lean(base, flat, p.foot_h + SKIN, p.foot_h + 0.81)
        below = lean(foot, flat, 0.9, p.foot_h - 0.1)
        rows.append({
            "yaw": math.degrees(math.atan2(flat[1], flat[0])), "length": length, "above": above, "below": below,
            "reveal": reach(base, p.foot_h + SKIN, flat) - reach(foot, p.foot_h - SKIN, flat),
            "tuck": float(max((loop @ flat).max() for loop in geom.polygons(shadow))) - reach(foot, SKIN, flat),
        })
    return rows


def inspect(rep, p, side, base, foot) -> None:
    exposed = shelf(base, foot, p)
    rows = measure(base, foot, p)
    rep.add(f"## {side} 銀ケースと黒ベースのつながり")
    rep.add()
    rep.add("銀ケースの下端の辺ごとに、合わせ目の上0.8 mmと、合わせ目から机ぎわまでの外面の傾きを2つのSTLから測った。"
            "傾きは鉛直からの角度で、正は下へ行くほど奥へ入る向き。引っ込みは、真上から見た外形と机ぎわの差。")
    rep.add(f"真上から見て、黒ベースが上側の外形からはみ出す面積は {exposed:.4f} mm²。")
    rep.add()
    rep.table(["向き", "辺の長さ（mm）", "合わせ目の上の傾き", "合わせ目の下の傾き", "合わせ目での控え（mm）",
               "机ぎわの引っ込み（mm）"],
              [[f"{r['yaw']:.1f}°", f"{r['length']:.1f}", f"{r['above']:.2f}°", f"{r['below']:.2f}°",
                f"{r['reveal']:.3f}", f"{r['tuck']:.2f}"] for r in rows])
    rep.expect(exposed < SHELF, f"{side} 黒ベースの棚が上から {exposed:.4f} mm² 見える")
    rep.expect(len(rows) >= 8, f"{side} 合わせ目の辺が{len(rows)}本しかない")
    for r in rows:
        label = f"{side} 合わせ目 {r['yaw']:.1f}° の辺"
        want = r["above"] if r["above"] > 1.0 else p.keel_deg
        rep.expect(abs(r["below"] - want) < SAME_PLANE,
                   f"{label}：黒ベースの傾き {r['below']:.2f}°（{want:.2f}° のはず）")
        rep.expect(max(r["above"], r["below"]) <= OVERHANG, f"{label}：張り出しが45°を超える")
        rep.expect(abs(r["reveal"] - p.seam_reveal) < 0.02,
                   f"{label}：控えが {r['reveal']:.3f} mm（設計値 {p.seam_reveal:.2f}）")
        rep.expect(r["tuck"] >= MIN_TUCK, f"{label}：机ぎわの引っ込みが {r['tuck']:.2f} mm しかない")
