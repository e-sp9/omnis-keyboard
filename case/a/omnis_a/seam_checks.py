"""銀ケースと黒ベースが1つの多面体に見えるかを、2つのSTLから測る。

銀ケースの下端の辺ごとに、次の4つを確かめる。
- 合わせ目の上下で、外面の傾きが符号まで含めて一致する。
- 黒ベースのどの高さも、銀ケースの面を下へ延ばした平面より合わせ目の控えだけ内側にある。
- 内へすぼまる面は机まで1枚で続く。垂直か、下へ開く面は、足もとで内へ折れる。
- 机ぎわが最大幅より引っ込む。
さらに、銀ケースの外へ出る上向きの棚がないことを面の向きから確かめる。右手のSTLは鏡映を戻した机座標で渡す。
"""

import math

import numpy as np
from manifold3d import CrossSection, FillRule

from . import geom

SAME_PLANE = 0.10           # 合わせ目の上下を同じ平面とみなす傾きの差（度）
INWARD = 1.0                # これより内へすぼまる面は、折らずに机まで下ろす（度）
FOLD = (30.0, 45.0)         # 足もとの折り返しの傾き。上限は支えなしで印刷できる角度（鉛直から、度）
MIN_TUCK = 1.5              # 机ぎわを、真上から見た外形より引っ込める量の下限（mm）
LEDGE = 30.0                # 鉛直からこれより寝た上向きの面を棚とみなす（度）
SHELF = 1e-3                # 上から見える棚の面積の上限。STLの丸めぶん（mm²）
SKIN = 0.01                 # 合わせ目のすぐ上とすぐ下で切る高さ（mm）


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
    """銀ケースの下端の外へ出た、黒ベースの上向きの棚の面積（mm²）。"""
    mesh = foot.to_mesh()
    tri = np.asarray(mesh.vert_properties, dtype=float)[:, :3][np.asarray(mesh.tri_verts)]
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    size = np.linalg.norm(normal, axis=1)
    flat = (normal[:, 2] > math.sin(math.radians(LEDGE)) * size) & (tri[:, :, 2].max(axis=1) < p.foot_h + geom.TINY)
    top = CrossSection([t[:, :2] for t in tri[flat]], FillRule.Positive)
    return (top - geom.section(outline(base, p.foot_h + SKIN))).area()


def measure(base, foot, p) -> list[dict]:
    """銀ケースの下端の辺ごとの値。長さ1 mm未満の辺は、角を丸める面なので除く。"""
    ring = outline(base, p.foot_h + SKIN)
    shadow = np.concatenate(geom.polygons(base.project() + foot.project()))
    below = foot.trim_by_plane((0, 0, -1), SKIN - p.foot_h).to_mesh()
    skin = np.asarray(below.vert_properties, dtype=float)[:, :3]
    ground = skin[skin[:, 2] < geom.TINY, :2]
    ends = np.roll(ring, -1, axis=0)
    rows = []
    for a, b in zip(ring, ends):
        edge = b - a
        length = float(np.linalg.norm(edge))
        if length < 1.0:
            continue
        flat = np.array([edge[1], -edge[0]]) / length
        above = lean(base, flat, p.foot_h + SKIN, p.foot_h + 0.81)
        seam = reach(base, p.foot_h + SKIN, flat)
        inward = above > INWARD
        # 銀ケースの面を下へ延ばした平面からの控え。黒ベースの全高でいちばん外へ出た所を測る。
        face = seam + (skin[:, 2] - p.foot_h - SKIN) * math.tan(math.radians(above))
        rows.append({
            "yaw": math.degrees(math.atan2(flat[1], flat[0])), "length": length, "above": above,
            "below": lean(foot, flat, SKIN if inward else p.keel_z + 0.1, p.foot_h - 0.1),
            "fold": None if inward else lean(foot, flat, SKIN, p.keel_z - 0.1),
            "reveal": seam - reach(foot, p.foot_h - SKIN, flat),
            "behind": float((face - skin[:, :2] @ flat).min()),
            "tuck": float((shadow @ flat).max()) - float((ground @ flat).max()),
        })
    return rows


def inspect(rep, p, side, base, foot) -> None:
    exposed = shelf(base, foot, p)
    rows = measure(base, foot, p)
    slope = (foot.trim_by_plane((0, 0, -1), -p.foot_h).project()
             - geom.section(outline(base, p.foot_h + SKIN))).area()
    rep.add(f"## {side} 銀ケースと黒ベースのつながり")
    rep.add()
    rep.add("銀ケースの下端の辺ごとに、合わせ目の上0.8 mmと、合わせ目から下の外面の傾きを2つのSTLから測った。"
            "傾きは鉛直からの角度で、正は下へ行くほど奥へ入る向き。面からの控えは、銀ケースの面を机まで延ばした平面と"
            "黒ベースのすき間が全高でいちばん狭い所の値。引っ込みは、真上から見た外形と机ぎわの差。")
    rep.add(f"真上から見て、銀ケースの下端の外へ出る黒ベースの棚（鉛直から{LEDGE:g}°を超えて寝た上向きの面）は "
            f"{exposed:.4f} mm²。下へ開く壁をそのまま延ばした斜面は、同じ見方で {slope:.1f} mm² 外へ出る。")
    rep.add()
    rep.table(["向き", "辺の長さ（mm）", "合わせ目の上の傾き", "合わせ目の下の傾き", "足もとの折り返し",
               "合わせ目での控え（mm）", "面からの控え（mm）", "机ぎわの引っ込み（mm）"],
              [[f"{r['yaw']:.1f}°", f"{r['length']:.1f}", f"{r['above']:.2f}°", f"{r['below']:.2f}°",
                "なし（机まで1枚）" if r["fold"] is None else f"{r['fold']:.1f}°",
                f"{r['reveal']:.3f}", f"{r['behind']:.3f}", f"{r['tuck']:.2f}"] for r in rows])
    rep.expect(exposed < SHELF, f"{side} 黒ベースの棚が上から {exposed:.4f} mm² 見える")
    rep.expect(len(rows) >= 8, f"{side} 合わせ目の辺が{len(rows)}本しかない")
    for r in rows:
        label = f"{side} 合わせ目 {r['yaw']:.1f}° の辺"
        rep.expect(abs(r["below"] - r["above"]) < SAME_PLANE,
                   f"{label}：合わせ目の上の傾き {r['above']:.2f}° に対し、黒ベースは {r['below']:.2f}°")
        rep.expect(r["above"] <= FOLD[1], f"{label}：張り出しが45°を超える")
        rep.expect(r["fold"] is None or FOLD[0] <= r["fold"] <= FOLD[1],
                   f"{label}：足もとの折り返しが {r['fold'] or 0:.2f}°（{FOLD[0]:g}〜{FOLD[1]:g}° のはず）")
        rep.expect(abs(r["reveal"] - p.seam_reveal) < 0.02,
                   f"{label}：控えが {r['reveal']:.3f} mm（設計値 {p.seam_reveal:.2f}）")
        rep.expect(r["behind"] > p.seam_reveal - 0.02,
                   f"{label}：黒ベースが銀ケースの面の延長へ {r['behind']:.3f} mm まで近づく")
        rep.expect(r["tuck"] >= MIN_TUCK, f"{label}：机ぎわの引っ込みが {r['tuck']:.2f} mm しかない")
