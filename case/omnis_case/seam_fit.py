"""合わせ目の検査用に、本番と同じ形から左の内側をメモリ上で切り出す。

八角枠の下の3面、手前と奥の角、足もとの折り返し、位置決めリブ、底ネジ1本、ゴム足のくぼみ3か所が
本番と同じ形で入る。本番と違うのは切り口だけで、アッパーケースの両端を梁でつないで外周の形を保ち、
ボトムベースの底には4個目のゴム足のくぼみを加える。本番の3個だけでは、重心が切り口側の支持辺の外へ出て傾く。
底面より下に脚を出すと造形台から浮くので、平らな底のまま、同じゴム足で高さをそろえる。
"""

import numpy as np
from manifold3d import CrossSection, Manifold

from . import analysis, assembly, fasteners, geom, shell

NAMES = ("seam_base_fit_test", "seam_foot_fit_test")
CUT = 76.6          # 左の机座標で、この x から内側を使う。2番目のゴム足のくぼみを丸ごと残す
HEIGHT = 8.8        # 合わせ目から上に残すアッパーケースの高さ。底ネジの受けを上面まで含む
TIE = (2.0, 4.0)    # 切り口の両端をつなぐ梁の幅と高さ
TIE_GAP = 0.3       # 梁とボトムベースのすき間
PROP = (82.10, 14.00)   # 試験片だけのくぼみ。切り口側の支持辺を切り口と平行にし、奥のウエイト室を避ける
MIN_REST = 5.0      # 重心と底ネジを、ゴム足の頂点を結ぶ支持辺から離す量の下限（mm）
MIN_WALL = 2.5      # くぼみと、ウエイト室、ざぐり、ほかのくぼみとの壁厚の下限（mm）
MIN_LIP = 1.2       # くぼみから切り口までの幅の下限（mm）。本番の2番目のくぼみと同じ
ROUNDING = 4e-6     # STLは単精度。座標100 mm付近の丸めの大きさ（mm）


def tie(p, lay) -> Manifold:
    """アッパーケースの切り口をつなぐ梁（STL座標）。"""
    beam = geom.box(CUT, CUT + TIE[0], -80, 80, 0, TIE[1])
    return shell.monolith(p, lay).translate((0, 0, -p.foot_h)) ^ beam


def window(p, name) -> Manifold:
    """配布STLから切り出す範囲（STL座標）。"""
    if name == NAMES[0]:
        return geom.box(CUT, 150, -80, 80, -1, HEIGHT)
    low = geom.box(CUT, 150, -80, 80, -1, p.foot_h)
    return low + geom.box(CUT + TIE[0] + TIE_GAP, 150, -80, 80, 0, p.foot_h + p.foot_lip_h)


def pocket(p) -> Manifold:
    """試験片だけに加えるゴム足のくぼみ。径と深さは本番と同じ。"""
    return geom.prism(CrossSection.circle(p.pad_pocket_d / 2.0, 96).translate(PROP), -1.0, p.pad_pocket_depth)


def samples(p):
    lay = assembly.layout(p, "left")
    solids = coupon(p, shell.base_printable(p, lay), shell.foot_printable(p, lay))
    return [Manifold(solids[name].to_mesh()) for name in NAMES]


def coupon(p, base, foot) -> dict:
    """配布STLの左のアッパーケースとボトムベースから切り出した2点。梁とくぼみを含む完成形。"""
    beam = tie(p, assembly.layout(p, "left"))
    return dict(zip(NAMES, (geom.weld((base ^ window(p, NAMES[0])) + beam),
                            geom.weld((foot ^ window(p, NAMES[1])) - pocket(p)))))


def pads(p) -> list[np.ndarray]:
    """試験片のゴム足のくぼみの中心。本番と共通の3か所と、試験片だけの1か所。"""
    return [c for c in shell.pad_centres(p, assembly.layout(p, "left")) if c[0] > CUT] + [np.array(PROP)]


def joints(p, lay) -> list:
    """試験片に入る底ネジ。"""
    return [j for j in fasteners.joints(p, lay) if j.group == "底面" and j.origin[0] > CUT]


def balance(centres, placed) -> tuple[np.ndarray, float]:
    """組んだ試験片の重心と、ゴム足の頂点を結ぶ多角形の辺までの距離（外なら負）。2点は同じ材料で刷る。"""
    moment, volume = np.zeros(3), 0.0
    for part in placed:
        mesh = part.to_mesh()
        # 単精度のまま足すと、重心が0.1 mm以上ずれることがある。
        tri = np.asarray(mesh.vert_properties, dtype=float)[:, :3][np.asarray(mesh.tri_verts)]
        size = np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])) / 6.0
        moment += (tri.sum(axis=1) / 4.0 * size[:, None]).sum(axis=0)
        volume += float(size.sum())
    centre = moment / volume
    return centre, analysis.cg_margin(centre, analysis.hull(np.array(centres)))


def inspect(rep, p, base, foot, parts) -> None:
    """試験片が、配布STLの同じ範囲に梁とくぼみを加えた形と一致し、組んで机に置けることを確かめる。parts は NAMES の順の2点。"""
    from . import joint_checks

    lay = assembly.layout(p, "left")
    top, low = parts
    for name, part, whole in zip(NAMES, parts, coupon(p, base, foot).values()):
        added, lost = (part - whole).volume(), (whole - part).volume()
        # 面の全体が丸めの分だけずれても、この体積を超えない。
        limit = ROUNDING * whole.surface_area()
        rep.expect(max(added, lost) < limit, f"{name} が期待形状と違う（余分 {added:.4f}、不足 {lost:.4f} mm³、上限 {limit:.4f}）")
        rep.expect(len(part.decompose()) == 1, f"{name} がひとつながりでない")
    placed = {"base": top.translate((0, 0, p.foot_h)), "foot": low}
    hit = (placed["base"] ^ low).volume()
    rep.expect(hit < 1e-3, f"合わせ目の試験片どうしが {hit:.4f} mm³ 干渉する")
    screws, centres = joints(p, lay), pads(p)
    rep.expect(len(screws) == 1, f"合わせ目の試験片の底ネジが{len(screws)}本")
    rep.expect(len(centres) == 4, f"合わせ目の試験片のゴム足が{len(centres)}か所")
    for j in screws:
        errors, _ = joint_checks.measure(p, j, placed)
        rep.expect(not errors, "合わせ目の試験片の底ネジ " + "、".join(errors))
    centre, margin = balance(centres, placed.values())
    rep.expect(margin >= MIN_REST, f"合わせ目の試験片の重心が支持辺から {margin:.2f} mm（{MIN_REST:g} mm 以上のはず）")
    # 切り口に最も近い2個のゴム足を結ぶ辺。底ネジも、切り口と反対の側にあること。
    a, b = sorted(sorted(centres, key=lambda c: c[0])[:2], key=lambda c: c[1])
    away = geom.unit([b[1] - a[1], a[0] - b[0]])
    screw = min(float((j.origin[:2] - a) @ away) for j in screws)
    rep.expect(screw >= MIN_REST, f"合わせ目の試験片の底ネジが切り口側の支持辺から {screw:.2f} mm（{MIN_REST:g} mm 以上のはず）")
    prop, radius = np.array(PROP), p.pad_pocket_d / 2.0
    walls = [float(np.linalg.norm(prop - j.origin[:2])) - radius - p.m2_head_d / 2.0 for j in screws]
    walls += [float(np.linalg.norm(prop - c)) - 2.0 * radius for c in centres[:-1]]
    walls += [float(np.linalg.norm(prop - np.clip(prop, (x0, y0), (x1, y1)))) - radius
              for x0, x1, y0, y1 in shell.weight_bays(p, lay)]
    rep.expect(min(walls) >= MIN_WALL, f"試験片だけのくぼみの壁厚が {min(walls):.2f} mm")
    rep.expect(prop[0] - radius - CUT >= MIN_LIP - 1e-6, f"試験片だけのくぼみから切り口まで {prop[0] - radius - CUT:.2f} mm")
    roof = (geom.prism(CrossSection.circle(radius, 96).translate(PROP), p.pad_pocket_depth, p.pad_pocket_depth + 2.5) - low).volume()
    rep.expect(roof < 1e-3, f"試験片だけのくぼみの天井に {roof:.3f} mm³ の欠け")
    rep.add("## 合わせ目の試験片")
    rep.add()
    rep.add(f"左の X={CUT:g} mm から内側を、アッパーケースは高さ {HEIGHT:g} mm、ボトムベースは位置決めリブの上端まで切り出した。"
            f"配布STLとの違いは、アッパーケース側の切り口をつなぐ梁と、ボトムベース側の4個目のゴム足のくぼみだけで、2点の干渉は {hit:.4f} mm³。"
            f"底ネジ {len(screws)} 本とゴム足のくぼみ {len(centres)} か所を含む。")
    rep.add(f"組んだ重心は X={centre[0]:.2f}、Y={centre[1]:.2f} mm。ゴム足の頂点だけが机に触れるとき、支持辺まで {margin:.2f} mm。"
            f"底ネジは切り口側の支持辺から {screw:.2f} mm 内側。試験片だけのくぼみの壁厚は最小 {min(walls):.2f} mm。")
    rep.add()
