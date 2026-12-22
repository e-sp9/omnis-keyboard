"""合わせ目の試験片。左の内側を、本番の銀ケースと黒ベースのSTLから同じ面で切り出す。

八角枠の下の3面、手前と奥の角、足もとの折り返し、位置決めリブ、底ネジ1本、ゴム足のくぼみ3か所が
本番と同じ形で入る。切り口だけは、銀ケースの両端を梁でつないで外周の形を保つ。
"""

import numpy as np
from manifold3d import Manifold

from . import assembly, fasteners, geom, manifest, shell

NAMES = manifest.SEAM
CUT = 76.6          # 左の机座標で、この x から内側を使う。2番目のゴム足のくぼみを丸ごと残す
HEIGHT = 8.8        # 合わせ目から上に残す銀ケースの高さ。底ネジの受けを上面まで含む
TIE = (2.0, 4.0)    # 切り口の両端をつなぐ梁の幅と高さ
TIE_GAP = 0.3       # 梁と黒ベースのすき間
ROUNDING = 4e-6     # STLは単精度。座標100 mm付近の丸めの大きさ（mm）


def tie(p, lay) -> Manifold:
    """銀ケースの切り口をつなぐ梁（STL座標）。"""
    beam = geom.box(CUT, CUT + TIE[0], -80, 80, 0, TIE[1])
    return shell.monolith(p, lay).translate((0, 0, -p.foot_h)) ^ beam


def window(p, name) -> Manifold:
    """配布STLから切り出す範囲（STL座標）。"""
    if name == NAMES[0]:
        return geom.box(CUT, 150, -80, 80, -1, HEIGHT)
    low = geom.box(CUT, 150, -80, 80, -1, p.foot_h)
    return low + geom.box(CUT + TIE[0] + TIE_GAP, 150, -80, 80, 0, p.foot_h + p.foot_lip_h)


def coupon(p, base, foot) -> dict:
    """配布STLの左の銀ケースと黒ベースから切り出した2点。"""
    beam = tie(p, assembly.layout(p, "left"))
    return dict(zip(NAMES, (geom.weld((base ^ window(p, NAMES[0])) + beam), geom.weld(foot ^ window(p, NAMES[1])))))


def pads(p) -> list[np.ndarray]:
    """試験片に入るゴム足のくぼみの中心。"""
    return [c for c in shell.pad_centres(p, assembly.layout(p, "left")) if c[0] > CUT]


def joints(p, lay) -> list:
    """試験片に入る底ネジ。"""
    return [j for j in fasteners.joints(p, lay) if j.group == "底面" and j.origin[0] > CUT]


def inspect(rep, p, base, foot, parts) -> None:
    """試験片が配布STLの同じ範囲と一致し、2点をネジで組めることを確かめる。parts は NAMES の順の2点。"""
    from . import joint_checks

    lay = assembly.layout(p, "left")
    top, low = parts
    for name, part, source, extra in ((NAMES[0], top, base, tie(p, lay)), (NAMES[1], low, foot, Manifold())):
        source ^= window(p, name)
        added, lost = (part - source - extra).volume(), (source - part).volume()
        # 面の全体が丸めの分だけずれても、この体積を超えない。
        limit = ROUNDING * part.surface_area()
        rep.expect(max(added, lost) < limit, f"{name} が配布STLと違う（余分 {added:.4f}、不足 {lost:.4f} mm³、上限 {limit:.4f}）")
        rep.expect(len(part.decompose()) == 1, f"{name} がひとつながりでない")
    placed = {"base": top.translate((0, 0, p.foot_h)), "foot": low}
    hit = (placed["base"] ^ low).volume()
    rep.expect(hit < 1e-3, f"合わせ目の試験片どうしが {hit:.4f} mm³ 干渉する")
    screws, holes = joints(p, lay), pads(p)
    rep.expect(len(screws) == 1, f"合わせ目の試験片の底ネジが{len(screws)}本")
    rep.expect(len(holes) == 3, f"合わせ目の試験片のゴム足が{len(holes)}か所")
    for j in screws:
        errors, _ = joint_checks.measure(p, j, placed)
        rep.expect(not errors, "合わせ目の試験片の底ネジ " + "、".join(errors))
    rep.add("## 合わせ目の試験片")
    rep.add()
    rep.add(f"左の X={CUT:g} mm から内側を、銀ケースは高さ {HEIGHT:g} mm、黒ベースは位置決めリブの上端まで切り出した。"
            f"配布STLとの違いは切り口をつなぐ梁だけで、2点の干渉は {hit:.4f} mm³。"
            f"底ネジ {len(screws)} 本とゴム足のくぼみ {len(holes)} か所を含む。")
    rep.add()
