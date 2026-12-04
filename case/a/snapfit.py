"""トラックボールカップの爪を載せた片持ちの梁の固さと、押し込む力・抜けにくさ・ひずみ・外すときの力を見積もる（任意）。

    .venv/bin/python snapfit.py               # stl/ の right_ball_cup.stl
    .venv/bin/python snapfit.py --h 0.15      # 要素を細かくする（時間がかかる）
    .venv/bin/python snapfit.py --stl ~/omnis-hole142

納める right_ball_cup.stl の、梁のまわり（カップの座標の +x の側）を一辺 h mm の立方体の要素に分け、3 次元の
有限要素法（omnis_a/snapfem.py。8 節点の六面体、線形弾性、PLA の弾性率 3000 MPa、ポアソン比 0.35）で解く。
片持ちの梁は根もとから遠いほど大きくたわむので、いちばんたわまない爪の下の端（y = SNAP_Y[0]）を基準にする。

- 押し込むとき：窓の縁が爪の下の端を押し、下の端が掛かり（ball_snap）のぶん引っ込んだときの横の力、スリットの
  閉じ量の最大（梁の上端がスリットの奥の壁に当たらないこと）、主ひずみ。押し込む力は、爪の前の斜面の傾き θ と
  摩擦角 φ から、横の力 × tan(θ + φ)。
- 抜けにくさ：同じ横の力 × tan(奥の肩の傾き + φ)。くさびのモデルで、爪が受け溝の肩を滑り始める力の見積もり。
  θ + φ が 90° を超えると、軸の向きに引くだけでは滑らない。実際に壊れる力は、樹脂の受け溝と爪の強さで決まり、
  この式からは出ない（試し刷りで確かめる）。
- 外すとき：銀ケースの内側から工具が届くフレアの外面（ファセットの外面から z = 2.3〜4.5 mm）の、梁の上端寄りを
  押したとき。スリットのどこかが FLEX_SLOT 閉じるまでに、爪の下の端がどれだけ引っ込むか。
寸法は build.json の記録から読む。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from omnis_a import manifest, parts, snapfem  # noqa: E402

FRICTIONS = (0.2, 0.3, 0.4)


def lug_angles(p) -> tuple[float, float]:
    """爪の前の斜面と奥の肩が、差し込む向き（カップの座標の z）となす角（度）。ベゼルの縁から外の くさびで測る。"""
    lug = max(parts.ball_snap_detents(p).decompose(), key=lambda m: m.bounding_box()[3])
    v = np.asarray(lug.to_mesh().vert_properties)[:, :3]
    w = p.ball_win_hw - p.ball_cup_gap
    v = v[v[:, 0] >= w - 0.02]                     # くさびの付け根はベゼルの縁の 0.01 mm 内
    x_in, x_out = v[:, 0].min(), v[:, 0].max()
    z_in, z_out = v[np.abs(v[:, 0] - x_in) < 1e-6, 2], v[np.abs(v[:, 0] - x_out) < 1e-6, 2]
    return (math.degrees(math.atan2(x_out - x_in, z_out.min() - z_in.min())),
            math.degrees(math.atan2(x_out - x_in, z_in.max() - z_out.max())))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stl", type=Path, default=HERE / "stl", help="STL と build.json のある場所")
    ap.add_argument("--h", type=float, default=0.2, help="要素の一辺（mm）")
    args = ap.parse_args()
    stl = args.stl.expanduser().resolve()
    p = manifest.params_of(stl, "right_ball_cup.stl")
    mesh = trimesh.load(stl / "right_ball_cup.stl")
    cup = Manifold(Mesh(vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
                        tri_verts=np.asarray(mesh.faces, dtype=np.uint32)))
    t0 = time.time()
    got = snapfem.snap_margins(cup, p, args.h)
    lead, shoulder = lug_angles(p)
    ins, tool = got["insert"], got["tool"]
    lateral = ins["force"]
    print(f"要素の一辺 {args.h:g} mm、要素 {got['elements']} 個、反復 {got['steps']} 回、{time.time() - t0:.0f} 秒")
    print(f"爪の面の傾き（差し込む向きから）: 前の斜面 {lead:.1f}°、奥の肩 {shoulder:.1f}°")
    print(f"押し込むとき（窓の縁が爪の下の端 y = {parts.SNAP_Y[0]:g} mm を押し、下の端を {p.ball_snap:g} mm 引っ込める。片側）:")
    print(f"  横の力 {lateral:.1f} N。スリットの閉じ量の最大 {ins['closure']:.2f} mm（スリットの幅 {parts.FLEX_SLOT:g} mm。"
          f"y = {ins['at'][0]:.1f} mm、z = {ins['at'][1]:.1f} mm）")
    for mu in FRICTIONS:
        phi = math.degrees(math.atan(mu))
        push = lateral * math.tan(math.radians(lead + phi))
        hold = "滑らない" if shoulder + phi >= 90.0 else f"{lateral * math.tan(math.radians(shoulder + phi)):.0f} N"
        print(f"  摩擦係数 {mu:g}: 押し込む力 {push:.1f} N。くさびのモデルで、内へ引いて肩を滑り始める力 {hold}")
    print(f"  摩擦なし: 内へ引いて肩を滑り始める力 {lateral * math.tan(math.radians(shoulder)):.0f} N"
          f"（摩擦係数 {math.tan(math.radians(90.0 - shoulder)):.2f} 以上で、引くだけでは滑らない）")
    s = ins["strain"] * 100.0
    print(f"  主ひずみ: 要素の 99% で {np.percentile(s, 99):.2f}% 以下、99.9% で {np.percentile(s, 99.9):.2f}% 以下、"
          f"いちばん大きい要素 {s.max():.2f}%")
    print(f"外すとき（フレアの外面 z = {snapfem.TOOL_Z[0]:g}〜{snapfem.TOOL_Z[1]:g} mm の、梁の上端から {snapfem.TOOL_Y:g} mm を"
          "内へ押す。片側）:")
    print(f"  スリットのどこかが {parts.FLEX_SLOT:g} mm 閉じるまでに、爪の下の端は {tool['low_at_close']:.2f} mm 引っ込む"
          f"（そのときの力 {tool['force_at_close']:.1f} N）")
    print(f"  爪の下の端を {p.ball_snap:g} mm 引っ込める力 {tool['force_for_snap']:.1f} N（そのときのスリットの閉じ量 "
          f"{tool['closure_for_snap']:.2f} mm）")


if __name__ == "__main__":
    main()
