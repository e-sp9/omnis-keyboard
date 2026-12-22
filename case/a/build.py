"""STL を stl/ に出す。

    .venv/bin/python build.py                      # すべての部品
    .venv/bin/python build.py --tilt 20 --slope 0  # 傾斜台だけを別の姿勢で（版 A-5.3 からは止まる。下を参照）
    .venv/bin/python build.py --set hole=14.2 --out ~/omnis-hole142   # 寸法を変えて別の場所へ

版 A-5.3 からの右手のコーナーファセット（銀モノリスの凸包、窓、カップ、黒ベース）は、左右 50°、前後 0° の
姿勢専用なので、--tilt、--slope、--set tilt= などでほかの姿勢を選ぶと、STL を書く前に止まる。
ファセットの仰角 facet_elev が 0° 以下か 90° 以上のとき、facet_yaw や facet_elev が数でないときも止まる。

書き出した STL は読み直し、閉じた形でなければ止まる。作ったときの寸法のすべてと、形を作る
コードの版は、STL と同じ場所の build.json に記録する。check.py、render.py、estimate.py は
この記録を読んで、同じ寸法で動く。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from omnis_a import assembly, control_frame, manifest, parts, plate, shell  # noqa: E402
from omnis_a.layout import Key, _voice_key  # noqa: E402
from omnis_a.params import DEFAULT, MODEL, Params  # noqa: E402


def to_trimesh(manifold) -> trimesh.Trimesh:
    mesh = manifold.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3],
                           faces=np.asarray(mesh.tri_verts), process=False)


def write_stl(manifold, path: Path) -> trimesh.Trimesh:
    """STL に書き、読み直して閉じた形か確かめる。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    to_trimesh(manifold).export(path)
    back = trimesh.load(path)
    if not (back.is_watertight and back.is_winding_consistent and back.volume > 0):
        raise SystemExit(f"{path.name}: 閉じた形になっていません")
    return back


def base_parts(p: Params) -> dict:
    """傾斜台（銀）と別体フット（黒）。どちらも底面を z = 0 に置いた印刷向き。"""
    return {
        "left_base": shell.base_printable(p, assembly.layout(p, "left")),
        "right_base": shell.base_printable(p, assembly.layout(p, "right")),
        "left_foot": shell.foot_printable(p, assembly.layout(p, "left")),
        "right_foot": shell.foot_printable(p, assembly.layout(p, "right")),
    }


def plate_parts(p: Params) -> dict:
    from omnis_a import fasteners
    return {f"{side}_plate": plate.printable(p, assembly.layout(p, side))
            for side in assembly.SIDES} | {"plate_key": fasteners.key_blank(p)}


def keycap_parts(p: Params) -> dict:
    """印刷するキーキャップ（任意）。上面を下にした向き。"""
    from omnis_a import left_corner
    left, right = assembly.layout(p, "left"), assembly.layout(p, "right")
    one = Key("1u", "alpha", 0.0, 0.0, cap_w=p.cap, cap_d=p.cap)
    return {
        "keycap_1u": parts.keycap_printable(p, one),
        # 名前は旧版のまま。版 A-5.5.0 からは左手の角の 1.75u のクリック 2 個に使う。
        "keycap_space": parts.keycap_printable(p, left_corner.click_key(p)),
        # 右 Enter と左 Space（どちらも 1.25u）に共通。
        "keycap_enter": parts.keycap_printable(p, right.key("enter")),
        "keycap_voice": parts.keycap_printable(p, _voice_key(p, left.alphas)),
    }


def all_parts(p: Params) -> dict:
    out = {}
    out.update(plate_parts(p))
    from omnis_a import battery
    out.update(base_parts(p))
    out.update(battery.print_set())
    from omnis_a import bezel
    out.update(bezel.printable())
    from omnis_a import left_corner
    left = assembly.layout(p, "left")
    out["left_wheel"] = left_corner.dial_print(p, left_corner.dial(p))
    out["left_encoder_retainer"] = left_corner.saddle_print(p, left_corner.encoder_saddle(p))
    out["left_encoder_mock"] = left_corner.encoder(p)
    out["left_control_frame"] = control_frame.control_frame(p)
    out["left_corner_module"] = left_corner.module(p, left)
    out["left_corner_pcb_mock"] = left_corner.board_print(p)
    out.update(keycap_parts(p))
    out["fit_test"] = parts.fit_test(p)
    out["cap_fit_test"] = parts.cap_fit_test(p)
    from omnis_a import fixtures
    lay = assembly.layout(p, "right")
    out["left_main_pcb_mock"] = fixtures.main_print(p, left)
    out["right_main_pcb_mock"] = fixtures.main_print(p, lay)
    out["right_ball_pcb_mock"] = fixtures.sensor_print(p)
    from omnis_a import fasteners
    out["insert_fit_test"] = parts.insert_fit_test(p)
    from omnis_a import dial_fit, rear
    out["dial_fit_test"] = dial_fit.coupon(p)
    out["rear_switch_slider"] = rear.slider_print()
    out["rear_fit_test"] = rear.coupon(p)
    out["rear_usb_pcb_mock"] = fasteners.rear_board(p)
    out["left_corner_clamp"] = fasteners.clamp(p)
    out["left_corner_washer"] = fasteners.washer(p)
    out["right_aa_mock"] = fixtures.aa_print(p)
    out["right_sensor_mock"] = fixtures.package_print(p)
    # Cut the printable (left-hand) part in STL coordinates, keeping its layer phase.
    base = out["left_base"]
    out["roof_fit_test"] = base.trim_by_plane((0, 0, 1), 69.16).translate((0, 0, -69.16))
    web = base.trim_by_plane((0, 0, 1), 55.48).trim_by_plane((0, 0, -1), -70.08)
    web = web.trim_by_plane((0, 1, 0), 1).trim_by_plane((1, 0, 0), 59).trim_by_plane((-1, 0, 0), -78)
    out["web_fit_test"] = web.translate((0, 0, -55.48))
    # D-080. Extract at production scale, preserving each part's bed face.
    from omnis_a import geom
    pocket = geom.box(-34, -24.8, -18, -8, -1, 20)
    out["latch_fit_test"] = out["left_control_frame"] ^ pocket
    out["landing_fit_test"] = out["left_corner_module"] ^ pocket
    out["light_fit_test"] = out["left_plate"] ^ geom.box(47, 86, -46, -15, -1, 10)
    crest = base ^ geom.box(41, 82, -50, -25, 62, 90)
    out["crest_fit_test"] = crest.translate((0, 0, -62))
    from omnis_a import seam_fit
    out.update(seam_fit.coupon(p, base, out["left_foot"]))
    return out


def fit_problems(p: Params) -> list[str]:
    """組んだときに傾斜台がプレートやスイッチに食い込まないかを見る。"""
    out = []
    for side in assembly.SIDES:
        half = assembly.half(p, side, knurl=False)
        base = half["base"] + half["foot"]
        inside = half["plate"] + half["switch_lower"] + half["switch_pins"] + half["switch_leg"]
        if "wheel" in half:
            inside += half["wheel"]
        overlap = (base ^ inside).volume()
        if overlap > 0.05:
            out.append(f"{side} の傾斜台が、プレートかスイッチ、ホイールと {overlap:.1f} mm³ 重なる"
                       "（内側の壁を立てたときは margin_inner を増やす）")
        if "ball_cup" in half:
            for name, m in (("傾斜台", base), ("プレートとスイッチ", inside)):
                ov = (half["ball_cup"] ^ m).volume()
                if ov > 0.05:
                    out.append(f"{side} のトラックボールカップが {name} と {ov:.1f} mm³ 重なる")
    return out


def parse_overrides(pairs: list[str]) -> dict:
    out = {}
    fields = Params.__dataclass_fields__
    for pair in pairs:
        name, _, raw = pair.partition("=")
        if name not in fields:
            raise SystemExit(f"--set: {name} という寸法はありません")
        current = getattr(DEFAULT, name)
        if isinstance(current, tuple):
            out[name] = tuple(float(v) for v in raw.split(","))
        else:
            out[name] = type(current)(raw)
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tilt", type=float, help="傾斜台だけを、この左右の傾きで出す")
    ap.add_argument("--slope", type=float, help="傾斜台だけを、この前後の傾きで出す")
    ap.add_argument("--set", action="append", default=[], metavar="名前=値", help="寸法を上書きする")
    ap.add_argument("--out", type=Path, default=HERE / "stl")
    args = ap.parse_args()
    args.out = args.out.expanduser()

    p = DEFAULT.with_(**parse_overrides(args.set))
    only_base = args.tilt is not None or args.slope is not None
    if args.tilt is not None:
        p = p.with_(tilt=args.tilt)
    if args.slope is not None:
        p = p.with_(slope=args.slope)
    try:
        shell.require_facet_angles(p)
    except ValueError as err:
        raise SystemExit(f"{err}。STL は書いていません。")
    try:
        shell.require_facet_posture(p)
    except ValueError as err:
        raise SystemExit(f"{err}。版 {MODEL} では、姿勢だけを変えた傾斜台は出せません。")
    try:
        assembly.layout(p, "left"), assembly.layout(p, "right")
    except RuntimeError as err:
        raise SystemExit(f"この寸法では配置できません: {err}")
    for problem in fit_problems(p):
        raise SystemExit(f"この寸法では部品が当たります: {problem}")
    if only_base:
        tag = manifest.posture_tag(args.tilt, args.slope)
        todo = {f"{name}{tag}": m for name, m in base_parts(p).items()}
        # 載せるプレートは同じ場所のものを使う。別の寸法や別の版で作ってあったら、合わないので止まる。
        for side in assembly.SIDES:
            name = f"{side}_plate.stl"
            if name not in manifest.registered(args.out):
                continue
            made = manifest.params_of(args.out, name)
            if made.with_(tilt=p.tilt, slope=p.slope) != p:
                raise SystemExit(f"{args.out} のプレートは別の寸法（{manifest.describe(made)}）"
                                 "で作られています。同じ --set を付けるか、--out で別の場所へ出してください。")
    else:
        todo = all_parts(p)

    leans = shell.wall_leans(p, assembly.layout(p, "left"))
    print(f"モデルの版は {MODEL}。姿勢は左右 {p.tilt:g}°、前後 {p.slope:g}°（合わせて {shell.steepest(p):.1f}°）。"
          f"壁の寝かせは内側 {leans['cheek']:.1f}°、奥 {leans['back']:.1f}°。寸法は{manifest.describe(p)}")
    for name, m in todo.items():
        back = write_stl(m, args.out / f"{name}.stl")
        size = back.bounds[1] - back.bounds[0]
        print(f"  {name}.stl  {size[0]:.1f} × {size[1]:.1f} × {size[2]:.1f} mm  "
              f"{back.volume / 1000:.1f} cm³  閉じた形")
    manifest.record(args.out, {f"{name}.stl": p for name in todo})
    print(f"寸法と版の記録: {args.out / manifest.NAME}")
    if not only_base:
        print("一式の指紋", manifest.fingerprint(args.out, {k: f"{k}.stl" for k in todo}))
    if only_base:
        print(f"確かめるには: check.py --stl {args.out} {manifest.tag_options(tag)}")


if __name__ == "__main__":
    main()
