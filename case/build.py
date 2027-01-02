"""STL を stl/ に出す。

    .venv/bin/python build.py                      # すべての部品
    .venv/bin/python build.py --set hole=14.2 --out ~/omnis-hole142   # 寸法を変えて別の場所へ

右手のコーナーファセット（アッパーケースの凸包、窓、カップ、ボトムベース）は、左右 50°、前後 0° の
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

from omnis_case import assembly, control_frame, manifest, plate, shell  # noqa: E402
from omnis_case import keycaps, cap_stand  # noqa: E402
from omnis_case.params import DEFAULT, MODEL, Params  # noqa: E402


def to_trimesh(manifold) -> trimesh.Trimesh:
    mesh = manifold.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3],
                           faces=np.asarray(mesh.tri_verts), process=False)


def write_stl(manifold, path: Path) -> trimesh.Trimesh:
    """STL に書き、読み直して閉じた形か確かめる。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    mesh = keycaps.to_mesh(manifold) if path.stem in keycaps.KINDS else to_trimesh(manifold)
    mesh.export(path)
    back = trimesh.load(path)
    if not (back.is_watertight and back.is_winding_consistent and back.volume > 0):
        raise SystemExit(f"{path.name}: 閉じた形になっていません")
    return back


def base_parts(p: Params) -> dict:
    """アッパーケースとボトムベース。どちらも底面を z = 0 に置いた印刷向き。"""
    return {
        "left_base": shell.base_printable(p, assembly.layout(p, "left")),
        "right_base": shell.base_printable(p, assembly.layout(p, "right")),
        "left_foot": shell.foot_printable(p, assembly.layout(p, "left")),
        "right_foot": shell.foot_printable(p, assembly.layout(p, "right")),
    }


def plate_parts(p: Params) -> dict:
    from omnis_case import fasteners
    return {f"{side}_plate": plate.printable(p, assembly.layout(p, side))
            for side in assembly.SIDES} | {"plate_key": fasteners.key_blank(p)}


def keycap_parts(p: Params) -> dict:
    """Finished surfaces in switch coordinates."""
    if (p.sw_stem, p.stem_depth, p.stem_slot) != (DEFAULT.sw_stem, DEFAULT.stem_depth, DEFAULT.stem_slot):
        raise ValueError("Cap sockets require the production switch dimensions")
    from omnis_case import left_corner

    positions = [k for side in assembly.SIDES for k in assembly.layout(p, side).keys]
    positions.extend(left_corner.keys(p))
    if {keycaps.kind(k) for k in positions} != keycaps.FILES.keys():
        raise ValueError("Cap production set does not match the assembled keys")
    caps = {part: cap_stand.shape(k) for k, part in keycaps.FILES.items()}
    for part, solid in caps.items():
        keycaps.shell_integrity(part, solid)
    return caps


def all_parts(p: Params) -> dict:
    from omnis_case import battery, bezel, fasteners, left_corner, rear

    out = plate_parts(p)
    out.update(base_parts(p))
    out.update(battery.print_set())
    out.update(bezel.printable())
    left = assembly.layout(p, "left")
    out["left_wheel_journal"] = left_corner.journal().rotate((0,90,0)).translate((0, 0, left_corner.JOURNAL_BED))
    out["left_wheel"] = left_corner.dial_print(p, left_corner.dial(p))
    out["left_encoder_retainer"] = left_corner.saddle_print(p, left_corner.encoder_saddle(p))
    out["left_control_frame"] = control_frame.control_frame(p)
    out["left_corner_module"] = left_corner.module(p, left)
    out.update(keycap_parts(p))
    out["rear_switch_slider"] = rear.slider_print()
    out["left_corner_clamp"] = fasteners.clamp(p)
    from omnis_case import upper_lock
    out["left_corner_bridge"] = upper_lock.bridge_print(p)
    out["left_corner_latch"] = upper_lock.key_print(p)
    return out


def fit_problems(p: Params) -> list[str]:
    """組んだときにアッパーケースがプレートやスイッチに食い込まないかを見る。"""
    out = []
    for side in assembly.SIDES:
        half = assembly.half(p, side, knurl=False)
        base = half["base"] + half["foot"]
        inside = half["plate"] + half["switch_lower"] + half["switch_pins"] + half["switch_leg"]
        if "wheel" in half:
            inside += half["wheel"]
        overlap = (base ^ inside).volume()
        if overlap > 0.05:
            out.append(f"{side} のアッパーケースが、プレートかスイッチ、ホイールと {overlap:.1f} mm³ 重なる"
                       "（内側の壁を立てたときは margin_inner を増やす）")
        if "ball_cup" in half:
            for name, m in (("アッパーケース", base), ("プレートとスイッチ", inside)):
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


def write_tray(folder):
    import keycap_tray as tray

    path = folder / f"{tray.PART}.stl"
    write_stl(tray.make(), path)
    print(f"保管用 {path.name}  SHA-256 {manifest.digest(path)}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tilt", type=float, help="アッパーケースだけを、この左右の傾きで出す")
    ap.add_argument("--slope", type=float, help="アッパーケースだけを、この前後の傾きで出す")
    ap.add_argument("--set", action="append", default=[], metavar="名前=値", help="寸法を上書きする")
    ap.add_argument("--out", type=Path, default=HERE / "stl")
    ap.add_argument("--keycap-tray", action="store_true", help="保管プレートだけを出す")
    args = ap.parse_args()
    args.out = args.out.expanduser()

    if args.keycap_tray:
        if args.set or args.tilt is not None or args.slope is not None:
            ap.error("保管プレートに本体の寸法は指定できません")
        return write_tray(args.out)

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
        raise SystemExit(f"{err}。版 {MODEL} では、姿勢だけを変えたアッパーケースは出せません。")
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
    if not only_base:
        write_tray(args.out)
    manifest.record(args.out, {f"{name}.stl": p for name in todo})
    print(f"寸法と版の記録: {args.out / manifest.NAME}")
    if not only_base:
        print("一式の指紋", manifest.fingerprint(args.out, {k: f"{k}.stl" for k in todo}))
    if only_base:
        print(f"確かめるには: check.py --stl {args.out} {manifest.tag_options(tag)}")


if __name__ == "__main__":
    main()
