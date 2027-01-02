"""BambuStudio の CLI でスライスし、印刷時間とフィラメントの重さを見積もる（任意）。

    .venv/bin/python estimate.py             # stl/ の一式をすべて
    .venv/bin/python estimate.py base        # 名前に base を含む部品だけ
    .venv/bin/python estimate.py --tilt 20 --slope 0   # アッパーケースを left_base_tilt20_slope0.stl などに替えて
    .venv/bin/python estimate.py --stl ~/omnis-hole142  # 別の場所に出した一式

スライスするのは、STL と同じ場所の build.json（build.py が書く記録）に登録された一式の部品
（28 点）だけ。check.py と同じ決まりで一式を選ぶ。一式の部品のどれかに記録がない、別の寸法や
別の版で作ってある、build.py が書いたあとで中身が変わっている、のどれかなら、そう知らせて
止まる。同じフォルダーにそれ以外の STL があっても、読まない（止まりもしない）。
出力の「一式の指紋」が check.py のものと同じなら、検査した一式と同じものを見積もっている。

圧入穴のある部品と左エンコーダー押さえは壁ループ5本、左右のプレート、アッパーケース、ボトムベース、左の操作モジュールと
エンコーダー押さえはArachneで刷る。
下穴から1.20 mmの帯に疎充填やノズル径以上の空白を検出した場合は不合格にする。
スライスするだけで、プリンターには何も送らない。BambuStudio の設定フォルダは読むだけにし、
CLI が書くもの（3MF、設定の写し、ログ）は使い捨ての置き場の中に閉じ込める（--datadir）。
置き場は環境変数 OMNIS_SCRATCH、なければ ~/.cache/omnis-case。リポジトリの中には書かない。

--support-audit では自動サポートを有効にしてスライスし、サポートの区間数（G-code の「; FEATURE: Support」と
「; FEATURE: Support interface」の数）を記録する。アッパーケースには SUPPORT_AUDIT_BASE の上限を使う。
左右のプレートは各17区間まで。ボトムベースはゴム足のくぼみに収まる界面材だけを高さ0.2、0.4 mmに各1区間まで
認める。橋の両端は界面材を除いて検査する。ほかの部品では1区間でも出たら不合格。

キャップは支えを含めて1個ずつ造形設定を適用する。--projects は配布する3MFを全個体検査する。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import subprocess
import sys
import zipfile
from decimal import Decimal
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from omnis_case import manifest, pad_checks, workdir  # noqa: E402
from omnis_case.params import DEFAULT, INSERT_DIAMETERS, MODEL  # noqa: E402

APP = Path("/Applications/BambuStudio.app/Contents/MacOS/BambuStudio")
PRESETS = Path.home() / "Library/Application Support/BambuStudio/system/BBL"

# この Mac の BambuStudio で選ばれていたプリセット
MACHINE = "Bambu Lab A1 mini 0.4 nozzle"
PROCESS = "0.20mm Standard @BBL A1M"
FILAMENT = "Bambu PLA Basic @BBL A1M"

# --support-audit でアッパーケース（*_base）に許すサポートの区間数の上限と、その基準。
SUPPORT_AUDIT_BASE = {
    "limit": 376,
    "slicer": "02.09.02.65",
    "basis": "5e74f67のアッパーケース：左 376（支持材 369＋界面 7）、右 374（368＋6）",
}

# 表に出す順（README の部品の番号と同じ）
ORDER = manifest.PARTS


def resolve(kind: str, name: str, *, root: Path | None = None) -> dict:
    """プリセットを、継承元（inherits）と取り込み（include）までたどって 1 つにまとめる。"""
    root = PRESETS if root is None else root
    data = json.loads((root / kind / f"{name}.json").read_text())
    merged: dict = {}
    if data.get("inherits"):
        merged.update(resolve(kind, data["inherits"], root=root))
    for extra in data.get("include", []):
        merged.update(resolve(kind, extra, root=root))
    merged.update(data)
    merged.pop("inherits", None)
    merged.pop("include", None)
    return merged


BEZELS = ("left_foot", "right_foot")
UPPER_CASES = ("left_base", "right_base")
CORNER = ("left_corner_module", "left_encoder_retainer")
BAYONET = ("right_ball_cup", "right_ball_bezel", "right_ball_keeper")
LOCK = ("left_corner_bridge", "left_corner_latch")
ARACHNE = (*LOCK, "left_wheel_journal", "left_wheel", "left_control_frame", *BAYONET, *manifest.BATTERY, *CORNER, *UPPER_CASES, "left_plate", "right_plate", *BEZELS)
REINFORCED = (*LOCK, "left_control_frame", *BAYONET, "_base", "_plate", "_foot", "corner_module", "encoder_retainer")


KEY_SETTINGS = dict(outer_wall_speed="25", inner_wall_speed="30", seam_position="back", seam_gap="12%",
                    resolution="0.001", enable_arc_fitting="0", elefant_foot_compensation="0")


def reinforcement(name, pilot_d=DEFAULT.insert_hole_d):
    if pilot_d not in INSERT_DIAMETERS:
        raise ValueError(f"Unsupported insert diameter: {pilot_d}")
    settings = {"wall_loops": "5" if name.endswith(REINFORCED) else "2",
                "wall_generator": "arachne" if name in ARACHNE else "classic"}
    if name == "left_wheel_journal":
        settings.update(wall_loops="4", outer_wall_speed="25", inner_wall_speed="30",
                        outer_wall_line_width="0.42", inner_wall_line_width="0.45",
                        initial_layer_line_width="0.5", initial_layer_speed="25",
                        elefant_foot_compensation="0", seam_gap="0%", resolution="0.001",
                        enable_arc_fitting="0", minimum_sparse_infill_area="1000")
    if name == "left_wheel":
        settings.update(wall_loops="4", outer_wall_speed="25", inner_wall_speed="30", initial_layer_speed="25",
                        small_perimeter_speed="100%", resolution="0.001", enable_arc_fitting="0",
                        minimum_sparse_infill_area="1000", bottom_shell_layers="16", xy_hole_compensation="0.006")
        # The edge break is a 45 degree overhang. Keep the speed of the tooth walls there too.
        settings.update({f"overhang_{i}_4_speed": "25" for i in range(1, 5)})
    if name.endswith("_foot"):
        # Fill the entire 5.60 mm slab, including the four pilot lands.
        settings["bottom_shell_layers"] = "28"
    if name.endswith("_plate"):
        settings.update(sparse_infill_density="90%", sparse_infill_pattern="zig-zag",
                        reduce_infill_retraction_mode="Disabled")
    if name == "left_plate":
        # Anchor the bridge beside the pinky locator at Z=2.4 on both ends.
        settings["bridge_angle"] = "90"
    if name in manifest.BATTERY:
        settings["wall_loops"] = "4"
    # Cover the two oblique inserts at Z=7.8 and 8.0 with solid infill.
    if name == "left_base":
        settings["top_shell_layers"] = "7"
    # The two ear pilots of the encoder retainer print on their side: fill 1.4 mm under and over
    # them, and let Arachne close the small gaps between the wall loops round them. The corner
    # module uses the same shell count around the posts.
    if name in LOCK:
        settings.update(top_shell_layers="7", bottom_shell_layers="7", minimum_sparse_infill_area="1800",
                        resolution="0.001", enable_arc_fitting="0", outer_wall_line_width="0.42",
                        sparse_infill_density="100%", sparse_infill_pattern="zig-zag")
        if name == "left_corner_latch":
            settings.update(brim_type="outer_only", brim_width="3", brim_object_gap="0.1")
    if name in CORNER:
        if name == "left_encoder_retainer":
            settings["minimum_sparse_infill_area"] = "1000"
        if name == "left_corner_module":
            settings.update(minimum_sparse_infill_area="1800", resolution="0.001", enable_arc_fitting="0")
        settings["top_shell_layers"] = settings["bottom_shell_layers"] = "7"
    # Avoid the two disconnected dots beside the USB roof, while keeping
    # both outer skins of the sill within the 0.01 mm edge tolerance.
    if name in BEZELS:
        settings["xy_contour_compensation"] = "-0.009"
    return settings


def latch_settings(name):
    # Keep the third wall at the tip instead of replacing it with top infill.
    return {"top_one_wall_type": "not apply"} if name == "left_control_frame" else {}


def slice_stl(stl: Path, work: Path, settings: dict, p, support_audit=False, *, classic_control=False) -> dict:
    """STL を 1 個スライスして、時間と重さを読む。できなければ {"error": 理由} を返す。"""
    from omnis_case import keycaps
    if stl.stem in keycaps.KINDS:
        return slice_cap(stl, work, settings)
    if stl.stem == "right_ball_cup" and not support_audit:
        # Keep the production layer schedule: a uniform 0.2 mm pitch would
        # omit the first contact of a retaining ledge.
        import build_3mf as bs
        from omnis_case import cap_roads, toolpaths
        from collections import defaultdict
        from xml.etree import ElementTree as ET
        bs.build(work, stl.parent, p.insert_hole_d, {stl.stem: bs.CUP_ITEMS[:1]})
        project=work / (stl.stem + ".3mf")
        sliced=bs.slice_project(project,work)
        with zipfile.ZipFile(sliced) as z:
            cap_roads.check_bed_cycle(z.read("Metadata/plate_1.gcode").decode())
            plate=ET.fromstring(z.read("Metadata/slice_info.config")).find("plate")
            data=bs.metadata(plate)
            if (plate.findall(".//warning") or data["support_used"]!="false" or
                    json.loads((work/"result.json").read_text())["sliced_plates"][0]["warning_message"]):
                raise ValueError("Unexpected cup warning or support")
            layers,feeds=defaultdict(list),defaultdict(list)
            def collect(label,z,a,b,width,feature,feed):
                if feature not in ("Prime tower","Brim","Skirt"):
                    layers[z].append((a,b,width,feature))
                    feeds[z].append(feed)
            _, support=toolpaths._segments(z,(),collect=collect)
            if support:
                raise ValueError("Cup support")
            lines=toolpaths.inspect(z,stl.stem,p,stl,roads=(layers,feeds),variable=True)
        sliced.replace(project)
        return dict(lines,seconds=int(data["prediction"]),grams=float(data["weight"]),
                    meters=float(plate.find("filament").get("used_m")),support="false",
                    support_sections=0,support_interface_sections=0)
    if stl.stem in ("left_control_frame", "left_corner_module"):
        # Keep the variable chamfer layers and the exact production orientation of the pins.
        import build_3mf as bs

        name = "04b_left_corner_bezel" if stl.stem == "left_control_frame" else "04a_left_corner_module"
        project = work / "single"
        items = bs.PLATES[name]
        bs.build(project, stl.parent, p.insert_hole_d, {name: items})
        path = project / f"{name}.3mf"
        offsets = bs.check_project(path, items, p.insert_hole_d)
        sliced = bs.slice_project(path, work)
        result, = json.loads((work / "result.json").read_text())["sliced_plates"]
        if result["warning_message"]:
            return {"error": result["warning_message"]}
        with zipfile.ZipFile(sliced) as archive:
            ((_, lines),), summary = bs.inspect_plate(archive, items, offsets, p, stl.parent)
            from xml.etree import ElementTree as ET
            plate, = ET.fromstring(archive.read("Metadata/slice_info.config")).findall("plate")
            meters = float(plate.find("filament").get("used_m"))
        sliced.replace(work / f"{stl.stem}.3mf")
        return dict(lines, seconds=summary["seconds"], grams=summary["grams"], meters=meters, support="false",
                    support_sections=0, support_interface_sections=0)
    out = work / f"{stl.stem}.3mf"
    out.unlink(missing_ok=True)
    process = settings["process"]
    if stl.stem.endswith(REINFORCED) or stl.stem in ARACHNE or stl.stem == "plate_key":
        # Reinforce the entire load-bearing host. Never change user presets.
        preset = json.loads(process.read_text())
        preset.update(reinforcement(stl.stem, p.insert_hole_d))
        preset.update(latch_settings(stl.stem))
        if stl.stem == "plate_key":
            preset.update(KEY_SETTINGS)
        if classic_control:
            preset["wall_generator"] = "classic"
        process = work / "insert-process.json"
        process.write_text(json.dumps(preset, ensure_ascii=False, indent=1))
    cmd = [str(APP), "--datadir", str(work / "datadir"),
           "--load-settings", f"{settings['machine']};{process}",
           "--load-filaments", str(settings["filament"]),
           "--orient", "0", "--arrange", "1", "--slice", "0",
           "--outputdir", str(work), "--export-3mf", out.name, str(stl)]
    if stl.stem == "left_wheel" or (support_audit and stl.stem.endswith("_foot")):
        # Preserve D-flat orientation and section alignment with 04c. With supports on, the default arrangement turned
        # left_foot by 90°. A turned foot still fails the audit.
        cmd.insert(-1, "--allow-rotations=0")
    # CLI は実行した場所に result.json を書くので、作業用のフォルダで動かす。STL と作業用の
    # フォルダは絶対パスで渡してあるので、どこから呼んでも同じファイルを読む。
    try:
        run = subprocess.run(cmd, check=False, capture_output=True, text=True, timeout=1200, cwd=work)
    except subprocess.TimeoutExpired:
        return {"error": "20 分たっても終わらなかった"}
    if run.returncode != 0 or not out.exists():
        tail = " / ".join((run.stdout + run.stderr).strip().splitlines()[-3:])
        return {"error": f"終了コード {run.returncode}: {tail}"}
    try:
        with zipfile.ZipFile(out) as z:
            info = z.read("Metadata/slice_info.config").decode()
            from omnis_case import toolpaths
            if classic_control:
                from omnis_case import rear_roads
                layers, _ = toolpaths._segments(z, {round(i * p.layer, 3) for i in range(1, 85)})
                host = rear_roads.bezel(layers, stl.stem, p, classic=True)
                if stl.stem.endswith("_foot") and host["return_walls"] >= 3:
                    return {"error": "Classic でベゼルの外周不足を再現できません"}
                return {k: host[k] for k in ("return_walls", "sill_walls", "sill_width_mm", "return_left", "return_right")
                        if k in host}
            lines = toolpaths.inspect(z, stl.stem, p, stl)
            plate, = json.loads((work / "result.json").read_text())["sliced_plates"]
            lines["warning_message"] = plate["warning_message"]
            if not support_audit and lines["warning_message"]:
                return {"error": lines["warning_message"], **lines}
            gcode = z.read("Metadata/plate_1.gcode").splitlines()
            lines["support_sections"] = sum(line.startswith(b"; FEATURE: Support") for line in gcode)
            lines["support_interface_sections"] = sum(
                line.startswith(b"; FEATURE: Support interface") for line in gcode
            )
            if support_audit and stl.stem.endswith("_plate") and lines["support_sections"] > 17:
                return {"error": "プレートの支持区間が17を超えた", **lines}
            if support_audit and not stl.stem.endswith(("_base", "_plate")) and lines["support_sections"]:
                # ボトムベースは造形線の種類、高さ、位置、幅を toolpaths.inspect で照合済み。
                if not (stl.stem in ("left_foot", "right_foot")
                        and lines["support_sections"] == lines["support_interface_sections"]
                        == len(lines["pad_interface_z"])):
                    return {"error": "想定外の自動サポートがある", **lines}
            if support_audit and stl.stem.endswith("_base") and lines["support_sections"] > SUPPORT_AUDIT_BASE["limit"]:
                body = lines["support_sections"] - lines["support_interface_sections"]
                return {
                    "error": f"アッパーケースのサポートが {lines['support_sections']} 区間（支持材 {body}＋界面 "
                    f"{lines['support_interface_sections']}）で、上限 {SUPPORT_AUDIT_BASE['limit']} 区間を超えた"
                    f"（上限は BambuStudio {SUPPORT_AUDIT_BASE['slicer']} で数えた {SUPPORT_AUDIT_BASE['basis']}）",
                    **lines,
                }
    except pad_checks.PadGCodeError as err:
        return {"error": f"ゴム足のG-code検査で不合格（{err}）"}
    except (zipfile.BadZipFile, KeyError, ValueError) as err:
        return {"error": f"3MF を読めなかった（{err}）"}

    def grab(pattern: str):
        m = re.search(pattern, info)
        return m.group(1) if m else None

    seconds, grams = grab(r'key="prediction" value="(\d+)"'), grab(r'key="weight" value="([\d.]+)"')
    if seconds is None or grams is None:
        return {"error": "3MF に時間か重さの記録がなかった"}
    if not support_audit and (lines["support_lines"] or grab(r'key="support_used" value="(\w+)"') != "false"):
        return {"error": "サポートを使用", **lines}
    if failed_roads(lines, stl.stem):
        return {"error": f"外周または貫通穴の検査 {lines}", **lines}
    return {
        **lines,
        "seconds": int(seconds),
        "grams": float(grams),
        "meters": float(grab(r'used_m="([\d.]+)"') or 0.0),
        "support": "true" if lines["support_lines"] else "false",
    }


def failed_roads(lines, name):
    limit = {"left_base": 10, "left_plate": 8, "left_foot": 8}.get(name, 0)
    # Allow only the tested dimple chord.
    if lines.get("unsupported_wall_feature") == "Overhang wall":
        if name.endswith("_battery_cap") and lines.get("unsupported_wall_z") == 0.6:
            limit = 3.10
    return (
        lines.get("sparse_mm2", 0) or lines.get("missing_road_mm2", 0)
        or lines.get("unsupported_rib_roads", 0)
        or lines.get("floating_starts", 0)
        or lines.get("floating_vertical_void_mm", 0) > 0
        or lines.get("unbraced_wall_mm", 0) > limit
        or any(v < 2 for k, v in lines.items() if k.endswith("_perimeters"))
        or any(v <= 0 for k, v in lines.items() if k.endswith("_radius_mm"))
    )


def clock(seconds: int) -> str:
    h, rest = divmod(int(seconds), 3600)
    m, s = divmod(rest, 60)
    return (f"{h}時間" if h else "") + f"{m}分{s:02d}秒"


def verify_readme(report, readme, files, mark):
    """Compare a saved standard slice, without relying on identical timing across slicer runs."""
    if (report["enable_support"] or report["fingerprint"] != mark or report["model"] != MODEL
            or set(report["parts"]) != set(files.values())):
        raise ValueError("指定したSTL一式の標準スライス記録が必要です")
    rows = [line.split("|") for line in readme.splitlines() if line.startswith("| [`") and ".stl`" in line]
    if len(rows) != len(files):
        raise ValueError(f"READMEの見積もりは{len(files)}行必要です")
    for name, file in files.items():
        matches = [cells for cells in rows if cells[1].strip() == f"[`{file}`](stl/{file})"]
        if len(matches) != 1:
            raise ValueError(f"READMEのファイル名またはリンクが一致しません {file}")
        part = report["parts"][file]
        setting = "壁ループ5" if name.endswith(REINFORCED) else "標準（既定）"
        if name == "plate_key":
            setting = "壁ループ2・背面シーム12%"
        if name in manifest.BATTERY:
            setting = "壁ループ4"
        if name in ("left_wheel", "left_wheel_journal"):
            setting = "壁ループ4"
        if name in ARACHNE:
            setting += " ＋ Arachne"
        if latch_settings(name):
            setting += "（上面も同じ壁数）"
        if name in manifest.CAPS.values():
            setting = "壁ループ24 ＋ Arachne（支え込み）"
        preset, duration, grams = (cell.strip() for cell in matches[0][3:6])
        if preset != setting or grams != f"{part['grams']:.2f}":
            raise ValueError(f"READMEの設定または重さが一致しません {file}")
        if not re.fullmatch(r"[0-9]{2}:[0-5][0-9]:[0-5][0-9]", duration):
            raise ValueError(f"READMEの時間は時:分:秒で指定してください {file} {duration}")
        hours, mins, secs = map(int, duration.split(":"))
        # Repeated BambuStudio slices of the same STL can differ by 1–4 s.
        delta = hours * 3600 + mins * 60 + secs - part["seconds"]
        if abs(delta) > 5:
            raise ValueError(f"READMEと標準スライスの時間差が5秒を超えています {file} {delta:+}秒")
    print(f"READMEの{len(rows)}行で設定と重さが一致し、時間差は各5秒以内でした。指紋 {mark}")


def verify_guides(case, root, mark):
    """Keep both published tables in lockstep with the distributed project presets."""
    from build_3mf import ACCESSORIES, PLATES

    def rows(text, suffix):
        return [line for line in text.splitlines() if line.startswith("| [") and suffix in line]

    if f"一式の指紋は `{mark}`" not in case:
        raise ValueError("case/READMEの指紋がSTL一式と一致しません")
    root = root.replace("](case/", "](")
    # The overview still publishes the previous plate. Accept only its exact
    # seven cap rows and fingerprint, or a fully synchronized pair of guides.
    previous = "一式の指紋は `4c75a6360b3b`" in root and f"一式の指紋は `{mark}`" not in root
    if previous:
        caps = [line for line in root.splitlines() if line.startswith(("| [06_keycaps.", "| [`keycap_"))]
        if hashlib.sha256("\n".join(caps).encode()).hexdigest() != (
            "44fb88d0985d8a5aa87f5fafa403f6acdc23cf665f8ad5a838941124b1f6f11d"
        ):
            raise ValueError("旧版のキーキャップの見積もりが変更されています")
        print("ルートREADMEは旧版のキーキャップを掲載しています。06の見積もりはcase/READMEを参照してください。")
    elif f"一式の指紋は `{mark}`" not in root:
        raise ValueError("ルートREADMEの指紋がSTL一式と一致しません")
    for suffix, count in ((".stl`](", len(manifest.PARTS)), (".3mf](", len(PLATES) + len(ACCESSORIES))):
        local, overview = rows(case, suffix), rows(root, suffix)
        if len(local) != count or len(overview) != count:
            raise ValueError(f"見積もりは{count}行必要です")
        for current, published in zip(local, overview, strict=True):
            if previous and current.startswith(("| [06_keycaps.", "| [`keycap_")):
                current, published = (row.rsplit("|", 3)[0] for row in (current, published))
            if current != published:
                raise ValueError(f"ルートとcaseのREADMEで見積もりが一致しません {current}")
    projects = {p.name: p for p in (HERE / "3mf").glob("*.3mf")}
    for row in rows(case, ".3mf]("):
        _, link, description, walls, *_ = (cell.strip() for cell in row.split("|"))
        name = link[1:link.index("]")]
        if link != f"[{name}](3mf/{name})":
            raise ValueError(f"3MFのリンクが一致しません {name}")
        with zipfile.ZipFile(projects.pop(name)) as archive:
            preset = json.loads(archive.read("Metadata/project_settings.config"))
        setting = f"{preset['wall_loops']}・{preset['wall_generator'].title()}"
        if name.startswith("04a_"):
            if (preset["top_shell_layers"], preset["bottom_shell_layers"]) != ("7", "7"):
                raise ValueError("04aの上下のシェルは各7層です")
            setting += "（上下各7層）"
        if walls != setting:
            raise ValueError(f"3MFの壁設定が一致しません {name}")
    if projects:
        raise ValueError(f"READMEにない3MFがあります {sorted(projects)}")
    print(f"両READMEのSTL {len(manifest.PARTS)}行、本体3MF {len(PLATES)}行、保管用{len(ACCESSORIES)}行と配布用の壁設定を照合しました。")


# Distribution projects contain no G-code. These are independently recorded
# CLI measurements from slices matching the published integer seconds.
PLATE_TIMINGS = HERE / "plate_timings.json"


def plate_timing(project, work):
    """Save the CLI time breakdown with its project and G-code header."""
    plate, = json.loads((work / "result.json").read_text())["sliced_plates"]
    with (work / "plate_1.gcode").open() as code:
        header = {}
        for line in code:
            if not line.startswith("; ") or line.startswith("; HEADER_BLOCK_END"):
                break
            key, _, value = line[2:].partition(":")
            header[key.strip()] = value.strip()
    return dict(project=manifest.digest(project), slicer=next(k for k in header if k.startswith("BambuStudio ")),
                layers=int(header["total layer number"]), length_mm=float(header["total filament length [mm]"]),
                # Keep the raw value: the CLI's volume label and scale disagree.
                volume_raw=float(header["total filament volume [cm^3]"]),
                grams=float(header["total filament weight [g]"]),
                total=plate["total_predication"], travel=plate["feature_type_times"]["Travel"])


def within_tolerance(value, reference, limit):
    return (isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)
            and abs(Decimal(str(value)) - Decimal(str(reference))) <= Decimal(limit))


def verify_plate_estimate(name, summary, readme, *, work=None):
    """Compare the setting-free reslice with the published default plate estimate."""
    row, = [line for line in readme.splitlines() if line.startswith(f"| [{name}.3mf]")]
    duration, grams = (cell.strip() for cell in row.split("|")[-3:-1])
    h, m, s = map(int, duration.split(":"))
    published = h * 3600 + m * 60 + s
    project = HERE / "3mf" / f"{name}.3mf"
    timing = summary.get("timing")
    # Older --projects reports kept the breakdown only next to plates.json.
    if timing is None and work and (work / "result.json").is_file() and (work / "plate_1.gcode").is_file():
        timing = plate_timing(project, work)
    baseline = json.loads(PLATE_TIMINGS.read_text())
    if not timing or timing.get("project") != manifest.digest(project) or timing.get("slicer") != baseline["slicer"]:
        raise ValueError(f"配布3MFと同じファイルとスライサーでの時間内訳が必要です {name}")

    ref = baseline["plates"][name]
    if timing.get("layers") != ref["layers"]:
        raise ValueError(f"層数が基準と一致しません {name}")
    if not within_tolerance(timing.get("length_mm"), ref["length_mm"], "0.50"):
        raise ValueError(f"フィラメント長が不明か、基準との差が0.50 mmを超えています {name}")
    # 0.50 mm of 1.75 mm filament is about 1.20 mm³. Older reports omit volume.
    if "volume_raw" in timing and not within_tolerance(timing["volume_raw"], ref["volume_raw"], "1.25"):
        raise ValueError(f"フィラメント体積が不明か、基準との差が1.25 mm³を超えています {name}")
    if (timing.get("grams") != summary["grams"] or Decimal(grams) != Decimal(str(ref["grams"]))
            or not within_tolerance(summary["grams"], ref["grams"], "0.01")):
        raise ValueError(f"重量の記録が一致しないか、基準との差が0.01 gを超えています {name}")

    total, travel = timing.get("total"), timing.get("travel")
    if (not all(isinstance(t, (int, float)) and math.isfinite(t) for t in (total, travel))
            or not 0 < travel < total or int(total) != summary["seconds"] or int(ref["total"]) != published):
        raise ValueError(f"総時間または移動時間の記録が一致しません {name}")
    # Visit order varies on multi-part plates. G-code crossing checks run separately.
    travel_limit = max(15, ref["travel"] * 0.05)
    if not ref["travel"] - travel_limit <= travel <= ref["travel"] + travel_limit:
        raise ValueError(f"移動時間の変動が大きすぎます {name}")
    delta = (total - travel) - (ref["total"] - ref["travel"])
    if abs(delta) > 5:
        raise ValueError(f"移動を除く造形時間の差が5秒を超えています {name} {delta:+.3f}秒")


def verify_plate_table(report, readme, *, roundtrip=None):
    if set(report) != {path.stem for path in (HERE / "3mf").glob("*.3mf")}:
        raise ValueError("プレートの一覧が一致しません")
    for name, summary in report.items():
        verify_plate_estimate(name, summary, readme, work=roundtrip / name if roundtrip else None)
    print(f"{len(report)}枚の造形時間と重量を照合しました。")


def slice_cap(stl, work, settings):
    """Print one supported key at an integer seat using the exact plate preset."""
    import build_3mf as bs
    from omnis_case import cap_plates, keycaps
    from xml.etree import ElementTree as ET
    import shutil

    kind = keycaps.KINDS[stl.stem]
    name = "single_" + stl.stem
    items = [(stl.stem, *(cap_plates.middle(kind) + [90, 90]))]
    for field, source in settings.items():
        shutil.copyfile(source, work / (field + ".json"))
    bs.generate(work, work, name, items, stl.parent, 3.)
    path = work / (name + ".3mf")
    bs.check_project(path, items)
    sliced = bs.slice_project(path, work)
    report = audit_caps(path, sliced, [(kind, 90, 90)])
    with zipfile.ZipFile(sliced) as archive:
        filament = ET.fromstring(archive.read("Metadata/slice_info.config")).find(".//filament")
        report["meters"] = float(filament.get("used_m"))
    sliced.replace(work / (stl.stem + ".3mf"))
    return report | dict(support="false", support_sections=0, support_interface_sections=0)


def audit_caps(path, sliced, seats=None):
    import cap_seams
    from omnis_case import cap_roads
    plate, = json.loads((sliced.parent / "result.json").read_text())["sliced_plates"]
    report = cap_roads.verify(path, sliced, plate, seats)
    cap_seams.audit(path, sliced, seats, report["objects"])
    with zipfile.ZipFile(sliced) as archive:
        from xml.etree import ElementTree as ET
        support = verify_support(archive, allow_no_support=True, per_object=True)
        info = {m.get("key"): m.get("value") for m in
                ET.fromstring(archive.read("Metadata/slice_info.config")).findall(".//plate/metadata")}
        if info["outside"] != "false" or info["support_used"] != "false":
            raise ValueError("Unexpected support or object outside bed")
        report.update(seconds=int(info["prediction"]), grams=float(info["weight"]),
                      support_stability=support)
    return report


def verify_support(archive, **options):
    """Run the same physical checks on BambuStudio re-exports and release plates."""
    from omnis_case import support_stability

    return support_stability.inspect(archive, **options)


def support_options(parts):
    """Which checks apply to a plate. Unknown parts must have support."""
    from omnis_case import keycaps

    parts = set(parts)
    if parts == {"rear_fit_test", "rear_switch_slider"}:
        return dict(allow_no_support=True, walls=False, per_object=False)
    if not parts or parts.intersection(UPPER_CASES) or not parts <= set(manifest.PARTS):
        return {}
    # Other bridges are checked at both ends by layer_audit.
    caps = parts <= keycaps.KINDS.keys()
    return dict(allow_no_support=True, walls=caps, per_object=caps)


def replay_support(paths):
    from xml.etree import ElementTree as ET

    for path in paths:
        with zipfile.ZipFile(path) as archive:
            info = ET.fromstring(archive.read("Metadata/slice_info.config"))
            parts = [obj.get("name").removesuffix(".stl") for obj in info.findall("plate/object")]
            yield path, verify_support(archive, **support_options(parts))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("only", nargs="?", default="", help="名前にこの文字を含む部品だけ")
    ap.add_argument("--stl", type=Path, default=HERE / "stl", help="STL と build.json のある場所")
    ap.add_argument("--tilt", type=float, help="この左右の傾きで出したアッパーケース（left_base_tilt20_slope0.stl など）を見積もる")
    ap.add_argument("--slope", type=float, help="この前後の傾きで出したアッパーケースを見積もる")
    ap.add_argument("--work", type=Path, help="CLI が書くものの置き場（既定は使い捨ての置き場の estimate/）")
    ap.add_argument("--json", type=Path, help="結果の保存先。--projects と併用すると説明書との照合は --verify-plates で別途実行")
    ap.add_argument("--projects", action="store_true", help="配布3MFをスライスし、全個体の造形線を検査する")
    ap.add_argument("--support-audit", action="store_true", help="自動サポートを有効にして線数を記録する")
    ap.add_argument("--verify-readme", type=Path, metavar="JSON", help="保存した標準スライスの結果を説明書の表と照合する")
    ap.add_argument("--verify-plates", type=Path, metavar="JSON", help="全プレートの監査結果を両説明書と照合する")
    ap.add_argument("--support-gcode", type=Path, nargs="+", help="スライス済み3MFのサポートと移動を検査する")
    args = ap.parse_args()
    if args.projects:
        import build_3mf as bs
        if args.only or args.support_gcode or args.verify_readme or args.verify_plates or args.work:
            ap.error("--projects は一式で実行してください")
        _, p, files = manifest.load_intact_set(args.stl)
        bs.verify(bs.PROJECTS, p, files, args.stl, strict=True, estimates=args.json)
        if args.support_audit:
            for name, items in bs.PLATES.items():
                path = workdir.scratch("roundtrip", name, "out.3mf")
                with zipfile.ZipFile(path) as archive:
                    result = verify_support(archive, **support_options(part for part, _, _ in items))
                print(path, json.dumps(result))
        return
    if args.support_gcode:
        if args.only or args.support_audit or args.verify_readme or args.verify_plates or args.work or args.json:
            ap.error("--support-gcode はほかの検査と別に実行してください")
        for path, result in replay_support(args.support_gcode):
            print(path, json.dumps(result))
        return
    if args.verify_plates:
        if args.only or args.support_audit or args.work or args.json or args.verify_readme:
            ap.error("--verify-plates はほかの検査と別に実行してください")
        _, _, files = manifest.load_intact_set(args.stl)
        case = (HERE / "README.md").read_text()
        verify_guides(case, (HERE.parent / "README.md").read_text(), manifest.fingerprint(args.stl, files))
        verify_plate_table(json.loads(args.verify_plates.read_text()), case,
                           roundtrip=args.verify_plates.parent / "roundtrip")
        return
    if args.verify_readme:
        if args.only or args.support_audit or args.work or args.json:
            ap.error("--verify-readme はスライスと別に実行してください")
        stl = args.stl.expanduser().resolve()
        _, _, files = manifest.load_intact_set(stl, args.tilt, args.slope)
        try:
            case = (HERE / "README.md").read_text()
            mark = manifest.fingerprint(stl, files)
            verify_readme(json.loads(args.verify_readme.read_text()), case, files, mark)
            verify_guides(case, (HERE.parent / "README.md").read_text(), mark)
        except (KeyError, ValueError) as exc:
            ap.error(str(exc))
        return
    suffix = "-support-on" if args.support_audit else ""
    # CLI は作業用のフォルダで動かすので、相対パスはここで絶対パスにしておく
    stl = args.stl.expanduser().resolve()
    tag = manifest.posture_tag(args.tilt, args.slope)
    work = (args.work or workdir.scratch("estimate" + suffix)).expanduser().resolve()
    out_json = (args.json or workdir.scratch(f"estimate{tag}{suffix}.json")).expanduser().resolve()

    # 登録された一式だけを選ぶ。古い記録、別の版、寸法の食い違い、中身が変わった STL は、ここで知らせて止まる
    _p_plate, p, files = manifest.load_intact_set(stl, args.tilt, args.slope)
    todo = [name for name in ORDER if not args.only or args.only in files[name]]
    if not todo:
        raise SystemExit(f"名前に「{args.only}」を含む部品はありません。あるのは: {'、'.join(files[n] for n in ORDER)}")

    if not APP.exists() or not PRESETS.exists():
        print("見積もりなし（BambuStudio か、そのプリセットが見つからない）")
        sys.exit(0)
    work.mkdir(parents=True, exist_ok=True)
    settings = {}
    for kind, name in (("machine", MACHINE), ("process", PROCESS), ("filament", FILAMENT)):
        settings[kind] = work / f"{kind}.json"
        preset = resolve(kind, name)
        if kind == "process":
            preset["enable_support"] = str(int(args.support_audit))
        settings[kind].write_text(json.dumps(preset, ensure_ascii=False, indent=1))

    version = subprocess.run([str(APP), "--help"], check=False, capture_output=True, text=True, timeout=60, cwd=work).stdout
    version = (re.search(r"BambuStudio-([\d.]+)", version) or [None, "?"])[1]
    mark = manifest.fingerprint(stl, files)
    from omnis_case import cap_plates
    print(f"BambuStudio {version} / {MACHINE} / {PROCESS} / {FILAMENT} / 06 {cap_plates.MATERIAL}")
    print(f"見積もる一式: `{stl}`（モデルの版 {MODEL}、姿勢は左右 {p.tilt:g}°、前後 {p.slope:g}°、一式の指紋 `{mark}`）")
    print()
    print("| ファイル | 印刷時間 | 重さ（g） | フィラメント（m） | サポート |")
    print("| --- | --- | --- | --- | --- |")
    results, failed, seconds, grams = {}, [], 0, 0.0
    from concurrent.futures import ThreadPoolExecutor

    def slice_one(name):
        file = files[name]
        folder = work / name
        folder.mkdir(exist_ok=True)
        r = slice_stl(stl / file, folder, settings, p, args.support_audit)
        archive = folder / (name + ".3mf")
        if archive.exists():
            archive.replace(work / archive.name)
        if name in BEZELS and not args.support_audit and "error" not in r:
            # Keep the Classic fallback check separate from the actual print estimates.
            fallback = folder / "classic"
            fallback.mkdir(exist_ok=True)
            sill = slice_stl(stl / file, fallback, settings, p, classic_control=True)
            if "error" in sill:
                r["error"] = "Classic の対照試験 " + sill["error"]
            else:
                r["classic_sill"] = sill
        return r

    with ThreadPoolExecutor(max_workers=3) as pool:
        slices = list(pool.map(slice_one, todo))
    for name, r in zip(todo, slices, strict=True):
        file = files[name]
        results[file] = r
        if "error" in r:
            failed.append(file)
            print(f"| `{file}` | 見積もりなし（{r['error']}） | | | |")
            continue
        seconds += r["seconds"]
        grams += r["grams"]
        support = {"false": "なし", "true": "あり"}.get(r["support"], r["support"])
        print(f"| `{file}` | {clock(r['seconds'])} | {r['grams']:.2f} | {r['meters']:.2f} | {support} |")
    total = "合計" if not failed else f"合計（見積もれた {len(todo) - len(failed)} 個ぶん）"
    print(f"| {total} | {clock(seconds)} | {grams:.2f} | | |")
    bands = [r for r in results.values() if r.get("inserts")]
    if not args.only and not failed and sum(r["inserts"] for r in bands) != 33:
        failed.append("圧入穴の検査数が本体33か所に一致しない")
    if bands:
        print(f"圧入穴 {sum(r['inserts'] for r in bands)} か所、壁ループ5、プレート、アッパーケース、ボトムベース、操作モジュールと押さえはArachne。"
              f"幅1.20 mmの帯に入る疎充填 {sum(r['sparse_mm2'] for r in bands):.5f} mm²、"
              f"ノズル径以上の空白の中心領域 {sum(r['missing_road_mm2'] for r in bands):.5f} mm²。")
    if not (failed or args.only):
        from omnis_case import rear_roads
        try:
            rear_roads.audit(results)
        except (KeyError, ValueError) as error:
            failed.append(str(error))
    if not (failed or args.only or args.support_audit):
        from omnis_case import plate_audit
        try:
            plate_audit.audit(results, files, p.layer)
        except (KeyError, ValueError) as error:
            failed.append(f"段付きキーと舌片の造形線を検査できない（{error}）")
    if args.support_audit:
        counted = [(f, r) for f, r in results.items() if r.get("support_sections")]
        print("\n自動サポートの区間（支持材＋界面）：" + ("、".join(
            f"{f} {r['support_sections']}（{r['support_sections'] - r.get('support_interface_sections', 0)}＋"
            f"{r.get('support_interface_sections', 0)}）" for f, r in counted) or "なし"))
        print(f"アッパーケースの上限は {SUPPORT_AUDIT_BASE['limit']} 区間。BambuStudio {SUPPORT_AUDIT_BASE['slicer']}、"
              f"{MACHINE}、{PROCESS}、{FILAMENT} で数えた {SUPPORT_AUDIT_BASE['basis']}。")
        if version != SUPPORT_AUDIT_BASE["slicer"]:
            print(f"注意：今の BambuStudio は {version} で、上限を数えた版と違う。区間の数え方が変わることがある。")
    if not args.only:
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(
            json.dumps(
                {
                    "enable_support": int(args.support_audit),
                    "bambustudio": version,
                    "machine": MACHINE,
                    "process": PROCESS,
                    "filament": FILAMENT,
                    "keycap_filament": cap_plates.MATERIAL,
                    "reinforcement": {
                        "wall_loops": 5, "arachne": ARACHNE, "left_base_top_shell_layers": 7,
                        "corner_top_bottom_shell_layers": 7,
                        "battery_wall_loops": 4, "foot_bottom_shell_layers": 28,
                    },
                    "model": MODEL,
                    "fingerprint": mark,
                    "parts": results,
                },
                ensure_ascii=False,
                indent=1,
            )
            + "\n"
        )
        print(f"\n結果を書いた場所: {out_json}")
    if failed:
        print(f"\n見積もれなかった部品がある: {'、'.join(failed)}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
