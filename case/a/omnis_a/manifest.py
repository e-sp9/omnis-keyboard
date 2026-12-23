"""STL を作ったときの記録（STL と同じ場所の build.json）。

build.py が書き、check.py、render.py、estimate.py が読む。STL ごとに、中身のハッシュと、
作ったときの寸法のすべて、形を作るコードの版（params.MODEL）を記録する。既定値をあとで
変えても、その STL を作ったときの寸法と姿勢のまま、確かめたり描いたりできる。

別の版のコードで作った STL は、今のコードでは同じ形を作り直せない。版のない古い記録
（既定値と違う寸法しか残っていない）は、作ったときの寸法が分からない。どちらも、読む前に
そう知らせて止まる。

    {"format": 2,
     "sets":  {"<寸法の組の名前>": {"model": "A-2.1", "params": {すべての寸法}}},
     "files": {"left_plate.stl": {"set": "<寸法の組の名前>", "sha256": "..."}}}
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

from .params import DEFAULT, MODEL, Params

NAME = "build.json"
FORMAT = 2
PARTS = ("left_plate", "right_plate", "left_base", "right_base", "left_foot", "right_foot",
         "right_ball_cup", "left_wheel", "keycap_1u", "keycap_space", "keycap_enter", "keycap_voice", "fit_test",
         "cap_fit_test")
PARTS += ("right_main_pcb_mock", "right_ball_pcb_mock", "insert_fit_test", "rear_usb_pcb_mock", "left_corner_clamp", "left_corner_washer", "right_aa_mock", "right_sensor_mock")
PARTS += ("roof_fit_test", "web_fit_test")
PARTS += ("plate_key", "rear_switch_slider", "rear_fit_test", "dial_fit_test")
PARTS += ("left_corner_module", "left_encoder_mock", "left_main_pcb_mock", "left_corner_pcb_mock", "left_encoder_retainer")
BATTERY = tuple(f"{side}_battery_{part}" for side in ("left","right") for part in ("cap","roof","leaf")) + ("battery_fit_test",)
BRUSHUP = ("latch_fit_test", "landing_fit_test", "light_fit_test", "crest_fit_test")
PARTS += BRUSHUP
SEAM = ("seam_base_fit_test", "seam_foot_fit_test")
PARTS += SEAM
PARTS += BATTERY + ("left_control_frame", "right_ball_bezel", "ball_bezel_fit_cup")
BASES = ("left_base", "right_base", "left_foot", "right_foot")


# ---- 寸法と記録の行き来 -----------------------------------------------------------

def values_of(p: Params) -> dict:
    """すべての寸法（JSON に書ける形）。"""
    out = {}
    for name in Params.__dataclass_fields__:
        value = getattr(p, name)
        out[name] = json.loads(json.dumps(value)) if isinstance(value, tuple) else value
    return out


def overrides(p: Params) -> dict:
    """今の既定値と違う寸法。"""
    base = values_of(DEFAULT)
    return {name: value for name, value in values_of(p).items() if value != base[name]}


def params_from(values: dict, where: str = NAME) -> Params:
    """記録された寸法から Params を作る。項目が今の params.py と合わなければ止まる。"""
    fields = Params.__dataclass_fields__
    missing = [name for name in fields if name not in values]
    extra = [name for name in values if name not in fields]
    if missing or extra:
        raise SystemExit(f"{where}: 記録された寸法の項目が、今の params.py と合いません"
                         f"（足りない: {'、'.join(missing) or 'なし'}／知らない: {'、'.join(extra) or 'なし'}）。"
                         "build.py で出し直してください。")
    kw = {}
    for name in fields:
        current = getattr(DEFAULT, name)
        value = values[name]

        def freeze(v):
            return tuple(freeze(item) for item in v) if isinstance(v, (list, tuple)) else v

        kw[name] = freeze(value) if isinstance(current, tuple) else type(current)(value)
    return Params(**kw)


def describe(p: Params) -> str:
    """今の既定値との違いを 1 行で。"""
    diff = overrides(p)
    if not diff:
        return "既定値のまま"
    return "、".join(
        f"{k}={json.dumps(v, ensure_ascii=False) if isinstance(v, list) else v}" for k, v in diff.items()
    )


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _set_name(model: str, values: dict) -> str:
    text = json.dumps({"model": model, "params": values}, sort_keys=True, ensure_ascii=False)
    return hashlib.sha256(text.encode()).hexdigest()[:10]


# ---- 読み書き -------------------------------------------------------------------

def _load(folder: Path) -> dict:
    path = folder / NAME
    if not path.exists():
        return {"format": FORMAT, "sets": {}, "files": {}}
    doc = json.loads(path.read_text())
    return {"format": doc.get("format", 1), "sets": doc.get("sets", {}), "files": doc.get("files", {})}


def registered(folder: Path) -> list[str]:
    """記録にある STL の名前。"""
    return sorted(_load(folder)["files"])


# Frozen production set at 9cadb895 (A-5.11.0-35deg). No Git access required for build.py.
PREVIOUS = {
    "ball_bezel_fit_cup.stl": "870329abb7042d1e817a4e447fc3cc269beb6627680a008619983b45d3879af2",
    "battery_fit_test.stl": "18336e75aad2166f5d393841ca4ae73a97463fbfefac6122475e677880a1810b",
    "cap_fit_test.stl": "9cf5dc03ff68a8d50f966ce9ce2146cb1319fb8a74d11e08974cda40e49c35e3",
    "crest_fit_test.stl": "6dc2ea73476ce7addc6cc0116673277a39390da389a49425151d43d873fad3c2",
    "dial_fit_test.stl": "c2aaadae1d6a6e0dc63b73c85762712b0f49c76cc11763575e263e610a77273f",
    "fit_test.stl": "d675d13d4c621e6a23837c0cc160bb1d7f9fcd7c36af043b823cb51148017c85",
    "insert_fit_test.stl": "ae7d8cbcfb9b4d4086e0261e220449ecf2eb4a44ef3766247c122093838c9e55",
    "keycap_1u.stl": "541ce46f9d089ef2d7ce18f6bae9f575e2f35952a1d7eeb6e575d03178f1b48f",
    "keycap_enter.stl": "48f131be35fef3a7b52b6296d8c0ea8225931872bfb9877729db3294cf518110",
    "keycap_space.stl": "ee9a3175030faae20bc2773787df6b6b25116b3384e94d36a183d07f79c243d7",
    "keycap_voice.stl": "52f8a83adc1de93913fcba027731f75a1a5bea9a13dab8e78f45dda3f57518f7",
    "landing_fit_test.stl": "28999889cc5c215fe07a9d6ada5fc51424afc7f3907189f14a946ec03ed6243d",
    "latch_fit_test.stl": "c1451f8c45ab6e177e647ac1abdd13f30ebcc46ab4b3196fd092f203d73e53f0",
    "left_base.stl": "c57c4ed779993c8a820a13d278bf1ebcd2ebbd7ba193de24c73bdb0cb2d912a9",
    "left_battery_cap.stl": "3f20e1e8bc3c53bea872327bb3c39bf42018ebe02242bc23b7c0c23d8b85fa8c",
    "left_battery_leaf.stl": "66fbd55f3a98d7ec5f6993b03a04e33860cfab03e5e8ddde94cfeff311de465b",
    "left_battery_roof.stl": "d0f041b3670c9c7d5a8aba7a5134891b0b0a71b63aa6e56dd5bb8978cb03f5e8",
    "left_control_frame.stl": "cd3b8b9c496a37d565b144a0678658d52e4104eb8fcfe4b5711fbac01491ecc5",
    "left_corner_clamp.stl": "50e6e6bedcf873156e10b41635d6c2e8424cb586d1a833607e53b4a9d6877938",
    "left_corner_module.stl": "4f561a06e6629bf2d45991655bb369b73818b8ead3f116d1d326b99004cde373",
    "left_corner_pcb_mock.stl": "d8475a741313eb57232681c7634481e2de0b2a1786f31088e088947b205fc3a0",
    "left_corner_washer.stl": "af1364f95984d1c4f8d6f061e4ab171560fd5fbf60cb39bb3cddd384dadb14fe",
    "left_encoder_mock.stl": "31f1db675d7f49f1a555b78fe67302afc4f5905b5a4d1fbf7aa1d4460b13574c",
    "left_encoder_retainer.stl": "bba9f7de55b8cd329668b6d07f868ba955e01216c2ad829cc40283b023184365",
    "left_foot.stl": "b9410d3b02567825341bc67f9f00cecbd9d91ad4d5ade95cf77727b9300b9450",
    "left_main_pcb_mock.stl": "145343771d3db4709266ca24ee5694d856f37c8dfd0c704343de83ed520155f6",
    "left_plate.stl": "063a820969e50c341a6f396ac15722eb3134d67600555beff1f3fe4d0e0d84a1",
    "left_wheel.stl": "74002a9797280ee8b965391d7e38d58bf593a2804ed72ea58b2fe9b881121e7b",
    "light_fit_test.stl": "7af1982c7f8ff9aadf983a401564b65a880daf8c38ad7a7d1e461696fb5aea9d",
    "plate_key.stl": "afe22cd2a37a7ab59dc2d15f3ecdea2bf1097b9550ad0109745ff639e5e5f83d",
    "rear_fit_test.stl": "4f681b365c704f3f415eff3dc64380940b85fc5a0578e163f44cbc7faa59f433",
    "rear_switch_slider.stl": "91b551937e71d662d50417834212af33b96790fa2eaeca90c4c7da0c068a3d2f",
    "rear_usb_pcb_mock.stl": "5d1e37e1fc232f3efa467f5e647909def9c1dd25d1ff669fe58945d643679bbe",
    "right_aa_mock.stl": "b1b35c15c35d290255eedc2ff02214363ec8cf91609f59ae4915b8f07bd562bf",
    "right_ball_bezel.stl": "80dca31336dc0e392451f1c0d759c069a94a1b9bad5246a6181cd7e014c82c2a",
    "right_ball_cup.stl": "b50e46ca5a4b2d6d0bd63d4063d4bec7840ed5d01f5309c692e0f4019d236949",
    "right_ball_pcb_mock.stl": "abe20fb167e3b27d97f40c9d6fd3a7ee6feab79a3078c69a5de5c796b12e7277",
    "right_base.stl": "8074e00a6c17afd7b0d939c241e6249b685127494b91ebf41c3c54c190ea2168",
    "right_battery_cap.stl": "6df6c02c1ab92238824e0c29032d89f04a8a19590cf6d5fadf97e43670e87e0c",
    "right_battery_leaf.stl": "a065276a05934dd10f294cf42b9cf0e0c2925e0e4982905b090c23d5c0b94b8a",
    "right_battery_roof.stl": "1d8b25668e2c251e6dae17176a45a7f4c3629ac127e41e3330e99320ed7850fe",
    "right_foot.stl": "9dc46d137e046304764bca443f18639c477885c02241a19cc99e2afc4be62d3d",
    "right_main_pcb_mock.stl": "f7d978f85b199dfbf04fe13a1cb64f39b4c7321dcdd0af462b454d71bedfe80a",
    "right_plate.stl": "8aa66768bd3283016a7e8c6771dc7401cba2eff2154b9e3befa2239c9c11023c",
    "right_sensor_mock.stl": "c5d4762c40c6145107738b24c724d681961597c3762dda231c9e2716bfaa01b7",
    "roof_fit_test.stl": "5d1b36bda52d3f283607b0e4acbcc2dd2207809d28d5cdd48c654209c02dbdec",
    "seam_base_fit_test.stl": "661c5bd080e8287739fbfbe24f9796941aeadb8d16c7a519ddaed0325396e066",
    "seam_foot_fit_test.stl": "91d3feedc780814a165eb4dc7012ff29aa1a2f831acc35dfa8a3160cb2e9cde8",
    "web_fit_test.stl": "ef5ed2efb4e2efceed32b02cf8d1a565393513087a9ca03b302796244fa434cc"
}


def record(folder: Path, written: dict[str, Params]) -> None:
    """書き出した STL の寸法、コードの版、中身のハッシュを記録する。

    同じ場所の、ほかの STL の記録は残す（古い形式の記録は、古い形式のまま残る）。
    なくなった STL の記録と、どの STL も使っていない寸法の組は落とす。
    """
    doc = _load(folder)
    for name, p in written.items():
        values = values_of(p)
        key = _set_name(MODEL, values)
        doc["sets"][key] = {"model": MODEL, "params": values}
        doc["files"][name] = {"set": key, "sha256": digest(folder / name)}
    files = {name: entry for name, entry in sorted(doc["files"].items()) if (folder / name).exists()}
    used = {entry.get("set") for entry in files.values()}
    sets = {key: value for key, value in sorted(doc["sets"].items()) if key in used}
    same = {name: sha for name, sha in PREVIOUS.items() if files.get(name, {}).get("sha256") == sha}
    out = {"format": FORMAT, "sets": sets, "files": files,
           "unchanged_sha256_from_A-5.11.0-35deg": same}
    (folder / NAME).write_text(json.dumps(out, ensure_ascii=False, indent=1) + "\n")


def _entry(folder: Path, name: str) -> tuple[dict, dict]:
    """その STL の記録と、寸法の組。扱えない記録なら、理由を伝えて止まる。"""
    if not (folder / name).exists():
        raise SystemExit(f"{folder / name} がありません。build.py で出してください。")
    doc = _load(folder)
    entry = doc["files"].get(name)
    if entry is None:
        raise SystemExit(f"{folder / NAME} に {name} の記録がありません。build.py で出し直してください。")
    if "set" not in entry or entry["set"] not in doc["sets"]:
        raise SystemExit(f"{folder / NAME} の {name} の記録は古い形式です（モデルの版がなく、当時の既定値と違う寸法しか"
                         "残っていません）。作ったときの寸法と姿勢が分からないので、今のスクリプトでは扱えません。"
                         "その STL を作ったコミットのスクリプトを使うか、build.py で出し直してください。")
    return entry, doc["sets"][entry["set"]]


def model_of(folder: Path, name: str) -> str:
    """その STL を作ったコードの版。"""
    return _entry(folder, name)[1].get("model", "?")


def params_of(folder: Path, name: str) -> Params:
    """その STL を作ったときの寸法。別の版のコードで作ったものなら、そう伝えて止まる。"""
    _file, rec = _entry(folder, name)
    if rec.get("model") != MODEL:
        raise SystemExit(f"{folder / name} は、モデルの版 {rec.get('model', '?')} で作られています。今のスクリプトの版は "
                         f"{MODEL} で、同じ寸法からでも同じ形を作り直せません。その版のコミットのスクリプトを使うか、"
                         "build.py で出し直してください。")
    return params_from(rec["params"], f"{folder / NAME} の {name}")


def intact(folder: Path, name: str) -> bool:
    """STL が、build.py が書いたときのままか。"""
    entry = _load(folder)["files"].get(name)
    return entry is not None and (folder / name).exists() and entry.get("sha256") == digest(folder / name)


def fingerprint(folder: Path, files: dict[str, str]) -> str:
    """一式の指紋。部品の STL の、記録されたハッシュをまとめた短い文字列。

    check.py と estimate.py の出力でこれが同じなら、同じ一式を見ている。
    """
    entries = _load(folder)["files"]
    text = "\n".join(f"{name}:{entries.get(name, {}).get('sha256', '-')}" for name in sorted(files.values()))
    return hashlib.sha256(text.encode()).hexdigest()[:12]


# ---- 姿勢だけ変えた傾斜台 ----------------------------------------------------------

def posture_tag(tilt: float | None = None, slope: float | None = None) -> str:
    """傾斜台だけを別の姿勢で出したときの、ファイル名の末尾（_tilt20_slope0 など）。"""
    tag = ""
    if tilt is not None:
        tag += f"_tilt{tilt:g}"
    if slope is not None:
        tag += f"_slope{slope:g}"
    return tag.replace(".", "p")


def variants(folder: Path) -> list[str]:
    """その場所にある、姿勢だけ変えた傾斜台の末尾（_tilt20_slope0 など）。"""
    out = set()
    for name in registered(folder):
        stem = name.removesuffix(".stl")
        if "_base_" in stem:
            out.add("_" + stem.split("_base_", 1)[1])
    return sorted(out)


def tag_options(tag: str) -> str:
    """末尾から、同じ傾斜台を選ぶためのオプション（--tilt 20 --slope 0 など）を作る。"""
    words = []
    for part in tag.strip("_").split("_"):
        for key in ("tilt", "slope"):
            if part.startswith(key):
                words.append(f"--{key} {part[len(key):].replace('p', '.')}")
    return " ".join(words)


# ---- 一式 -----------------------------------------------------------------------

def load_set(folder: Path, tilt: float | None = None, slope: float | None = None) -> tuple[Params, Params, dict]:
    """その場所の一式を作ったときの寸法。

    返すのは、プレートの一式の寸法、傾斜台の寸法（姿勢だけが違うことがある）、
    部品の名前 -> ファイルの名前。tilt や slope を渡すと、傾斜台はその姿勢で出したもの
    （left_base_tilt20_slope0.stl など）を使う。古い記録や別の版の部品が混じっていたら、
    そう伝えて止まる。部品どうしの寸法が食い違っていても、組めないので止まる（左右の傾斜台と黒ベースの
    4 つは、同じ寸法で作ってあるはず）。
    """
    tag = posture_tag(tilt, slope)
    files = {name: f"{name}{tag if name in BASES else ''}.stl" for name in PARTS}
    found = {name: params_of(folder, files[name]) for name in PARTS}
    p_plate = found["left_plate"]
    for name in PARTS:
        if name not in BASES and found[name] != p_plate:
            raise SystemExit(f"{files[name]} は、left_plate.stl と別の寸法（{describe(found[name])}）で"
                             "作られています。build.py で一式を出し直してください。")
    p = found["left_base"]
    if found["right_base"] != p:
        raise SystemExit("左右の傾斜台が別の寸法で作られています。build.py で出し直してください。")
    for name in ("left_foot", "right_foot"):
        # 黒ベースは傾斜台と同じ寸法で作る（build.py は傾斜台と黒ベースを一緒に出す）。別の寸法の黒ベースが
        # 混じると、支柱や位置決めのリブが傾斜台と合わない
        if found[name] != p:
            raise SystemExit(f"{files[name]} は、{files['left_base']} と別の寸法（{describe(found[name])}）で"
                             "作られています。build.py で一式を出し直してください。")
    if (tilt is not None and abs(p.tilt - tilt) > 1e-9) or (slope is not None and abs(p.slope - slope) > 1e-9):
        raise SystemExit(f"{files['left_base']} の記録の姿勢が、左右 {p.tilt:g}°、前後 {p.slope:g}° です。"
                         "build.py で出し直してください。")
    if p_plate.with_(tilt=p.tilt, slope=p.slope) != p:
        raise SystemExit(f"プレート（{describe(p_plate)}）と傾斜台（{describe(p)}）が"
                         "別の寸法で作られています。同じ寸法で出し直してください。")
    return p_plate, p, files


def changed(folder: Path, files: dict[str, str]) -> list[str]:
    """一式のうち、build.py が書いたあとで中身が変わった STL。"""
    return [name for name in files.values() if not intact(folder, name)]


def load_intact_set(folder: Path, tilt: float | None = None, slope: float | None = None) -> tuple[Params, Params, dict]:
    """load_set と同じ。ただし、STL の中身が記録のハッシュと合うことも確かめる。

    build.json を残したまま STL だけを差し替えた一式は、記録の寸法と実物が合わない。
    描画や見積もりは、そういう一式を記録の寸法のまま扱わないよう、ここで知らせて止まる。
    """
    p_plate, p, files = load_set(folder, tilt, slope)
    bad = changed(folder, files)
    if bad:
        raise SystemExit(f"{folder} の {'、'.join(bad)} は、build.py が書いたあとで中身が変わっています"
                         f"（{NAME} に記録されたハッシュと合わない）。記録の寸法と同じ形か分からないので、"
                         "build.py で出し直してください。")
    return p_plate, p, files
