"""Markdown tables for README.md, read from results/*.json.

    python report_tables.py > /tmp/tables.md
"""

from __future__ import annotations

import json

import common

R = common.RESULT_DIR
LABEL = {"now": "現行", "A": "案A", "B": "案B", "C": "案C"}


def load(name):
    return json.loads((R / name).read_text())


def table(head, rows):
    out = ["| " + " | ".join(head) + " |", "| " + " | ".join("---:" if i else "---" for i in range(len(head))) + " |"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def f(x, n=2):
    return f"{x:.{n}f}"


def heights():
    c = load("checks.json")
    h, fit = c["heights"], c["fit"]
    rows = []
    names = {"R1": "上段", "R2": "中段", "R3": "下段", "T": "親指 1.25u", "H": "中段（F/J くぼみ・バー）",
             "Hb": "中段 差し替え（横バー、正立）", "Hd": "中段 差し替え（丸ドット、正立）"}
    for fam in ("now", "A", "B", "C"):
        for role, v in h[fam].items():
            tilt = {"R1": "+5.5°", "R3": "−5.5°"}.get(role, "0°") if fam == "C" else "0°"
            rows.append([LABEL[fam], names[role], f(v["top_max"]), f(v["top_centre"]), f(v["above_bezel_max"]),
                         "—" if fam == "now" else f(v["cut_vs_now_max"]), "—" if fam == "now" else f(v["cut_vs_now_centre"]),
                         f(v["rim_above_bezel"]), tilt])
    t1 = table(["案", "段", "天面の最高点", "天面の中心", "ケース上面からの突出（最高点）", "現行比の削減（最高点）",
                "現行比の削減（中心）", "スカート下端とケース上面のすき間", "天面の傾き"], rows)
    rows = []
    for tag, v in fit.items():
        w = v["worst"]
        rows.append([tag, f(max(w["plate"], 0), 3), f(w["housing"], 3), f(w["housing_tall"], 3), f(w["pairs"], 3),
                     f(w["other_housing"], 3), v["key_count"], v["pair_count"], f(v["ceiling_32"]), f(v["ceiling_34"]),
                     f(v["ceiling_end_tall"]), f(v["min_pair_gap"]), f(v["min_plate_gap_end"])])
    t2 = table(["組み合わせ", "プレート", "ハウジング（公称）", "ハウジング（+0.10）", "隣のキャップ", "隣のハウジング",
                "キー数", "隣接ペア数", "天井裏 3.2 mm", "天井裏 3.4 mm", "天井裏 公差端", "隣キー最小すき間",
                "スカート下端と井戸の床（公差端）"], rows)
    return t1, t2


def roof():
    c = load("checks.json")["roof"]
    return min(v["min_roof"] for v in c.values()), max(v["min_roof"] for v in c.values())


def light_tables():
    c = load("checks.json")
    lt = c["light"]
    rows = []
    for fam in ("now", "A", "B", "C"):
        for case, name in (("enter", "右 Enter（LED 手前）"), ("space349", "左 Space 349°（LED 手前）"),
                           ("space169", "左 Space 169°（LED 奥、参考）")):
            v = lt[fam][case]
            rows.append([LABEL[fam], name, f(v["escaped"] * 100), "—" if fam == "now" else f(v["vs_now"]),
                         f(v["side_share"] * 100, 0), f(v["band_width"], 1),
                         f"{v['glare']['rays_reaching_chip']} / {v['glare']['rays']}"])
    t = table(["案", "キー", "抜ける光（%）", "現行比", "LED 側の裾から（%）", "光の帯幅（mm）",
               "目から LED チップへ届く光線"], rows)
    ex = c.get("exposure")
    t2 = ""
    if ex:
        rows = [[LABEL[fam]] + [f(ex[fam][k]["housing_mm2"], 1) for k in ("c3r2", "c3r1", "c3r0", "space")]
                for fam in ("now", "A", "B", "C")]
        t2 = table(["案", "上段（人差し指）", "中段（F）", "下段", "左 Space"], rows)
    return t, t2


def finger_tables():
    fz = load("finger.json")
    rows = []
    for t, g in fz["r1_geometry"].items():
        rows.append([f"{float(t):.1f}°", f(g["reach_gain_median"]), f(g["mismatch_median"], 1), f(g["mismatch_worst"], 1),
                     f(g["top_max"]), f(g["step_vs_r2"]), "—" if g["binding_sf"] > 1e6 else f(g["binding_sf"], 1)])
    t1 = table(["上段の傾き", "リーチ短縮（中央値、mm）", "押し込み角の中段との差（中央値、°）", "同（最大、°）",
                "天面の最高点（mm）", "上段の手前縁と中段の奥縁の段差（mm）", "軸のこじれに対する安全率"], rows)
    rows = []
    for o, g in fz["r3_summary"].items():
        name = {"flat": "平ら（対照）", "relief": "上縁を大きく逃がす"}.get(o, f"逆チルト −{o[3:]}°")
        rows.append([name, f(g["mismatch_median"], 1), f(g["mismatch_worst"], 1), f(g["top_max"]),
                     f(g["upper_edge_step"]), f(g["dip_max"])])
    t2 = table(["下段の形", "押し込み角の中段との差（中央値、°）", "同（最大、°）", "天面の最高点（mm）",
                "下段の奥縁と中段の手前縁の段差（mm）", "滑らせたときの溝の深さ（mm）"], rows)
    return t1, t2


def experiments():
    e = load("experiments.json")
    a = e["A"]
    rows = []
    for k, v in a.items():
        s = v["socket"]
        h = v.get("homing", {})
        hom = ""
        if "open_layers" in h:
            hom = f"くぼみ {h['open_layers']} 層、深さ {h['depth']:.2f}、径 {h['d_max']:.2f}→{h['d_min']:.2f}"
        elif h.get("layers"):
            hom = f"{h['layers']} 層、高さ {h['height']:.2f}、{h['base_x']:.2f}×{h['base_y']:.2f}→{h['top_x']:.2f}×{h['top_y']:.2f}"
        rows.append([k, f"{v['seconds'] // 60}:{v['seconds'] % 60:02d}", f(v["grams"]), f(v["engagement"], 1),
                     f(v.get("top_face_cover", 0) * 100, 1), "—" if "ironing_cover" not in v else f(v["ironing_cover"] * 100, 1),
                     "—" if "edge" not in v else f(v["edge"]["max_step"]), f(v["bridges"].get("max_len", 0), 1),
                     v.get("audit_support_roads", "—"), repr(v["warning"]) if v["warning"] else "なし", v["floating"],
                     f(s["tunnel_width_min"]), hom])
    ta = table(["条件", "時間", "g", "十字の掛かり（mm）", "天面を覆う造形線（%）", "アイロニング（%）",
                "縁の 1 層の張り出し（mm）", "最長ブリッジ（mm）", "自動サポートを有効にしたときのサポート線",
                "警告", "浮き島", "十字穴の幅（G-code）", "ホーミング（G-code）"], rows)
    rows = []
    for k, v in e["B"].items():
        _b, dish, depth, layer = k.split("_")
        d = v["dish"]
        rows.append([{"cyl": "シリンドリカル", "sph": "スフェリカル"}[dish], depth,
                     {"adaptive": "0.20＋上 1.4 mm を 0.08"}.get(layer, layer),
                     f"{v['seconds'] // 60}:{v['seconds'] % 60:02d}", f(v["grams"]), d["top_layers"], d["max_step"],
                     "—" if d["band_min"] is None else f(d["band_min"]), "—" if d["band_max"] is None else f(d["band_max"])])
    tb = table(["皿", "深さ（mm）", "積層（mm）", "時間", "g", "皿に出る段の数", "段の高さ（mm）",
                "いちばん細い段の帯（mm）", "いちばん広い段の帯（mm）"], rows)
    rows = []
    for k, v in e["C"].items():
        s = v["socket"]
        rows.append([k + "°", f"{v['seconds'] // 60}:{v['seconds'] % 60:02d}", repr(v["warning"])[:46] if v["warning"] else "なし",
                     v["floating"], v.get("audit_support_roads", "—"), f(s["tunnel_width_min"], 3), f(s["tunnel_width_max"], 3),
                     f(s["tunnel_len_y"], 3)])
    tc = table(["上段の傾き", "時間", "警告", "浮き島", "自動サポート有効時のサポート線", "十字穴の通り幅 最小（mm）",
                "同 最大（傾き方向、水平面）", "傾き方向の長さ（水平面）"], rows)
    rows = []
    for k, v in e["D"].items():
        s = v["socket"]
        rows.append([k, f(s["tunnel_width_min"], 3), f(s["tunnel_width_max"], 3), f(s["tunnel_len_x"], 3),
                     f(s["tunnel_len_y"], 3), f(s["wall_min"], 3)])
    td = table(["キャップ・条件", "十字穴の通り幅 最小", "同 最大", "長さ x", "長さ y", "柱の最薄部"], rows)
    return ta, tb, tc, td


def plate():
    p = load("plate.json")
    rows = []
    for name, v in p.items():
        info = v["plate"]
        rows.append([f"`3mf/{name}.3mf`", v["objects"], f"{info['seconds'] // 3600}:{info['seconds'] % 3600 // 60:02d}:{info['seconds'] % 60:02d}",
                     f(info["grams"]), repr(v["warning_message"]) if v["warning_message"] else "空", v["support_roads_total"],
                     v["floating_total"], "はい" if v["kept_object_settings"] else "いいえ"])
    t1 = table(["プロジェクト", "部品数", "時間", "g", "warning_message", "サポート線", "浮き島",
                "オブジェクト別設定が残る"], rows)
    a = p["keycaps_A1mini_all"]["per_object"]
    rows = []
    for code, v in a.items():
        s = v["socket"]
        h = v.get("homing", {})
        hom = "—"
        if h.get("kind") == "dimple":
            hom = f"くぼみ {h['open_layers']} 層／深さ {h['depth']:.2f}／径 {h['d_max']:.2f}→{h['d_min']:.2f}"
        elif h.get("kind") in ("bar", "dot"):
            hom = (f"{'横バー' if h['kind'] == 'bar' else '丸ドット'} {h['layers']} 層／高さ {h['height']:.2f}／"
                   f"{h['base_x']:.2f}×{h['base_y']:.2f}→{h['top_x']:.2f}×{h['top_y']:.2f}／連続 {'○' if h['continuous'] else '×'}")
        eng = min(e["empty_min"] for e in v["engrave"]) if v["engrave"] else None
        rows.append([code, "/".join(f"{x:.2f}" for x in v["layer_heights"]), v["layers"], f(v["grams_share"]),
                     v["support_roads"], v["floating"], f"{s['tunnel_width_min']:.3f}–{s['tunnel_width_max']:.3f}",
                     f"{s['closed_layers']}/{s['layers']}", f(s["wall_min"], 3), hom,
                     "—" if eng is None else f"{eng * 100:.0f}%"])
    t2 = table(["ID", "積層（mm）", "層数", "g（按分）", "サポート線", "浮き島", "十字穴の幅（mm）",
                "十字穴が閉じた輪の層", "柱の最薄部（mm）", "ホーミング（G-code）", "刻印の抜け"], rows)
    return t1, t2


if __name__ == "__main__":
    for t in (*heights(), *light_tables(), *finger_tables(), *experiments(), *plate()):
        print(t)
        print()
    print("roof", roof())
