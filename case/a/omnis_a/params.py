"""Omnis A案ケース（版A-5：Plan B — 50° くびれモノリス＋ウエイト内蔵薄型ベース）の寸法。

長さは mm、角度は度。値を変えたら build.py → check.py → render.py の順に出し直す。
座標は「キー面の座標」(u, v, w) で書く。

    u : 行の向き。外側（小指側）から内側（親指側）へ。小指の列の中心が 0。
    v : 列の向き。手前から奥へ。中指の列の手前のキーの中心が 0。
    w : キー面に垂直。スイッチが載る面（スイッチ板の上面）が 0、上が正。

左右とも「内側が +u」の向きで作り、右手は最後に左右を反転する。
"""

from __future__ import annotations

from dataclasses import dataclass, replace

# 形を作るコードの版。
#   A-2.1  底の台の段差、上から見た角の丸み、仕切り、端子でない脚
#   A-2.2  キャップの寸法を積層の境目に合わせた。音声入力キーのスイッチが載る面を固定に戻した
#   A-3.0  シャープな1段C面と多面体角、ベゼル引き締め、段付きウェル、別体の黒フット、背高キャップ
#   A-4.0  左右 35° / 前後 5° チルト、右トラックボールを base 内側壁へ埋め込み（別体カップ）、自然親指配置
#   A-5.0  Plan B：左右 50° / 前後 0° の急角度チルト、下半分 38° くびれモノリス（ぽってり解消）、
#          市販 5g バランスウエイト収納ポケット付き薄型黒ベース（+180 g 内蔵＆マイクロサクション対応）
#   A-5.1  右手トラックボールを物理最大径 Ø 55 mm（Kensington / Perixx PERIPRO-304 規格）へ拡張、
#          八角形 38° 切妻アーチ窓＆強化サイドマウントカップ化（サポート不要・全干渉ゼロ）
#   A-5.2  ボール機構のカッチリ固定化：カップ両側 XY 弾性スナップディテント＋右黒ベース一体型の
#          30° セルフウェッジ背面ロック支柱＋深め 2.5 mm フット嵌合リブ＋3 点トライポッド支持＆32° 挿入口
#   A-5.3  右手トラックボールを手前壁と内側壁の角（手前内側 45°・上向き 21°）の平らなコーナー
#          ファセットへ移し、球を上かつ手前へ出した。銀モノリスは、元の傾斜台・ファセットの枠・
#          37° のスカートの凸包で作る凹みのない凸多面体。黒ベースも凸な多角形に広げた
#   A-5.3.1-35deg  案 1（35° コンパクトコーナー）：ファセットの向きを、角の法線から、机の +x から手前へ 35°・
#          上向き 15° の固定の向きに変え、球を奥へ 18.5 mm、外側へ 4.5 mm、下へ 4 mm 動かした（露出 15.0 mm）。
#          銀モノリスの凸包はファセットの外面で切る。カップの弾性スリットを球から離した。
#          プレート・左手・キーキャップは A-5.3 のまま
#   A-5.3.2-35deg  案 1 の試し刷りで、球の重さでカップが内側へ外れた。爪の梁を下端だけでつながる片持ちにし、
#          爪を出 0.45 mm ののこぎり歯にして梁の上端寄りに短く置いた（爪の下の端が引っ込むまでに、梁の上端が
#          スリットに当たらない）。窓の半幅を 28.4 mm に広げ、背面ロック支柱を背面の輪の 50° まで伸ばした
#   A-5.3.3-35deg（PR #9）右手に背面支持、固定ピン、仮基板を追加した。
#   PR #7 の試刷りで標準のスイッチ穴を14.0 mm角、爪掛かりを1.4 mmとした。
#   A-5.4.3-35deg（PR #11）左手20穴に同じ寸法を採用し、4キー基板の切欠きを
#          0.22 mm下げたエンコーダーの位置に合わせた。
#   A-5.4.4-35deg  左手の親指キーを右手と左右対称にした。左の 1.75u Space をやめ、右の Enter と
#          副親指キーと同じ位置・角度に 1.5u Space と 1u キーを置く（左プレート 17 キー）。
#          右手と共通部品の STL は変えない。
#   A-5.5.0-35deg  左手のコーナーを、1.75u の黒いクリック 2 段（keycap_space.stl、スイッチ本体を -90° 回す）と
#          14 mm 角の銅色の音声入力キー（keycap_voice.stl）の 3 キーにした（左 20 キー、両手 37 キー）。
#          ダイヤルを (2.5, 22.5) へ下げ、エンコーダーの押さえと支柱、コーナー基板、配線を組み直した。
#          右手の球と左右のコーナーファセットを 4 mm 手前へ出し、前の固定ピンを壁に沿わせた。
#   A-5.5.1-35deg  幅広キーが回って当たる件の対策。1.5u の主親指キー（右 Enter・左 Space）のくぼみだけ、片側の
#          すき間を 0.35 mm から 0.60 mm に広げ（wide_well_gap）、副親指キーのくぼみとの間の壁の細い先を抜いた。
#          左手の下のクリックを 0.9 mm 下げ（縦ピッチ 17.9 mm、クリックの間 1.40 mm）、キャップの柱と
#          十字穴の嵌合を選ぶ試験片 cap_fit_test.stl を足した。銀ケース・黒ベース・キーキャップなどは変えない。
#   A-5.5.2-35deg  試し刷りをもとに、キーキャップ4種の柱の外径を 5.20 mm、十字穴の幅を 1.32 mm にした。
#   A-5.6.0-35deg  左右とも親指を内側から 1.25u、1u、1u の 3 キーにし、仮メイン基板を各 18 キーに対応。
MODEL = "A-5.6.0-35deg"


@dataclass(frozen=True)
class Params:
    # ---- 姿勢 ---------------------------------------------------------------
    # 手首が最も自然な左右 50° チルト＋前後 0°（垂直・水平ラインが引き立つ建築的プロポーション）。
    tilt: float = 50.0          # 左右の傾き。内側が高い
    slope: float = 0.0          # 前後の傾き
    tilt_nominal: float = 50.0  # プレートの端面と、右手のコーナーファセットを決めた姿勢（ファセットはこの姿勢専用）
    slope_nominal: float = 0.0
    cheek_lean: float = 30.0    # 上部内側壁の寝かせ（スイッチ端子逃げ＋親指ボール操作角を両立）
    outer_lean: float = 6.0     # 外側壁のわずかな寝かせ（50° チルト時にプレート印刷面の傾斜を 44° に収める）
    plug_kappa: float = 24.0    # プレート差し込み部の内側面寝かせ（50° - 24° = 26° <= 30° でまっすぐ着脱可）
    h_low: float = 14.0         # 外側の手前の角で、上面の縁が机から上がる高さ（最小）
    clear_floor: float = 1.4    # スイッチの下端と底の上面の間に残すすき間

    # ---- くびれ造形（Plan B：下膨れを消す 38° アンダーカット、全斜面 45° 以内）--------
    cheek_under_z: float = 15.0    # 内側壁のくびれが始まる高さ（机座標 z）
    cheek_under_deg: float = 38.0  # 下へ向かって内側へ絞り込む角度（38° <= 45° でサポート不要）
    front_under_z: float = 0.0     # 手前壁は垂直に落としてプレート差し込み部と干渉しないようにする
    front_under_deg: float = 0.0

    # ---- キー配置（Kailh Choc V2、17 mm ピッチ）--------------------------------
    pitch: float = 17.0
    cap: float = 16.5           # 1u のキーキャップの外形（17 mm ピッチ用）
    rows: int = 3
    stagger: tuple[float, ...] = (-14.0, -8.0, 0.0, -1.5, -0.5)

    # ---- Choc V2（図面 CPG135301D03）-----------------------------------------
    sw_body: float = 13.95
    sw_flange: float = 15.0
    sw_flange_t: float = 0.8
    sw_shoulder: float = 1.6
    sw_crown: float = 12.4
    sw_top: float = 3.1
    sw_stem: float = 6.4
    sw_stem_tol: float = 0.15
    sw_travel: float = 3.2
    sw_travel_tol: float = 0.25
    sw_height_tol: float = 0.10
    sw_below: float = 2.2
    sw_post: float = 3.3
    sw_pin: float = 3.0
    sw_clip: float = 1.65
    sw_clip_w: float = 4.0
    sw_clip_out: float = 0.3

    # ---- プレート -------------------------------------------------------------
    hole: float = 14.0
    clip_t: float = 1.4
    clip_alt: float = 1.2
    clip_w: float = 6.0
    clip_d: float = 0.8
    bezel: float = 4.5
    plate_t: float = 3.2
    well_gap: float = 0.35
    # 主親指キー（右 Enter・左 Space）が軸のまわりに回れるように、幅広のくぼみだけ片側を広く取る。
    wide_well_gap: float = 0.60
    well_step: float = 0.88
    flange_gap: float = 0.25
    rim: float = 2.25

    # ---- 外形 -----------------------------------------------------------------
    margin_outer: float = 2.55  # 小指の列のキャップの外端から外形まで
    margin_inner: float = 4.45  # 内側の列のキャップの内端から外形まで（50°時の端子クリアランス確保）
    back_cut_u: float = 30.0
    back_cut_v: float = 10.5
    chamfer_top: float = 0.85   # 上面と側面の間のシャープな1段C面
    chamfer_soft: float = 0.0
    chamfer_corner: float = 1.6  # 縦の角の面取り
    corner_blend: float = 0.0
    wall: float = 1.8           # 傾斜台の壁の厚み
    well_chamfer: float = 0.25

    # ---- プレートと傾斜台の合わせ目 ---------------------------------------------
    seam: float = 3.1
    seat_land: float = 0.4
    plug_gap: float = 0.20

    # ---- 薄型ウエイト内蔵黒ベース（foot：市販 5g バランスウエイト＋マイクロサクション対応）--
    foot_h: float = 5.6         # 黒ベースの厚み（底床 1.4 mm + ウエイト溝 4.2 mm）
    foot_inset: float = 1.5     # 外側・手前・奥の水平引っ込み（銀ケース下端から）
    foot_step: float = 1.5
    foot_wing_x: float = 104.0  # 内側へ張り出す薄型ベース端（机座標 x。50° 転倒防止の支点）
    foot_bevel: float = 1.0     # 黒ベース上縁のシャープな 45° C面
    floor_t: float = 5.6        # 底板全体の厚み
    foot_lip_h: float = 1.4     # 銀モノリス底開口の内側へ嵌る面取り付き位置決めリブの高さ
    foot_lip_w: float = 1.4     # 位置決めリブの幅
    foot_lip_gap: float = 0.14  # 銀モノリス内壁との精密すき間（ガタつき防止）
    # ウエイト収納ポケット（上面開き＝ブリッジ 0・底面完全フラット。市販 5g 幅 19mm×厚 3.8mm を2列×2〜3段重ね可）
    weight_bay_w: float = 20.4  # ポケット幅（19 mm ウエイトに余裕 +1.4 mm）
    weight_bay_l: float = 64.0  # ポケット長さ（5 g 刻み 5 連 = 58 mm が余裕で収まる）
    weight_bay_d: float = 4.2   # ポケット深さ（底板 1.4 mm 残し。上は中空なので 2〜3 段積み可能）
    weight_g: float = 180.0     # 想定内蔵ウエイト重量（5g × 36個相当。安定性計算に使用）
    weight_unit_g: float = 5.0  # ウエイト 1 個の重さ（市販の 5 g 貼り付けウエイト）
    weight_w: float = 19.0      # ウエイト 1 個の幅
    weight_t: float = 3.8       # ウエイト 1 個の厚み（積むときの 1 段の高さ）
    weight_pitch: float = 11.6  # ウエイト 1 個の長さ（5 連で 58 mm）
    pad_d: float = 8.0
    pad_h: float = 0.8          # 極薄マイクロサクションシート／薄型ゴム足想定
    pad_edge: float = 0.6
    pad_mark_w: float = 0.8
    pad_mark_depth: float = 0.4
    cable_w: float = 13.0
    cable_h: float = 7.0
    cable_sill: float = 2.0

    # ---- 親指キー、音声入力キー --------------------------------------------------
    # 親指キーは左右で同じ値を使う（キー面の座標が同じなので、机の上では左右対称になる）。
    enter_rot: float = -11.0    # 主親指キー（右 Enter・左 Space）
    thumb2_rot: float = -5.5
    thumb3_rot: float = 0.0
    click_w: float = 1.75       # 左手の角のクリック（1.75u、keycap_space.stl）
    enter_w: float = 1.25
    voice_cap: float = 14.0
    voice_sink: float = 1.8
    voice_u: float = -1.25

    # ---- 配置 ------------------------------------------------------------------
    v_front: float = -40.35
    enter_at: tuple[float, float] = (64.00, -25.50)
    thumb2_at: tuple[float, float] = (43.30, -24.50)
    thumb3_at: tuple[float, float] = (24.30, -26.50)
    wheel_v: float = -24.0
    wheel_u1: float = 75.0

    # ---- スクロールホイール（左）--------------------------------------------------
    wheel_d: float = 10.4
    wheel_len: float = 15.2
    wheel_end: float = 0.6
    wheel_rise: float = 3.2
    wheel_pad: float = 0.4
    wheel_pad_r: float = 1.4
    wheel_play: float = 0.2
    axle_d: float = 1.75
    lip_h: float = 0.0
    lip_w: float = 2.0
    # Facet coordinates: x across, y up the bezel, z into the case.
    # 左手のコーナーのキー。(名前, 種類, x, y, キャップの向き, スイッチ本体の回し)。
    #   click  1.75u の黒いクリック。縦のピッチ 17.9 mm（A-5.5.0 は 17.0 mm で、クリックの間 0.50 mm。2 個が逆向きに
    #          1.1° 回ると当たった。A-5.5.1 で下のクリックを 0.9 mm 下げ、間を 1.40 mm にした）。スイッチ本体を -90° 回し、
    #          キャップは横長のまま。
    #          ソケットはキーの奥側（-x）の下寄りに来て、エンコーダーの下を空ける
    #   voice  14 mm 角の銅色の音声入力キー（Choc V2）。上のクリックと同じ段。180° 回してソケットを下へ逃がす
    corner_keys: tuple = (
        ("click1", "click", 7.0, 1.5, 180.0, -90.0),
        ("click2", "click", 7.0, -16.4, 180.0, -90.0),
        ("voice", "voice", -16.0, 1.5, 180.0, 0.0),
    )
    corner_datum: float = 2.20
    dial_x: float = 2.5   # 上のクリックの右上の脚の穴と、エンコーダーをよける基板の切欠きの間に 0.85 mm を残す
    dial_y: float = 22.5
    dial_d: float = 20.4
    dial_t: float = 5.6
    dial_projection: float = 4.8
    dial_teeth: int = 48
    dial_knurl: float = 0.44
    dial_axle_d: float = 6.0
    dial_radial_gap: float = 0.16
    dial_gap: float = 0.563
    encoder_whd: tuple = (12.0, 12.0, 7.0)
    encoder_board: tuple = (15.0, 14.0, 1.6)
    encoder_neck: float = 1.4
    encoder_lead_x: float = -4.0
    encoder_lead_radius: float = 5.4
    encoder_lead_offset: float = 4.1  # S-bend offset of the PCB pad from the end of the lead arc.
    left_main_fpc: tuple = (65.4, 6.25, 7.5, 3.0, 4.0)
    left_wire_guide_xy: tuple = (58.55, 25.7)
    left_board_toe: tuple = (53.0, -34.8, 3.6, 4.0)
    # 左 Space のソケットは 0° だとエンコーダーの押さえピンに当たるので、180° 回す。
    left_flip_keys: tuple = ("c3r0", "c3r2", "c4r0", "c4r1", "c4r2", "space")
    corner_lower_land: tuple = (17.0, -23.6, 4.0, 3.2)
    lower_post_margin: float = 1.4
    dial_register_drop: float = 0.22
    brow_depth: float = 2.8
    brow_back_flare: float = 0.72
    # エンコーダーの押さえ。小基板を受ける横梁と足（card）はダイヤルの y から、押さえピン（2 本）と支柱はピンの頭の面の
    # y から測る。押さえピンは基板ピンと平行で、どれも頭の向き（ファセットを上る向き）へ引いて抜く。
    # A-5.5 では押さえピンと支柱をキーの穴とダイヤルの外へ出した。左は音声入力キーの穴より上、右は上のクリックの
    # 外側で、メイン基板の下を避けて低く置く（左右で高さが違う）。
    encoder_mount_x: tuple = (15.5, 18.0)   # ダイヤルの軸から押さえピンの軸まで（左、右）
    encoder_bridge_top: float = 3.7          # 横梁の上端（横梁の基準から）。ダイヤルの裏の円盤まで約 1 mm
    encoder_card_dy: float = -5.35   # 押さえの横梁と足の基準。ダイヤルの y から測る
    encoder_mount_dy: tuple = (-0.9, -8.5)  # 押さえピンの頭の面。ダイヤルの y から測る（左、右）
    encoder_pin_z: float = 20.0
    encoder_seat_gap: float = 0.10
    left_cell_counts: tuple = (9, 8, 7, 8, 3)
    # Four hand-supported configurations of the same 78 mm harness (deck coordinates).
    # A-5.5 で左のコーナーが 4 mm 手前へ出たので解き直した（長さ 78 mm、曲げ半径 5 mm 以上、コネクターから 7 mm 以上まっすぐ）。
    left_wire_service: tuple = (
        (0, (50.3, 19.575, -19.551), (11.467, 5.511, 7.081), 9.281, 6.358, 17.111),
        (5, (52.391, 17.742, -18.823), (9.551, 8.852, 13.331), 7.0, 14.852, 14.73),
        (15, (55.628, 17.565, -8.753), (9.273, 7.814, 15.225), 8.081, 12.75, 9.263),
        (25, (61.491, 15.821, -2.775), (3.966, 8.184, 20.112), 7.497, 10.283, 6.741),
    )
    # コーナー基板の基板ピン（1 本。right_lock_pin.stl と同じ形）。A-5.5 では下のクリックの外側（+x）でモジュールの腕に
    # 押さえピンと平行に挿し、頭を基板の舌に掛ける。抜くときは頭の向き（ファセットを上る向き）へ止まるまで
    # corner_pin_pull だけ引き、内側へ抜く。
    corner_pin_xy: tuple = (19.5, -11.5)   # ピンの頭の面の中心（ファセットの座標）
    corner_pin_turn: float = 0.0           # ピンの軸の向き。0 で軸が下向き、頭が上（引く向きは +y）
    corner_pin_pull: float = 11.0          # 頭の向きへ引く長さ。9.00 mm で軸が受けの穴から出きり、11.25 mm で抜き道の端に当たる
    corner_fpc: tuple = (-12.0, 6.0, 6.0, 3.0, 3.0)  # 音声入力キーを 180° 回して空いた、キーの裏の上寄り
    pocket_r: float = 1.2
    pocket_ring: float = 0.5
    pocket_ring_depth: float = 0.5

    # ---- トラックボール（右：手前内側の角のコーナーファセットに Ø 55 mm 球を面一スナップ固定）----
    # ファセットは、外向きの法線が facet_yaw と facet_elev で決まる平面。球の中心は机の座標（右手は反転する前、
    # 内側が +x）で決める。カップと窓の寸法は案 1・案 2 で共通（right_ball_cup.stl を 1 個刷れば両方に付く）。
    facet_yaw: float = 35.0     # ファセットの法線の水平の向き（机の +x から手前（-y）へ測る、度）
    facet_elev: float = 15.0    # ファセットの法線の仰角（水平から上へ、度）。カップの支持突起の重力の向きもこれで決まる
    ball_d: float = 55.0        # 市販最大規格 Ø 55 mm（Kensington SlimBlade/Expert・Perixx PERIPRO-304）
    ball_x: float = 76.5        # 球の中心（机の座標）
    ball_y: float = -18.0       # A-5.5 で 4 mm 手前へ（左のコーナーファセットも同じ量だけ動く）
    ball_z: float = 43.5        # 球の上端 71.0 mm
    ball_prot: float = 15.0     # ファセット外面からの突出量（外面での球の断面 Ø 49.0 mm。カップの前面開口は STL で Ø 49.9 mm、かかり約 2.5 mm）
    ball_gap: float = 0.25      # 球とカップ内面のすき間（ガタを抑えつつ滑らかに転がる精密クリアランス）
    ball_win_hw: float = 28.4   # 窓の半幅（片持ちの梁の裏のスリットとボウルの空洞の間に 0.85 mm 以上を残す）
    ball_win_knee: float = 10.8     # 切妻の肩の高さ
    ball_win_top_half: float = 4.9  # 屋根の水平ブリッジ半幅（全幅 9.8 mm <= 10 mm でサポート不要）
    ball_win_slope: float = 0.98    # ファセット面内の切妻勾配（15° 寝かせのファセットで実オーバーハング 43.6°）
    ball_cup_gap: float = 0.22      # 窓の縁とカップのベゼルのすき間（FDM の刷り上がりの太りを見込む）
    ball_cup_roof_gap: float = 0.36  # 窓の屋根（水平な橋）とベゼルの上の縁のすき間（ファセット面内。縦に 0.34 mm）
    ball_snap: float = 0.45         # カップの左右の爪が窓の縁より外へ出る量（窓の縁の受け溝に掛かる。0.4 mm ノズルの線幅より大きく）
    ball_flange: float = 1.8        # カップのフランジが窓より外へ出る幅（左右と下だけ。屋根側は窓の輪郭で止める）
    ball_chan_gap: float = 0.6      # カップと、角の空洞のカップを差し込む通路のすき間（切妻の天井と左右）
    facet_skirt: float = 37.0       # ファセットの枠の下から黒ベースへ下りるスカートの実オーバーハング角（度）

    # ---- 仮基板、部品外形、背面固定（長さは mm）---------------------------------
    pcb_t: float = 1.6
    pcb_key_width: float = 16.0
    pcb_plate_gap: float = 0.15
    pcb_post_d: float = 5.2
    pcb_pin_d: float = 3.25     # Ø2.90 socket collars, switch pattern from the existing deck
    pcb_leg_d: float = 2.2
    socket_size: tuple[float, ...] = (13.3, 6.9, 1.9)  # CPG135001S30 including both contacts
    socket_housing_w: float = 10.1
    socket_tab: tuple[float, ...] = (1.9, .55)
    socket_collar: tuple[float, ...] = (2.95, 1.35, 1.90)
    socket_pin_pitch_y: float = 2.2
    socket_xy: tuple[float, ...] = (-2.5, 4.85)
    mcu_size: tuple[float, ...] = (21.0, 17.8, 4.0)
    mcu_uv: tuple[float, ...] = (20.0, -17.0)
    left_mcu_uv: tuple[float, ...] = (47.7, 7.1)
    main_fpc: tuple[float, ...] = (65.4, 11.0, 7.5, 3.0, 4.0)
    power_switch: tuple[float, ...] = (10.0, -33.0, 6.0, 3.0, 2.4)
    reset_switch: tuple[float, ...] = (9.0, -27.0, 4.0, 3.0, 2.0)
    aa_size: tuple[float, ...] = (14.5, 50.5)
    aa_xy: tuple[float, ...] = (22.0, 9.5)
    aa_floor: float = 1.8
    sensor_yaw_offset: float = 5.0
    usb_size: tuple[float, ...] = (9.2, 8.5, 3.4)
    sensor_wh: tuple[float, ...] = (20.0, 18.0)
    sensor_window: tuple[float, ...] = (4.0, 4.0)
    lens_wh: tuple[float, ...] = (10.0, 10.0)
    lens_height: float = 3.4
    sensor_package: tuple[float, ...] = (10.9, 16.2, 1.65)
    package_tongue: float = 1.2
    working_distance: float = 2.4
    sensor_connector: tuple[float, ...] = (7.0, 2.8, 2.0)
    card_gap: float = 0.12
    stop_gap: float = 0.275
    rib_radius: float = 1.8
    rib_angle: float = 22.0
    lead_chamfer: float = 1.2
    rail_top: float = 4.8
    root_flare: float = 4.0
    cup_ear_x: float = 27.7
    cup_ear_y: tuple[float, ...] = (2.5, 9.5)
    cup_post_span: tuple[float, ...] = (24.8, 30.7)
    pcb_flip_keys: tuple[str, ...] = ("c0r0", "c2r2", "c3r0", "thumb3")
    board_seat_sites: tuple = ((22.5, 38.5, 45), (59.5, 39.7, 45), (53, -34, -43))
    weight_cells: tuple = (
        (42, 23, True, 9),
        (59, 31, True, 8),
        (78, 35, False, 7),
        (58, -5, True, 4),   # A-5.5 で球と一緒に 4 mm 手前へ
        (25, -29, False, 2),
    )
    def cells(self, side):
        if side == "left":
            return tuple((*cell[:3], n) for cell, n in zip(self.weight_cells, self.left_cell_counts, strict=True))
        return self.weight_cells

    weight_wall: float = 1.2
    aa_contacts: tuple[float, ...] = (3.5, 3.5)
    pin_detent: float = 0.45
    pin_flex_t: float = 1.01
    pin_arm_height: float = 2.0
    pin_split_width: float = 1.0
    pin_bump_station: float = 8.75
    pin_exit_run: float = 0.26
    pin_head_len: float = 1.2
    pin_sites_xy: tuple = ((33.0, 45.10, 0.0), (50.0, -47.05, 180.0))  # 前のピンは手前の壁に沿わせる
    card_pin_x: float = 9.45
    optical_outer_wall: float = 3.55
    card_pin_rear: float = 10.75
    stand_back_wall: float = 5.0
    board_seat_gap: float = 0.015
    right_lip_gap: float = 0.11
    weight_wall_fraction: float = 0.64
    weight_edge_gap: float = 0.35
    card_pin_z: float = -6.8
    card_withdraw: float = 10.5
    card_side_step: float = 10.0
    cheek_gap: float = 0.14
    case_pin_bore_lift: float = 0.14   # Leave 0.04 below the case pin
    foot_pin_bore_drop: float = 0.27  # Leave 0.09 above its roof
    wire_d: float = 1.8
    wire_loop_radius: float = 6.7
    wire_fold_v: float = 32.7
    wire_fold_w: float = -18.0
    wire_lead: float = 7.8
    wire_guide_radius: float = 1.1
    wire_guide_root: float = 2.35
    wire_guide_xy: tuple = (50.4, 27.0)
    wire_guide_tip: float = 1.20
    wire_guide_arc: tuple = (4.3, 135.0, 150.0)
    # 束を手で支えた代表姿勢。持ち上げ量、折り返し点・接線（基板座標）、各端の長さ。
    # A-5.5 で球が 4 mm 手前へ出て収納長が 74.39 mm になったので、同じ長さで解き直した。
    wire_service: tuple = (
        (5, (60.968, 36.122, -12.302), (4.497, -5.522, 9.487), 13.076, 20.511, 16.809),
        (15, (59.217, 34.925, 0.459), (6.237, 0.606, 6.356), 13.071, 14.362, 15.91),
        (25, (65.022, 29.883, 7.255), (0.383, -8.077, 9.937), 11.667, 16.384, 11.886),
    )
    wire_tangent: float = 8.0
    compression_modulus: float = 2000.0    # N/mm², assumed effective PLA wall modulus
    layer: float = 0.2
    # ---- キーキャップ（印刷用の実形状＝プレビューでもこのまま使う）------------------
    cap_skirt: float = 4.8
    cap_margin: float = 0.25
    cap_top: float = 12.0
    cap_taper: float = 2.2
    cap_wall: float = 0.9
    cap_roof: float = 1.4
    cap_round: float = 1.6
    voice_cap_h: float = 2.8
    stem_post: float = 5.2
    stem_slot: tuple[float, float] = (4.15, 1.32)
    stem_depth: float = 3.8

    def with_(self, **kw) -> "Params":
        return replace(self, **kw)

    # ---- 導いた値 -------------------------------------------------------------
    @property
    def encoder_card_y(self) -> float:
        return self.dial_y + self.encoder_card_dy


    @property
    def floor_top(self) -> float:
        return self.foot_h

    @property
    def foot_riser(self) -> float:
        return self.foot_h

    @property
    def stem_low(self) -> float:
        return self.sw_stem - self.sw_stem_tol

    @property
    def travel_max(self) -> float:
        return self.sw_travel + self.sw_travel_tol

    @property
    def top(self) -> float:
        return self.bezel

    @property
    def bottom(self) -> float:
        return -self.plate_t


DEFAULT = Params()
