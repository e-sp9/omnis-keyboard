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
#          市販 5g バランスウエイト収納ポケット付き薄型黒ベース（左175 g、右100 g）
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
#   A-5.7.0-35deg  M2 インサートと位置決め穴で固定。基板上面を −2.20 mm に変更。
#   A-5.7.1-35deg  背面ベゼルを黒ベースと一体化。電源スライダーと背面試験片を追加。
#   A-5.7.2-35deg  衛星基板、電池ラグの絶縁、配線経路を実基板に合わせた。
#   A-5.7.3-35deg  銀ケースの窓上の斜面を基板受けにつなぎ、舌片受けの先端を0.10 mm短くした。
#   A-5.7.4-35deg  黒ベースの底面にゴム足のくぼみを左右各6か所設けた。
#   A-5.7.5-35deg  銀ケース背面に造形後に切り取る底板を追加。
#   A-5.7.6-35deg  角窓の内側に斜面を追加。接合部とリブ横の試験片を追加。
#   A-5.7.7-35deg  小さい屋根の下にも柱を追加し、移動前にノズルを上げる。背面の遮光段を黒ベースへ移す。
MODEL = "A-5.7.7-35deg-rocker-4"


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

    # ---- 薄型ウエイト内蔵黒ベース（foot：市販 5g バランスウエイトとゴム足）--
    foot_h: float = 5.6         # 黒ベースの厚み（底床 1.4 mm + ウエイト溝 4.2 mm）
    foot_inset: float = 1.5     # 外側・手前・奥の水平引っ込み（銀ケース下端から）
    foot_step: float = 1.5
    foot_wing_x: float = 104.0  # 内側へ張り出す薄型ベース端（机座標 x。50° 転倒防止の支点）
    foot_bevel: float = 1.0     # 黒ベース上縁のシャープな 45° C面
    floor_t: float = 5.6        # 底板全体の厚み
    foot_lip_h: float = 1.4     # 銀モノリス底開口の内側へ嵌る面取り付き位置決めリブの高さ
    foot_lip_w: float = 1.4     # 位置決めリブの幅
    foot_lip_gap: float = 0.14  # 銀モノリス内壁との精密すき間（ガタつき防止）
    # ウエイト収納ポケット（上面開き。市販 5g 幅 19mm×厚 3.8mm を2列×2〜3段重ね可）
    weight_bay_w: float = 20.4  # ポケット幅（19 mm ウエイトに余裕 +1.4 mm）
    weight_bay_l: float = 64.0  # ポケット長さ（5 g 刻み 5 連 = 58 mm が余裕で収まる）
    weight_bay_d: float = 4.2   # ポケット深さ（底板 1.4 mm 残し。上は中空なので 2〜3 段積み可能）
    weight_g: float = 180.0     # 搭載量の上限。安定性の計算には左右の区画に実際に収まる枚数を使う
    weight_unit_g: float = 5.0  # ウエイト 1 個の重さ（市販の 5 g 貼り付けウエイト）
    weight_w: float = 19.0      # ウエイト 1 個の幅
    weight_t: float = 3.8       # ウエイト 1 個の厚み（積むときの 1 段の高さ）
    weight_pitch: float = 11.6  # ウエイト 1 個の長さ（5 連で 58 mm）
    # 3M SJ-5302。机とのすき間はゴム足の高さからくぼみの深さを引く。
    pad_d: float = 7.9
    pad_h: float = 2.2
    pad_pocket_d: float = 8.6
    pad_pocket_depth: float = 0.6
    pad_pocket_edge: float = 2.6
    cable_w: float = 9.6
    cable_h: float = 4.0
    cable_sill: float = 1.7  # 旧版との互換用。長丸穴の高さは背面基板の座面から決まる。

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
    dial_projection: float = 4.00  # 平らな外面を保ち、受けの前壁を内側へ0.80厚くする
    dial_teeth: int = 48
    dial_knurl: float = 0.44
    dial_axle_d: float = 6.05
    dial_radial_gap: float = 0.035
    dial_gap: float = 0.81
    dial_room: float = 0.78
    dial_outer_flat_y: float = 2.20
    dial_flat_gap: float = 0.060
    dial_inner_flat_gap: float = 0.042
    # EC12E-085 STEP + D32。D-031で外径、内径、平面位置、差し込み深さを実測する。
    dial_socket_d: float = 3.10
    dial_flat_y: float = 0.55
    dial_key_gap: float = 0.095
    dial_engagement: float = 2.40
    dial_hub_d: float = 9.20
    encoder_whd: tuple = (12.4, 13.2, 5.80)
    encoder_tip: float = 8.50
    encoder_shoulder: float = 5.85
    encoder_face_gap: float = 0.20
    sk1_relief: float = 0.18
    sk2_margin: float = 0.50
    sk2_fit: float = 0.25
    encoder_board: tuple = (16.8, 16.0, 1.6)
    encoder_front: float = 7.0
    encoder_neck: float = 2.6  # 固定する基板の高さ。ダイヤルの着座は軸先端で決める
    encoder_lead_x: float = -4.0
    encoder_lead_radius: float = 5.4
    encoder_lead_offset: float = 4.1  # S-bend offset of the PCB pad from the end of the lead arc.
    left_main_fpc: tuple = (60.083, -16.431, 11.0, 4.25, 2.95)
    left_wire_guide_xy: tuple = (58.55, 25.7)
    left_wire_tip_xy: tuple = (55.2, 28.75)
    left_board_toe: tuple = (53.0, -34.8, 3.6, 4.0)
    # 左 Space のソケットは 0° だとエンコーダーの押さえに当たるので、180° 回す。
    left_flip_keys: tuple = ("c3r0", "c3r2", "c4r0", "c4r1", "c4r2", "space")
    corner_lower_land: tuple = (17.0, -23.6, 4.0, 3.2)
    lower_post_margin: float = 1.4
    dial_register_drop: float = 0.22
    brow_depth: float = 2.8
    brow_back_flare: float = 0.72
    # 押さえの両端を裏側からM2ネジで固定する。
    encoder_mount_x: tuple = (15.5, 18.0)   # ダイヤルの軸から押さえのネジの軸まで（左、右）
    encoder_bridge_top: float = 5.1          # 横梁の上端（横梁の基準から）。ダイヤルの裏の円盤まで約 1 mm
    encoder_card_dy: float = -5.35   # 押さえの横梁と足の基準。ダイヤルの y から測る
    encoder_mount_dy: tuple = (1.65, -8.5)  # 押さえのネジ頭の面。ダイヤルの y から測る（左、右）
    encoder_head_z: float = 20.0
    encoder_seat_gap: float = 0.10
    corner_pull: float = 8.5
    corner_roll: float = -4.1
    left_cell_counts: tuple = (9, 9, 9, 8)
    corner_fpc: tuple = (-13.6, 6.8, 11., 4.25, 2.95)  # 音声入力キーを 180° 回して空いた、キーの裏の上寄り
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
    # The same joint data drives the cutters, assembly, gauges and section views.
    insert_hole_d: float = 3.00
    insert_depth: float = 4.85
    insert_length: float = 4.0
    encoder_depth: float = 5.85
    insert_chamfer: float = 0.35
    insert_boss_d: float = 6.4
    m2_clear_d: float = 2.30
    m2_head_d: float = 4.50
    m2_head_depth: float = 2.60
    dowel_d: float = 1.60
    dowel_gap: float = 0.08
    key_head_d: float = 2.60
    key_head_gap: float = 0.058
    key_pcb_gap: float = 0.041
    key_head_h: float = 1.20
    key_depth: float = 1.40
    seat_t: float = 2.20
    plate_screws: tuple = ((-2.3, -26.5), (18.5, 38.5), (32.0, -13.0), (69.5, -13.0))
    plate_locators: tuple = ((-10.35, 15.6), (47.0, -35.20))
    tongues: tuple = (3.0, 29.0)
    def supports(self,side):
        # Opposite socket orientations leave different gaps between the pins.
        return ((-7.6, 11.), (26.55 if side=='right' else 25., 40.), (72.25, 18.40 if side == "left" else 18.55))

    deck_screws: tuple = ((-5.0, -32.5), (-3.5, 32.65))
    base_screws: tuple = ((24.0, -36.6), (28.5, 38.5), (88.5, 35.0))
    corner_screws: tuple = ((-17.0, -13.2), (19.5, -9.5))
    corner_locators: tuple = ((-6.7, -5.0), (15.9, 1.0))
    clamp_screws: tuple = ((-10.5, -35.2), (10.5, -35.2))
    optical_screws: tuple = ((-10.6, -3.2), (14.2, -3.2))
    optical_locators: tuple = ((-9.5, 2.6), (12.95, 2.6))
    rear_screws: tuple = ((-14.5, -7.85), (14.5, -7.85))
    rear_locators: tuple = ((-14.5, -3.1), (6.7, -4.6))
    rear_origin: tuple = (50.0, 42.45, 7.96)
    sh_stroke: float = 3.2
    switch_x: float = 12.8
    aa_lug: tuple = (8.0, 6.35, 1.6)
    lug_setback: float = 0.45
    lug_wrap: float = 0.25
    lug_floor_relief: float = 0.40
    lug_end_relief: float = 1.365
    battery_wire_d: float = 1.70
    battery_radius: float = 2.65
    battery_free_length: float = 84.
    battery_pad_angle: float = 30.
    negative_pad_angle: float = -29.
    pad_straights: tuple = (1.90, .50)
    minus_terminal_bond: float = .60
    negative_free_length: float = 86.
    lug_tolerance: float = .10
    aa_height: float = 14.0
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
    mcu_size: tuple[float, ...] = (10.0, 15.0, 2.5)
    mcu_uv: tuple[float, ...] = (10.9, -30.0)
    left_mcu_uv: tuple[float, ...] = (10.9, -30.0)
    main_fpc: tuple[float, ...] = (62.053, 10.949, 9.0, 4.25, 2.95)
    power_switch: tuple[float, ...] = (10.0, -33.0, 6.0, 3.0, 2.4)
    reset_switch: tuple[float, ...] = (9.0, -27.0, 4.0, 3.0, 2.0)
    aa_size: tuple[float, ...] = (17.0, 57.0)
    aa_xy: tuple[float, ...] = (24.73, -1.182)  # ラグの先端と底ねじ座ぐりの間にも外周を残す
    lug_wire_xy: tuple = (2.41, 5.16)
    battery_pads: tuple = ((14.70, 3.64), (18.90, 3.64))
    # BH-311-1D 負極端子は暫定包絡（幅、箱からの突出、床からの上端）。
    minus_tab: tuple = (5.0, 2.10, 10.0)
    minus_exit: tuple = (1.35, 5.0)  # 端面からの距離、床からの高さ
    minus_channel: tuple = (6.57, 5.218)  # 箱中心から+x、端面から手前
    battery_channel_offset: float = 6.30
    battery_channel_forward: float = .178
    battery_channel_gap: float = .16
    battery_throat: float = 1.56
    battery_clips: tuple = ((8.6, 10.8), (11.8, 14.0))
    tie_eye: float = 1.30
    tie_edge: float = .82
    tie_reach: float = 4.10
    tie_upper_reach: float = 3.38    # 正極の上段だけプレートねじ頭をよける
    tie_depth: float = 3.60
    aa_play: float = 0.42
    aa_length_tol: float = 1.0
    aa_end_play: float = .66
    aa_measured_h: float = 14.0  # 組み込む箱の実測高で受けの高さを指定する。既定は公称値
    aa_terminal_well: float = 1.26
    aa_floor: float = 0.4
    # ---- 底面の電池蓋（Issue #46、てこ蓋）---------------------------------------------
    # 黒ベースの底を foot_extra だけ下へ足し、その厚みに蓋を収める。上の形状は座標も形も変えない
    # （この版の机の座標は「足す前の底面」が z = 0、新しい底面は z = -foot_extra）。
    # BH-311-1D は開口を下にし、旧位置から奥へ 0.168 mm 移す。箱の天面（裏返したので上）は z = aa_floor + aa_height で、
    # 押さえ板と箱の縁で高さを決める。箱の縁の下には、背の高い箱でも当たらない受けを残す。
    foot_extra: float = 5.0      # 箱を 1.2 mm 下げ、蓋の皮と電池の逃げを足す
    aa_axis: float = 8.35        # 電池の軸の高さ。箱の天面から（別型番 BH-311-1A の図面 3111A-1099 の端面図の読み取り値。実測で直す）
    aa_axis_tol: float = 0.30    # 上の読み取り値に見込む誤差（実測前）
    aa_box_tol: float = 0.50     # 箱の幅と高さの仮公差
    aa_cell_d: tuple = (13.5, 14.5)   # IEC 60086 LR6／HR6 の直径の最小と最大
    aa_cell_l: tuple = (49.2, 50.5)   # 同じく長さ
    aa_sill: float = 0.62        # 箱の縁の下の受けを、公称の縁から下げる量（高さ +0.5 mm の箱でも天面が上がらない）
    terminal_lift: float = 0.40  # ラグ基板と負極端子の下端。箱の開口面から（被覆と公差 0.35 mm を床の上に取る）
    door_skin: float = 1.20      # 電池の真下に残す蓋の厚み
    door_cell_gap: float = 2.60  # 最大径の電池と蓋のすき間（軸の読み取り誤差 0.30、取り出し用の帯 0.15、造形 0.10、5 N で押したたわみを見込む）
    door_ribbon: float = 0.15    # 取り出し用の帯の厚み（二つ折りのポリイミドテープなど）
    door_gap: float = 0.44       # 蓋と開口の水平すき間（底面に見える目地の幅）
    door_x: tuple = (-15.63, 9.27)   # 蓋の外側と内側の縁（箱の中心から）。外側はゴム足のくぼみ、内側はウエイト区画の壁で決まる
    door_chamfer: float = 6.06
    door_end: float = 26.98      # 蓋の前後の縁（箱の中心から）。最大長の電池が通る
    door_hinge: float = 7.10     # 支点の軸（箱の中心から外側へ）。電池の荷重は、この腕の長さでしか蓋を開けない
    door_pivot_z: float = 1.50   # 支点の高さ（新しい底面から）
    door_tilt: float = 14.0      # 外すときの傾き（度）
    door_dog_y: float = 14.2      # 歯の位置（中心から前後へ）
    door_dog_width: float = 9.2   # 荷重を受ける歯の幅
    door_pad: tuple = (2.8, 8.0, 13.39)  # 復帰材の幅、長さ、自由高さ
    strap: tuple = (2.43, 1.00)  # 電池箱の浮きを止める L 字の板の幅と厚み
    sensor_yaw_offset: float = 5.0
    usb_size: tuple[float, ...] = (8.94, 7.35, 3.26)
    sensor_wh: tuple[float, ...] = (30.10, 18.0)
    sensor_window: tuple[float, ...] = (16.96, 8.60)
    sensor_window_x: float = 2.52
    sensor_centre_x: float = 1.55
    lens_x: float = 1.15
    lens_gap: float = 0.40
    lens_seat: float = 1.25
    solder_gap: float = 0.25
    solder_depth: float = 1.20
    lens_wh: tuple[float, ...] = (12.90, 8.25)
    lens_height: float = 3.4
    sensor_package: tuple[float, ...] = (16.2, 10.1, 1.65)
    package_tongue: float = 1.2
    working_distance: float = 2.4
    sensor_connector: tuple[float, ...] = (9.0, 2.4, 2.95)  # 6線の直付け部と被覆の包絡
    sensor_port_x: float = .70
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
    pcb_flip_keys: tuple[str, ...] = ("c0r0", "c1r2", "c2r1", "c2r2", "c3r0", "thumb3")
    board_seat_sites: tuple = ((22.5, 38.5, 45), (59.5, 39.7, 45), (53, -34, -43))
    weight_cells: tuple = (
        (41.5, 9.4, True, 8),
        (59.75, 13.1, False, 8),
        (77.0, 31.0, True, 8),
        (58, -5, True, 4),   # A-5.5 で球と一緒に 4 mm 手前へ
    )
    def cells(self, side):
        if side == "left":
            return tuple((*cell[:3], n) for cell, n in zip(self.weight_cells, self.left_cell_counts, strict=True))
        return self.weight_cells[:1] + self.weight_cells[2:]

    weight_wall: float = 1.2
    right_lip_gap: float = 0.11
    weight_wall_fraction: float = 0.64
    weight_edge_gap: float = 0.35
    cheek_gap: float = 0.14
    wire_d: float = 1.8
    # PR #7 e297799、SH樹脂本体の中心。左右を反転する前の (u,v,角度)。
    main_angles: tuple = (68., 43.)
    rear_headers: tuple = (
        ((6.231, 34.401, 184.), (61.614, 38.318, 145.)),
        ((6.331, 34.521, 184.), (61.200, 30.700, 180.)),
    )
    wire_loop_radius: float = 6.7
    wire_fold_v: float = 32.7
    wire_fold_w: float = -18.0
    wire_guide_radius: float = 1.1
    wire_guide_root: float = 2.35
    wire_guide_xy: tuple = (52.25, 26.8)
    wire_guide_tip: float = 1.20
    wire_guide_arc: tuple = (4.3, 135.0, 150.0)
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
    def pad_lift(self) -> float:
        return self.pad_h - self.pad_pocket_depth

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
