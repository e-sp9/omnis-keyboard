"""Omnis REV.0 の寸法。

長さは mm、角度は度。値を変えたら build.py → check.py → render.py の順に出し直す。
座標は「キー面の座標」(u, v, w) で書く。

    u : 行の向き。外側（小指側）から内側（親指側）へ。小指の列の中心が 0。
    v : 列の向き。手前から奥へ。中指の列の手前のキーの中心が 0。
    w : キー面に垂直。スイッチが載る面（スイッチ板の上面）が 0、上が正。

左右とも「内側が +u」の向きで作り、右手は最後に左右を反転する。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

MODEL = "REV.0"

# Fixed tooling shared by the full case, cell gauge and fit coupon.
AA_X, AA_Y, AA_Z = 23.8, 29.0, 9.35
AA_PIVOT = (-15.6, 16.60)
AA_BOLTS = ((6.6, -21.6, 6.65), (6.6, 21.40, 6.65),
            (36.55, -14.15, 7.65), (36.55, 23.72, 7.65))
AA_PILOT = 1.78
AA_MOUTH = 2.40
AA_LEAD = 0.40
INSERT_DIAMETERS = (3.22, 3.24, 3.25)
AA_LUG = (8.0, 6.35, 1.60)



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

    # ---- くびれ造形（下膨れを消す 38° アンダーカット、全斜面 45° 以内）--------
    cheek_under_z: float = 15.0    # 内側壁のくびれが始まる高さ（机座標 z）
    cheek_under_deg: float = 38.0  # 下へ向かって内側へ絞り込む角度（38° <= 45° でサポート不要）
    front_under_z: float = 0.0     # 手前壁は垂直に落としてプレート差し込み部と干渉しないようにする
    front_under_deg: float = 0.0

    # ---- キー配置（Kailh Choc V2、基準ピッチ 17 mm）--------------------------------
    pitch: float = 17.0
    cap: float = 16.5           # 1u のキーキャップの外形（17 mm ピッチ用）
    rows: int = 3
    # 小指側から順に、ホーム段の中指を基準にした前後差、列ごとの行ピッチ、内側への補正量。
    stagger: tuple[float, ...] = (-12.60, -8.0, 0.0, -3.10, -3.75)
    row_pitch: tuple[float, ...] = (16.80, 17.0, 17.0, 16.85, 16.85)
    column_offset: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, -0.15)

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
    back_cut_v: float = 9.25
    chamfer_top: float = 0.85   # 上面と側面の間のシャープな1段C面
    # Sculpted crest. Intercepts in the deck and desk frames respectively.
    crest_front: float = 112.65
    crest_rear: float = 121.5
    shoulder: float = 136.3
    flank: float = 123.3
    crest_bevel: float = 2.15
    light_length: float = 14.0
    light_reach: float = 2.15
    pcb_front_clip: float = 106.0
    pcb_rear_clip: float = 115.5
    chamfer_soft: float = 0.0
    chamfer_corner: float = 1.6  # 縦の角の面取り
    corner_blend: float = 0.0
    wall: float = 1.8           # アッパーケースの壁の厚み
    well_chamfer: float = 0.25

    # ---- プレートとアッパーケースの合わせ目 ---------------------------------------------
    seam: float = 3.1
    seat_land: float = 0.4
    plug_gap: float = 0.20

    # ---- 薄型ウエイト内蔵ボトムベース（foot：市販 5g バランスウエイトとゴム足）--
    foot_h: float = 5.6         # ボトムベースの厚み（底床 1.4 mm + ウエイト溝 4.2 mm）
    seam_reveal: float = 0.15   # 合わせ目でボトムベースを控える水平量。嵌合のがたでボトムベースが外へ出ない値
    keel_z: float = 2.0         # アッパーケースの壁が内へすぼまらない外側・奥で、ボトムベースの面を内へ折る高さ（底面から）
    keel_deg: float = 37.0      # 同じ所で、折り目から机ぎわまでを絞る角度（鉛直から）
    floor_t: float = 5.6        # 底板全体の厚み
    foot_lip_h: float = 1.4     # アッパーケース底開口の内側へ嵌る面取り付き位置決めリブの高さ
    foot_lip_w: float = 1.4     # 位置決めリブの幅
    foot_lip_gap: float = 0.14  # アッパーケース内壁との精密すき間（ガタつき防止）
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
    # くぼみの中心（左の机座標）。2番目と3番目を結ぶ線は、右 Enter の転倒力を決める 35° の線に載せる。
    pad_sites: tuple = ((7.52, -32.05), (82.10, -32.16), (96.96, -10.93),
                        (96.90, 28.50), (8.10, 29.68), (54.00, 36.88))
    cable_w: float = 9.6
    cable_h: float = 4.0
    cable_sill: float = 1.7  # 旧版との互換用。長丸穴の高さは背面基板の座面から決まる。

    # ---- 親指キー、音声入力キー --------------------------------------------------
    # 親指キーは左右で同じ値を使う（キー面の座標が同じなので、机の上では左右対称になる）。
    enter_rot: float = -11.0    # 主親指キー（右 Enter・左 Space）
    thumb2_rot: float = -5.5
    thumb3_rot: float = 0.0
    enter_w: float = 1.25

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
    # Facet coordinates: x towards the front, y up the bezel, z into the case.
    # 左手のコーナーのキー。(名前, 種類, x, y, キャップの向き, スイッチ本体の回し)。
    # 手前に上下のクリック、上段に1.75uの音声入力キー。
    latch_y: tuple = (-13.0, -1.0)
    rear_latch_y: tuple = (-13.0, .72)
    latch_w: float = 5.4
    latch_t: float = 1.4
    latch_land: float = 25.95
    latch_clearance: float = 0.20
    latch_engagement: float = 0.46
    control_clearance: float = .35
    control_clip: float = 1.60
    corner_keys: tuple = (
        ("click1", "alpha", 16.06, 4.08, 0., 90.),
        ("click2", "alpha", 16.06, -14.08, 0., 270.),
        ("voice", "voice", 0., 22.26, 0., 90.),
        ("macro", "macro", -17.18, -5.00, 90., 0.),
    )
    corner_sink: float = 3.20
    corner_datum: float = 5.40
    # ドラムの軸はモジュールの x 方向
    dial_x: float = 0.0
    dial_y: float = -11.0
    dial_axis_z: float = 6.80
    dial_d: float = 30.4
    dial_w: float = 8.40         # ドラムの幅
    dial_t: float = 1.40         # 軸先端に着座する円板の厚さ
    dial_web: float = 1.80       # ハブの外からリムまでの増し厚
    dial_bore: float = 24.40     # エンコーダーの胴を納める内径
    dial_edge: float = 0.60
    dial_slot_gap: float = 1.10
    dial_slot_clip: float = 0.50  # 窓の四隅の面取り。ドラムの角の面取りと平行にする
    dial_body_relief: float = 0.50  # 八角枠の裏で、エンコーダーの胴の角を逃がす深さ
    dial_tip_width: float = 0.42
    dial_teeth: int = 52
    dial_knurl: float = 0.60
    dial_axle_d: float = 6.05
    dial_measured_d: float = 0.0  # 0 は軸径公差全域。実測軸だけに合わせるときは dial_axle_d と同じ実測値を入れる
    dial_radial_gap: float = 0.035
    dial_gap: float = 1.115
    dial_outer_flat_y: float = 2.20
    dial_flat_gap: float = 0.060
    dial_inner_flat_gap: float = 0.042
    # EC12E-085 STEP + D32。実機で外径、内径、平面位置、差し込み深さを実測する。
    dial_socket_d: float = 3.10
    dial_flat_y: float = 0.55
    dial_key_gap: float = 0.095
    dial_engagement: float = 2.55
    dial_hub_d: float = 11.80
    dial_rib_tip_d: float = 5.85           # ハブの圧入パッド3か所の先端を通る円の径（軸は 6.05）
    encoder_side: int = -1       # 小基板が立つ側。閉じた円板（+x 側）が使う人を向く
    encoder_whd: tuple = (12.4, 13.2, 5.80)
    encoder_tip: float = 8.50
    encoder_shoulder: float = 5.85
    # 小基板は窓に垂直に立つ長方形。軸が原点、+x が窓の下、+y が窓の外。
    encoder_board: tuple = (28.0, 19.5, 1.6)
    encoder_front: float = 3.1
    encoder_ear_xy: tuple = (11.5, -13.4)  # M2×5 の穴の中心（±x）。ドラムの外側を通る
    encoder_boss_wall: float = 8.85
    encoder_seat_gap: float = 0.10
    encoder_lead_x: float = 11.9
    encoder_lead_y: tuple = (-1.70, -4.24, -6.78)
    corner_lead_x: tuple = (12.40, 14.94, 17.48)
    corner_lead_y: float = 2.10
    # 押さえは小基板の裏に沿う梁。M2×6 の2本でモジュールの背面に留める。
    retainer_screws: tuple = ((-25.40, -19.45), (-21.30, 13.20))
    retainer_grip: float = 3.00
    retainer_cheek: float = 5.25
    retainer_z: tuple = (16.60, 26.00)
    retainer_y: tuple = (-26.0, 4.0)
    retainer_window: tuple = (-13.4, 3.3)
    # R1 の内隅加工前の輪郭。+x 側の突起で軸受を保持する。
    corner_board: tuple = (
        (-24.85, -15.9), (-18., -15.9), (-18., -14.3), (-10.5, -14.3), (-8.9, -14.3), (-8.9, -7.5),
        (-10.5, -7.5), (-10.5, -3.4), (-8.9, -3.4), (-8.9, 5.15),
        (7.32, 5.15), (7.32, 0), (7.8, -1), (7.8, -8), (5.88, -8),
        (5.88, -14), (7.8, -14), (7.8, -22.2), (23.5, -22.2),
        (24.85, -19), (24.85, 10.4), (9.6, 26.1), (5.2, 30.5), (-5.2, 30.5), (-9.6, 26.1),
        (-18, 18.8), (-18, 6.8), (-24.98, 6.8), (-24.98, -1.98), (-25.93, -1.98),
        (-25.93, -8.55), (-24.85, -8.55))
    corner_board_inner: float = 9.7
    corner_bridge_y: float = 5.15
    left_wire_guide_xy: tuple = (58.50, 22.30)
    left_wire_tip_xy: tuple = (55.2, 28.75)
    left_board_toe: tuple = (53.0, -34.8, 3.6, 4.0)
    # Space はキーと同じ 349°。向きを反転するのは以下の 6 キー。
    left_flip_keys: tuple = ("c0r2", "c3r0", "c3r2", "c4r0", "c4r1", "c4r2")
    corner_lower_land: tuple = (16.05, -24.05, 2.50, 3.0)
    lower_post_margin: float = 1.4
    corner_pull: float = 9.8
    corner_roll: float = -4.1
    left_cell_counts: tuple = (9, 9, 9, 8)
    corner_fpc: tuple = (0.0, 7.40, 10., 2.9, 4.25)
    sh_mated: float = 6.3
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
    ball_y: float = -18.0       # 左のコーナーファセットも同じ量だけ動く
    ball_z: float = 43.5        # 球の上端 71.0 mm
    ball_prot: float = 15.0     # ファセット外面からの突出量（外面での球の断面 Ø 49.0 mm。カップの前面開口は STL で Ø 49.9 mm、かかり約 2.5 mm）
    ball_gap: float = 0.25      # 球とカップ内面のすき間（ガタを抑えつつ滑らかに転がる精密クリアランス）
    ball_win_hw: float = 28.4   # 35°窓の半幅
    ball_win_knee: float = 10.8     # 切妻の肩の高さ
    ball_win_top_half: float = 4.9  # 屋根の水平ブリッジ半幅（全幅 9.8 mm <= 10 mm でサポート不要）
    ball_win_slope: float = 0.98    # ファセット面内の切妻勾配（15° 寝かせのファセットで実オーバーハング 43.6°）
    ball_cup_gap: float = 0.22      # 窓の縁とカップのベゼルのすき間（FDM の刷り上がりの太りを見込む）
    ball_cup_roof_gap: float = 0.36  # 窓の屋根（水平な橋）とベゼルの上の縁のすき間（ファセット面内。縦に 0.34 mm）
    ball_snap: float = 0.45         # カップの左右の爪が窓の縁より外へ出る量（窓の縁の受け溝に掛かる。0.4 mm ノズルの線幅より大きく）
    ball_flange: float = 1.8        # カップのフランジが窓より外へ出る幅（左右と下だけ。屋根側は窓の輪郭で止める）
    ball_chan_gap: float = 0.6      # カップと、角の空洞のカップを差し込む通路のすき間（切妻の天井と左右）
    facet_skirt: float = 37.0       # 手前の壁から枠の下へ回り込む面を決めるスカートの実オーバーハング角（度）
    bezel_apron: float = 1.5        # 八角枠の下の辺より下へ、ファセットの面を延ばす水平量（ここから下を絞る）

    # ---- 仮基板、部品外形、背面固定（長さは mm）---------------------------------
    # The same joint data drives the cutters, assembly, gauges and section views.
    insert_hole_d: float = 3.22
    insert_depth: float = 4.85
    insert_length: float = 3.0
    insert_od: float = 3.50
    encoder_depth: float = 5.85
    insert_mouth_d: float = 3.74
    insert_land: float = 0.24
    insert_relief: float = 0.70
    insert_boss_d: float = 6.4
    m2_clear_d: float = 2.30
    m2_head_d: float = 4.50
    m2_head_depth: float = 2.60
    dowel_d: float = 1.60
    dowel_gap: float = 0.08
    # The blind socket and the board hole are fixed mating datums.
    key_socket_d: float = 2.716
    key_head_d: float = 2.47
    key_stem_d: float = 1.59
    key_head_lead: float = 0.235
    key_head_cut: float = 0.125
    key_tip_lead: float = 0.48
    key_tip_cut: float = 0.24
    corner_pin_d: float = 1.32
    corner_pin_relief: float = 0.04
    corner_pin_lead: float = 0.60
    corner_pin_cut: float = 0.20
    retainer_clear_d: float = 2.40
    key_pcb_gap: float = 0.041
    key_head_h: float = 1.20
    key_depth: float = 1.40
    seat_t: float = 2.20
    plate_screws: tuple = ((-2.3, -26.5), (18.5, 38.5), (32.0, -13.0), (72.80, -15.25))
    plate_locators: tuple = ((-10.35, 14.85), (47.0, -35.20))
    tongues: tuple = (3.0, 29.0)
    pcb_relief: float = 0.20

    @property
    def support_z(self):
        return -self.seat_t - self.pcb_t - self.pcb_relief

    def web_v(self, side):
        # 窓の屋根とカップの着脱経路に合わせた、基板受けの縦リブの位置。
        return 18.40 if side == "left" else 18.55

    def supports(self, side):
        # Opposite socket orientations leave different gaps between the pins.
        return ((-7.6, 12.40), (26.40, 38.65), (72.25, 15.15 if side == "left" else 15.30))

    deck_screws: tuple = ((-5.0, -32.5), (-3.5, 33.45))
    base_screws: tuple = ((24.0, -36.6), (28.5, 38.5), (88.5, 35.0))
    corner_screws: tuple = ((-13.0, 15.5), (13.0, 15.5))
    corner_locators: tuple = ((-22.9, 4.7), (22.94, -5.01))
    clamp_screws: tuple = ((-10.5, -35.2), (10.5, -35.2))
    optical_screws: tuple = ((-10.6, -3.2), (14.2, -3.2))
    optical_locators: tuple = ((-9.5, 2.6), (12.95, 2.6))
    rear_screws: tuple = ((-14.5, -7.85), (14.5, -7.85))
    rear_locators: tuple = ((-14.5, -3.1), (6.7, -4.6))
    rear_origin: tuple = (50.0, 42.45, 7.96)
    sh_stroke: float = 3.2
    switch_x: float = 12.8
    battery_wire_d: float = 1.70
    battery_radius: float = 2.65
    battery_pad_angle: float = 30.
    negative_pad_angle: float = -29.
    pad_straights: tuple = (1.90, .50)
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
    power_switch: tuple[float, ...] = (10.0, -33.0, 6.0, 3.0, 2.4)
    reset_switch: tuple[float, ...] = (9.0, -27.0, 4.0, 3.0, 2.0)
    battery_pads: tuple = ((14.70, 3.64), (18.90, 3.64))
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
    pcb_flip_keys: tuple[str, ...] = ("c0r0", "c0r2", "c1r2", "c2r1", "c2r2", "c3r0", "thumb3")
    board_seat_sites: tuple = ((22.5, 38.5, 45), (59.5, 39.7, 45), (53, -34, -43))
    weight_cells: tuple = (
        (41.5, 9.4, True, 8),
        (59.75, 13.1, False, 8),
        (77.0, 31.0, True, 8),
        (58, -5, True, 4),   # トラックボールの下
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
    wire_loop_radius: float = 6.7
    wire_fold_v: float = 30.80
    wire_fold_w: float = -18.0
    wire_guide_radius: float = 0.65
    wire_guide_root: float = 2.20
    wire_guide_xy: tuple = (52.25, 25.25)
    wire_guide_tip: float = 1.20
    wire_guide_arc: tuple = (4.3, 135.0, 150.0)
    compression_modulus: float = 2000.0    # N/mm², assumed effective PLA wall modulus
    layer: float = 0.2
    # ---- キーキャップ（印刷用の実形状＝プレビューでもこのまま使う）------------------
    cap_margin: float = 0.25
    cap_round: float = 1.75
    stem_post: float = 5.2
    stem_slot: tuple[float, float] = (4.15, 1.32)
    stem_depth: float = 3.8

    def with_(self, **kw) -> "Params":
        return replace(self, **kw)

    # ---- 導いた値 -------------------------------------------------------------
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


# Right window only. The left insert, common hull and internal
# opening locators still use ball_win_* above. Dimensions in mm and degrees.
WINDOW_HW, WINDOW_KNEE, WINDOW_TOP_HALF = 29.55, 11.79, 7.07
# Put the three 3 mm seat floors on layer boundaries (Z=14.6, 19.6, 19.6).
# Solve the optical constraint in bezel.seat_directions for the side elevation.
SEAT_R, SEAT_FRONT, SEAT_SPREAD = 1.50, 7.13097512, 39.67096442
TURN = 18
DEPTH, BORE, OD, TIP = 3.6, 27.99, 27.70, 28.74
# Each slot takes a rigid lug. A separate, bed-supported leaf is part
# of the fixed cup. All angles here are in the locked cup frame.
START = (91.15, 224.5, 314.5)
SHOULDER = (-31.05, -25.1)
ENTRY = (SHOULDER[0] - 0.4, SHOULDER[1] + 0.5)
STOP = TURN + SHOULDER[1]
# Compensate the rounded ends of the sliced lug and slot at the 0° stop.
# Applied only at STL export. The assembled CAD uses the nominal datum.
PRINT_STOP = STOP - 0.057
LAND, RAIL, CLEAR = 1.6, OD + 0.17, 0.14
RACK = TIP + CLEAR
ROOT, FOLLOWER = -4.7, (13.95, 16.55)
BEAM_R, BEAM_W, BEAM_H = 28.57, 1.493, 1.0
ARM_LENGTH = math.radians(sum(FOLLOWER) / 2 - ROOT) * (BEAM_R + BEAM_W / 2)
CONTACT_R, LEDGE, PRELOAD = 27.83, 28.31, 0.2
SHOE = (-4.28, 15.17)
# The enlarged throat changes the sliced cam. Advance the lead-in by
# 0.003 degrees to retain the three 0.027–0.031 mm locked deflections.
CAM = [(-2.583, OD), (-1.44, CONTACT_R + 0.232), (-0.55, CONTACT_R + 0.232), (1.25, OD)]
WELL = 30.6
HEIGHT, BEVEL, LIP_BEVEL = 1.60, 0.35, 0.50
REVEAL, LAP = 0.15, 0.86
LIP_R, LIP_Y = 25.18, 0.028
RIM = 3.8

STAND_ANGLE = 15
STAND_Y = -37.6
FLANGE = 1.10
BEVEL_Z = 0.9
FLANGE_FACES = ((0, 17, WINDOW_HW), (180, 17, WINDOW_HW), (270, 31, 29.422))
