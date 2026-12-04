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
#   A-5.3.1-25deg  案 2（バランス型）：ファセットの法線を内側から手前へ 25° 振り（facet_yaw）、上へ 15° 起こし
#          （facet_elev）、球を内側の壁の手前寄りへ奥へ押し込んだ。銀モノリスの凸包はファセットの面で切り、手前の
#          壁より手前へ出さない。右手の傾斜台の内側の壁は高さ 74 mm から下を 12° に立てて詰めた。プレート、左手、
#          キーキャップの形は A-5.3 と同じ（STL もバイト単位で同じ）
#   A-5.3.2-25deg  案 2 の実物の試作で、球を入れるとカップが重さで内側へ外れたので、カップの爪の梁を下端だけで
#          つながる片持ちにし、爪を非対称の のこぎり歯（掛かり 0.50 mm）にした。窓の半幅を 28.4 mm に広げ、背面
#          ロック支柱を背面の輪の中ほどまで伸ばした。球の位置と向き、右の黒ベースの座面とゴム足は A-5.3.1 と同じ。
#          刷る前のレビューで、片持ちの梁が回りながらたわみ、爪の下の端が受け溝から抜けきらないと分かったので、
#          爪を梁の上端寄りに短くし（掛かり 0.45 mm）、梁を薄く、スリットを広げ、梁の上端の裏のつながりを切った
#          （刷っていないので、MODEL は変えない）
MODEL = "A-5.3.2-25deg"


@dataclass(frozen=True)
class Params:
    # ---- 姿勢 ---------------------------------------------------------------
    # 手首が最も自然な左右 50° チルト＋前後 0°（垂直・水平ラインが引き立つ建築的プロポーション）。
    tilt: float = 50.0          # 左右の傾き。内側が高い
    slope: float = 0.0          # 前後の傾き
    tilt_nominal: float = 50.0  # プレートの端面と、右手のファセットを決めた姿勢（ファセットはこの姿勢専用）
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
    hole: float = 14.1
    clip_t: float = 1.4
    clip_alt: float = 1.2
    clip_w: float = 6.0
    clip_d: float = 0.8
    bezel: float = 4.5
    plate_t: float = 3.2
    well_gap: float = 0.35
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
    # 右手の黒ベースだけは、銀モノリスの底の壁（厚み 1.8 mm）がどの辺でも黒ベースの平らな上面に 1.0 mm 載るよう、
    # 引っ込みと上縁の C 面を小さくする（0.4 + 0.4 = 0.8 mm。左手は foot_inset + foot_bevel = 2.5 mm で、壁が載らない）
    seat_inset: float = 0.4     # 右手の黒ベースを、銀モノリスを真上から見た影から引っ込める量
    seat_bevel: float = 0.4     # 右手の黒ベースの上縁の 45° C 面（0.2 mm の層 2 枚）
    floor_t: float = 5.6        # 底板全体の厚み
    foot_lip_h: float = 1.4     # 銀モノリス底開口の内側へ嵌る面取り付き位置決めリブの高さ
    foot_lip_w: float = 1.4     # 位置決めリブの幅
    foot_lip_gap: float = 0.14  # 銀モノリス内壁との精密すき間（ガタつき防止）
    # ウエイト収納ポケット（上面開き＝ブリッジ 0・底面完全フラット。市販 5g 幅 19mm×厚 3.8mm を2列×2〜3段重ね可）
    weight_bay_w: float = 20.4  # ポケット幅（19 mm ウエイトに余裕 +1.4 mm）
    weight_bay_l: float = 64.0  # ポケット長さ（5 g 刻み 5 連 = 58 mm が余裕で収まる）
    weight_bay_d: float = 4.2   # ポケット深さ（底板 1.4 mm 残し。上は中空なので 2〜3 段積み可能）
    weight_g: float = 180.0     # 想定内蔵ウエイト重量（5g × 36個相当。安定性計算に使用）
    pad_d: float = 8.0
    pad_h: float = 0.8          # 極薄マイクロサクションシート／薄型ゴム足想定
    pad_edge: float = 0.6
    pad_mark_w: float = 0.8
    pad_mark_depth: float = 0.4
    cable_w: float = 13.0
    cable_h: float = 7.0
    cable_sill: float = 2.0

    # ---- 親指キー、音声入力キー --------------------------------------------------
    space_rot: float = 5.0
    enter_rot: float = -14.0    # 右の主親指キー（Enter、1.5u）
    thumb2_rot: float = -6.0    # 右の副親指キー（1u）
    space_w: float = 1.75
    enter_w: float = 1.50
    voice_cap: float = 14.0
    voice_sink: float = 1.8
    voice_u: float = -1.25

    # ---- 配置 ------------------------------------------------------------------
    v_front: float = -40.35
    space_at: tuple[float, float] = (41.0, -22.5)
    enter_at: tuple[float, float] = (61.5, -25.0)
    thumb2_at: tuple[float, float] = (39.0, -21.2)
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
    pocket_r: float = 1.2
    pocket_ring: float = 0.5
    pocket_ring_depth: float = 0.5

    # ---- トラックボール（右：内側の壁の手前寄りの平らなファセットに Ø 55 mm 球を面一スナップ固定）----------
    # ファセットは、外向きの法線を facet_yaw と facet_elev で決めた平らな面。球の中心は机の座標（右手は
    # 反転する前、内側が +x）で決める。カップと窓の寸法は案 1（A-5.3.1-35deg）と同じにして、
    # right_ball_cup.stl を両方の傾斜台で使えるようにする（カップの形は facet_elev だけで決まり、facet_yaw は効かない）。
    facet_yaw: float = 25.0     # ファセットの法線を、上から見て +x（内側）から -y（手前）へ振る角度（度）
    facet_elev: float = 15.0    # ファセットの法線が水平から上を向く角度（度）。カップの 3 点支持は、この向きの重力に合わせる
    ball_d: float = 55.0        # 市販最大規格 Ø 55 mm（Kensington SlimBlade/Expert・Perixx PERIPRO-304）
    ball_x: float = 76.5        # 球の中心（机の座標）
    ball_y: float = -2.0
    ball_z: float = 43.5        # 球の上端 71.0 mm
    ball_prot: float = 15.0     # ファセット外面からの突出量（外面での球の直径 Ø 49.0 mm。カップの前面開口は STL 実測で約 Ø 49.9 mm）
    ball_gap: float = 0.25      # 球とカップ内面のすき間（ガタを抑えつつ滑らかに転がる精密クリアランス）
    ball_win_hw: float = 28.4   # 窓の半幅（片持ちの梁の裏のスリットとボウルの空洞の間の壁を 0.85 mm 以上残す）
    ball_win_knee: float = 10.8     # 切妻の肩の高さ
    ball_win_top_half: float = 4.9  # 屋根の水平ブリッジ半幅（全幅 9.8 mm <= 10 mm でサポート不要）
    ball_win_slope: float = 0.98    # ファセット面内の切妻勾配（垂直から 15° 寝たファセットで、印刷するときの屋根の斜面 43.6°）
    ball_cup_gap: float = 0.22      # 窓の縁とカップのベゼルのすき間（FDM の刷り上がりの太りを見込む）
    ball_cup_roof_gap: float = 0.36  # 窓の屋根（水平な橋）とベゼルの上の縁のすき間（ファセット面内）
    ball_snap: float = 0.45         # カップの左右の爪が窓の縁より外へ出る量（窓の縁の受け溝に掛かる。0.4 mm ノズルの線幅より大きく）
    ball_flange: float = 1.8        # カップのフランジが窓より外へ出る幅（左右と下だけ。屋根側は窓の輪郭で止める）
    ball_chan_gap: float = 0.6      # カップと、角の空洞のカップを差し込む通路のすき間（切妻の天井と左右）
    facet_skirt: float = 37.0       # ファセットの枠の下から黒ベースへ下りるスカートの実オーバーハング角（度）
    base_cheek_lean: float = 12.0   # 右手の傾斜台の内側の壁を、折れ目より下で立てた寝かせ（度。左手とプレートは cheek_lean のまま）
    base_cheek_knee: float = 74.0   # その折れ目の高さ（机座標 z）。上はプレートの内側の壁が続き、差し込み部とスイッチの脚を逃がす

    # ---- キーキャップ（印刷用の実形状＝プレビューでもこのまま使う）------------------
    layer: float = 0.2
    cap_skirt: float = 4.8
    cap_margin: float = 0.25
    cap_top: float = 12.0
    cap_taper: float = 2.2
    cap_wall: float = 0.9
    cap_roof: float = 1.4
    cap_round: float = 1.6
    voice_cap_h: float = 2.8
    stem_post: float = 5.3
    stem_slot: tuple[float, float] = (4.15, 1.35)
    stem_depth: float = 3.8

    def with_(self, **kw) -> "Params":
        return replace(self, **kw)

    # ---- 導いた値 -------------------------------------------------------------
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
