# Omnis 一次資料の照合表（v1 ドラフト）

[DESIGN.md](DESIGN.md) で使った部品と資料について、一次資料の場所、版、確認した日、確かめた値、調達先をまとめます。確認した日はすべて 2026-12-12 です。資料はリポジトリに入れず、作業用のフォルダ `/tmp/omnis-scratch-pcb-design/dl` に置いて読みました。

この表の書き方は次のとおりです。

- 「確認した値」は資料の該当箇所を読んで写した値です。図から読み取った値は「図の読み取り」と書きます。
- 「未確認」は資料が手に入らなかったか、資料に書かれていなかった項目です。記憶では埋めていません。
- LCSC の在庫と価格は JLCPCB の部品検索（`jlcpcb.com/api/overseas-pcb-order/v1/shoppingCart/smtGood/selectSmtComponentList`）の応答から写しました。価格は1個のときの米ドルです。区分の Basic は JLCPCB の基本部品、Extended は拡張部品（部品ごとに段取りの費用がかかる）です。

## 1. 部品と資料ごとの照合

### 1.1 u-blox NINA-B306-00B（推奨の無線モジュール）

| 項目 | 内容 |
| --- | --- |
| 資料 | NINA-B3 series Data sheet UBX-17052099 R15（2025-06-03）<https://content.u-blox.com/sites/default/files/NINA-B3_DataSheet_UBX-17052099.pdf> |
| 資料 | NINA-B3 series System integration manual UBX-17056748 R15 <https://content.u-blox.com/sites/default/files/NINA-B3_SIM_UBX-17056748.pdf> |
| 技適 | SIM 5.4.3 の図20に、技適マーク、R、204-810006。最小 Ø3.0 mm。MIC ID はモジュールのラベルにないので、最終製品の技術文書に Japan Radio Certificate の写しを添える（u-blox のサポートから入手） |
| 国の承認 | SIM 6.2 の表で、NINA-B3x1、B3x2、B3x6 とも Japan が Approved |
| 外形 | NINA-B3x6 は 10.0 × 15.0 mm、厚さ 2.23 mm（+0.40／−0.20）、重さ 1.0 g 未満 |
| 電源 | VCC 1.7–3.6 V。VCC_IO は内部で VCC につながる。内蔵の降圧コンバータを使う。USB は VBUS に 5 V をかけると使える |
| GPIO | NINA-B301、B302、B306 とも 28本 |
| アンテナ | NINA-B3x6 は基板のトレースアンテナ（Abracon の技術）で、ANT ピンは内部で切れている |
| 配置の条件（SIM 3.3） | 基板の辺の中央に置く。モジュールの両側に 10 mm 以上の GND を延ばす。モジュールの下は全面 GND で、アンテナの下は図14の形に GND を抜く。アンテナの下に追加の GND パッドが4つある。大きな金属部品は 10 mm 以上離す。ケースまで 10 mm 以上離す（PC と ABS は影響が小さい）。アンテナを製品の外へ向ける |
| その他 | NINA-B306-01B は外付けの LFXO（32.768 kHz）を載せていない品。Open CPU（B30x）は Bluetooth のアドレスを UICR の CUSTOMER[0]、[1] に書き込んで出荷し、SIM に保存の手順がある。書き込みは SWD から nRF Connect Programmer などで行う手順が示されている |
| 調達 | LCSC C6127317、Extended、在庫148、$18.2678。JLCPCB の部品ページ <https://jlcpcb.com/partdetail/UBLOX-NINA_B30600B/C6127317> |
| 未確認 | ピン番号と nRF52840 の GPIO の対応表の転記、フットプリントの寸法、図14の GND の抜き方の数値（回路図の段階で写す） |

### 1.2 Nordic nRF52840

| 項目 | 内容 |
| --- | --- |
| 資料 | nRF52840 Product Specification v1.5（Nordic の文書 4413_417。Seeed の Wiki が公開している写し）<https://files.seeedstudio.com/wiki/XIAO-BLE/nRF52840_PS_v1.5.pdf> |
| 最新版 | Nordic の v1.11 は `docs-be.nordicsemi.com` から取得しようとして HTTP 403 になり、読めなかった |
| 推奨動作条件 | VDD 1.7–3.6 V（標準 3.0 V）、VDDH 2.5–5.5 V、VBUS 4.35–5.5 V、VDD の立ち上がり（0 → 1.7 V）は 60 ms 以内 |
| 消費電流（3 V、25 °C） | System ON・RAM 保持なし・RTC 1.50 µA、System ON・全 RAM 保持・RTC 3.16 µA、System OFF 0.40 µA。CPU（64 MHz、DC/DC、フラッシュから）3.3 mA |
| 無線の電流（DC/DC） | 送信 0 dBm 6.40 mA、+8 dBm 16.40 mA、受信 1 Mbps 6.26 mA |
| GPIO | 内部プルアップ／プルダウン 11–13–16 kΩ。VIH 0.7 × VDD、VIL 0.3 × VDD。NFC パッドは2本を違う状態にすると 1–10 µA のリーク |
| SAADC | 入力抵抗 1 MΩ 超。利得 1/6、内部基準 0.6 V で入力範囲 3.6 V |

### 1.3 TI TPS61099（昇圧）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSD88M（2016-07、改訂 2026-08）<https://www.ti.com/lit/ds/symlink/tps61099.pdf> |
| 入力 | 0.7–5.5 V。UVLO は立ち上がり 0.6 V（最大 0.7 V）、ヒステリシス 200 mV（本文では下がりの標準 0.4 V）。0.7 V で 3 kΩ より軽い負荷なら起動する |
| 出力 | 可変品 1.8–5.5 V、VREF 1.00 V（PWM で 0.98–1.02 V、PFM で 1.03 V）。固定品の TPS610993 は 3.0 V（PWM 2.94–3.06 V、PFM 3.1 V）、TPS610994 は 3.3 V |
| 静止電流 | VIN 0.4 µA（最大 1.1 µA）、VOUT 0.6 µA（最大 1.5 µA）、停止時 0.5 µA（最大 1.6 µA） |
| 停止 | EN が低いと整流 PMOS を完全に切り、入出力を切り離す。停止時の入力電流は 0.5 µA 未満 |
| 保護 | 電流制限 0.8–1.25 A（出力 2.5 V 以上）、出力が 1.6 V 未満のときスイッチ電流を 200 mA に制限、過電圧 5.8 V |
| FB | リーク 10 nA（最大 50 nA）。R2 の電流を FB のリークの100倍以上にするよう書かれている |
| 部品 | 出力 3.0 V 以下で 1.0 µH を推奨（表 8-2）。出力容量は 20 µF（公称）以上、入力は 10 µF を推奨 |
| 効率 | 図 6-5（TPS610994）、図 6-6（TPS610993）。VIN 1.5 V で 0.1 mA 以上は 86–90%、VIN 0.7 V は 76–80%（図の読み取り） |
| 調達 | TPS61099DRVR（WSON-6）LCSC C2842395、Extended、在庫7,638、$1.4842。固定 3.0 V の TPS610993YFFR は DSBGA で C2070793、在庫21 |

### 1.4 TI TPS2116（電源切替）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSFG1A（2021-01、改訂 2021-05）<https://www.ti.com/lit/ds/symlink/tps2116.pdf> |
| 範囲 | 入力 1.6–5.5 V、2.5 A、オン抵抗 37 mΩ 標準（5 V、200 mA） |
| 電流 | VIN2 から供給中の静止電流 1.35 µA（25 °C）、3.7 µA（−40〜85 °C の最大）。VIN1 から供給中の VIN2 の待機電流 0.05 µA（25 °C） |
| 逆電流 | 出力から VIN への逆電流を止める。VOUT 5.5 V、VINx 0 V で VINx から流れ出る電流は 25 °C で 0.001 µA、85 °C で 0.05 µA |
| 端子 | PR1 で VIN1／VIN2 を選ぶ。MODE を VIN1 につなぐと優先モード。ST は VIN1 を使っていないとき低になるオープンドレイン |
| 調達 | TPS2116DRLR LCSC C3235557、Extended、在庫39,195、$0.376 |

### 1.5 TI TPS709（USB 側 LDO）

| 項目 | 内容 |
| --- | --- |
| 資料 | SBVS186H（2012-03、改訂 2021-07）<https://www.ti.com/lit/ds/symlink/tps709.pdf> |
| 値 | 入力 2.7–30 V、静止電流 1 µA（IGND 1.3 µA 標準、出力 3.3 V 以下で最大 2.05 µA）、停止 150 nA、出力電流 150 mA（ピーク 200 mA）、逆電流保護あり、起動 200–600 µs（出力 3.3 V 以下） |
| 調達 | TPS70930DBVR（3.0 V）LCSC C133981、Extended、在庫3,706、$0.3366。2.8 V の TPS70928DBVR（C962976）は在庫0 |

### 1.6 TI TPS7A02（センサー用 LDO）

| 項目 | 内容 |
| --- | --- |
| 資料 | SBVS277C（2019-07、改訂 2022-09）<https://www.ti.com/lit/ds/symlink/tps7a02.pdf> |
| 値 | 静止電流 25 nA、停止 3 nA、入力 1.5–6.0 V、200 mA、出力精度 1.5%。P 品だけが、停止時に 60 Ω で出力を放電する（7.3.2） |
| 調達 | TPS7A0218PDBVR（1.8 V）LCSC C3748843、Extended、在庫4,602、$0.7519 |

### 1.7 Diodes DMN1019USN（逆接保護）

| 項目 | 内容 |
| --- | --- |
| 資料 | DS36999 Rev. 2-2（2014-05）<https://www.diodes.com/datasheet/download/DMN1019USN.pdf> |
| 定格 | VDSS 12 V、VGSS ±8 V、ID 9.3 A（Vgs 4.5 V）、ボディダイオードの最大電流 2 A、SC59、ゲート保護ダイオード付き |
| 特性 | Vgs(th) 0.35–0.53–0.8 V（ID 250 µA）。RDS(on) は Vgs 4.5 V で 10 mΩ 以下、2.5 V で 12、1.8 V で 14、1.5 V で 18、1.2 V で 41 mΩ 以下（2.4 A）。IDSS 1 µA 以下（12 V）、IGSS ±2 µA 以下（±8 V） |
| 図の読み取り | 図1で Vgs 1.0 V のとき ID は約 2.3–3 A で飽和。図2（VDS 5 V）で 25 °C の曲線は Vgs 約 0.8 V から立ち上がる |
| 比較した品 | AO3416（Alpha & Omega、Rev 5.1、2023-12、<https://www.aosmd.com/res/datasheets/AO3416.pdf>）は Vgs(th) 0.4–0.7–1.1 V、RDS(on) は 1.8 V で 34 mΩ 以下までの規定で、0.9 V の電池には向かない |
| 調達 | DMN1019USN-7 LCSC C145103、Extended、在庫575、$0.2992 |

### 1.8 Bourns MF-PSMF050X（ポリスイッチ）

| 項目 | 内容 |
| --- | --- |
| 資料 | MF-PSMF SERIES, REV. Q 09/26 <https://www.bourns.com/docs/Product-Datasheets/mf-psmf.pdf> |
| 値 | Vmax 6 V、Imax 40 A、保持 0.50 A、遮断 1.00 A、抵抗 Rmin 0.15 Ω・R1max 0.9 Ω、8.0 A で 0.1 s 以内、遮断中の電力 0.5 W（標準）、0805 |
| 調達 | MF-PSMF050X-2 LCSC C116170、Extended、在庫22,415、$0.037 |

### 1.9 PixArt PMW3610DM-SUDU と LM18-LSI

| 項目 | 内容 |
| --- | --- |
| 資料 | PMW3610DM-SUDU Data Sheet R2.4（PMS0003-PMW3610DM-SUDU-DS-R2.4-170914）。PixArt は公開しておらず、第三者のサイトの写しを読んだ <https://trackballs.eu/media/Nakabayashi/Digio2/PMW3610DM-SUDU.pdf> |
| レンズの資料 | LM18-LSI の外形図（README で照合済み）<https://github.com/ufan/pmw3610_breakout/blob/main/datasheet/lens-LM18-LSI.pdf> |
| レンズ | データシートは LM18-LSI と組むよう書いている。LM19-LSI は出てこない |
| 電源 | VDD 1.7–1.8–2.1 V（100 mVp-p の雑音を含む）、VDDIO 1.7–1.8–3.3 V。絶対最大は VDD 2.2 V、VDDIO 3.4 V、入力 VDDIO + 0.5 V |
| 電流（25 °C、VDD 1.8 V、標準） | RUN 0.60 mA（レーザーを含む）、Rest1 36 µA、Rest2 16 µA、Rest3 7 µA、Shutdown 3 µA。VDD を 0 から上げる間に最大 60 mA |
| 光学 | レンズの基準面から読み取り面まで 2.2–2.4–2.6 mm（被写界深度は最小 ±0.2 mm）、速度 24–30 ips、加速度最大 10 g、解像度は最大 3200 cpi |
| SPI | 3線（SDIO 1本）、SCLK 最大 2 MHz、NCS、MOTION（アクティブ・ロー）、NRESET（アクティブ・ロー） |
| 電源の順序 | VDD と VDDIO はどちらが先でもよいが、間は 100 µs 以内 |
| 実装 | パッケージはウェーブはんだだけで認定。参考回路は C10、C11、C13 を、5 mm 未満・20 mil 以上の配線でピンに近づける |
| 調達 | LCSC C42442560、Extended、在庫0。国内は [3 章](#3-手はんだ部品国内の購入先) |
| 未確認 | Ø55 mm の球での追従性（資料に球の記述がない） |

### 1.10 Alps EC12E シリーズ（エンコーダー）と比べた品

| 項目 | 内容 |
| --- | --- |
| 資料 | EC12E Series カタログ（Update 2510）<https://tech.alpsalpine.com/cms.media/product_catalog_ec_02_ec12e_en_83b4ff2fe9.pdf> |
| EC12E24404A6 | 標準タイプ、操作部の長さ 25.0 mm、Lightest（jog）3±2 mN·m、24クリック、24パルス、図面 No.3 |
| EC12E2420301 | 中空軸、8.5 mm、標準 3–20 mN·m、24クリック、24パルス、図面 No.4（Ø3.1 ± 0.05 mm、2.1 ± 0.05 mm の寸法がある） |
| 取付 | 図面 No.1〜4 とも、取付脚 13.2 mm 間隔（穴 2.0 × 2.1 mm）、A・C・B は取付脚の列から 7.5 mm、5 mm の範囲に 2.5 mm 間隔、穴 Ø1.0 mm |
| 比べた品 | EC11E（カタログ Update 2510、<https://tech.alpsalpine.com/cms.media/product_catalog_ec_01_ec11e_en_611f078659.pdf>）は本体 11.7 × 12 mm、取付脚 12.5 mm 間隔、軸 Ø6、操作部 20 mm。EC10E1220505（Alps の製品ページの印刷、秋月電子の添付 <https://akizukidenshi.com/goodsaffix/EC10E1220505.pdf>）は取付高 7 mm、24クリック・12パルス、操作方向 Horizontal。Bourns PEC11R（<https://www.bourns.com/docs/Product-Datasheets/PEC11R.pdf>）は M7 のブッシング付きで、手はんだは推奨しないと書かれている |
| 調達 | EC12E2420301 LCSC C358625（スルーホール、在庫1,076、$1.1393）、EC12E24404A6 は秋月電子（[3 章](#3-手はんだ部品国内の購入先)） |
| 未確認 | デテントで止まったときの接点の状態、本体の高さ、取付脚の突き出し、中空軸の穴の形 |

### 1.11 Kailh CPG135001S30（Choc 用ホットスワップソケット）

| 項目 | 内容 |
| --- | --- |
| 資料 | Kailh の図面 Rev C <https://www.kailhswitch.com/uploads/15927/files/CPG135001S30.pdf>（`case/a/README.md` で照合済み） |
| 値 | 両端子を含む幅 13.45 ± 0.10 mm、奥行き 6.85 ± 0.10 mm、カラー径 2.90 ± 0.10 mm（README から転記） |
| フットプリント | README で照合した KiSwitch の `SW_Kailh_Choc_V2_1.00u`（コミット 75de714）を使う |
| 調達 | LCSC C5333465、Extended、在庫0。国内は [3 章](#3-手はんだ部品国内の購入先) |

### 1.12 JST SH（基板間のコネクタ）

| 項目 | 内容 |
| --- | --- |
| 資料 | SH CONNECTOR カタログ <https://www.jst-mfg.com/product/pdf/eng/eSH.pdf> |
| 圧着端子 | SSH-003T-P0.2-H、AWG #32〜#28、被覆外径 0.4–0.8 mm |
| ハウジング | SHR-06V-S-B は幅 9.0 mm、SHR-08V-S-B は 11.0 mm（突起付き）、奥行き 2.8 mm |
| ヘッダー | 横型の SM06B-SRSS-TB は幅 8.0 mm、SM08B-SRSS-TB は 10.0 mm、奥行き 4.25 ＋ 0.7 mm、高さ 2.9 mm。上向きの BM06B-SRSS-TB は高さ 4.25 mm |
| 調達 | SM06B-SRSS-TB(LF)(SN) LCSC C160405、在庫59,048、$0.6768。SM08B-SRSS-TB(LF)(SN) C160407、在庫85,194、$0.3111。どちらも Extended |
| 未確認 | 国内で買える圧着済みの線 |

### 1.13 単三電池

| 項目 | 内容 |
| --- | --- |
| アルカリ | Energizer E91 Product Datasheet（Form No. E91NA0426）<https://data.energizer.com/pdfs/E91NA0426.pdf>。IEC-LR6、公称 1.5 V、内部抵抗 150–300 mΩ（新品）、重さ 23.0 g。外形は直径 13.70–14.50 mm、長さ 49.50–50.50 mm、＋端子 Ø5.50 mm 以下・高さ 1.00 mm 以上、−端子 Ø7.00 mm 以上。0.8 V までの連続放電の容量は、25 mA で約 2,900 mAh、100 mA で約 2,600 mAh、250 mA で約 2,100 mAh、500 mA で約 1,600 mAh（図の読み取り） |
| ニッケル水素 | Panasonic eneloop。海外向け BK-3MCCE は「Up to 2000 mAh／min. 1900 mAh（IEC 61951-2 2017 7.3.2）」、日本向け BK-3MCD は min. 2,000 mAh。どちらも Panasonic の製品ページの検索結果の抜粋で確かめた（ページ本体は取得していない） |

### 1.14 Seeed XIAO nRF52840 と Plus（比べた品）

| 項目 | 内容 |
| --- | --- |
| 資料 | Wiki <https://wiki.seeedstudio.com/XIAO_BLE/>、KiCad 一式 v1.1（`Seeed-Studio-XIAO-nRF52840V1.1-KiCad-Project-260105.zip`、回路図の日付 2025-12-19）<https://files.seeedstudio.com/wiki/XIAO-BLE/Seeed-Studio-XIAO-nRF52840V1.1-KiCad-Project-260105.zip> |
| 技適 | 通常版と Sense は 211-220207（Bay Area Compliance Laboratories、2022-04-25、型式 XIAO-nRF52840 Sense、XIAO-nRF52840、チップアンテナ 2.0 dBi）<https://files.seeedstudio.com/Seeed_Certificate/documents_certificate/102010448-TELEC.pdf>。Plus と Sense Plus は 222-257139（DERYCOM、2025-04-25、型式 XIAO nRF52840-Plus など、10 mW、セラミックアンテナ 2.09 dBi）<https://files.seeedstudio.com/Seeed_Certificate/documents_certificate/102010672-TELEC.pdf> |
| GPIO | 通常版 11本（D0–D10）と裏の NFC1（P0.09）、NFC2（P0.10）。Plus は 20本（D0–D19。D16 は電池電圧の ADC 用 P0.31） |
| 電源の経路（v1.1 の基板ファイルのネットから） | VBUS → ショットキー SDM20U40 → VIN。VBAT → P-ch LP0404N3T5G（ゲートは VBUS、100 kΩ で GND へ）→ VIN。VIN → LDO SGM2040-3.3 → 3V3 → nRF52840 の VDD と VDDH（通常電圧モード）。充電 IC BQ25101 は IN が VBUS、OUT が VBAT、/CE は 10 kΩ で GND。電池の分圧は 1 MΩ と 510 kΩ を P0.14 で切り替え |
| 充電電流 | P0.13 でおよそ 50 mA か 100 mA（Wiki） |
| 3V3 端子 | Wiki の表で「3V3_OUT、Power Output」 |
| 調達 | LCSC C37327670（Seeed）在庫0。国内は [3 章](#3-手はんだ部品国内の購入先) |
| 未確認 | 3V3 へ外から電圧をかけたときの SGM2040 の逆電流。Plus の回路図での充電回路の接続 |

### 1.15 Raytac MDBT50Q-1MV2（比べた品）

| 項目 | 内容 |
| --- | --- |
| 資料 | Approval Sheet Version L（2023-05-24）<https://www.raytac.com/download/index.php?index_id=43>、製品ページ <https://www.raytac.com/product/ins.php?index_id=24> |
| 技適 | 仕様書 9.3 に、C&S（RAB ID 018）の Construction Type Certification、R 018-180280、2018-07-30。型式欄は MDBT50Q、MDBT50Q-1M、MDBT50Q-P1M、MDBT50Q-U1M、MDBT50Q-P、MDBT50Q-U |
| 値 | 10.5 × 15.5 × 2.05 mm、GPIO 48本、電源 1.7–5.5 V。アンテナの端の外側 3.8 mm を全層で GND なしにし、基板の端に寄せる |
| 調達 | LCSC C5118826、Extended、在庫0、$19.0475 |

### 1.16 JLCPCB の製造能力

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://jlcpcb.com/capabilities/pcb-capabilities>、<https://jlcpcb.com/capabilities/pcb-assembly-capabilities> |
| 基板 | 2層の線幅／間隔 0.10 / 0.10 mm（1 oz）。ビアは最小 穴 0.15 / 径 0.25 mm、推奨の最小穴 0.2 mm。スルーホールのランド幅は2層 1 oz で推奨 0.25 mm 以上、最小 0.18 mm。外形から銅まで 0.2 mm 以上。シルクの線幅 0.15 mm 以上、文字高 1.0 mm 以上、パッドとの間 0.15 mm。板厚 0.4–2.0 mm、1.6 mm の公差 ±10%。内層の銅は既定 0.5 oz |
| PCBA | Economic は片面、2／4／6層、0.8–1.6 mm、1枚 10 × 10 mm から、最小 0402、IC のピン間 0.4 mm、BGA は中心間 0.5 mm、リフロー 255 ± 5 °C。Standard は両面、0.35 mm、BGA 0.3 mm。スルーホール部品はウェーブはんだで実装できる。BGA、QFN、LGA は X 線検査が付く |

### 1.17 RMK

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://github.com/rmk-rs/rmk>、`main` のコミット 01707a17985247449f23d3a048a8041d3cb4ab52（2026-12-11）。`rmk/Cargo.toml` の `version` は 0.9.0 |
| 確かめた箇所 | `docs/docs/main/docs/configuration/input_device/pmw3610.mdx`、`encoder.md`、`configuration/wireless.md`、`configuration/layout.md`、`features/low_power.md`、`features/wireless.md`、`rmk/src/input_device/battery.rs`、`rmk/src/input_device/pmw3610.rs`、`rmk/src/split/ble/central.rs`、`rmk/src/ble/mod.rs` |
| 実測値（ソースのコメント） | 周辺側の起きている電流 38 µA（分割の max_latency 30）、72 µA（10）、30 µA（60）、21 µA（300）。中央側の接続スリープ 59 µA（subrating、HCL 60、SF 30）、切断スリープ 22–24 µA。測った基板と電圧は書かれていない |
| 接続の設定 | ホストへは 15 ms・レイテンシ30、続いて 7.5 ms・レイテンシ60 を要求。分割は 7.5 ms・レイテンシ30、中央のスリープ中は 20 ms・レイテンシ200 か 200 ms・レイテンシ20 |
| PMW3610 のドライバ | 初期化で REST1_RATE と REST1_DOWNSHIFT を設定。シャットダウンのレジスタ（0x3b）は使わない。`force_awake` がなければ、スリープ中の電力はセンサー自身に任せる |

## 2. PCBA 部品（LCSC の在庫と区分）

2026-12-12 の JLCPCB の部品検索の値です。どの部品も JLCPCB の部品ライブラリにあり、PCBA で選べます。在庫は発注の直前に確かめ直します。

| 用途 | 型番 | LCSC | 区分 | 在庫 | 1個の価格 | 一次資料 |
| --- | --- | --- | --- | ---: | ---: | --- |
| 無線モジュール | NINA-B306-00B | C6127317 | Extended | 148 | $18.2678 | 1.1 |
| 昇圧 | TPS61099DRVR | C2842395 | Extended | 7,638 | $1.4842 | 1.3 |
| 昇圧のインダクタ 1.0 µH | Sunlord SWPA3015S1R0NT | C43388 | Extended | 2,172 | $0.0466 | LCSC の表示（飽和 2.35 A、39 mΩ）。メーカーの資料は未確認 |
| 電源切替 | TPS2116DRLR | C3235557 | Extended | 39,195 | $0.376 | 1.4 |
| USB 側 LDO 3.0 V | TPS70930DBVR | C133981 | Extended | 3,706 | $0.3366 | 1.5 |
| センサー用 LDO 1.8 V | TPS7A0218PDBVR | C3748843 | Extended | 4,602 | $0.7519 | 1.6 |
| 逆接保護 | DMN1019USN-7 | C145103 | Extended | 575 | $0.2992 | 1.7 |
| ポリスイッチ（電池、VBUS） | MF-PSMF050X-2 | C116170 | Extended | 22,415 | $0.037 | 1.8 |
| 電源スイッチ | C&K JS102011SAQN | C221660 | Extended | 527 | $0.8517 | LCSC の表示（300 mA、6 V）。C&K の資料は未確認 |
| リセットスイッチ | TS-1187A-B-A-B | C318884 | Basic | 382,073 | $0.0197 | LCSC の表示 |
| 昇圧の停止 | 2N7002 | C8545 | Basic | 4,990,401 | $0.0151 | LCSC の表示 |
| USB の ESD | ST USBLC6-2SC6Y | C2969755 | Extended | 2,127 | $0.3168 | LCSC の表示。ST の資料は未確認 |
| USB-C | HRO TYPE-C-31-M-12 | C165948 | Extended | 196,091 | $0.1867 | LCSC の表示。HRO の資料は未確認 |
| CC の抵抗 5.1 kΩ ±1% | 0402WGF5101TCE | C25905 | Basic | 10,088,086 | $0.0008 | LCSC の表示 |
| キーのダイオード | 1N4148W（SOD-123） | C81598 | Basic | 3,212,857 | $0.0123 | LCSC の表示 |
| 昇圧の R1 1.8 MΩ ±1% | 0402WGF1804TCE | C38587 | Extended | 19,833 | $0.0026 | LCSC の表示 |
| 昇圧の R2、EN とエンコーダーの引き上げ 1 MΩ ±1% | 0402WGF1004TCE | C26083 | Basic | 3,312,440 | $0.001 | LCSC の表示 |
| 引き下げ 100 kΩ ±1% | 0402WGF1003TCE | C25741 | Basic | 14,448,008 | $0.0009 | LCSC の表示 |
| ADC の直列抵抗など 10 kΩ ±1% | 0402WGF1002TCE | C25744 | Basic | 34,800,884 | $0.0009 | LCSC の表示 |
| 22 µF 25 V X5R 0805 | CL21A226MAQNNNE | C45783 | Basic | 4,272,685 | $0.0728 | LCSC の表示 |
| 10 µF 25 V X5R 0805 | CL21A106KAYNNNE | C15850 | Basic | 9,031,469 | $0.0221 | LCSC の表示 |
| 4.7 µF 16 V X5R 0603 | CL10A475KO8NNNC | C19666 | Basic | 3,921,175 | $0.0135 | LCSC の表示 |
| 1 µF 25 V X5R 0402 | CL05A105KA5NQNC | C52923 | Basic | 12,537,803 | $0.0047 | LCSC の表示 |
| 100 nF 16 V X7R 0402 | CL05B104KO5NNNC | C1525 | Basic | 36,326,954 | $0.0021 | LCSC の表示 |
| 1 nF 50 V X7R 0402 | CL05B102KB5NNNC | C14442 | Extended | 1,081,692 | $0.0034 | LCSC の表示 |
| 線束のヘッダー 6極 | SM06B-SRSS-TB(LF)(SN) | C160405 | Extended | 59,048 | $0.6768 | 1.12 |
| 線束のヘッダー 8極 | SM08B-SRSS-TB(LF)(SN) | C160407 | Extended | 85,194 | $0.3111 | 1.12 |
| エンコーダー（中空軸を選ぶ場合、スルーホール） | EC12E2420301 | C358625 | Extended | 1,076 | $1.1393 | 1.10 |

採用しなかった表面実装品の在庫（同じ日）は次のとおりです。

| 型番 | LCSC | 在庫 | 採用しない理由 |
| --- | --- | ---: | --- |
| Raytac MDBT50Q-1MV2 | C5118826 | 0 | 在庫なし |
| Seeed XIAO nRF52840 | C37327670 | 0 | 在庫なし。電源の経路（1.14） |
| u-blox NINA-B302-00B（金属の PIFA アンテナ） | C6335962 | 0 | 在庫なし |
| Kailh CPG135001S30 | C5333465 | 0 | 在庫なし。国内で買う |
| PixArt PMW3610DM-SUDU | C42442560 | 0 | 在庫なし。国内で買う |
| TPS610993YFFR（固定 3.0 V、DSBGA） | C2070793 | 21 | 在庫が少なく、Economic PCBA の BGA の条件（中心間 0.5 mm）に合わない恐れ |
| Murata LQM21PN1R0MGHL | C703134 | 517 | LCSC の表示で飽和 1.1 A。電流制限の最大 1.25 A より小さい |
| SHOU HAN MSK12C02（スライドスイッチ） | C431540 | 245,912 | 定格 50 mA（LCSC の表示）。起動時の電流に足りない恐れ |
| AO3416 | C43307 | 15,415 | Vgs(th) の最大 1.1 V で、0.9 V の電池では導通しない恐れ |
| Ebyte E73-2G4M08S1C | C356849 | 470 | 技適を一次資料で確かめられない |

## 3. 手はんだ部品（国内の購入先）

| 部品 | 店 | 商品ページ | 店の品番 | 価格（税込） | 在庫 | 確かめ方 |
| --- | --- | --- | --- | ---: | --- | --- |
| Kailh CPG135001S30（Choc 用ソケット、10個） | 遊舎工房 | <https://shop.yushakobo.jp/products/a01ps> | SKU A0500PS-LP-10 | ¥170 | 在庫あり（305） | ページは HTTP 429 で直接読めず、検索エンジンの抜粋で確かめた。注文前に確かめ直す |
| PMW3610DM-SUDU ＋ LM18-LSI ＋ ブレイクアウト基板（1セット） | BOOTH（zzz-kbd） | <https://zzz-kbd.booth.pm/items/7066618> | 商品 7066618、種類「1セット（基板x1、PMW3610x1、レンズx1）」 | ¥3,500 | カートに入れられる | BOOTH の商品 JSON を取得 |
| 同上（予備の購入先） | BOOTH（k4lex-lab） | <https://k4lex-lab.booth.pm/items/8301020> | 商品 8301020 | ¥3,100 | 在庫切れ | BOOTH の商品 JSON を取得 |
| Alps EC12E24404A6（推奨のエンコーダー） | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g129600/> | 販売コード 129600 | ¥100 | 在庫あり | 商品ページを取得 |
| Alps EC12E2420801（ブッシング付き） | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g106357/> | 販売コード 106357 | ¥100 | 在庫あり | 商品ページを取得 |
| 単三×1本の電池ボックス（ラグ端子）BH-311-1D | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g100220/> | 販売コード 100220 | ¥40 | 在庫あり | 商品ページを取得。長辺 57 mm、高さ 14 mm |
| Seeed XIAO nRF52840（比べた品） | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g117341/> | 販売コード 117341（型番 102010448） | ¥1,780 | 在庫あり | 商品ページを取得 |
| Seeed XIAO nRF52840（比べた品） | スイッチサイエンス | <https://www.switch-science.com/products/8145> | 8145 | — | — | ページは HTTP 429 で直接読めず、検索結果で商品があることだけ確かめた |

- PMW3610 のセットは、センサーを購入者がはんだ付けする前提で販売されています（どちらの商品ページにも記載）。zzz-kbd のブレイクアウト基板は siderakb 氏の pmw3610-pcb の設計です。
- 線束の電線と、JST SH の圧着済みの線は、国内の店を確かめられていません。

## 4. 未確認の項目

- 総務省の公開データベースでの認証番号の照合（Web-API は HTTP 403）。
- NINA-B306 のピンの対応表、フットプリント、アンテナの下の GND の抜き方の数値。
- Sunlord SWPA3015S1R0NT、C&K JS102011SAQN、ST USBLC6-2SC6Y、HRO TYPE-C-31-M-12、UNI-ROYAL と Samsung の受動部品の、メーカーのデータシートの値（LCSC の表示だけを使った）。
- ADI MAX17220（静止電流 300 nA の昇圧。LCSC C879657、在庫2,957）は、ADI のデータシートの取得が通信の途中で切れ、照合していない。
- PMW3610 の PixArt 公式の配布元（第三者のサイトの写しを読んだ）。
- EC12E のデテントの接点の状態、本体の高さ、中空軸の穴の形。
- BH-311-1D の幅、壁の厚さ、接点の寸法。
- 遊舎工房とスイッチサイエンスのページ本体（アクセス制限）。
- 国内で買える JST SH の圧着済みの線。
