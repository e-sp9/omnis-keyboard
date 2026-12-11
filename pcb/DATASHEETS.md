# Omnis 一次資料の照合表（v2 ドラフト）

[DESIGN.md](DESIGN.md) で使った部品と資料について、一次資料の場所、版、確認した日、確かめた値、調達先をまとめます。確認した日はすべて 2026-12-12 です。資料はリポジトリに入れず、作業用のフォルダ `/tmp/omnis-scratch-pcb-design/dl` に置いて読みました。

この表の書き方は次のとおりです。

- 「確認した値」は資料の該当箇所を読んで写した値です。図から読み取った値は「図の読み取り」と書きます。
- 「未確認」は資料が手に入らなかったか、資料に書かれていなかった項目です。記憶では埋めていません。
- LCSC の在庫と価格は JLCPCB の部品検索（`jlcpcb.com/api/overseas-pcb-order/v1/shoppingCart/smtGood/selectSmtComponentList`）の応答から写しました。価格は1個のときの米ドルです。区分の Basic は JLCPCB の基本部品、Extended は拡張部品（部品ごとに段取りの費用がかかる）です。「JLCPCB Assembly」の名前の C99000 番台の品は、ほかの客が預けた部品なので在庫に数えません。
- v1 から値を直した項目には「v1 の訂正」と書きます。

## 1. 部品と資料ごとの照合

### 1.1 u-blox NINA-B306-00B（無線モジュール）

| 項目 | 内容 |
| --- | --- |
| 資料 | NINA-B3 series Data sheet UBX-17052099 R15 <https://content.u-blox.com/sites/default/files/NINA-B3_DataSheet_UBX-17052099.pdf>、System integration manual（SIM）UBX-17056748 R15 <https://content.u-blox.com/sites/default/files/NINA-B3_SIM_UBX-17056748.pdf> |
| 技適 | SIM 5.4.3 の図20に、技適マーク、R、204-810006。最小 Ø3.0 mm。最終製品の技術文書に Japan Radio Certificate の写しを添える（u-blox のサポートから入手）。SIM 6.2 の表で NINA-B3x6 は Japan が Approved |
| 外形 | NINA-B3x6 は 10.0 × 15.0 mm、厚さ 2.23 mm（+0.40／−0.20） |
| 電源（Table 8、10） | VCC（10）1.7–3.6 V、絶対最大 3.9 V。VCC_IO（9）は「NINA-B3 では VCC につなぐこと」。デジタル端子の絶対最大は VCC ＋ 0.3 V（VCC 3.6 V 以下）。過電圧と逆電圧の保護はない。v1 の訂正: v1 は「VCC_IO は内部で VCC につながる」と書いたが、Table 8 は外部でつなぐよう指示している |
| GPIO | §2.7 で、設定する前は38本（うち8本はアナログ機能も使える）。v1 の訂正: v1 の28本は u-connectXpress 版の NINA-B31 の表（Table 3）の値 |
| 主な端子（Table 8） | SWDCLK 11、SWDIO 15、RESET_N 19（P0.18）、VBUS 31（USB を使うには 5 V が要る）、USB_DP 54、USB_DM 55、ANT 13（B301 だけ）、GND 6・12・14・26・30・53、EGP（中央の露出 GND）、EAGP（B306 だけ、アンテナの下の露出 GND）。全端子の割り当ては DESIGN 4.1–4.2 節 |
| 無線の近くの端子 | 16（P0.03）、17（P0.28）、18（P0.02）、20（P0.31）、21（P1.12）、22（P1.13）、23（P0.29）、24（P0.30）、28・29（NFC、P0.09・P0.10）、35–41（P1.01、P1.02、P1.03、P1.10、P1.11、P1.15、P1.14）は「radio sensitive」。10 kHz 未満の信号と標準の駆動力だけを勧めている |
| NFC の端子 | NFC として設定していないとき、2本を違う論理にすると 1–4 µA のリーク（Table 23） |
| デジタル端子（Table 23） | 出力 High は VCC − 0.4 V 以上（標準の駆動力で 1–2–4 mA）。内部のプルアップとプルダウンは 13 kΩ（標準） |
| 消費電流（Table 14、15） | スリープ（RAM 保持なし）400 nA、64 kB 保持 880 nA、256 kB 保持 2.3 µA。スタンバイ（RTC、64 kB 保持、32.768 kHz 水晶）1.3 µA。送信 0 dBm 4.9 mA、+8 dBm 14.1 mA、受信 4.8 mA。peripheral として 50 ms 間隔・+8 dBm・データなしの接続待機で平均 110 µA（3.3 V）、ピーク 19 mA |
| USB の VBUS の電流（Table 16） | USB 動作中 2.4 mA、サスペンド 262 µA |
| 水晶 | -00B は 32.768 kHz の水晶を内蔵。-01B は内蔵しない |
| アンテナ（SIM §3.3.3.2、図13、図14） | 基板の辺の中央に置く。GND をモジュールの両側に 10 mm 以上延ばす。モジュールの下は全面 GND で、アンテナの下だけ 8 mm × 3.1 mm の GND を抜く（図14）。アンテナの下に GND につなぐ4個のパッドがある。大きな金属部品とケースは 10 mm 以上離す（PC と ABS は影響が小さく、POS は大きい）。アンテナを外へ向ける |
| Bluetooth のアドレス（SIM §2.2.2） | Open CPU 版は UICR の CUSTOMER[0]、[1] に書いて出荷。`nrfjprog --memrd 0x10001080 --n 8` で読み、全消去の前に `nrfjprog --readuicr uicr.hex` で UICR 全体を保存する |
| 調達 | LCSC C6127317、Extended、在庫148、$18.2678 |

### 1.2 Nordic nRF52840

| 項目 | 内容 |
| --- | --- |
| 資料 | nRF52840 Product Specification v1.5（Nordic の文書 4413_417。Seeed の Wiki が公開している写し）<https://files.seeedstudio.com/wiki/XIAO-BLE/nRF52840_PS_v1.5.pdf>。Nordic の v1.11 は HTTP 403 で読めなかった |
| 消費電流（3 V、25 °C） | System ON・全 RAM 保持・RTC 3.16 µA、System OFF 0.40 µA |
| USB（§5.3.8） | VBUS 4.35–5 –5.5 V。D+、D− は VSS − 0.3 V から VUSB33 ＋ 0.3 V。USB の内部レギュレーターの静止電流 170 µA（VBUS から）。USB を有効にしてから USBPWRRDY まで 1 ms。電源側の抵抗はケーブルを含めて VDDH を VBUS につながない場合 6 Ω 以下、つなぐ場合 3.8 Ω 以下 |
| SAADC（§6.23） | 取得時間は信号源の抵抗 10 kΩ 以下で 3 µs、40 kΩ 以下で 5 µs、100 kΩ 以下で 10 µs、200 kΩ 以下で 15 µs、400 kΩ 以下で 20 µs、800 kΩ 以下で 40 µs。ゲイン 1/6 と 1/4 の誤差は ±3%。校正後のオフセット ±2 LSB（10ビット）。ゲインの温度係数 0.02 %/°C。変換時間 2 µs 未満 |

### 1.3 TI TPS61099（昇圧）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSD88M（2016-07、改訂 2026-08）<https://www.ti.com/lit/ds/symlink/tps61099.pdf> |
| 入力 | 推奨 0.7–5.5 V。UVLO は立ち上がり 0.6 V（標準）・0.7 V（最大）、ヒステリシス 200 mV。下がりの 0.4 V は本文の標準値で、最大値の規定はない（v1 の訂正: 0.4 V を動作の下限の根拠に使わない） |
| 起動（§7.3.4） | 出力が約 1.6 V になるまでインダクタのピーク電流を約 200 mA に抑え、その後 500 µs かけて電流制限を 0.7 × ILIM まで上げる。0.7 V の入力で 3 kΩ より軽い負荷なら起動できる。負荷が重く出力が 1.6 V を超えないと起動しない |
| EN（§6.5） | VIN 1.5 V 以下: Low 0.2 × VIN 以下、High 0.8 × VIN 以上。VIN 1.5 V 超: Low 0.4 V 以下、High 1.2 V 以上。EN へのリーク最大 50 nA（VEN 5 V）。固定出力品は EN を Low にする時間を 400 µs 以上にする |
| 停止（§7.3.3） | EN が Low で、スイッチを止め、整流用の PMOS を完全に切って入出力を切り離す。停止時の入力電流 0.5 µA 未満（本文）。表では VIN 3.7 V、VOUT 0 V で 0.5 µA 標準、1.6 µA 最大 |
| 静止電流 | VIN へ 0.4 µA（最大 1.1 µA）、VOUT へ 0.6 µA（最大 1.5 µA）、−40〜85 °C |
| 出力 | 可変品 1.8–5.5 V。VREF は PWM で 0.98–1.00–1.02 V、PFM で 1.03 V（標準だけ）。固定 3.0 V の TPS610993 は PWM で 2.94–3.06 V、PFM で 3.1 V。過電圧保護 5.6–6.0 V |
| FB | リーク 10 nA（最大 50 nA）。R2 に流す電流を FB のリークの100倍以上にするよう書いている（§8.2.2） |
| 電流制限 | 出力 2.5 V 以上で 0.8–1–1.25 A、2.5 V 未満で 0.5–0.75 A。出力が 1.6 V 未満では 200 mA に制限 |
| 効率（図6-5、6-6、図の読み取り） | TPS610994（3.3 V）: VIN 1.5 V で 5 µA 約78%、10 µA 約82%、0.1 mA 約86%、1 mA 約87%、10 mA 約88%。VIN 0.7 V で 5 µA 約70%、0.1 mA 約76%、1 mA 約77%、20 mA 約83%。TPS610993（3.0 V）: VIN 1.5 V で 0.1–10 mA 約87–89%、VIN 0.7 V で約78–80% |
| 部品 | 出力 3.0 V 以下で 1.0 µH を推奨。出力容量 20 µF（公称）以上、入力 10 µF を推奨 |
| 調達 | TPS61099DRVR（WSON-6）LCSC C2842395、Extended、在庫7,626、$1.4842。TPS610993YFFR（DSBGA）は C2070793、在庫21 で使わない |

### 1.4 TI TPS2116（電源切替）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSFG1A（2021-01、改訂 2021-05）<https://www.ti.com/lit/ds/symlink/tps2116.pdf> |
| 範囲 | 入力 1.6–5.5 V、2.5 A |
| 静止電流（§6.5） | VIN2 から供給中（VIN2 > VIN1 ＋ 0.2 V）の VIN2 の電流 1.35 µA（25 °C）、最大 3.7 µA（−40〜85 °C）、4.5 µA（〜105 °C）。VIN1 から供給中（VIN1 > VIN2 ＋ 0.1 V）の VIN1 の電流 1.32 µA（25 °C）、最大 3.6 µA。供給していない側は 0.05–0.3 µA（条件による）。v1 の訂正: 1.35 µA は VIN2 が VIN1 より高い条件の標準値で、85 °C までの最大は 3.7 µA |
| 逆電流（§6.5、§7.3.4） | 逆流阻止は VOUT が選んだ入力を 42 mV（最大 70 mV）上回ると働き、17 mV（最大 40 mV）まで下がると戻る。応答時間 2 µs（VOUT が入力より 1 V 高いとき）。働く電流 1.4–4 A。阻止中の漏れ（VOUT 5.5 V、VINx 0 V、もう一方は開放）は VINx から 25 °C 0.001 µA、85 °C 0.05 µA、105 °C 0.15 µA（いずれも標準）。逆流阻止が起きる用途では、出力のクランプか約 100 µF の容量を勧めている |
| 切替（§6.6） | 切替時間 6.2 µs（3.3 V、10 Ω、10 µF）、8 µs（5 V）、17.7 µs（1.8 V）。ソフトスタート 1.3 ms（3.3 V、100 Ω、10 µF）。出力 1 V 未満からの起動だけソフトスタートし、1 V 超の切替では使わない |
| 優先モード（§7.4、§8） | MODE を VIN1 につなぎ、VIN1 から PR1 へ分圧でしきい値を作る。PR1 の基準 0.92–1–1.08 V、PR1 のリーク 0.1 µA。ST はオープンドレインで、VIN1 を使っている時に開放（引き上げで High）、VIN2 か両方停止で Low |
| 電源の切り替わり（§7.4） | TPS2116 は高いほうの入力で動く。その入力が 1 V/10 µs より速く落ちるとき、もう一方が 2.5 V 以上でないとリセットし、出力 1 V 未満ならソフトスタートからやり直す |
| 調達 | TPS2116DRLR LCSC C3235557、Extended、在庫39,190、$0.376 |

### 1.5 TI TPS709（USB 側 LDO、TPS70933）

| 項目 | 内容 |
| --- | --- |
| 資料 | SBVS186H <https://www.ti.com/lit/ds/symlink/tps709.pdf> |
| 精度 | 出力 3.3 V 以上 ±1%、3.3 V 未満 ±2%（温度範囲全体）。負荷による変動 20 mV（最大 50 mV、100 µA–150 mA） |
| 電圧降下 | TPS70933 で 50 mA のとき 295 mV（最大 650 mV） |
| 起動 | EN から 0.95 × 出力まで、出力 3.3 V 以下で 200 µs（最大 600 µs）。負荷 47 Ω、出力の容量 2.2 µF の条件 |
| 逆電流 | 出力 3 V、IN＝EN＝0 V のとき、IN から流れ出る 10 nA、OUT へ流れ込む 100 nA |
| 部品 | 出力に 2.2 µF 以上のセラミック。EN の High 0.9 V 以上 |
| 調達 | TPS70933DBVR（3.3 V）LCSC C89347、Extended、在庫188,681、$0.3304。v1 の TPS70930（C133981）は使わない |

### 1.6 TI TPS7A02（センサー用 LDO）

| 項目 | 内容 |
| --- | --- |
| 資料 | SBVS277C <https://www.ti.com/lit/ds/symlink/tps7a02.pdf> |
| 値 | 静止電流 25 nA（標準）、停止 3 nA、200 mA、電流制限 240–450–750 mA。P 品は停止時に出力を放電する |
| 調達 | TPS7A0218PDBVR（1.8 V）LCSC C3748843、Extended、在庫4,602、$0.7519 |

### 1.7 TI TPS22917（センサーの負荷スイッチ）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSDW8B（2017-09、改訂 2021-12）<https://www.ti.com/lit/ds/symlink/tps22917.pdf> |
| 値 | 入力 1–5.5 V、連続 2 A。オン抵抗 120 mΩ（VIN 1.8 V、標準）、80 mΩ（5 V）。静止電流 0.5 µA（最大 1.0 µA、−40〜85 °C）、停止 10 nA（最大 100 nA） |
| 立ち上がり（§7.6、25 °C、1 µF、10 Ω） | VIN 1.8 V で、CT 開放 100 µs、CT 100 pF 以上で 1.2 µs/pF（標準）。オン時間は 3.6 µs/pF |
| 放電 | QOD を出力につなぐと内部の抵抗（150 Ω 以上）で放電する |
| 調達 | TPS22917DBVR LCSC C2681320、Extended、在庫27,742、$0.3667 |

### 1.8 TI TXS0104E（SCLK、SDIO、NCS のレベル変換）

| 項目 | 内容 |
| --- | --- |
| 資料 | SCES651K（改訂 2023-10）<https://www.ti.com/lit/ds/symlink/txs0104e.pdf> |
| 電源 | A 側 VCCA 1.65–3.6 V、B 側 VCCB 2.3–5.5 V、VCCA ≤ VCCB。投入の順序はどちらが先でもよい |
| OE | VCCA 基準。Low で全 I/O が高インピーダンス。電源の投入と切断の間は OE を抵抗で GND へ引き、VCCA と VCCB が安定するまで有効にしない（§8.3.4） |
| 電流（§6.6） | ICCA ＋ ICCB 最大 14.4 µA。VCCA＝0 V、VCCB 5.5 V の ICCB 最大 1 µA。OE Low の I/O の漏れ ±2 µA（−40〜85 °C） |
| 構造 | 各 I/O に 10 kΩ の内部プルアップ（A 側は VCCA、B 側は VCCB へ）と、立ち上がりを速くするワンショット |
| 調達 | TXS0104EPWR（TSSOP-14）LCSC C44955、Extended、在庫15,477、$0.3881 |

### 1.9 TI SN74LV1T34（MOTION のレベル変換）

| 項目 | 内容 |
| --- | --- |
| 資料 | SCLS743E（改訂 2024-02）<https://www.ti.com/lit/ds/symlink/sn74lv1t34.pdf> |
| 値 | 電源 1.6–5.5 V。入力の High のしきい値は VCC 3.0–3.3 V で最大 1.39 V、3.6 V で 1.48 V（−40〜125 °C）。入力のリーク ±1 µA。静止電流 1 µA（標準）、10 µA（最大） |
| 調達 | SN74LV1T34DBVR LCSC C100024、Extended、在庫10,631、$0.3641 |

### 1.10 Diodes DMN1019USN（Q1、Q1B、測定スイッチ）

| 項目 | 内容 |
| --- | --- |
| 資料 | DS36999 Rev. 2-2 <https://www.diodes.com/datasheet/download/DMN1019USN.pdf> |
| 定格 | VDSS 12 V、VGSS ±8 V、ID 9.3 A（Vgs 4.5 V）、SC59 |
| 特性 | Vgs(th) 0.35–0.53–0.8 V（250 µA）。RDS(on) 最大 10 mΩ（4.5 V）、12 mΩ（2.5 V）、14 mΩ（1.8 V）、18 mΩ（1.5 V）、41 mΩ（1.2 V）。IDSS 1 µA 以下（12 V）、IGSS ±2 µA 以下（±8 V）。Ciss 2,426 pF（VDS 10 V）、Qg 27.3 nC（4.5 V） |
| 調達 | DMN1019USN-7 LCSC C145103、Extended、在庫575、$0.2992。1台に4個（左右で8個） |

### 1.11 Littelfuse 466（F1）

| 項目 | 内容 |
| --- | --- |
| 資料 | Littelfuse 466 Series（Revised 05/18/15、JLCPCB が配布するメーカーの PDF） |
| 値 | 1206、速断、薄膜。0.750 A 品は最大 63 V、遮断容量 50 A（63 V）、冷えた状態の抵抗 0.106 Ω（10% の電流、25 °C）、溶断 I²t 0.0276 A²s。1 A 品は 0.075 Ω、0.0423 A²s |
| 溶断の時間 | 定格の100%で4時間以上切れない、200%で5 s 以内、300%で0.2 s 以内（25 °C） |
| 調達 | 0466.750NRHF LCSC C187594、Extended、在庫11,729、$0.0967 |

### 1.12 Bourns MF-PSMF050X（F2、VBUS）

| 項目 | 内容 |
| --- | --- |
| 資料 | MF-PSMF SERIES, REV. Q <https://www.bourns.com/docs/Product-Datasheets/mf-psmf.pdf> |
| 値 | 最大 6 V、保持 0.50 A、遮断 1.00 A、抵抗 最小 0.15 Ω・遮断後 R1max 0.9 Ω、8.0 A で 0.1 s 以内（試験の条件） |
| 扱い | VBUS の基板内の短絡の保護だけに使う。v1 の電池側の使い方は、抵抗が大きく起動の電圧を保証できないので外した |
| 調達 | MF-PSMF050X-2 LCSC C116170、Extended、在庫22,415、$0.037 |

### 1.13 C&K JS202011SCQN（SW1）

| 項目 | 内容 |
| --- | --- |
| 資料 | C&K JS Series（JLCPCB が配布するメーカーの PDF） |
| 値 | 2回路2接点（DPDT）、表面実装。接点の定格 6 VDC・0.3 A、接触抵抗 70 mΩ 以下、絶縁抵抗 100 MΩ 以上（500 V）、電気的寿命 5,000回、−40〜85 °C。接点は銀めっき。ストローク 2.0 mm |
| 扱い | EN の操作だけに使い、電池の電流は流さない。銀めっきの接点に µA だけ流すと接触が不安定になる恐れがあるので、SW1 を入れるたびに C_K と C_KG の充電の電流（47 kΩ を通して最大 35 µA から始まる）が流れる |
| 調達 | LCSC C221666、Extended、在庫888、$1.2292 |

### 1.14 Sunlord SWPA3015S1R0NT（L1）

| 項目 | 内容 |
| --- | --- |
| 資料 | Sunlord の仕様書 Rev.07、Appendix A（販売店 alfatec が配布する写し）<https://www.alfatec.de/fileadmin/productfiles/datasheets/sunlord_swpa3015s_series.pdf>。Sunlord の公式の配布元は未確認 |
| 値 | 1.0 µH ±30%、自己共振 150 MHz、DCR 最大 0.039 Ω（標準 0.030 Ω）、飽和電流の欄 2.32 A（Max. の欄）・2.80 A（Typ.）、温度上昇の電流 2.35 A・2.50 A、−40〜125 °C（自己発熱を含む）。v1 の訂正: v1 の 2.35 A は温度上昇の電流だった |
| 調達 | LCSC C43388、Extended、在庫2,172、$0.0466 |

### 1.15 ST USBLC6-2SC6Y（USB の ESD 保護）

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://www.st.com/resource/en/datasheet/usblc6-2sc6y.pdf> |
| 値（25 °C） | 漏れ電流 10 nA（最大 150 nA、5.25 V）。VBUS と GND の間の降伏電圧 6 V 以上（1 mA）。I/O と GND の間のクランプ電圧 12 V（1 A、8/20 µs）、17 V（5 A）。I/O の容量 2.5–3.5 pF |
| 調達 | LCSC C2969755、Extended、在庫2,072、$0.3168 |

### 1.16 そのほかの半導体（LCSC の表示だけを使った品）

| 品 | LCSC | 使った値 | メーカーの資料 |
| --- | --- | --- | --- |
| AO3401A（Q1C、P-ch） | C15127、Basic、在庫804,581 | 30 V、RDS(on) 85 mΩ（Vgs −2.5 V） | 未取得 |
| Nexperia RB521S30（D_EN） | C179457、Extended、在庫8,707 | 30 V、逆電流 2.5 µA（30 V） | 未取得 |
| 1N4148W（キー） | C81598、Basic、在庫3,215,038 | SOD-123 | 未取得 |
| HRO TYPE-C-31-M-12（USB-C） | C165948、Extended、在庫197,872 | — | 未取得 |
| TS-1187A-B-A-B（リセット） | C318884、Basic、在庫381,279 | — | 未取得 |

### 1.17 PixArt PMW3610DM-SUDU と LM18-LSI

| 項目 | 内容 |
| --- | --- |
| 資料 | PMW3610DM-SUDU Data Sheet R2.4（PMS0003-PMW3610DM-SUDU-DS-R2.4-170914）。PixArt は公開しておらず、第三者のサイトの写しを読んだ <https://trackballs.eu/media/Nakabayashi/Digio2/PMW3610DM-SUDU.pdf> |
| レンズの資料 | LM18-LSI Data Sheet R1.03（PMS0039-LM18-LSI-DS-R1.03-241114）の写し <https://github.com/ufan/pmw3610_breakout/blob/main/datasheet/lens-LM18-LSI.pdf> |
| 端子 | 1 +VCSEL、2 SDIO、3 SCLK、4 NC、5 NCS、6 VDDIO、7 NRESET（Low でリセット）、8 MOTION（Low で動きあり）、9 VCP、10 PASS_T、11 GND、12 CP、13 CN、14 VDD、15 XYLASER、16 −VCSEL |
| 推奨の動作条件（Table 2） | 0–40 °C。VDD 1.7–1.8–2.1 V、VDDIO 1.7–1.8–3.3 V（100 mVp-p の雑音を含む）。電源の立ち上がり時間 1 ms 以上（0 V から VDD）。SCLK 最大 2 MHz。レンズの基準面から読み取り面まで 2.2–2.4–2.6 mm。SDIO と MOTION の負荷 100 pF 以下 |
| 絶対最大 | VDD 2.2 V、VDDIO 3.4 V、入力 VDDIO ＋ 0.5 V。レーザーの出力 716 µW（Class 1 の上限）、VCSEL の電流 3.3 mA |
| 電流（標準） | RUN 0.60 mA（レーザーを含む）、Rest1 36 µA、Rest2 16 µA、Rest3 7 µA、Shutdown 3 µA。VDD を 0 から 1.8 V へ上げる間に最大 60 mA |
| 入出力 | VIL 0.2 × VDDIO 以下、VIH 0.8 × VDDIO 以上（SCLK、SDIO）。MOTION と SDIO の出力 High は 1 mA で 0.8 × VDDIO 以上 |
| 電源の投入（p.17） | VDD と VDDIO はどちらが先でもよいが、間隔は 100 µs 以内。安定したら NCS を High から Low にして SPI をリセットする |
| 図6 | +VCSEL（1）は PASS_T（10）につなぎ、C12 10 nF。−VCSEL（16）と XYLASER（15）をつなぐ。VCP（9）に C10 10 µF X7R と C11 10 nF X7R、CP–CN に C13 100 nF X7R。VDD に C16 100 nF と C17 3.3 µF/16 V。C10、C11、C13 は表面実装、X7R、±10%、6.3–16 V。CN、CP、VCP からの配線は 5 mm 未満、20 mil 以上 |
| 目の安全（Eye Safety） | 図6の回路で IEC/EN 60825-1 の Class 1 を満たすよう設計。PixArt が出荷前に LOP を Class 1 の水準に校正して保存しているので、組み立てる側の校正は不要。LM18-LSI と組んで推奨の動作条件で Class 1 を保つ。ほかの手段で LOP を上げると 716 µW を超える恐れがある |
| 故障の検出 | XYLASER に GND への経路（75 kΩ 未満のリーク）ができると、レーザーの駆動を止める。故障時のレーザーの電流 300 µA |
| LM18-LSI（図2） | 読み取り面からレンズの基準面まで 2.2–2.40–2.6 mm（PMW3610DM-SUDU と組む場合）、読み取り面からセンサーの端子の基準面まで 8.35 mm（標準）。外形 12.90 × 8.25 mm、厚さ 5.95 mm |
| LM19-LSI | PMW3610 の資料に出てこない。非採用 |
| 実装 | ウェーブはんだだけで認定（260 °C、7 s、着座面から 1.8 mm 下） |
| 調達 | LCSC C42442560、在庫0。国内は [3 章](#3-手はんだ部品国内の購入先) |

### 1.18 Alps EC12E シリーズ（エンコーダー）

| 項目 | 内容 |
| --- | --- |
| 資料 | 製品ページ EC12E2420301 <https://tech.alpsalpine.com/e/products/detail/EC12E2420301/>、EC12E24404A6 <https://tech.alpsalpine.com/e/products/detail/EC12E24404A6/>、カタログ（Update 2510）<https://tech.alpsalpine.com/cms.media/product_catalog_ec_02_ec12e_en_83b4ff2fe9.pdf> |
| 共通 | 定格 0.5 mA・5 VDC、動作電流 最大 5 mA・最小 0.5 mA（抵抗負荷）、A・B の2相、24クリック・24パルス、−10〜70 °C、絶縁抵抗 10 MΩ 以上、押し引きの強さ 80 N、寿命 30,000回。チャタリング 3 ms 以下、試験は 10 kΩ、毎秒360° |
| デテントの接点（出力の図） | デテントの安定位置で A 相は OFF。B 相のデテントの位置は指定できない（図の注記）。注意書きに「品によって、デテントの出力が A、B の両方で指定されるか、A だけか」とある |
| EC12E2420301 | 中空軸、操作部の長さ 8.5 mm、標準トルク 3–20 mN·m。中空部は Ø3.1 ± 0.05 mm の穴と幅 2.1 ± 0.05 mm の溝（図の読み取り。正式な仕様書で確かめる） |
| EC12E24404A6 | 操作部の長さ 25.0 mm、Lightest（jog）3±2 mN·m。v1 の訂正: v1 の「操作部15 mm、全長25 mm」は誤り |
| 取付の穴 | 取付脚 13.2 mm 間隔（穴 2.0 × 2.1 mm）、A・C・B は取付脚の列から 7.5 mm、A と B の間 5 mm、穴 Ø1.0 mm（+0.1）。取付面からの端子の長さ 3.5 mm |
| 注意 | デテントのある品はデテントの位置ではんだ付けする。手はんだは 350 °C、3 s、1回 |
| 調達 | EC12E2420301 LCSC C358625（スルーホール）、EC12E24404A6 は秋月電子（[3 章](#3-手はんだ部品国内の購入先)） |

### 1.19 Kailh CPG135001S30（ホットスワップソケット）と kiswitch のフットプリント

| 項目 | 内容 |
| --- | --- |
| 資料 | Kailh の図面 Rev C（2024-01-09）<https://www.kailhswitch.com/uploads/15927/files/CPG135001S30.pdf> |
| 定格 | 12 V AC/DC 以下・2 VDC 以上、10 mA 以下・10 µA DC 以上。接触抵抗 100 mΩ 以下、絶縁抵抗 100 MΩ 以上（500 V）、挿す力 最大 3.0 kgf、機械的寿命100回 |
| 外形 | 両端子を含む幅 13.45 ± 0.10 mm、奥行き 6.85 ± 0.10 mm、高さ 1.85 ± 0.1 mm、カラー径 2.90 ± 0.10 mm |
| PCB LAYOUT | Ø3.00 mm の穴2個。寸法 5.00 mm と 2.20 mm（図の読み取り） |
| フットプリント | kiswitch のコミット `75de7140cb9ee390539719d808997667980b1081` の `library/footprints/Switch_Keyboard_Hotswap_Kailh.pretty/SW_Hotswap_Kailh_Choc_V1V2_1.00u.kicad_mod`（Git の blob `3886422d`）。穴 Ø3.05 mm が (0, −5.9) と (5, −3.8)、裏面のランド 2.55 × 2.5 mm が (−3.5, −6) と (8.5, −3.8)（B.Cu、B.Mask、B.Paste）、中央 Ø5.05 mm、Ø1.9 mm が (±5.5, 0)、Ø1.6 mm が (−5, 5.15)。`_1.50u`、`_1.75u` も同じパッド |
| v1 の訂正 | v1 の `SW_Kailh_Choc_V2_1.00u` は直付け用で、パッド1、2が穴 1.2 mm のスルーホール、裏面のランドがない |
| 調達 | LCSC C5333465 は在庫0。国内は [3 章](#3-手はんだ部品国内の購入先) |

### 1.20 JST SH（基板間のコネクタ）

| 項目 | 内容 |
| --- | --- |
| 資料 | SH CONNECTOR カタログ <https://www.jst-mfg.com/product/pdf/eng/eSH.pdf> |
| 圧着端子 | SSH-003T-P0.2-H、AWG #32〜#28、被覆外径 0.4–0.8 mm |
| ハウジング（突起付き／なしの幅 B） | SHR-06V-S-B 9.0 mm／7.0 mm、SHR-07V-S-B 10.0 mm／8.0 mm、SHR-08V-S-B 11.0 mm／9.0 mm。奥行き 2.8 mm |
| ヘッダー | 横型 SM06B-SRSS-TB 幅 8.0 mm、SM07B 9.0 mm、SM08B 10.0 mm、高さ 2.9 mm |
| 調達 | SM06B-SRSS-TB(LF)(SN) C160405（在庫59,048、$0.6768）、SM07B-SRSS-TB(LF)(SN) C160406（在庫20,889、$0.3958）、SM08B-SRSS-TB(LF)(SN) C160407（在庫85,197、$0.3111）、背面に5極を使う場合の SM05B-SRSS-TB(LF)(SN) C136657（在庫34,144）。どれも Extended |

### 1.21 単三電池

| 項目 | 内容 |
| --- | --- |
| アルカリ | Energizer E91 Product Datasheet（Form No. E91NA0426）<https://data.energizer.com/pdfs/E91NA0426.pdf>。IEC-LR6、公称 1.5 V、内部抵抗 150–300 mΩ（新品）、−18〜55 °C。外形は直径 13.70–14.50 mm、長さ 49.50–50.50 mm、＋端子 Ø5.50 mm 以下・高さ 1.00 mm 以上、−端子 Ø7.00 mm 以上 |
| 容量 | 0.8 V までの連続放電で 25 mA 約 2,900 mAh、100 mA 約 2,600 mAh、250 mA 約 2,100 mAh、500 mA 約 1,600 mAh。業界標準の Radio/Clock の試験（50 mA を1日1時間、1.0 V まで）の曲線は約54時間で 1.0 V になる（約 2,700 mAh）。いずれも図の読み取り |
| ニッケル水素 | Panasonic eneloop。海外向け BK-3MCCE は「Up to 2000 mAh／min. 1900 mAh」、日本向け BK-3MCD は min. 2,000 mAh。どちらも Panasonic の製品ページの検索結果の抜粋で確かめた（ページ本体は取得していない） |

### 1.22 USB-IF の試験手順

| 項目 | 内容 |
| --- | --- |
| 資料 | USB-IF Test Procedure 1.3 <https://usb.org/sites/default/files/USB-IFTestProc1_3.pdf> |
| B.4 突入電流 | つないだ直後の1秒間の電流を測り、MATLAB で電荷（µC）にする。USB の規定は 10 µF を直接充電することを許し、これが上限 50.0 µC になる。電源を自分で持つ機器は測れる突入がないこと |

### 1.23 比べた無線モジュール（v1 から変わらない）

| 品 | 資料と確かめた値 |
| --- | --- |
| XIAO nRF52840 と Plus | Wiki <https://wiki.seeedstudio.com/XIAO_BLE/>、KiCad 一式 v1.1。技適 211-220207（通常版と Sense）<https://files.seeedstudio.com/Seeed_Certificate/documents_certificate/102010448-TELEC.pdf>、222-257139（Plus と Sense Plus）<https://files.seeedstudio.com/Seeed_Certificate/documents_certificate/102010672-TELEC.pdf>。充電 IC BQ25101 の OUT が VBAT、/CE は 10 kΩ で GND。LCSC C37327670 在庫0 |
| Raytac MDBT50Q-1MV2 | Approval Sheet Version L <https://www.raytac.com/download/index.php?index_id=43>。技適 R 018-180280（型式欄は MDBT50Q-1M など）。LCSC C5118826 在庫0 |

### 1.24 JLCPCB の製造能力

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://jlcpcb.com/capabilities/pcb-capabilities>、<https://jlcpcb.com/capabilities/pcb-assembly-capabilities> |
| 基板 | 2層の線幅／間隔 0.10 / 0.10 mm（1 oz）。ビアは最小 穴 0.15 / 径 0.25 mm。スルーホールのランド幅は推奨 0.25 mm 以上。外形から銅まで 0.2 mm 以上。内層の銅は既定 0.5 oz |
| PCBA | Economic は片面、2／4／6層、0.8–1.6 mm、最小 0402、IC のピン間 0.4 mm、BGA は中心間 0.5 mm。スルーホール部品も実装できる。部品の登録と、希望の数量での受注の可否は発注の時に確かめる |

### 1.25 RMK

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://github.com/rmk-rs/rmk>、`main` のコミット 01707a17985247449f23d3a048a8041d3cb4ab52（2026-12-11） |
| 分割の接続（`rmk/src/split/ble/central.rs`） | 左右の間は 7.5 ms、max_latency 30、監視 6 s。中央のスリープ中は、PC とつながっていれば 20 ms・レイテンシ200、なければ 200 ms・レイテンシ20。サブレーティングはスリープ中に30（PC あり）か100（PC なし） |
| 測定値（ソースのコメント） | 中央の接続スリープ 59 µA（PC 側のレイテンシ60、サブレート30）、切断スリープ 24 µA、周辺 21 µA。周辺の起きている電流 72 µA（レイテンシ10）、38 µA（30）、30 µA（60）、21 µA（300）。測った基板と電圧は書かれていない |
| 入力デバイス | `rmk/src/input_device/mod.rs` の `InputDevice` トレイト（`read_event`）で独自の入力を作れる。`rotary_encoder.rs` は A、B を `is_low` で読む |
| 電池 | `battery.rs` の換算は `(mV − 3600) / 6`（上限100） |
| USB | `rmk-macro` が embassy-nrf の `HardwareVbusDetect` で USB のドライバを作る |
| PMW3610 | nRF の Flex GPIO による半二重 SPI。MOTION は内部プルアップを有効にする |

## 2. PCBA 部品（LCSC の在庫と区分）

2026-12-12 の JLCPCB の部品検索の値です。どの部品も JLCPCB の部品ライブラリにあり、PCBA で選べます。在庫は発注の直前に確かめ直します。「台」は左右の片方の基板一式です。

| 用途 | 型番 | LCSC | 区分 | 在庫 | 1個の価格 | 資料 |
| --- | --- | --- | --- | ---: | ---: | --- |
| 無線モジュール | NINA-B306-00B | C6127317 | Extended | 148 | $18.2678 | 1.1 |
| 昇圧 | TPS61099DRVR | C2842395 | Extended | 7,626 | $1.4842 | 1.3 |
| L1 1.0 µH | Sunlord SWPA3015S1R0NT | C43388 | Extended | 2,172 | $0.0466 | 1.14 |
| 電源切替 | TPS2116DRLR | C3235557 | Extended | 39,190 | $0.376 | 1.4 |
| USB 側 LDO 3.3 V | TPS70933DBVR | C89347 | Extended | 188,681 | $0.3304 | 1.5 |
| センサー用 LDO 1.8 V（右） | TPS7A0218PDBVR | C3748843 | Extended | 4,602 | $0.7519 | 1.6 |
| センサーの負荷スイッチ（右） | TPS22917DBVR | C2681320 | Extended | 27,742 | $0.3667 | 1.7 |
| レベル変換（右） | TXS0104EPWR | C44955 | Extended | 15,477 | $0.3881 | 1.8 |
| MOTION の変換（右） | SN74LV1T34DBVR | C100024 | Extended | 10,631 | $0.3641 | 1.9 |
| Q1、Q1B、測定スイッチ ×2 | DMN1019USN-7 | C145103 | Extended | 575 | $0.2992 | 1.10 |
| Q1C | AO3401A | C15127 | Basic | 804,581 | $0.0792 | 1.16 |
| F1 | Littelfuse 0466.750NRHF | C187594 | Extended | 11,729 | $0.0967 | 1.11 |
| F2（背面） | Bourns MF-PSMF050X-2 | C116170 | Extended | 22,415 | $0.037 | 1.12 |
| SW1（背面） | C&K JS202011SCQN | C221666 | Extended | 888 | $1.2292 | 1.13 |
| D_EN | Nexperia RB521S30 | C179457 | Extended | 8,707 | $0.1568 | 1.16 |
| USB の ESD（背面） | ST USBLC6-2SC6Y | C2969755 | Extended | 2,072 | $0.3168 | 1.15 |
| USB-C（背面） | HRO TYPE-C-31-M-12 | C165948 | Extended | 197,872 | $0.1867 | 1.16 |
| リセットスイッチ | TS-1187A-B-A-B | C318884 | Basic | 381,279 | $0.0197 | 1.16 |
| キーのダイオード（37個） | 1N4148W | C81598 | Basic | 3,215,038 | $0.0123 | 1.16 |
| エンコーダー（左の小基板、スルーホール） | Alps EC12E2420301 | C358625 | Extended | 1,076 | $1.1393 | 1.18 |
| 線束のヘッダー 6極（右） | SM06B-SRSS-TB(LF)(SN) | C160405 | Extended | 59,048 | $0.6768 | 1.20 |
| 線束のヘッダー 7極（背面） | SM07B-SRSS-TB(LF)(SN) | C160406 | Extended | 20,889 | $0.3958 | 1.20 |
| 線束のヘッダー 8極（左） | SM08B-SRSS-TB(LF)(SN) | C160407 | Extended | 85,197 | $0.3111 | 1.20 |
| C10 10 µF 16 V X7R ±10% 0805（PixArt 図6） | Samsung CL21B106KOQNNNE | C95841 | Extended | 294,813 | $0.0399 | 1.17 |
| C11 10 nF 16 V X7R ±10% 0402（図6） | Samsung CL05B103KO5NNNC | C318577 | Extended | 102,130 | $0.0051 | 1.17 |
| C13、C16 ほか 100 nF 16 V X7R ±10% 0402 | Samsung CL05B104KO5NNNC | C1525 | Basic | 36,318,889 | $0.0021 | 1.17 |
| C17 3.3 µF 16 V X7R 0805（図6） | Fenghua 0805B335K160NT | C38332 | Extended | 25,026 | $0.1068 | 1.17 |
| C12、C_EN、エンコーダーの RC 10 nF 50 V X7R 0402 | Samsung CL05B103KB5NNNC | C15195 | Basic | 5,307,378 | $0.0032 | — |
| CT 2.2 nF 50 V X7R 0402 | Samsung CL05B222KB5NNNC | C84703 | Extended | 160,798 | $0.0063 | 1.7 |
| AIN 1 nF 50 V X7R 0402 | Samsung CL05B102KB5NNNC | C14442 | Extended | 1,081,592 | $0.0034 | — |
| 昇圧の出力 22 µF 25 V X5R 0805 | Samsung CL21A226MAQNNNE | C45783 | Basic | 4,269,813 | $0.0731 | — |
| 昇圧の入力、C_K 10 µF 25 V X5R 0805 | Samsung CL21A106KAYNNNE | C15850 | Basic | 9,029,517 | $0.0221 | — |
| VSYS、C_KG 4.7 µF 16 V X5R 0603 | Samsung CL10A475KO8NNNC | C19666 | Basic | 3,921,651 | $0.0135 | — |
| VIN1 2.2 µF 16 V X5R 0603 | Samsung CL10A225KO8NNNC | C23630 | Basic | 3,058,321 | $0.0082 | 1.5 |
| VBUS、LDO の入力 1 µF 25 V X5R 0402 | Samsung CL05A105KA5NQNC | C52923 | Basic | 12,531,529 | $0.0047 | — |
| 抵抗 10 MΩ ±1%（R_PD、Q1C） | 0402WGF1005TCE | C26082 | Extended | 1,552,339 | $0.0012 | — |
| 抵抗 2.2 MΩ ±1%（R_G1） | 0402WGF2204TCE | C11490 | Extended | 93,770 | $0.0011 | — |
| 抵抗 2.0 MΩ ±1%（R1） | 0402WGF2004TCE | C11512 | Extended | 3,760,518 | $0.001 | — |
| 抵抗 1 MΩ ±1%（R2、R_H、ゲート） | 0402WGF1004TCE | C26083 | Basic | 3,316,267 | $0.001 | — |
| 抵抗 360 kΩ ±1%（PR1） | 0402WGF3603TCE | C45956 | Extended | 27,532 | $0.0009 | — |
| 抵抗 200 kΩ ±1%（PR1） | 0402WGF2003TCE | C25764 | Basic | 2,682,758 | $0.0013 | — |
| 抵抗 100 kΩ ±1%（OE） | 0402WGF1003TCE | C25741 | Basic | 14,448,008 | $0.0009 | — |
| 抵抗 47 kΩ ±1%（R_SRC） | 0402WGF4702TCE | C25792 | Basic | 4,353,094 | $0.0017 | — |
| 抵抗 10 kΩ ±1%（ADC、NRESET） | 0402WGF1002TCE | C25744 | Basic | 34,800,884 | $0.0009 | — |
| 抵抗 5.1 kΩ ±1%（CC） | 0402WGF5101TCE | C25905 | Basic | 10,088,086 | $0.0008 | — |
| 抵抗 4.7 kΩ ±1%（エンコーダー） | 0402WGF4701TCE | C25900 | Basic | 11,989,581 | $0.0012 | — |
| 抵抗 1 kΩ ±1%（R_ENSW） | 0402WGF1001TCE | C11702 | Basic | 24,017,521 | $0.001 | — |

- v1 の訂正: C14442（1 nF）は Extended（v1 は Basic と書いた）。C1525 の在庫は 36,318,889。
- PixArt の図6の C10、C11、C13 は 6.3–16 V の指定なので、50 V の C15195 は使わず、16 V の C318577 を使います。C12 には指定がないので C15195 を使います。
- DMN1019USN-7 の在庫575個は、左右の一式で8個を使うので足りますが、少なめです。
- 採用しなかった表面実装品: Raytac MDBT50Q-1MV2（C5118826、在庫0）、XIAO nRF52840（C37327670、在庫0）、Kailh CPG135001S30（C5333465、在庫0。国内で買う）、PMW3610DM-SUDU（C42442560、在庫0。国内で買う）、TPS610993YFFR（C2070793、在庫21、DSBGA）、TPS70930DBVR（C133981。しきい値の余裕のため 3.3 V 品へ）、JS102011SAQN（C221660。1回路で EN の操作に足りない）、2N7002（C8545。USB で昇圧を止める回路をやめた）。

## 3. 手はんだ部品（国内の購入先）

| 部品 | 店 | 商品ページ | 店の品番 | 価格（税込） | 在庫 | 確かめ方 |
| --- | --- | --- | --- | ---: | --- | --- |
| Kailh CPG135001S30（Choc 用ソケット、10個） | 遊舎工房 | <https://shop.yushakobo.jp/products/a01ps> | SKU A0500PS-LP-10 | ¥170（v1 の検索の抜粋） | 未確認 | 2026-12-12 の取得は商品ページ、商品 JSON とも HTTP 429。注文前に確かめ直す |
| PMW3610 のブレイクアウト基板のキット（1セット: 基板、PMW3610、レンズ） | BOOTH（zzz-kbd） | <https://zzz-kbd.booth.pm/items/7066618> | 商品 7066618、種類「1セット（基板x1、PMW3610x1、レンズx1）」 | ¥3,500 | 在庫あり | BOOTH の商品 JSON を取得。基板の表面実装部品は実装済みで、PMW3610 は買った人がはんだ付けする。レンズの型番は商品ページに書かれていない。この設計ではキットのセンサーとレンズだけを使い、自作の光学基板に付ける |
| 同上（予備の購入先） | BOOTH（k4lex-lab） | <https://k4lex-lab.booth.pm/items/8301020> | 商品 8301020 | ¥3,100 | 在庫切れ | v1 で BOOTH の商品 JSON を取得 |
| 単三×1本の電池ボックス（ラグ端子）BH-311-1D | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g100220/> | 販売コード 100220 | ¥40 | 在庫あり | v1 で商品ページを取得。57 × 17 × 14 mm |
| Alps EC12E24404A6（エンコーダーの比較案） | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g129600/> | 販売コード 129600 | ¥100 | 在庫あり | v1 で商品ページを取得 |
| JST SH の圧着済みの線（6極） | マルツ | <https://www.marutsu.co.jp/pc/i/579074/> | PRT-10361 | 未確認 | 未確認 | 2026-12-12 の取得は HTTP 403。被覆外径、芯数（7極、8極）、長さ、在庫を注文前に確かめる |

- ソケットは部品の形は表面実装ですが、JLCPCB では実装せず、手はんだの部品として発注表に載せます。
- PMW3610 は自作の光学基板に新しく付けます。キットの基板に付いたセンサーを外して使う前提にはしません。手はんだの熱、光学面の汚れと静電気、レンズの保持、ロットの続き具合は試作で確かめます。
- 線束の電線（被覆外径 0.40–0.45 mm）と、7極・8極の圧着済みの線の国内の店は確かめられていません。

## 4. 未確認の項目

- 総務省の公開データベースでの認証番号の照合（Web-API は HTTP 403）。
- AO3401A、RB521S30、1N4148W、HRO TYPE-C-31-M-12、TS-1187A のメーカーのデータシート（LCSC の表示だけを使った）。
- Sunlord の公式の配布元（販売店の写しを読んだ）。PixArt の公式の配布元（第三者のサイトの写しを読んだ）。
- EC12E2420301 の中空部の正確な形（Alps の正式な仕様書）。EC12E のデテントで B 相が閉じる割合。
- Kailh のソケットの図面の 2.20 mm と、kiswitch のフットプリントの穴の y の差 2.1 mm の違い。
- LM18-LSI の図2で、センサーの端子の基準面と基板の関係。
- NINA の内部の容量（USB の突入の計算に使う）。
- 遊舎工房とマルツの商品ページ本体（アクセス制限）。国内で買える JST SH の圧着済みの線。
- ADI MAX17220 は v1 で比べようとしたが、データシートの取得が途中で切れたので扱わない。
