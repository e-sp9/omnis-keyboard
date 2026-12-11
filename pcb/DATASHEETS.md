# Omnis 一次資料の照合表（v3 ドラフト）

[DESIGN.md](DESIGN.md) で使った部品と資料について、一次資料の場所、版、確認した日、確かめた値、調達先をまとめます。確認した日はすべて 2026-12-12 です。資料はリポジトリに入れず、作業用のフォルダ `/tmp/omnis-scratch-pcb-design/dl` に置いて読みました。v3 で新しく使う部品（TLV840、TMUX1101、SN74LXC1T45、SN74LXC2T45）と、使い方を変えた部品（TPS22917、DMN1019USN）の値を足し、v3 で使わなくなった部品は 1.27 節に分けました。

この表の書き方は次のとおりです。

- 「確認した値」は資料の該当箇所を読んで写した値です。図から読み取った値は「図の読み取り」と書きます。
- 「未確認」は資料が手に入らなかったか、資料に書かれていなかった項目です。記憶では埋めていません。
- LCSC の在庫と価格は JLCPCB の部品検索（`jlcpcb.com/api/overseas-pcb-order/v1/shoppingCart/smtGood/selectSmtComponentList`）の応答から写しました。価格は1個のときの米ドルです。区分の Basic は JLCPCB の基本部品、Extended は拡張部品（部品ごとに段取りの費用がかかる）です。「JLCPCB Assembly」の名前の C99000 番台の品は、ほかの客が預けた部品なので在庫に数えません。
- v2 から値を直した項目には「v2 の訂正」と書きます。

## 1. 部品と資料ごとの照合

### 1.1 u-blox NINA-B306-00B（無線モジュール）

| 項目 | 内容 |
| --- | --- |
| 資料 | NINA-B3 series Data sheet UBX-17052099 R15 <https://content.u-blox.com/sites/default/files/NINA-B3_DataSheet_UBX-17052099.pdf>、System integration manual（SIM）UBX-17056748 R15 <https://content.u-blox.com/sites/default/files/NINA-B3_SIM_UBX-17056748.pdf> |
| 技適 | SIM 5.4.3 の図20に、技適マーク、R、204-810006。最小 Ø3.0 mm。最終製品の技術文書に Japan Radio Certificate の写しを添える（u-blox のサポートから入手）。SIM 6.2 の表で NINA-B3x6 は Japan が Approved |
| 外形 | NINA-B3x6 は 10.0 × 15.0 mm、厚さ 2.23 mm（+0.40／−0.20） |
| 電源（§2.1.2、Table 8、10） | VCC（10）1.7–3.6 V、絶対最大 3.9 V。§2.1.2 は「NINA-B3 では VCC_IO はモジュールの中で電源の入力につながる」と説明し、Table 8 は端子9 VCC_IO を「NINA-B3 では VCC につなぐこと」と指定している。デジタル端子の絶対最大は VCC ＋ 0.3 V（VCC 3.6 V 以下）。過電圧と逆電圧の保護はない。v2 の訂正: v2 は「モジュールの中ではつながっていない」と書いたが、§2.1.2 と食い違っていた。外部でも VCC とつなぐ割り当ては変えない |
| GPIO | §2.7 で、設定する前は38本（うち8本はアナログ機能も使える） |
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
| USB の電源（§5.3.2、§5.3.8） | VBUS 4.35–5 –5.5 V。VBUS が有効な範囲に入ると USBDETECTED を出す（3.4–4.0–4.3 V）。USBD を ENABLE で有効にし、VBUS があると USB のレギュレーターが入り、最悪の整定時間のあとに USBPWRRDY を出す（有効にしてから 1 ms 以内）。USBPWRRDY は「D+ のプルアップを入れてよい」という知らせ。レギュレーターの静止電流 170 µA（VBUS から）。電源側の抵抗はケーブルを含めて VDDH を VBUS につながない場合 6 Ω 以下、つなぐ場合 3.8 Ω 以下。v2 の訂正: v2 の設計書は「USBPWRRDY を待ってから USB を有効にする」と書いたが、順序は VBUS の検出 → USBD.ENABLE → USBPWRRDY → D+ のプルアップ |
| SAADC（§6.23） | 取得時間は信号源の抵抗 10 kΩ 以下で 3 µs、40 kΩ 以下で 5 µs、100 kΩ 以下で 10 µs、200 kΩ 以下で 15 µs、400 kΩ 以下で 20 µs、800 kΩ 以下で 40 µs。サンプルの容量 2.5 pF（最大のゲインのとき）。入力抵抗 1 MΩ 超。ゲイン 1/6 と 1/4 の誤差は ±3%。校正後のオフセット ±2 LSB（10ビット）。ゲインの温度係数 0.02 %/°C。変換時間 2 µs 未満 |
| GPIO（§6.9） | 入力 High 0.7 × VDD 以上、Low 0.3 × VDD 以下。出力 High は標準の駆動力 0.5 mA で VDD − 0.4 V 以上、高駆動 3 mA（VDD 1.7 V 以上）と 5 mA（VDD 2.7 V 以上）で VDD − 0.4 V 以上。出力 Low は同じ条件で 0.4 V 以下 |

### 1.3 TI TPS61099（昇圧）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSD88M（2016-07、改訂 2026-08）<https://www.ti.com/lit/ds/symlink/tps61099.pdf> |
| 入力 | 推奨 0.7–5.5 V。電気的特性の表は VIN 0.7–5.5 V の条件で、0.7 V 未満の動作は規定していない。UVLO は立ち上がり 0.6 V（標準）・0.7 V（最大）で最小の規定はなく、ヒステリシス 200 mV。下がりの 0.4 V は本文の標準値で、最大値の規定はない。絶対最大 −0.3–6 V |
| 起動（§7.3.4） | 出力が約 1.6 V になるまでインダクタのピーク電流を約 200 mA に抑え、その後 500 µs かけて電流制限を 0.7 × ILIM まで上げる。0.7 V の入力で 3 kΩ より軽い負荷なら起動できる |
| EN（§6.5） | VIN 1.5 V 以下: Low 0.2 × VIN 以下、High 0.8 × VIN 以上。VIN 1.5 V 超: Low 0.4 V 以下、High 1.2 V 以上。EN へのリーク最大 50 nA（VEN 5 V） |
| 停止（§7.3.3） | EN が Low で、スイッチを止め、整流用の PMOS を完全に切って入出力を切り離す。停止時の入力電流 0.5 µA 未満（本文）。表では VIN 3.7 V、VOUT 0 V で 0.5 µA 標準、1.6 µA 最大 |
| 静止電流 | VIN へ 0.4 µA（最大 1.1 µA）、VOUT へ 0.6 µA（最大 1.5 µA）、−40〜85 °C |
| 出力 | 可変品 1.8–5.5 V。VREF は PWM で 0.98–1.00–1.02 V、PFM で 1.03 V（標準だけ）。過電圧保護 5.6–6.0 V |
| FB | リーク 10 nA（最大 50 nA）。R2 に流す電流を FB のリークの100倍以上にするよう書いている（§8.2.2） |
| 電流制限 | 出力 2.5 V 以上で 0.8–1–1.25 A、2.5 V 未満で 0.5–0.75 A。出力が 1.6 V 未満では 200 mA に制限 |
| 効率（図6-5、6-6、図の読み取り） | TPS610994（3.3 V）: VIN 1.5 V で 5 µA 約78%、10 µA 約82%、0.1 mA 約86%、1 mA 約87%、10 mA 約88%。VIN 0.7 V で 5 µA 約70%、0.1 mA 約76%、1 mA 約77%、20 mA 約83%。TPS610993（3.0 V）: VIN 1.5 V で 0.1–10 mA 約87–89%、VIN 0.7 V で約78–80% |
| 部品 | 出力 3.0 V 以下で 1.0 µH を推奨。出力容量 20 µF（公称）以上、入力 10 µF を推奨 |
| 調達 | TPS61099DRVR（WSON-6）LCSC C2842395、Extended、在庫7,626、$1.4842 |

### 1.4 TI TPS2116（電源切替）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSFG1A（2021-01、改訂 2021-05）<https://www.ti.com/lit/ds/symlink/tps2116.pdf> |
| 範囲 | 入力 1.6–5.5 V、2.5 A |
| 静止電流（§6.5） | VIN2 から供給中の VIN2 の電流 1.35 µA（25 °C）、最大 3.7 µA（−40〜85 °C）。VIN1 から供給中の VIN1 の電流 1.32 µA（25 °C）、最大 3.6 µA。供給していない側は 0.05–0.3 µA（条件による） |
| 逆電流（§6.5、§7.3.4） | 逆流阻止は VOUT が選んだ入力を 42 mV（最大 70 mV）上回ると働き、17 mV（最大 40 mV）まで下がると戻る。応答時間 2 µs（VOUT が入力より 1 V 高いとき）。阻止中の漏れ（VOUT 5.5 V、VINx 0 V）は VINx から 25 °C 0.001 µA、85 °C 0.05 µA（いずれも標準）。逆流阻止が起きる用途では、出力のクランプか約 100 µF の容量を勧めている |
| 切替（§6.6） | 切替時間 6.2 µs（3.3 V、10 Ω、10 µF）、8 µs（5 V）、17.7 µs（1.8 V）。いずれも標準値で、最大値の規定はない。ソフトスタート 1.3 ms（3.3 V、100 Ω、10 µF）。出力 1 V 未満からの起動だけソフトスタートする |
| 優先モード（§7.4、§8） | MODE を VIN1 につなぎ、VIN1 から PR1 へ分圧でしきい値を作る。PR1 の基準 0.92–1–1.08 V、PR1 のリーク 0.1 µA |
| 電源の切り替わり（§7.4） | 高いほうの入力で動く。その入力が 1 V/10 µs より速く落ちるとき、もう一方が 2.5 V 以上でないとリセットし、出力 1 V 未満ならソフトスタートからやり直す |
| 調達 | TPS2116DRLR LCSC C3235557、Extended、在庫39,190、$0.376 |

### 1.5 TI TPS709（USB 側 LDO、TPS70933）

| 項目 | 内容 |
| --- | --- |
| 資料 | SBVS186H <https://www.ti.com/lit/ds/symlink/tps709.pdf> |
| 精度 | 出力 3.3 V 以上 ±1%、3.3 V 未満 ±2%（温度範囲全体）。負荷による変動 20 mV（最大 50 mV、100 µA–150 mA） |
| 電圧降下 | TPS70933 で 50 mA のとき 295 mV（最大 650 mV） |
| 起動 | EN から 0.95 × 出力まで、出力 3.3 V 以下で 200 µs（最大 600 µs）。負荷 47 Ω、出力の容量 2.2 µF の条件 |
| 電流制限 | 出力 0.9 × 公称で 200–320–500 mA |
| 逆電流 | 出力 3 V、IN＝EN＝0 V のとき、IN から流れ出る 10 nA、OUT へ流れ込む 100 nA |
| 部品 | 出力に 2.2 µF 以上のセラミック。EN の High 0.9 V 以上 |
| 調達 | TPS70933DBVR（3.3 V）LCSC C89347、Extended、在庫188,681、$0.3304 |

### 1.6 TI TPS7A02（センサー用 LDO）

| 項目 | 内容 |
| --- | --- |
| 資料 | SBVS277C <https://www.ti.com/lit/ds/symlink/tps7a02.pdf> |
| 値 | 静止電流 25 nA（標準）、停止 3 nA、200 mA。出力の精度は VOUT 1.5 V 以上で 25 °C ±1%、−40〜125 °C ±1.5%。電流制限（出力 90%）240–450–750 mA、出力 0 V の短絡では 65 mA に下がる（foldback）。熱遮断 170 °C（戻り 145 °C）。P 品は停止時に出力を放電する |
| 調達 | TPS7A0218PDBVR（1.8 V）LCSC C3748843、Extended、在庫4,602、$0.7519 |

### 1.7 TI TPS22917（VBUS のソフトスタートとセンサーの負荷スイッチ）

| 項目 | 内容 |
| --- | --- |
| 資料 | SLVSDW8B（2017-09、改訂 2021-12）<https://www.ti.com/lit/ds/symlink/tps22917.pdf> |
| 範囲 | 入力 1–5.5 V（絶対最大 −0.3–6 V）、連続 2 A。ON の High 1–5.5 V、Low 0–0.35 V。ON は浮かせない |
| 値 | オン抵抗 120 mΩ（VIN 1.8 V、標準）、80 mΩ（5 V）。静止電流 0.5 µA（最大 1.0 µA、−40〜85 °C）、停止 10 nA（最大 100 nA） |
| 立ち上がり（§7.6、25 °C、1 µF、10 Ω、標準値だけ） | 出力の立ち上がり時間: VIN 5 V で CT 開放 55 µs、CT 100 pF 以上で 1.8 µs/pF。VIN 1.8 V で CT 開放 100 µs、CT 100 pF 以上で 1.2 µs/pF。最も速い傾き（SRON）: 5 V で 2300 (mV/µs)·pF、1.8 V で 1100 (mV/µs)·pF。オン時間: 5 V で 4 µs/pF、1.8 V で 3.6 µs/pF。公差と温度の規定はない。CT は「この端子と VIN の間に」つなぐと書いている |
| 逆流阻止 | 有効な間、VOUT が VIN を上回り逆電流が 0.5–1 A（RCB の作動電流）を超えると 10 µs 以内に切る。VIN の逆方向の漏れは最大 1 µA |
| 放電 | QOD を出力につなぐと内部の抵抗（150 Ω 以上）で放電する |
| 使い方 | 左右の VBUS に1個ずつ（CT 10 nF で約 18 ms）、右のセンサーの電源に1個（CT 10 nF で約 12 ms）。v2 は CT 2.2 nF だった |
| 調達 | TPS22917DBVR LCSC C2681320、Extended、在庫27,662、$0.3667 |

### 1.8 TI TLV840（電圧監視、TLV840MADL10）

| 項目 | 内容 |
| --- | --- |
| 資料 | SNVSBC3C（2019-12、改訂 2020-09）<https://www.ti.com/lit/ds/symlink/tlv840.pdf> |
| 型番の読み方（§5） | M＝CT（遅延の容量）と MR（手動リセット）あり、A＝遅延 40 µs（CT 開放）、DL＝オープンドレイン・Low で動作、10＝VIT− 1.0 V |
| しきい値（§7.5） | VIT− の精度は 0.8–1.7 V の品で −2.5〜+2.5%（標準 ±0.5%）なので 0.975–1.025 V。ヒステリシス VHYS 2.5–5–7%（VIT− に対して）で、解除の電圧 VIT+ は 0.999–1.097 V |
| 電源 | VDD 0.7–6 V（絶対最大 −0.3–6.5 V）。VPOR（出力が規定の状態になる最低の VDD）0.7 V。VDD の電流 0.12 µA（標準）、0.3 µA（最大、VDD 2 V、−40〜85 °C） |
| 出力（DL） | VOL 0.3 V 以下（VDD 0.7 V、15 µA）。オープンドレインの漏れ 10 nA（標準）、100 nA（最大、VDD＝引き上げ 6 V、−40〜85 °C）。RESET の絶対最大 −0.3–6.5 V、±20 mA |
| 時間（§7.6） | 下がりの検出 tP_HL 30–50 µs。グリッチの無視 10 µs（5% のオーバードライブ）。解除の遅れ tD は CT 開放で 40–80 µs、CT 10 nF で 6.2 ms、CT 1 µF で 619 ms（標準）。CT の内部の抵抗 500 kΩ |
| MR | 内部で 100 kΩ で VDD へ引き上げ。Low でリセット。浮かせるか High で解除 |
| 調達 | TLV840MADL10DBVR LCSC C3684898、Extended、在庫67、$0.4855。在庫が少ないので発注の直前に確かめる。代わりの候補は TLV840CADL11DBVR（C3688551、VIT− 1.1 V、MR なし、同じ日の検索で在庫51）で、使うときは 5.3 節のしきい値を計算し直す |

### 1.9 TI TMUX1101（電池電圧の測定スイッチ）

| 項目 | 内容 |
| --- | --- |
| 資料 | SCDS410D（2019-03、改訂 2024-02）<https://www.ti.com/lit/ds/symlink/tmux1101.pdf> |
| 範囲 | 推奨の電源 1.08–5.5 V。信号（S、D）は 0 V から VDD まで。絶対最大は VDD −0.5–6 V、S と D は −0.5 V から VDD ＋ 0.5 V、SEL は −0.5–6 V |
| SEL | 1.8 V の論理に対応。Fail-Safe Logic で、電源より先に SEL に電圧がかかってもよい。VDD 1.2 V ±10% と 1.8 V ±10% の表のしきい値は High 1.07 V 以上（1.8 V）など。TMUX1101 は SEL が High でオン |
| オン抵抗 | VDD 1.2 V ±10%: 25 °C で 70 Ω、−40〜85 °C で 105 Ω 以下。VDD 1.8 V ±10%: 40 Ω、80 Ω 以下。1.32–1.62 V の表はない |
| 電源の電流 | VDD 1.2 V ±10% で 0.001 µA（標準、25 °C）、0.38 µA（最大、−40〜125 °C） |
| 調達 | TMUX1101DBVR LCSC C1852057、Extended、在庫220、$2.7461。互換品の TPTMUX1101DBVR（TECH PUBLIC、C47117642）は電源の下限が 1.6 V で、1.0–1.6 V の電池を測れないので使わない |

### 1.10 TI SN74LXC1T45、SN74LXC2T45（光学センサーの信号の変換）

| 項目 | 内容 |
| --- | --- |
| 資料 | SN74LXC1T45 SCES934A（2021-09、改訂 2021-12）<https://www.ti.com/lit/ds/symlink/sn74lxc1t45.pdf>、SN74LXC2T45 <https://www.ti.com/lit/ds/symlink/sn74lxc2t45.pdf> |
| 電源 | VCCA、VCCB とも 1.1–5.5 V（絶対最大 −0.5–6.5 V）。入力は 0–5.5 V。DIR は VCCA を基準にする。DIR が High で A → B、Low で B → A |
| しきい値（データの入力、VCCI を基準） | VCC 1.65 V: VT+ 0.76–1.13 V、VT− 0.35–0.69 V。2.3 V: VT+ 1.08–1.56 V、VT− 0.56–0.97 V。3 V: VT+ 1.48–1.92 V、VT− 0.89–1.5 V。4.5 V: VT+ 2.19–2.74 V、VT− 1.51–1.97 V。シュミットトリガで、遅い入力に強い（入力の立ち上がりの速さの規定はない） |
| 出力 | 100 µA で High VCCO − 0.1 V 以上、Low 0.1 V 以下。VCCO 1.65 V で ±8 mA まで |
| 漏れと電源のないとき | データの入力の漏れ ±1 µA（25 °C）、±2 µA（−40〜85 °C）。入力と DIR には弱いプルダウンが入っていて、漏れはこの値に含まれる。どちらかの VCC が 100 mV 未満か浮いているとき、すべての出力が高インピーダンスになる（VCC isolation）。Ioff は ±1 µA（25 °C）、±2 µA（−40〜85 °C） |
| 電源の電流 | ICCA ＋ ICCB は 3 µA（25 °C、最大）、4 µA（−40〜85 °C、最大）。標準値の規定はない。SN74LXC2T45 も同じ値 |
| 向きの切り替え（§6.6〜） | VCCA 1.2 ± 0.1 V の表で ten 150 ns 以下、tdis 85 ns 以下（−40〜85 °C、すべての VCCB）。ほかの VCCA ではこれより短い |
| 調達 | SN74LXC1T45DBVR LCSC C4364198、Extended、在庫6,475、$0.6392（右に2個）。SN74LXC2T45DCUR LCSC C5217891、Extended、在庫15,847、$0.801（右に1個） |
| 比べた品 | SN74AXC1T45（C2677376）、SN74AXC2T45（C1858360）、SN74AXC4T774（C1849453）は、しきい値が 0.65 × VCCI と 0.35 × VCCI で余裕が大きいが、入力の立ち上がりを 10 ns/V 以下にする必要があり、PMW3610 の出力（100 pF で最大 200 ns）に合わないので使わない |

### 1.11 Diodes DMN1019USN（Q1）

| 項目 | 内容 |
| --- | --- |
| 資料 | DS36999 Rev. 2-2 <https://www.diodes.com/datasheet/download/DMN1019USN.pdf> |
| 定格 | VDSS 12 V、VGSS ±8 V、ID 9.3 A（Vgs 4.5 V）、SC59 |
| 特性 | Vgs(th) 0.35–0.53–0.8 V（250 µA）。RDS(on) 最大 10 mΩ（4.5 V）、12 mΩ（2.5 V）、14 mΩ（1.8 V）、18 mΩ（1.5 V）、41 mΩ（1.2 V、2.4 A）。1.2 V 未満の規定はない。IDSS 1 µA 以下（12 V、25 °C）。IGSS ±2 µA 以下（±8 V）。内蔵ダイオードの順電圧 0.8 V（標準）、1.2 V（最大、10 A）。Ciss 2,426 pF（VDS 10 V）、Qg 27.3 nC（4.5 V） |
| 熱 | 熱抵抗（接合から周囲）は最小のパッドで 160 °C/W（10 s 未満 115 °C/W）、1 インチ角・2 oz の銅箔で 96 °C/W（10 s 未満 68 °C/W） |
| 使い方 | v3 は Q1 を2個並列にし、ゲートを VBAT に直結する。v2 の測定スイッチの2個と Q1B はなくした |
| 調達 | DMN1019USN-7 LCSC C145103、Extended、在庫575、$0.2992。1台に2個（左右で4個） |

### 1.12 Littelfuse 466（F1）

| 項目 | 内容 |
| --- | --- |
| 資料 | Littelfuse 466 Series（Revised 05/18/15、JLCPCB が配布するメーカーの PDF） |
| 値 | 1206、速断、薄膜。0.750 A 品は最大 63 V、遮断容量 50 A（63 V）、冷えた状態の抵抗 0.106 Ω（公称値。定格の10% の電流、25 °C）、溶断 I²t 0.0276 A²s。1 A 品は 0.075 Ω、0.0423 A²s。冷えた状態の抵抗の最大値は書かれていない |
| 溶断の時間 | 定格の100%で4時間以上切れない、200%で5 s 以内、300%で0.2 s 以内（25 °C） |
| 扱い | 起動の保証の計算は上限を 0.159 Ω（公称の1.5倍）と仮定する。v2 の訂正: v2 は 0.106 Ω を30%増しにした値を使い、公称値と量産の上限を区別していなかった |
| 調達 | 0466.750NRHF LCSC C187594、Extended、在庫11,729、$0.0967 |

### 1.13 Bourns MF-PSMF050X（F2、VBUS）

| 項目 | 内容 |
| --- | --- |
| 資料 | MF-PSMF SERIES, REV. Q <https://www.bourns.com/docs/Product-Datasheets/mf-psmf.pdf> |
| 値 | 最大 6 V、保持 0.50 A、遮断 1.00 A、抵抗 最小 0.15 Ω・遮断後 R1max 0.9 Ω、8.0 A で 0.1 s 以内（試験の条件） |
| 扱い | VBUS の基板内の短絡の保護だけに使う |
| 調達 | MF-PSMF050X-2 LCSC C116170、Extended、在庫22,415、$0.037 |

### 1.14 C&K JS202011SCQN（SW1）

| 項目 | 内容 |
| --- | --- |
| 資料 | C&K JS Series（JLCPCB が配布するメーカーの PDF） |
| 値 | 2回路2接点（DPDT）、表面実装。接点の定格 6 VDC・0.3 A、接触抵抗 70 mΩ 以下、絶縁抵抗 100 MΩ 以上（500 V）、電気的寿命 5,000回、−40〜85 °C。接点は銀めっき。ストローク 2.0 mm |
| 扱い | v3 は2回路を並列にして、EN への給電の経路（SW_A と SW_B の間）を開閉する。流れるのは µA だけ。銀めっきの接点に µA だけ流すと接触が不安定になる恐れがあるので、2回路を並列にし、試作で切替の寿命と接触を確かめる（DESIGN 5.10 節） |
| 調達 | LCSC C221666、Extended、在庫888、$1.2292 |

### 1.15 Sunlord SWPA3015S1R0NT（L1）

| 項目 | 内容 |
| --- | --- |
| 資料 | Sunlord の仕様書 Rev.07、Appendix A（販売店 alfatec が配布する写し）<https://www.alfatec.de/fileadmin/productfiles/datasheets/sunlord_swpa3015s_series.pdf>。Sunlord の公式の配布元は未確認 |
| 値 | 1.0 µH ±30%、自己共振 150 MHz、DCR 最大 0.039 Ω（標準 0.030 Ω）、飽和電流の欄 2.32 A（Max. の欄）・2.80 A（Typ.）、温度上昇の電流 2.35 A・2.50 A、−40〜125 °C（自己発熱を含む） |
| 調達 | LCSC C43388、Extended、在庫2,172、$0.0466 |

### 1.16 ST USBLC6-2SC6Y（USB の ESD 保護）

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://www.st.com/resource/en/datasheet/usblc6-2sc6y.pdf> |
| 値（25 °C） | 漏れ電流 10 nA（最大 150 nA、5.25 V）。VBUS と GND の間の降伏電圧 6 V 以上（1 mA）。I/O と GND の間のクランプ電圧 12 V（1 A、8/20 µs）、17 V（5 A）。I/O の容量 2.5–3.5 pF |
| 調達 | LCSC C2969755、Extended、在庫2,072、$0.3168 |

### 1.17 そのほかの半導体（LCSC の表示だけを使った品）

| 品 | LCSC | 使った値 | メーカーの資料 |
| --- | --- | --- | --- |
| 1N4148W（キー） | C81598、Basic、在庫3,215,038 | SOD-123 | 未取得 |
| HRO TYPE-C-31-M-12（USB-C） | C165948、Extended、在庫197,872 | — | 未取得 |
| TS-1187A-B-A-B（リセット） | C318884、Basic、在庫381,279 | — | 未取得 |

### 1.18 PixArt PMW3610DM-SUDU と LM18-LSI

| 項目 | 内容 |
| --- | --- |
| 資料 | PMW3610DM-SUDU Data Sheet R2.4（PMS0003-PMW3610DM-SUDU-DS-R2.4-170914）。PixArt は公開しておらず、第三者のサイトの写しを読んだ <https://trackballs.eu/media/Nakabayashi/Digio2/PMW3610DM-SUDU.pdf> |
| レンズの資料 | LM18-LSI Data Sheet R1.03（PMS0039-LM18-LSI-DS-R1.03-241114）の写し <https://github.com/ufan/pmw3610_breakout/blob/main/datasheet/lens-LM18-LSI.pdf> |
| 端子 | 1 +VCSEL、2 SDIO、3 SCLK、4 NC、5 NCS、6 VDDIO、7 NRESET（Low でリセット）、8 MOTION（Low で動きあり）、9 VCP、10 PASS_T、11 GND、12 CP、13 CN、14 VDD、15 XYLASER、16 −VCSEL |
| 推奨の動作条件（Table 2） | 0–40 °C。VDD 1.7–1.8–2.1 V、VDDIO 1.7–1.8–3.3 V（100 mVp-p の雑音を含む）。電源の立ち上がり時間 1 ms 以上（0 V から VDD）。SCLK 最大 2 MHz。レンズの基準面から読み取り面まで 2.2–2.4–2.6 mm。SDIO と MOTION の負荷 100 pF 以下 |
| 絶対最大 | VDD 2.2 V、VDDIO 3.4 V、入力 VDDIO ＋ 0.5 V。レーザーの出力 716 µW（Class 1 の上限）、VCSEL の電流 3.3 mA |
| 電流（標準） | RUN 0.60 mA（レーザーを含む）、Rest1 36 µA、Rest2 16 µA、Rest3 7 µA、Shutdown 3 µA。VDD を 0 から 1.8 V へ上げる間に最大 60 mA。Shutdown からの起床 16–23 ms |
| 入出力 | VIL 0.2 × VDDIO 以下、VIH 0.8 × VDDIO 以上（SCLK、SDIO）。入力のリーク ±1 µA（標準）、±10 µA（最大）。MOTION と SDIO の出力は 1 mA で Low 0.2 × VDDIO 以下、High 0.8 × VDDIO 以上 |
| SPI の時間 | アドレスの最後のビットの SCLK の立ち上がりから、データの最初のビットの SCLK の立ち下がりまで 4 µs 以上（tSRAD）。NCS の立ち上がりから SDIO が高インピーダンスになるまで 250 ns 以下（tNCS-SDIO） |
| 電源の投入（p.17） | VDD と VDDIO はどちらが先でもよいが、間隔は 100 µs 以内。安定したら NCS を High から Low にして SPI をリセットする |
| 図6 | +VCSEL（1）は PASS_T（10）につなぎ、C12 10 nF。−VCSEL（16）と XYLASER（15）をつなぐ。VCP（9）に C10 10 µF X7R と C11 10 nF X7R、CP–CN に C13 100 nF X7R。VDD に C16 100 nF と C17 3.3 µF/16 V。VDDIO（6）に C15 100 nF。C10、C11、C13 は表面実装、X7R、±10%、6.3–16 V。CN、CP、VCP からの配線は 5 mm 未満、20 mil 以上。v2 の訂正: v2 は C15 を書いていなかった |
| 目の安全（Eye Safety） | 図6の回路で IEC/EN 60825-1 の Class 1 を満たすよう設計。PixArt が出荷前に LOP を Class 1 の水準に校正して保存しているので、組み立てる側の校正は不要。LM18-LSI と組んで推奨の動作条件で Class 1 を保つ。ほかの手段で LOP を上げると 716 µW を超える恐れがある |
| 故障の検出 | XYLASER に GND への経路（75 kΩ 未満のリーク）ができると、レーザーの駆動を止める。故障時のレーザーの電流 300 µA |
| MOTION のレジスタ（0x02） | ビット7 MOT、4 OVF、3 LP_VALID（1 でレーザーの出力の設定が有効）、2 LSR_FAULT（1 で −VCSEL が GND か VDD と短絡）、0 RST_FLAG |
| レジスタの表 | 0x11 PERFORMANCE、0x1B RUN_DOWNSHIFT、0x1C REST1_RATE（10 ms 単位）、0x1D REST1_DOWNSHIFT、0x1E REST2_RATE、0x1F REST2_DOWNSHIFT、0x20 REST3_RATE（既定 0x32 で 500 ms）、0x2D OBSERVATION1、0x3A POWER_UP_RESET、0x3B SHUTDOWN、0x41 SPI_CLK_ON_REQ。0x13–0x1A、0x21–0x2C、0x2E–0x34、0x48–0x7E などは RESERVED |
| 実装（p.5） | このパッケージはウェーブはんだだけで認定（260 °C、7 s、着座面から 1.8 mm 下）。治具を使い、洗浄しない（no-wash）工程で全体をはんだ付けする。治具はセンサーの端子だけをフラックスとはんだに出し、本体を覆う。フラックスが本体に付くと、蒸気がパッケージに入る恐れがある。v2 の訂正: v2 の設計書の「手はんだのあとはフラックスを洗う」はこの指定と矛盾していた |
| LM18-LSI（図2） | 読み取り面からレンズの基準面まで 2.2–2.40–2.6 mm（PMW3610DM-SUDU と組む場合）、読み取り面からセンサーの端子の基準面まで 8.35 mm（標準）。外形 12.90 × 8.25 mm、厚さ 5.95 mm |
| LM19-LSI | PMW3610 の資料に出てこない。非採用 |
| 調達 | LCSC C42442560、在庫0。国内は [3 章](#3-手はんだ部品国内の購入先) |

### 1.19 Alps EC12E シリーズ（エンコーダー）

| 項目 | 内容 |
| --- | --- |
| 資料 | 製品ページ EC12E2420301 <https://tech.alpsalpine.com/e/products/detail/EC12E2420301/>、EC12E24404A6 <https://tech.alpsalpine.com/e/products/detail/EC12E24404A6/>、カタログ（Update 2510）<https://tech.alpsalpine.com/cms.media/product_catalog_ec_02_ec12e_en_83b4ff2fe9.pdf> |
| 共通 | 定格 0.5 mA・5 VDC、動作電流 最大 5 mA・最小 0.5 mA（抵抗負荷）、A・B の2相、24クリック・24パルス、−10〜70 °C、絶縁抵抗 10 MΩ 以上、押し引きの強さ 80 N、寿命 30,000回。チャタリング最大 3 ms、バウンス最大 2 ms（10 kΩ の条件。チャタリングの試験は毎秒360°） |
| デテントの接点（出力の図） | デテントの安定位置で A 相は OFF。B 相のデテントの位置は指定できない（図の注記）。注意書きに「品によって、デテントの出力が A、B の両方で指定されるか、A だけか」とある |
| EC12E2420301 | 中空軸、操作部の長さ 8.5 mm、標準トルク 3–20 mN·m。外形図 D32 は中空部に Ø3.1 ± 0.05 mm と、それと直交する向きの 2.1 ± 0.05 mm を別々に示す（図の読み取り）。2.1 mm が溝の幅か平らな面の間の幅かは図からは決まらない。v2 の訂正: v2 は「Ø3.1 mm の穴に幅 2.1 mm の溝」と読み、Ø3.0 mm の軸と幅 2.0 mm のキーを決めていた |
| EC12E24404A6 | 操作部の長さ 25.0 mm、Lightest（jog）3±2 mN·m |
| 取付の穴 | 取付脚 13.2 mm 間隔（穴 2.0 × 2.1 mm）、A・C・B は取付脚の列から 7.5 mm、A と B の間 5 mm、穴 Ø1.0 mm（+0.1）。取付面からの端子の長さ 3.5 mm |
| 注意 | デテントのある品はデテントの位置ではんだ付けする。手はんだは 350 °C、3 s、1回 |
| 調達 | EC12E2420301 LCSC C358625（スルーホール）、EC12E24404A6 は秋月電子（[3 章](#3-手はんだ部品国内の購入先)） |

### 1.20 Kailh CPG135001S30（ホットスワップソケット）とフットプリント

| 項目 | 内容 |
| --- | --- |
| 資料 | Kailh の図面 Rev C（2024-01-09）<https://www.kailhswitch.com/uploads/15927/files/CPG135001S30.pdf> |
| 定格 | 12 V AC/DC 以下・2 VDC 以上、10 mA 以下・10 µA DC 以上。接触抵抗 100 mΩ 以下、絶縁抵抗 100 MΩ 以上（500 V）、挿す力 最大 3.0 kgf、機械的寿命100回。接点は金めっき |
| 外形 | 両端子を含む幅 13.45 ± 0.10 mm、奥行き 6.85 ± 0.10 mm、高さ 1.85 ± 0.1 mm。カラー径 2.90 ± 0.10 mm、カラーどうしの中心の差 5.00 ± 0.1 mm と 2.20 ± 0.1 mm（上面図） |
| PCB LAYOUT | Ø3.00 mm の穴2個、中心の差 5.00 mm と 2.20 mm。ランド 2.60 × 2.60 mm（図の読み取り）。一般公差は 5 mm 以下 ±0.10 mm、5–10 mm ±0.15 mm |
| 比べたフットプリント | kiswitch のコミット `75de7140cb9ee390539719d808997667980b1081` の `SW_Hotswap_Kailh_Choc_V1V2_1.00u`（Git の blob `3886422d`）は、穴 Ø3.05 mm が (0, −5.9) と (5, −3.8)（中心の差 5.0 × 2.1 mm）、裏面のランド 2.55 × 2.5 mm が (−3.5, −6) と (8.5, −3.8)（B.Cu、B.Mask、B.Paste）。Rev C と y が 0.10 mm、ランドの寸法も違うので、v3 は Rev C に合わせたプロジェクト専用のフットプリントを作る（DESIGN 9.2 節） |
| 調達 | LCSC C5333465 は在庫0。国内は [3 章](#3-手はんだ部品国内の購入先) |

### 1.21 JST SH（基板間のコネクタ）

| 項目 | 内容 |
| --- | --- |
| 資料 | SH CONNECTOR カタログ <https://www.jst-mfg.com/product/pdf/eng/eSH.pdf> |
| 圧着端子 | SSH-003T-P0.2-H、AWG #32〜#28、被覆外径 0.4–0.8 mm |
| ハウジング（突起付き／なしの幅 B） | SHR-06V-S-B 9.0 mm／7.0 mm、SHR-07V-S-B 10.0 mm／8.0 mm、SHR-08V-S-B 11.0 mm／9.0 mm。奥行き 2.8 mm |
| ヘッダー | 横型 SM06B-SRSS-TB 幅 8.0 mm、SM07B 9.0 mm、SM08B 10.0 mm、高さ 2.9 mm |
| 調達 | SM06B-SRSS-TB(LF)(SN) C160405（在庫59,048、$0.6768）、SM07B-SRSS-TB(LF)(SN) C160406（在庫20,889、$0.3958）、SM08B-SRSS-TB(LF)(SN) C160407（在庫85,197、$0.3111）。どれも Extended |

### 1.22 単三電池

| 項目 | 内容 |
| --- | --- |
| アルカリ | Energizer E91 Product Datasheet（Form No. E91NA0426）<https://data.energizer.com/pdfs/E91NA0426.pdf>。IEC-LR6、公称 1.5 V、内部抵抗 150–300 mΩ（新品）、−18〜55 °C。外形は直径 13.70–14.50 mm、長さ 49.50–50.50 mm、＋端子 Ø5.50 mm 以下・高さ 1.00 mm 以上、−端子 Ø7.00 mm 以上 |
| 容量 | 0.8 V までの連続放電で 25 mA 約 2,900 mAh、100 mA 約 2,600 mAh、250 mA 約 2,100 mAh、500 mA 約 1,600 mAh。業界標準の Radio/Clock の試験（50 mA を1日1時間、1.0 V まで）の曲線は約54時間で 1.0 V になる（約 2,700 mAh）。いずれも図の読み取り |
| ニッケル水素 | Panasonic eneloop。海外向け BK-3MCCE は「Up to 2000 mAh／min. 1900 mAh」、日本向け BK-3MCD は min. 2,000 mAh。どちらも Panasonic の製品ページの検索結果の抜粋で確かめた（ページ本体は取得していない） |

### 1.23 USB-IF の突入の試験

| 項目 | 内容 |
| --- | --- |
| 資料 | USB-IF Compliance Updates の Electrical の項目 45「Inrush Current Test Description」（2021-06、必須）<https://compliance.usb.org/index.asp?UpdateFile=Electrical&Format=Standard>。USB-IF Test Procedure 1.3 <https://usb.org/sites/default/files/USB-IFTestProc1_3.pdf> の B.4 |
| 測り方（項目45） | つないでから 100 ms 以上を、1 MS/s 以上で記録する。100 mA を超えた電流を突入として扱い、100 mA を超えてから 100 µs 以上 100 mA を下回るまでを1つの区間とする。区間ごとに 100 mA を超えた分の電荷を求め、最も大きい区間で合否を決める。100 mA を一度も超えなければ合格。USB-C の受け側は、電源なし・ありと、相手の Rp（既定、1.5 A、3 A）と、未接続の状態の8通りで試す |
| 上限（B.4） | USB の規定は 10 µF を直接充電することを許し、これが上限 50.0 µC になる |

### 1.24 比べた無線モジュール（v1 から変わらない）

| 品 | 資料と確かめた値 |
| --- | --- |
| XIAO nRF52840 と Plus | Wiki <https://wiki.seeedstudio.com/XIAO_BLE/>、KiCad 一式 v1.1。技適 211-220207（通常版と Sense）<https://files.seeedstudio.com/Seeed_Certificate/documents_certificate/102010448-TELEC.pdf>、222-257139（Plus と Sense Plus）<https://files.seeedstudio.com/Seeed_Certificate/documents_certificate/102010672-TELEC.pdf>。充電 IC BQ25101 の OUT が VBAT、/CE は 10 kΩ で GND。LCSC C37327670 在庫0 |
| Raytac MDBT50Q-1MV2 | Approval Sheet Version L <https://www.raytac.com/download/index.php?index_id=43>。技適 R 018-180280（型式欄は MDBT50Q-1M など）。LCSC C5118826 在庫0 |

### 1.25 JLCPCB の製造能力

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://jlcpcb.com/capabilities/pcb-capabilities>、<https://jlcpcb.com/capabilities/pcb-assembly-capabilities> |
| 基板 | 2層の線幅／間隔 0.10 / 0.10 mm（1 oz）。ビアは最小 穴 0.15 / 径 0.25 mm。スルーホールのランド幅は推奨 0.25 mm 以上。外形から銅まで 0.2 mm 以上。内層の銅は既定 0.5 oz。NPTH の穴の公差は未確認 |
| PCBA | Economic は片面、2／4／6層、0.8–1.6 mm、最小 0402、IC のピン間 0.4 mm、BGA は中心間 0.5 mm。スルーホール部品も実装できる。部品の登録と、希望の数量での受注の可否は発注の時に確かめる |

### 1.26 RMK

| 項目 | 内容 |
| --- | --- |
| 資料 | <https://github.com/rmk-rs/rmk>、`main` のコミット 01707a17985247449f23d3a048a8041d3cb4ab52（2026-12-11） |
| 分割の接続（`rmk/src/split/ble/central.rs`） | 左右の間は 7.5 ms、max_latency 30、監視 6 s。中央のスリープ中は、PC とつながっていれば 20 ms・レイテンシ200、なければ 200 ms・レイテンシ20。サブレーティングはスリープ中に30（PC あり）か100（PC なし） |
| 測定値（ソースのコメント） | 中央の接続スリープ 59 µA（PC 側のレイテンシ60、サブレート30）、切断スリープ 24 µA、周辺 21 µA。周辺の起きている電流 72 µA（レイテンシ10）、38 µA（30）、30 µA（60）、21 µA（300）。測った基板と電圧は書かれていない |
| 入力デバイス | `rmk/src/input_device/mod.rs` の `InputDevice` トレイト（`read_event`）で独自の入力を作れる。`rotary_encoder.rs` は A、B を `is_low` で読む |
| 電池 | `battery.rs` の換算は `(mV − 3600) / 6`（上限100） |
| USB | `rmk-macro` が embassy-nrf の `HardwareVbusDetect` で USB のドライバを作る |
| PMW3610 | nRF の Flex GPIO による半二重 SPI（`bitbang_spi.rs`）。MOTION は内部プルアップを有効にする。書き込むレジスタはページ0の 0x11、0x1B、0x1C、0x1D、0x2D、0x32、0x3A、0x41、0x7F とページ1の 0x05、0x7F（Round 2 のレビュー2系統の確認）。書き込みの終わりで SDIO を入力に戻さない（Round 2 のレビューの確認） |

### 1.27 v3 で使わなくなった品

| 品 | v2 での用途 | 使わない理由 |
| --- | --- | --- |
| TI TXS0104E（C44955） | SCLK、SDIO、NCS の変換 | A 側の入力の条件（1.8 V で High 1.60 V 以上、Low 0.15 V 以下）が PMW3610 の出力の保証（1.44 V 以上、0.36 V 以下）と重ならない。内蔵の 10 kΩ のプルアップで、Low の間に両側から約 480 µA が流れる。VCCB の下限 2.3 V に USB を抜く時の谷が近い |
| TI SN74LV1T34（C100024） | MOTION の変換 | 入力の High の 1.39 V は VCC 3.0–3.3 V の値で、上限 3.35 V を含まない。センサーの電源を切ると入力が浮く |
| AOS AO3401A（C15127） | Q1C（Q1 のゲートを VIN2 から上げる P-ch） | 内蔵ダイオードを通して VIN2 と電池の側がつながり、残った電荷で逆挿しのときに Q1 が入る恐れがあった |
| Nexperia RB521S30（C179457） | D_EN（EN の保持の回路） | EN の保持の回路をやめた |
| DMN1019USN の測定スイッチ2個と Q1B | 電池電圧の測定、Q1C の制御 | 負の入力で遮断を失い得る、低い Vgs で RDS(on) の規定を外れる。測定は TMUX1101 に替えた |

## 2. PCBA 部品（LCSC の在庫と区分）

2026-12-12 の JLCPCB の部品検索の値です。v3 で新しく使う品と数を変えた品（TLV840MADL10DBVR、TMUX1101DBVR、SN74LXC1T45DBVR、SN74LXC2T45DCUR、TPS22917DBVR、DMN1019USN-7、220 kΩ、470 kΩ、3.3 kΩ）は、この日にもう一度検索して確かめました。ほかの行は同じ日の v2 の検索の値です。どの部品も JLCPCB の部品ライブラリにあり、PCBA で選べます。在庫は発注の直前に確かめ直します。「台」は左右の片方の基板一式です。

| 用途 | 型番 | LCSC | 区分 | 在庫 | 1個の価格 | 1台の数 |
| --- | --- | --- | --- | ---: | ---: | --- |
| 無線モジュール | NINA-B306-00B | C6127317 | Extended | 148 | $18.2678 | 1 |
| 昇圧 | TPS61099DRVR | C2842395 | Extended | 7,626 | $1.4842 | 1 |
| L1 1.0 µH | Sunlord SWPA3015S1R0NT | C43388 | Extended | 2,172 | $0.0466 | 1 |
| 電源切替 | TPS2116DRLR | C3235557 | Extended | 39,190 | $0.376 | 1 |
| USB 側 LDO 3.3 V | TPS70933DBVR | C89347 | Extended | 188,681 | $0.3304 | 1 |
| 電圧監視 | TLV840MADL10DBVR | C3684898 | Extended | 67 | $0.4855 | 1 |
| 負荷スイッチ（VBUS、右のセンサー） | TPS22917DBVR | C2681320 | Extended | 27,662 | $0.3667 | 左1、右2 |
| センサー用 LDO 1.8 V（右） | TPS7A0218PDBVR | C3748843 | Extended | 4,602 | $0.7519 | 右1 |
| 電池電圧の測定スイッチ | TMUX1101DBVR | C1852057 | Extended | 220 | $2.7461 | 1 |
| 変換 1ビット（右、SDIO と MOTION） | SN74LXC1T45DBVR | C4364198 | Extended | 6,475 | $0.6392 | 右2 |
| 変換 2ビット（右、SCLK と NCS） | SN74LXC2T45DCUR | C5217891 | Extended | 15,847 | $0.801 | 右1 |
| Q1（2個並列） | DMN1019USN-7 | C145103 | Extended | 575 | $0.2992 | 2 |
| F1 | Littelfuse 0466.750NRHF | C187594 | Extended | 11,729 | $0.0967 | 1 |
| F2（背面） | Bourns MF-PSMF050X-2 | C116170 | Extended | 22,415 | $0.037 | 1 |
| SW1（背面） | C&K JS202011SCQN | C221666 | Extended | 888 | $1.2292 | 1 |
| USB の ESD（背面） | ST USBLC6-2SC6Y | C2969755 | Extended | 2,072 | $0.3168 | 1 |
| USB-C（背面） | HRO TYPE-C-31-M-12 | C165948 | Extended | 197,872 | $0.1867 | 1 |
| リセットスイッチ | TS-1187A-B-A-B | C318884 | Basic | 381,279 | $0.0197 | 1 |
| キーのダイオード | 1N4148W | C81598 | Basic | 3,215,038 | $0.0123 | 左20、右17 |
| エンコーダー（左の小基板、スルーホール） | Alps EC12E2420301 | C358625 | Extended | 1,076 | $1.1393 | 左1 |
| 線束のヘッダー 6極（右） | SM06B-SRSS-TB(LF)(SN) | C160405 | Extended | 59,048 | $0.6768 | 右1 |
| 線束のヘッダー 7極（背面） | SM07B-SRSS-TB(LF)(SN) | C160406 | Extended | 20,889 | $0.3958 | 1 |
| 線束のヘッダー 8極（左） | SM08B-SRSS-TB(LF)(SN) | C160407 | Extended | 85,197 | $0.3111 | 左1 |
| C10 10 µF 16 V X7R ±10% 0805（PixArt 図6） | Samsung CL21B106KOQNNNE | C95841 | Extended | 294,813 | $0.0399 | 右1 |
| C11 10 nF 16 V X7R ±10% 0402（図6） | Samsung CL05B103KO5NNNC | C318577 | Extended | 102,130 | $0.0051 | 右1 |
| C13、C15、C16、TMUX1101 の VDD ほか 100 nF 16 V X7R 0402 | Samsung CL05B104KO5NNNC | C1525 | Basic | 36,318,889 | $0.0021 | — |
| C17 3.3 µF 16 V X7R 0805（図6） | Fenghua 0805B335K160NT | C38332 | Extended | 25,026 | $0.1068 | 右1 |
| C12、TPS22917 の CT、AIN の 10 nF、エンコーダーの RC 10 nF 50 V X7R 0402 | Samsung CL05B103KB5NNNC | C15195 | Basic | 5,307,378 | $0.0032 | — |
| C_EN 1 nF 50 V X7R 0402 | Samsung CL05B102KB5NNNC | C14442 | Extended | 1,081,592 | $0.0034 | 1 |
| 昇圧の出力 22 µF 25 V X5R 0805 | Samsung CL21A226MAQNNNE | C45783 | Basic | 4,269,813 | $0.0731 | 2 |
| C_IN、VSYS 10 µF 25 V X5R 0805 | Samsung CL21A106KAYNNNE | C15850 | Basic | 9,029,517 | $0.0221 | 3 |
| VIN1 2.2 µF 16 V X5R 0603 | Samsung CL10A225KO8NNNC | C23630 | Basic | 3,058,321 | $0.0082 | 1 |
| VBUS、LDO の入力、TLV840 の CT 1 µF 25 V X5R 0402 | Samsung CL05A105KA5NQNC | C52923 | Basic | 12,531,529 | $0.0047 | 3 |
| 抵抗 10 MΩ ±1%（R_PD） | 0402WGF1005TCE | C26082 | Extended | 1,552,339 | $0.0012 | 1 |
| 抵抗 2.0 MΩ ±1%（R1） | 0402WGF2004TCE | C11512 | Extended | 3,760,518 | $0.001 | 1 |
| 抵抗 1 MΩ ±1%（R2、SEL のプルダウン） | 0402WGF1004TCE | C26083 | Basic | 3,316,267 | $0.001 | 2 |
| 抵抗 470 kΩ ±1%（ADC） | 0402WGF4703TCE | C25790 | Extended | 1,011,437 | $0.0012 | 1 |
| 抵抗 360 kΩ ±1%（PR1） | 0402WGF3603TCE | C45956 | Extended | 27,532 | $0.0009 | 1 |
| 抵抗 220 kΩ ±1%（R_BL、R_PU、R_SER） | 0402WGF2203TCE | C25767 | Extended | 224,968 | $0.0013 | 3 |
| 抵抗 200 kΩ ±1%（PR1） | 0402WGF2003TCE | C25764 | Basic | 2,682,758 | $0.0013 | 1 |
| 抵抗 100 kΩ ±1%（MOTION、NCS、SCLK のプルアップ） | 0402WGF1003TCE | C25741 | Basic | 14,448,008 | $0.0009 | 右3 |
| 抵抗 10 kΩ ±1%（NRESET） | 0402WGF1002TCE | C25744 | Basic | 34,800,884 | $0.0009 | 右1 |
| 抵抗 5.1 kΩ ±1%（CC） | 0402WGF5101TCE | C25905 | Basic | 10,088,086 | $0.0008 | 2 |
| 抵抗 3.3 kΩ ±1%（エンコーダー） | 0402WGF3301TCE | C25890 | Basic | 1,481,156 | $0.0012 | 左2 |
| 抵抗 1 kΩ ±1%（SDIO の直列） | 0402WGF1001TCE | C11702 | Basic | 24,017,521 | $0.001 | 右1 |

- 在庫が少ない品: TLV840MADL10DBVR は67個、TMUX1101DBVR は220個、DMN1019USN-7 は575個（左右で4個を使う）、NINA-B306-00B は148個です。試作の数では足りますが、発注の直前に確かめます。
- PixArt の図6の C10、C11、C13 は 6.3–16 V の指定なので、50 V の C15195 は使わず、16 V の C318577 と C1525 を使います。C12 には指定がないので C15195 を使います。
- C_IN のソフトターミネーションの品は回路図の段階で選び、この表に足します。
- 採用しなかった表面実装品: Raytac MDBT50Q-1MV2（C5118826、在庫0）、XIAO nRF52840（C37327670、在庫0）、Kailh CPG135001S30（C5333465、在庫0。国内で買う）、PMW3610DM-SUDU（C42442560、在庫0。国内で買う）、TPS610993YFFR（C2070793、在庫21、DSBGA）、TPS70930DBVR（C133981）、TPTMUX1101DBVR（C47117642、電源の下限 1.6 V）、SN74AXC1T45／2T45／4T774（入力の立ち上がりの条件）、TPS3839 と TLV803E（しきい値か電源の下限が 1.6 V 以上で単三1本を見られない）、1.27 節の品。

## 3. 手はんだ部品（国内の購入先）

| 部品 | 店 | 商品ページ | 店の品番 | 価格（税込） | 在庫 | 確かめ方 |
| --- | --- | --- | --- | ---: | --- | --- |
| Kailh CPG135001S30（Choc 用ソケット、10個） | 遊舎工房 | <https://shop.yushakobo.jp/products/a01ps> | SKU A0500PS-LP-10 | ¥187（Round 2 のレビューの確認） | 販売可（Round 2 のレビューの確認）。4袋（40個）を買えるかは未確認 | 2026-12-12 のこちらの取得は商品 JSON が HTTP 403（v2 のときは 429）。Round 2 のレビュー（系統1）が同じ日に商品 JSON を取得し、Choc 用の SKU が販売可・187円と報告した。37キーに4袋が要る。注文前に確かめる |
| PMW3610 のブレイクアウト基板のキット（1セット: 基板、PMW3610、レンズ） | BOOTH（zzz-kbd） | <https://zzz-kbd.booth.pm/items/7066618> | 商品 7066618、種類「1セット（基板x1、PMW3610x1、レンズx1）」 | ¥3,500 | 在庫あり（v2 の確認） | BOOTH の商品 JSON を取得（v2）。基板の表面実装部品は実装済みで、PMW3610 とレンズは未実装。レンズの型番は商品ページに書かれていない。この設計ではキットのセンサーとレンズだけを使い、自作の光学基板に付ける。レンズは届いた現物の刻印で LM18 かを確かめる |
| 同上（予備の購入先） | BOOTH（k4lex-lab） | <https://k4lex-lab.booth.pm/items/8301020> | 商品 8301020 | ¥3,100 | 在庫切れ | v1 で BOOTH の商品 JSON を取得 |
| 単三×1本の電池ボックス（ラグ端子）BH-311-1D | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g100220/> | 販売コード 100220 | ¥40 | 在庫あり | v1 で商品ページを取得。57 × 17 × 14 mm |
| Alps EC12E24404A6（エンコーダーの比較案） | 秋月電子通商 | <https://akizukidenshi.com/catalog/g/g129600/> | 販売コード 129600 | ¥100 | 在庫あり | v1 で商品ページを取得 |
| JST SH の圧着済みの線（6極、20 cm） | マルツ | <https://www.marutsu.co.jp/pc/i/579074/> | PRT-10361 | ¥506（Round 2 のレビューの確認） | メーカー取り寄せ約30営業日（Round 2 のレビューの確認） | 2026-12-12 のこちらの取得は HTTP 403。Round 2 のレビュー（系統2）が同じ日に価格と納期を報告した。被覆外径は未確認 |
| JST SH の 7極・8極の圧着済みの線 | 未定 | — | — | — | — | 国内の店で見つかっていない。代わりに、ハウジング（SHR-07V-S-B、SHR-08V-S-B）、圧着端子 SSH-003T-P0.2-H、被覆外径 0.40–0.45 mm の線を買って手で圧着する方法を、店、工具、数量と合わせて回路図の段階で決める |

- ソケットは部品の形は表面実装ですが、JLCPCB では実装せず、手はんだの部品として発注表に載せます。
- PMW3610 は自作の光学基板に新しく付けます。キットの基板に付いたセンサーを外して使う前提にはしません。はんだ付けは DESIGN 6.2 節の2案のどちらかで行います。光学面の汚れと静電気、レンズの保持、ロットの続き具合は試作で確かめます。

## 4. 未確認の項目

- 総務省の公開データベースでの認証番号の照合（Web-API は HTTP 403）。
- 1N4148W、HRO TYPE-C-31-M-12、TS-1187A のメーカーのデータシート（LCSC の表示だけを使った）。
- Sunlord の公式の配布元（販売店の写しを読んだ）。PixArt の公式の配布元（第三者のサイトの写しを読んだ）。
- EC12E2420301 の中空部の正確な形（実物を測る）。EC12E のデテントで B 相が閉じる割合。
- Kailh の Choc V2 のスイッチの図面。Rev C のランドの位置の数値（図面を KiCad に取り込んで決める）。JLCPCB の NPTH の穴の公差。
- LM18-LSI の図2で、センサーの端子の基準面と基板の関係。PixArt の図5の基板の穴の位置。
- NINA の内部の容量と VBUS の入力の容量（USB の突入の計算に使う）。
- Samsung の 10 µF（C15850）の DC バイアスでの実効容量の曲線。
- F1 の冷えた状態の抵抗の上限。Q1 の 25 °C 以外の IDSS と Vgs 1.0–1.2 V の RDS(on)。
- TPS2116 の切替時間の最大、TPS22917 の立ち上がりの公差。
- PMW3610 の表にないレジスタ（0x32、0x7F、ページ1の 0x05）の用途。
- 遊舎工房とマルツの商品ページ本体（こちらの取得はアクセス制限）。国内で買える JST SH の 7極・8極の圧着済みの線と、手で圧着する場合の部品と工具。
