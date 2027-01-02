# Omnis

Omnisは、右手でトラックボールを転がしながら、左手でクリックやスクロールができる左右分割キーボードです。左右を肩幅に合わせて置き、手のひらを立てて打てるよう、内側を50°持ち上げました。

![ブラックのOmnis。左手前にスクロールドラムと4個のキー、右手前に直径55 mmのトラックボール](case/preview/hero.jpg)

[設計のねらい](docs/concept.md) ・ [造形と組み立て](case/README.md) ・ [キーの操作](firmware/README.md#通常用の操作) ・ [初回通電検査](firmware/README.md#初回通電検査)

> [!NOTE]
> **REV.0は開発中です。** ケースの造形データとファームウェアの試作版を公開しています。左右の八角窓は幅60.82 mmです。左のマクロキーを含む40キー用に、造形データとファームウェアを更新しました。基板の製造データは初期ロットの頒布後に公開する予定です。現時点では、このリポジトリのファイルだけで実機を組み上げることはできません。

## 40キーと左右の操作部

![文字キーと親指キーを真上から見た配置。下段は左右の操作部の正面図。左の操作部では上が左クリック、下が右クリック](case/preview/layout.jpg)

左右のメインキーは各18個です。片側に3行5列の文字キーと親指キー3個があり、左の35°コーナーにクリックキー2個と音声入力キー、マクロキーを加えて、合計40キーです。

50°に傾けた状態で指が届きやすいように、左右とも小指の列を奥へ、人差し指の2列を手前へ移しました。前後のキーピッチは小指が16.80 mm、人差し指が16.85 mm、薬指と中指が17.00 mmです。[列ごとの移動量と旧版との互換性](case/README.md#文字キーの配置と旧版との互換性)

文字キーと左のクリックキーには、指先が中央に収まる深皿のキーキャップ（V1）を使います。皿の深さは1.18 mm、中央の曲率半径は15.30 mmです。FとJには指で探せる突起があります。親指キーは手前へなだらかに下がり、左Spaceと右Enterは幅1.25uです。

| 位置 | 操作 |
| --- | --- |
| [左の八角枠](case/preview/left.jpg) | 手前に深皿の1uキーを縦に並べ、上を左クリック、下を右クリックに使います。親指で縦に転がすドラムは直径30.40 mm、幅8.40 mmで、軸を両側で支えます。奥には上下の角を斜めに落とした縦長のマクロキー（15.521 × 33.72 mm）があります。上段の音声入力キーは八角枠に沿って両肩を落とした1.75uの凸面で、ドラムに向かって低くなります。 |
| [右の八角ベゼル](case/preview/right.jpg) | 直径3 mmのセラミック球3個が直径55 mmのトラックボールを支えます。ベゼルを正面から見て時計回りに18°回すと、[球を外して清掃](case/README.md#球の着脱と清掃)できます。 |
| 左右の底面 | 左右に単三電池を1本ずつ入れます。[底面の蓋を押して開ける](case/README.md#電池を交換する)ので、交換に工具は要りません。 |

## 色と大きさ

ケースから音声入力キーまで、造形する部品はすべて同じ色のマットなPLAで統一します。色はブラックとコットンホワイトの2色です。冒頭のブラックには光沢のある黒い球、下のコットンホワイトにはグレーの球（Perixx PERIPRO-304相当）を合わせました。どちらも、実物の色に近づけてREV.0の形状をMitsubaで描いた完成予想図です。

![コットンホワイトのOmnisとグレーのトラックボール](case/preview/hero_cotton_white.jpg)

[着座位置から](case/preview/seat.jpg) ・ [正面](case/preview/front.jpg) ・ [側面](case/preview/side.jpg) ・ [背面](case/preview/rear.jpg) ・ [底面](case/preview/feet.jpg)

| 項目 | REV.0の仕様 |
| --- | --- |
| ケースの外寸（片側） | 幅110.5 × 奥行き99.5 × 高さ82.45 mm。アッパーケース、スイッチプレート、ボトムベースを組み合わせた寸法で、キーキャップとゴム足を除く |
| 傾き | 左右50°、前後0°で固定 |
| 推定質量 | V1を含む40個を取り付けた場合は左423.71 g、右432.97 g（旧型は左422.29 g、右431.51 g）。基板のモデル、スイッチ、ウエイト、右の球を含む。電池と交換機構、締結金具、ゴム足、フォームを除く |
| 熱圧入インサートとネジ | uxcellのM2 × 長さ3.0 mm × 外径3.5 mmを33個、M2×5を26本、M2×6を15本使います。ネジの有効なかかりは最短1.90 mm（4.75山）です。電池受けの8本だけはM2×5を樹脂に直接ねじ込みます。[ネジの本数と組み立て方](case/README.md#ネジと熱圧入インサート) |
| キースイッチ | Kailh Choc V2を40個 |
| ファームウェア | Rustと[RMK](https://github.com/rmk-rs/rmk)を使用。キー入力、接続先の切り替え、トラックボール、スクロール、電源監視などを実装。実機での動作は未確認 |

## 1台分を造形する

Bambu Lab A1 mini用の[3MF](case/3mf/)のうち01a〜06を各1回、計12枚印刷します。06の1枚にキーキャップ40個をまとめました。1u（V1）が30個、HomeとThumb_Mainが各2個、Thumb_Subが4個、VoiceとMacroが各1個です。01aと01bにはツリーサポートを指定しました。印刷前に[プレート配置図](case/preview/bambu_plates.png)と[サポートの外し方](case/README.md#サポートを外す)を確認してください。

次の表はBambuStudio 02.09.02.65で実際にスライスした見積もりです。ノズル径は0.4 mmです。同じ3MFでもスライスし直すとノズルの移動経路によって時間が変わります。実際の造形時間と使用量は環境によって変わります。

- 01a〜04cの10枚はBambu PLA Basicを使い、`Textured PEI Plate` を65 °Cに設定します。
- 05のトラックボール部品と06のキーキャップはPolymaker Panchroma Matte PLAを使います。フィラメント設定は `PolyTerra PLA @BBL A1M`、プレートは `Smooth PEI Plate / High Temp Plate` を選び、ベッド温度は初層から最後まで45 °Cにします。[積層ピッチと支えの外し方](case/README.md#キーキャップの印刷と支えの外し方)も確認してください。

| 3MF | 造形する部品 | 壁の周数・生成方法 | 時間（時:分:秒） | 重さ（g） |
| --- | --- | --- | ---: | ---: |
| [01a_left_case.3mf](case/3mf/01a_left_case.3mf) | 左アッパーケース | 5・Arachne | 03:21:29 | 63.78 |
| [01b_right_case.3mf](case/3mf/01b_right_case.3mf) | 右アッパーケース | 5・Arachne | 03:03:47 | 60.69 |
| [02a_left_plate.3mf](case/3mf/02a_left_plate.3mf) | 左スイッチプレート | 5・Arachne | 01:03:26 | 22.36 |
| [02b_right_plate.3mf](case/3mf/02b_right_plate.3mf) | 右スイッチプレート | 5・Arachne | 01:03:32 | 22.36 |
| [03a_left_bottom.3mf](case/3mf/03a_left_bottom.3mf) | 左ボトムベース | 5・Arachne | 02:02:49 | 63.76 |
| [03b_right_bottom.3mf](case/3mf/03b_right_bottom.3mf) | 右ボトムベース | 5・Arachne | 02:17:00 | 69.17 |
| [03c_battery_parts.3mf](case/3mf/03c_battery_parts.3mf) | 左右の電池蓋・受け・板ばね | 4・Arachne | 01:15:49 | 25.15 |
| [04a_left_corner_module.3mf](case/3mf/04a_left_corner_module.3mf) | 左操作モジュール | 5・Arachne（上下各7層）  | 01:01:04 | 18.60 |
| [04b_left_corner_bezel.3mf](case/3mf/04b_left_corner_bezel.3mf) | 左の八角枠 | 5・Arachne  | 00:26:04 | 3.58 |
| [04c_small_parts.3mf](case/3mf/04c_small_parts.3mf) | ドラム・手前の軸受・エンコーダー押さえ・背当て板・かんぬき・固定部品・電源スライダー | 2・Classic | 01:02:03 | 17.12 |
| [05_right_trackball.3mf](case/3mf/05_right_trackball.3mf) | 右のボールカップ、八角ベゼル、支持球カバー3個 | 5・Arachne | 01:36:57 | 21.74 |
| [06_keycaps.3mf](case/3mf/06_keycaps.3mf) | キーキャップ6種類40個（音声入力・マクロを含む） | 24・Arachne  | 08:21:49 | 66.95 |
| **合計** | **12枚** | | **26:35:49** | **455.26** |

03cの左電池蓋の外面に `OMNIS` の刻印があります。無印の蓋も引き続き使えます。刻印を加えたい場合は `case/` で `python build_3mf.py --left-battery-cap-45c "$OMNIS_SCRATCH/left_battery_cap_45C.3mf"` を実行し、[左の電池蓋だけを印刷](case/README.md#左の電池蓋だけを印刷する)してください。全層45 °Cで14分01秒、3.38 gが目安です。

**新しいマクロキー（`keycap_macro`）は必ず新しい04aと組み合わせてください。** 深くした裾が端押しで旧04aに当たるためです。[交換する3点](case/README.md#左操作モジュールを交換する)は音声入力キー、マクロキー、04aです。八角枠と固定具、ほかの38個のキーキャップはそのまま使えます。`case/` で次の2行を実行し、45 °Cのプレートをキー用と04a用に分けて印刷します。

```sh
python build_3mf.py --left-corner-keycaps-45c "$OMNIS_SCRATCH/left_corner_keycaps_45C.3mf"
python build_3mf.py --left-corner-45c "$OMNIS_SCRATCH/04a_left_corner_module_45C.3mf"
```

八角枠の裏の舌にかんぬきを差して左操作モジュールの上部を固定します。従来の丸い基板押さえから交換する場合は、04a、04b、04cの背当て板とかんぬきの4点をそろえてください。04aの位置決めピンは2本を同時に差しやすいように細くしました。根元の幅は穴を結ぶ方向が1.28 mm、直交する方向が1.32 mmです。[4点まとめて印刷する場合と04aだけを交換する場合の手順](case/README.md#左操作モジュールを交換する)を参照してください。

プレート裏のくぼみに段付きキーが入りにくい場合は、[段付きキー6本だけを印刷](case/README.md#段付きキーだけを印刷する)できます。同じ配列のプレートやケースはそのまま使えます。

02a・02bはジグザグで90%充填します。裏面には深さ0.80 mmのくぼみがあり、SlimFlex（旧PORON）の薄いフォームを入れても、入れずに組んでも基板の取付高さは同じです。プレートと基板の間のフォームにテープは不要です。底面シートは貼ってはがせる薄手の両面テープで固定し、固定できない場合は入れないでください。[材料の選び方と原寸型紙](case/README.md#吸音フォームを使う場合)を参照してください。

**旧配列から切り替える場合は、01a・01b、02a・02b、03a・03bの6枚を印刷し直し、新配列に合う左右のメイン基板を使ってください。** 配列だけを変更する場合は、03cから06までの部品を引き続き使えます。

**左右対称の八角窓と手前に並ぶクリックキーがある39キー版からの変更**には、新しい04a・04b、06のMacroを1個、スイッチ1個のほか、40キー版の左メイン基板と4キー用の左コーナー基板（04L）が必要です。40キー版では左の親指キー（Command / Ctrl）の配線が変わり、左メイン基板から左コーナー基板へつなぐ信号にマクロキーの分が加わりました。**左コーナー基板だけでなく左メイン基板も必ず40キー版に交換し、39キー版の基板と組み合わせないでください。** 上部を固定する背当て板とかんぬきは04cで印刷します。01a・01b、04cのほかの部品、左エンコーダー小基板（05L）はそのまま使えます。幅45.18 mmの左窓には取り付けられません。

クリックキー2個がすでに手前に並んでいて、軸受を付けるとドラムが回りにくくなる場合は、04cの手前の軸受だけを交換できます。[音声入力キーと軸受を1個ずつ印刷する手順](case/README.md#音声入力キーと軸受だけを印刷する)もあります。

04cの表には既定の壁設定を示しました。背当て板とかんぬきはArachneで5周、ドラムと手前の軸受はArachneで4周、ドラムの底面は16層、エンコーダー押さえはArachneで5周です。04bの八角枠は窓の面取りに合わせて積層ピッチを変えています。[部品ごとの設定](case/README.md#プレートごとの注意点)を保って造形してください。

[支持球とカバーの取り付け方](case/README.md#支持球とカバーを取り付ける)も確認してください。直径3 mmの支持球を座に載せ、カバーの窓を球に合わせます。ピンセットで中央の舌だけを持ち上げ、53°回して舌を戻します。外すときは舌を持ち上げて逆に回します。奥の左右では回転方向が逆です。

<details>
<summary>本体STL全31種類の必要数と1個あたりの見積もり</summary>

[部品一覧](case/preview/parts.jpg)の一式の指紋は `4c046b25a50c` です。本体31点と保管プレートを合わせて公開STLは32点です。下表は各部品を単独でスライスした値です。アッパーケースにはサポートを付けず、キーキャップには専用の支えを付けました。1台分の所要時間と材料には上の3MFの合計を使ってください。

| STL | 必要数 | 設定 | 1個の時間（時:分:秒） | 1個の重さ（g） |
| --- | ---: | --- | ---: | ---: |
| [`left_base.stl`](case/stl/left_base.stl) | 1 | 壁ループ5 ＋ Arachne | 01:37:29 | 45.11 |
| [`right_base.stl`](case/stl/right_base.stl) | 1 | 壁ループ5 ＋ Arachne | 01:29:27 | 42.32 |
| [`left_foot.stl`](case/stl/left_foot.stl) | 1 | 壁ループ5 ＋ Arachne | 02:02:54 | 63.76 |
| [`right_foot.stl`](case/stl/right_foot.stl) | 1 | 壁ループ5 ＋ Arachne | 02:16:56 | 69.17 |
| [`left_plate.stl`](case/stl/left_plate.stl) | 1 | 壁ループ5 ＋ Arachne | 00:59:01 | 22.36 |
| [`right_plate.stl`](case/stl/right_plate.stl) | 1 | 壁ループ5 ＋ Arachne | 00:59:11 | 22.36 |
| [`plate_key.stl`](case/stl/plate_key.stl) | 4 | 壁ループ2・背面シーム12% | 00:07:23 | 0.08 |
| [`rear_switch_slider.stl`](case/stl/rear_switch_slider.stl) | 2 | 標準（既定） | 00:07:42 | 0.16 |
| [`left_corner_module.stl`](case/stl/left_corner_module.stl) | 1 | 壁ループ5 ＋ Arachne  | 01:01:04 | 18.60 |
| [`left_control_frame.stl`](case/stl/left_control_frame.stl) | 1 | 壁ループ5 ＋ Arachne（上面も同じ壁数）  | 00:26:04 | 3.58 |
| [`left_wheel.stl`](case/stl/left_wheel.stl) | 1 | 壁ループ4 ＋ Arachne | 00:26:20 | 4.34 |
| [`left_wheel_journal.stl`](case/stl/left_wheel_journal.stl) | 1 | 壁ループ4 ＋ Arachne | 00:08:46 | 0.35 |
| [`left_encoder_retainer.stl`](case/stl/left_encoder_retainer.stl) | 1 | 壁ループ5 ＋ Arachne | 00:28:00 | 8.70 |
| [`left_corner_clamp.stl`](case/stl/left_corner_clamp.stl) | 2 | 標準（既定） | 00:08:07 | 0.30 |
| [`left_corner_bridge.stl`](case/stl/left_corner_bridge.stl) | 1 | 壁ループ5 ＋ Arachne | 00:13:59 | 2.50 |
| [`left_corner_latch.stl`](case/stl/left_corner_latch.stl) | 1 | 壁ループ5 ＋ Arachne | 00:13:30 | 0.66 |
| [`right_ball_cup.stl`](case/stl/right_ball_cup.stl) | 1 | 壁ループ5 ＋ Arachne | 01:28:06 | 17.99 |
| [`right_ball_bezel.stl`](case/stl/right_ball_bezel.stl) | 1 | 壁ループ5 ＋ Arachne | 00:13:32 | 3.50 |
| [`right_ball_keeper.stl`](case/stl/right_ball_keeper.stl) | 3 | 壁ループ5 ＋ Arachne | 00:06:57 | 0.15 |
| [`left_battery_cap.stl`](case/stl/left_battery_cap.stl) | 1 | 壁ループ4 ＋ Arachne | 00:13:02 | 3.11 |
| [`left_battery_roof.stl`](case/stl/left_battery_roof.stl) | 1 | 壁ループ4 ＋ Arachne | 00:43:03 | 7.73 |
| [`left_battery_leaf.stl`](case/stl/left_battery_leaf.stl) | 1 | 壁ループ4 ＋ Arachne | 00:07:12 | 0.24 |
| [`right_battery_cap.stl`](case/stl/right_battery_cap.stl) | 1 | 壁ループ4 ＋ Arachne | 00:12:31 | 3.12 |
| [`right_battery_roof.stl`](case/stl/right_battery_roof.stl) | 1 | 壁ループ4 ＋ Arachne | 00:43:15 | 7.73 |
| [`right_battery_leaf.stl`](case/stl/right_battery_leaf.stl) | 1 | 壁ループ4 ＋ Arachne | 00:07:13 | 0.24 |
| [`keycap_1u.stl`](case/stl/keycap_1u.stl) | 30 | 壁ループ24 ＋ Arachne（支え込み） | 00:31:40 | 1.70 |
| [`keycap_home.stl`](case/stl/keycap_home.stl) | 2 | 壁ループ24 ＋ Arachne（支え込み） | 00:31:38 | 1.70 |
| [`keycap_thumb_main.stl`](case/stl/keycap_thumb_main.stl) | 2 | 壁ループ24 ＋ Arachne（支え込み）  | 00:32:38 | 2.00 |
| [`keycap_thumb_sub.stl`](case/stl/keycap_thumb_sub.stl) | 4 | 壁ループ24 ＋ Arachne（支え込み） | 00:31:24 | 1.75 |
| [`keycap_macro.stl`](case/stl/keycap_macro.stl) | 1 | 壁ループ24 ＋ Arachne（支え込み） | 00:43:59 | 2.51 |
| [`keycap_voice.stl`](case/stl/keycap_voice.stl) | 1 | 壁ループ24 ＋ Arachne（支え込み）  | 00:40:39 | 2.09 |

</details>

## キーキャップの保管プレート（任意）

06で印刷した40個を、111.0 × 129.2 mmの板にまとめて保管できます。07は本体12枚の合計に含みません。既存の部品はすべてそのまま使えます。

| 保管用3MF | 用途 | 壁の周数・生成方法 | 時間（時:分:秒） | 重さ（g） |
| --- | --- | --- | ---: | ---: |
| [07_keycap_tray.3mf](case/3mf/07_keycap_tray.3mf) | キーキャップ40個の保管・キット同梱 | 4・Arachne | 02:18:02 | 51.59 |

![左は40個を装着した状態、右は区画と刻印が見える空の保管プレート](case/preview/keycap_tray.jpg)

取り外すときは外周から順に両側をつまみ、真上へ抜きます。中央の CLICK 1 と CLICK 2 は両方とも左手用です。左コーナーの手前に、1を上段（左クリック）、2を下段（右クリック）として取り付けます。

先に[造形環境](case/README.md#生成と検査の手順)を用意し、`case` で `python build_3mf.py --keycap-tray-fit` を実行してください。`$OMNIS_SCRATCH/out/keycap_tray_fit_test.3mf` を印刷し、下線付きの1.26 mmで無理なく抜き差しできるか確認します。[3段の試し方と配置](case/README.md#キーキャップの保管プレート任意)を参照してください。

## 設計と検査

左のドラムは奥をエンコーダーのD軸、手前を造形した固定軸で支えます。小基板の厚さを1.54〜1.62 mmとし、ドラムの傾きを見込んだ計算で、歯先から標準頭のM2ネジまで最小0.74 mmのすき間があります。

[ケースの説明書](case/README.md)に、部品の調達、組み立て、分解、データの再生成と検査の手順をまとめました。全40キーを上端の公差を含む＋0.15 mmから−3.60 mmまで動かす計算では、周囲の部品との干渉は0.000 mm³でした。造形後のはまり具合や打鍵感、電池の持ち、光学センサーがグレーの球の動きを追えるかどうかは実機で確認する予定です。

## ライセンス

このリポジトリの3Dモデル（STL）、ケース生成コード、画像、設計資料は [CC BY-NC-SA 4.0（表示 - 非営利 - 継承 4.0 国際）](https://creativecommons.org/licenses/by-nc-sa/4.0/deed.ja) で公開しています。ライセンスの全文は [LICENSE](LICENSE) にあります。

Copyright (c) 2026 e-sp9

個人での自作、3Dプリント、改変は非営利の範囲で自由です。元のデータや改変したデータは、非営利の範囲で共有できます。改変したデータを共有するときは、同じ CC BY-NC-SA 4.0 で公開してください。共有する際は著作権者を表示し、ライセンスへのリンクを記載してください。改変した場合はその旨も示してください。

製造販売、有償頒布、有償での3Dプリント代行などの商用利用には著作権者の許可が必要です。

[firmware/](firmware/) 配下の Omnis のソースコードには [MIT License](firmware/LICENSE) を適用します。依存ライブラリと無線用バイナリのライセンスは [ファームウェアの説明](firmware/README.md#ライセンス) を参照してください。
