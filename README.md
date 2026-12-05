# Omnis

> [!NOTE]
> 開発中のプロジェクトです。いまは3Dプリントでケースを試作している段階で、回路・基板とファームウェアにはまだ着手していません。

Omnis（オムニス）はこれ一台あれば何でもできる、自分にとって理想のキーボードを自作するプロジェクトです。左右に分けた本体を大きく傾けて置き、右手に直径55 mmのトラックボール、左手にスクロールホイールを備えます。机にケーブルを出さずに使えるよう、単三電池での駆動と、Bluetoothなどの無線での接続を検討しています。

<img src="case/a/preview/hero.jpg" alt="左右に分かれた銀色のケース。左手の角に黒い円盤ダイヤル、銅色のキー、マクロキー3個、右手の角に黒いトラックボールがある" width="100%">

現在の3Dモデル（`main`、版 A-5.4.3-35deg）を手前のやや上から描いた図です。左手の手前内側の角には水平な円盤ダイヤル、銅色の音声入力キー、マクロキー3個、右手の手前内側の角には直径55 mmのトラックボールがあります。

## 目指しているもの

自宅でもオフィスでも、普段のブラウジングから開発まで、マウスを出さずに一台で済ませたいと考えています。声を出せるときは音声入力が中心ですが、深夜や人の多いオフィスでは、キーだけで一日仕事ができる必要があります。

手元で使っている Lofree Flow 2、LaraPad Gen2、小人キー（17 mmピッチ版）、ZENAIM の気に入っているところを持ち寄り、それぞれの不満を解消する形を探しています。アルミの重みや机に置いて眺めたくなる外観、思ったとおりに自分の手足のように操作できることも、Omnisで大事にしたい質感です。

考えていることの詳細は [docs/concept.md](docs/concept.md) にまとめています。

## 主な特徴

「目指す姿」はコンセプトで考えている要件、「現在の3Dモデル」は `main` の設計（[case/a/README.md](case/a/README.md)、[params.py](case/a/omnis_a/params.py)）の値です。

| 項目 | 目指す姿 | 現在の3Dモデル（`main`） |
| --- | --- | --- |
| 左右分割 | 自宅でも左右を離して使う。左右の連結や無段階の角度調整は必須ではない | 左右別々のケース。左右をつなぐ部品はない |
| キー数と配列 | 17 mmピッチで、中指の列を奥、小指の列を手前にずらす。ファンクション列、独立した数字列と矢印キー、右端の Delete・Home・End・Page Up・Page Down、Caps Lock は省く | 37キー（左20・右17）。片手に文字キー3行×5列。親指キーは左が1.75uのSpace、右が1.5uのEnterと1uのキー。左手の角には1.75uの音声入力キーと1uのマクロキー3個がある。円盤ダイヤルはキー数に含めない |
| 数字・記号・矢印 | LaraPad の配列にならい、左Spaceを押している間に数字、右Enterを押している間に記号を打つ。矢印はレイヤー上の I・J・K・L 付近に置く。英語と日本語は文字キーの同時押しで切り替える | ファームウェアは RMK を使う予定で、まだ着手していない |
| 角度 | 手元の小人キーは立てられる上限まで立てて使っている。手のひらが机に対して起きるほど楽で、もう少し立ててみたい。体感では「45度くらい」なので、試作では小人キーの実際の傾きを基準にする | 左右の傾き50°（内側が高い）、前後の傾き0° |
| 大きさ | 薄さや小ささは競わない。大きめの球を載せて片側が厚くなっても、輪郭がすっきりしていればよい | プレート、銀ケース、黒ベースを組んだ外寸は、左右とも幅110.3 × 奥行き95.5 × 高さ83.4 mm（固定ピンを除く） |
| トラックボール | 大きめの球で、無理のない姿勢のまま数文字を狙って選び、目的の位置へドラッグする | 直径55 mmの球を右手の手前内側の角に置く。左右の角の面は左右対称で、外向きの法線は、上から見て各ケースの内側の向きから手前へ35°、水平から上へ15°。球はこの面から15.0 mm出ていて、中心は机から43.5 mm |
| スクロールホイール | Logicool MX Master のようなスクロールホイールで、左手からすぐに縦スクロールする。横スクロールの頻度は低い | 左手の角の上段に、机に水平な円盤ダイヤル（刻みの山を含む外径20.4 mm、谷の径19.52 mm、厚さ5.6 mm、刻み48本）を置く。縦軸のエンコーダーを想定した印刷の仮部品で、回し心地を左右するエンコーダーなどの実部品は未選定 |
| 音声入力キー | 銅色の独立したキー。膝の上から左手を伸ばし、指一本で押す。短押しで開始・終了、長押しで押している間だけ入力する。各自が使うアプリのショートカットを割り当てる | 左手の角の中段に1.75uで置く。横長のキャップを横向きのまま使うため、スイッチとソケットを90°回している |
| 電源 | 交換式の単三電池が候補。毎日仕事で使い、電池交換が月1回程度で済むのが理想。消費電力とサイズが許せばボタン電池も試す。電池の種類と実際の持ちは未確定 | 左右とも黒ベースに単三電池1本と両端のばね・接点を収める空間を確保し、共通のゲージで確かめている。電池金具の形は仮置き |
| 無線と接続先 | Bluetooth などで、机にケーブルを出さない。自宅はMac、オフィスではMacとWindowsを頻繁に切り替えるので、接続先を手元で切り替える。コピーなどはどちらでも同じ位置で押し、記号はUS配列どおりに打つ | 左右ともマイコン（XIAO nRF52840 級）、電源スイッチ、リセットスイッチの外形を仮置き。背面にUSB-Cの枠と開口。回路は未設計 |
| 質感と安定 | アルミの重みと、机に置いて眺めたくなる外観。打鍵で揺れたり角度が変わったりせず、持ち運んでも壊れにくい | PLAの3Dプリント。黒ベースに5 gのウエイトを右30枚（150 g）、左35枚（175 g）積める。ウエイト、印刷部品、スイッチまで含めた推定質量は右436.91 g（球を含む）、左357.55 g |
| スイッチ | ZENAIM のような軽い押し始め。打鍵音はほどよく、押した感覚が残ればよい | Kailh Choc V2。プレートと左手の角のモジュールの穴は、試刷りで決めた14.0 × 14.0 mm。仮基板は、ホットスワップソケット（Kailh CPG135001S30）の外形が収まる形にしている |

## 現在の3Dモデル

`main` には、左右とも35°の角を持つA案ケースの版 A-5.4.3-35deg が入っています。STLは23点で、一式の指紋は `ee78b0b21ef5` です。右手は手前内側の角にトラックボールを置き、カップと球を背面から支えます。左手は手前内側の角に、上から水平な円盤ダイヤル、銅色の1.75uの音声入力キー、1uのマクロキー3個をまとめています。設計の詳細、組み立て方、試刷りの見積もりは [case/a/README.md](case/a/README.md) にあります。

<table>
  <tr>
    <td width="50%"><img src="case/a/preview/layout.jpg" alt="左右のプレートを真上から見たキー配置と、左右の角の操作部"></td>
    <td width="50%"><img src="case/a/preview/front.jpg" alt="左右のケースを正面から見た図。高さ83.4 mm、幅110.3 mm"></td>
  </tr>
  <tr>
    <td>キー配置。上はプレートを平らに置いて真上から描いた図、下は左右の角の操作部です。</td>
    <td>正面から見た左右のケース。キー面は左右50°、前後0°で、高さは83.4 mmです。</td>
  </tr>
  <tr>
    <td width="50%"><img src="case/a/preview/left.jpg" alt="左手の角。上から水平なダイヤル、銅色の音声入力キー、マクロキー3個"></td>
    <td width="50%"><img src="case/a/preview/right.jpg" alt="右手の角に収まった直径55 mmのトラックボール"></td>
  </tr>
  <tr>
    <td>左手の角。上から水平な円盤ダイヤル、銅色の音声入力キー、マクロキー3個です。</td>
    <td>右手の角に置いた直径55 mmのトラックボール。</td>
  </tr>
</table>

右手は実物の試刷りを重ねて改めてきました。一方、14.0 mm角の穴を持つ50°用のプレート本体と、左手の版 A-5.4.3-35deg の本体は、まだ実物で試刷りしていません。

左手の角の音声入力キーは横長のキャップを横向きのまま使うため、スイッチとソケットを90°回して配置しています。同梱の `keycap_space.stl` の十字穴は縦横が同じ寸法ですが、実物のスイッチの軸や市販のMX互換キャップでは、十字の腕や穴の幅が縦と横で違う場合があるので、はまり具合は実物で確かめます。

左右の3Dモデルでは、ケースの中に仮基板、想定した配線、ウエイト、単三電池の外形を配置し、すき間を確かめています。仮基板は3Dプリントのモックで、電気回路はありません。配線は設計上想定している経路です。メイン基板側は板厚3.2 mmのプレートのままなので、実物のホットスワップソケットを使うには、プレート裏のざぐりか、薄いプレートへの変更が要ります。

<table>
  <tr>
    <td width="50%"><img src="case/a/preview/left_internal_cutaway.png" alt="左手の内部。銀ケースとプレートを外した状態と、黒ベースの支柱"></td>
    <td width="50%"><img src="case/a/preview/internal_cutaway.png" alt="右手のケースの内側と、仮メイン基板の裏に想定した配線"></td>
  </tr>
  <tr>
    <td>左手の内部（3Dモデル）。銀ケースとプレートを外した状態と、前後のピンと上側の耳の受け。</td>
    <td>右手の内部（3Dモデル）。手前の壁とプレートの半分を取り除いた図と、仮メイン基板の裏に想定した配線の経路。</td>
  </tr>
  <tr>
    <td width="50%"><img src="case/a/preview/left_section_vertical.png" alt="左手の角を通る垂直断面。ダイヤル、エンコーダー、音声入力キー、マクロキー"></td>
    <td width="50%"><img src="case/a/preview/section_vertical.png" alt="右手の球の中心を通る垂直断面。カップ、背面のリブ、光学基板の位置"></td>
  </tr>
  <tr>
    <td>左手の角を通る断面。縦軸のエンコーダーの真上にダイヤルが載ります。</td>
    <td>右手の球の中心を通る断面。カップと背面のリブで球を支え、光学センサーの位置を決めています。</td>
  </tr>
  <tr>
    <td width="50%"><img src="case/a/preview/left_wiring_weights.png" alt="左手の想定した配線の経路とウエイト"></td>
    <td width="50%"><img src="case/a/preview/parts.jpg" alt="版 A-5.4.3-35deg で印刷する23部品を印刷の向きで並べた図"></td>
  </tr>
  <tr>
    <td>左手の基板どうしをつなぐ、想定した配線の経路とウエイトの位置。</td>
    <td>版 A-5.4.3-35deg で印刷する23部品を、印刷する向きのまま並べた図。</td>
  </tr>
</table>

### STL

各STLは印刷する向きで出力しています。リンクを開くと、GitHubの画面で3Dモデルを回して見られます。

| 区分 | ファイル |
| --- | --- |
| 左手 | [left_plate.stl](case/a/stl/left_plate.stl)（プレート）、[left_base.stl](case/a/stl/left_base.stl)（銀ケース）、[left_foot.stl](case/a/stl/left_foot.stl)（黒ベース）、[left_corner_module.stl](case/a/stl/left_corner_module.stl)（角の操作モジュール）、[left_wheel.stl](case/a/stl/left_wheel.stl)（円盤ダイヤル） |
| 左手の仮部品 | [left_main_pcb_mock.stl](case/a/stl/left_main_pcb_mock.stl)（仮メイン基板）、[left_corner_pcb_mock.stl](case/a/stl/left_corner_pcb_mock.stl)（仮コーナー基板）、[left_encoder_mock.stl](case/a/stl/left_encoder_mock.stl)（仮エンコーダー）、[left_encoder_retainer.stl](case/a/stl/left_encoder_retainer.stl)（エンコーダーの押さえ） |
| 右手 | [right_plate.stl](case/a/stl/right_plate.stl)（プレート）、[right_base.stl](case/a/stl/right_base.stl)（銀ケース）、[right_foot.stl](case/a/stl/right_foot.stl)（黒ベース）、[right_ball_cup.stl](case/a/stl/right_ball_cup.stl)（球のカップ） |
| 右手の仮部品 | [right_main_pcb_mock.stl](case/a/stl/right_main_pcb_mock.stl)（仮メイン基板）、[right_ball_pcb_mock.stl](case/a/stl/right_ball_pcb_mock.stl)（仮光学基板）、[right_sensor_mock.stl](case/a/stl/right_sensor_mock.stl)（センサー外形） |
| 左右共通 | [right_lock_pin.stl](case/a/stl/right_lock_pin.stl)（割りピン）、[right_aa_mock.stl](case/a/stl/right_aa_mock.stl)（単三電池の外形） |
| キーキャップ | [keycap_1u.stl](case/a/stl/keycap_1u.stl)（文字・マクロ）、[keycap_space.stl](case/a/stl/keycap_space.stl)（Space・音声入力）、[keycap_enter.stl](case/a/stl/keycap_enter.stl)（Enter）、[keycap_voice.stl](case/a/stl/keycap_voice.stl)（旧版の音声入力キー用） |
| 試刷り | [fit_test.stl](case/a/stl/fit_test.stl)（スイッチ穴の大きさを比べる板） |

## 開発の現在地

| 領域 | 状態 | 内容 |
| --- | --- | --- |
| コンセプト | 検討を続けている | [docs/concept.md](docs/concept.md) に、使い方、配列、角度、無線・電源の要件をまとめている |
| 右手のケース | `main` に反映 | 実物の試刷りの結果をもとに、球の位置と固定を改めてきた（[#4](https://github.com/e-sp9/omnis-keyboard/issues/4)、固定を改めた経緯は [case/a/README.md](case/a/README.md) の「何が動いていたか」）。現在の版でも、実物で確かめる項目が残っている |
| 左手のケース | `main` に反映、未試刷り | 左手の角を右手と左右対称の35°にそろえ、ダイヤル、音声入力キー、マクロキーをまとめた（[PR #11](https://github.com/e-sp9/omnis-keyboard/pull/11)）。本体はまだ実物で試刷りしていない |
| スイッチ穴 | `main` に反映 | `fit_test.stl` の試刷りで14.0 × 14.0 mmに決めた（[PR #7](https://github.com/e-sp9/omnis-keyboard/pull/7)）。この穴を持つ50°用のプレート本体はまだ実物で確かめていない |
| 仮基板 | `main` に反映 | 左右とも3Dプリントのモックで、スイッチ、ケース、配線の位置とすき間を確かめるためのもの。電気回路はない |
| 回路・基板 | 未着手 | KiCadで設計する予定。[pcb/](pcb/) はまだ空 |
| ファームウェア | 未着手 | Rust で書かれたキーボードファームウェアの [RMK](https://github.com/rmk-rs/rmk) を使う予定。レイヤー、接続先の切り替え、音声入力キーの動作はこれから。[firmware/](firmware/) はまだ空 |
| 無線・電源 | 未着手 | マイコンと単三電池は、左右のケースに外形を仮置きしただけ |
| 実機の組み立て | 未着手 | 配線、実物のセンサーとエンコーダーを使った動作確認はこれから |

右手の球の位置を比べた25°の案（[Draft PR #5](https://github.com/e-sp9/omnis-keyboard/pull/5)）は、`main` に入っていません。

### これからの進め方

順番や内容は試作の結果を見て変えます。

1. 左手の版 A-5.4.3-35deg と、14.0 mm角の穴を持つ左右のプレートを試刷りして確かめる。
2. 左右のプレートに実物のスイッチとキーキャップを挿し、傾き、揺れ、親指の位置、音声入力キーのキャップのはまり具合を確かめる。
3. 仮配線で普段の仕事に使い、文章の入力、Spaceを押しながらの数字入力、膝から左手を伸ばしての音声入力を試す。
4. トラックボールとダイヤルを実際に動かし、数文字のドラッグと、長いページを読んでから打鍵に戻る操作を試す。その結果を見て、球の大きさ、センサー、エンコーダーを決める。
5. KiCadで回路と基板を設計する。メイン基板側で実物のホットスワップソケットを使うには、プレート裏のざぐりか、薄いプレートへの変更が要る。
6. RMK でファームウェアを作り、無線接続と電池での駆動を試す。電池の持ちもあわせて確かめる。

## リポジトリの構成

| 場所 | 内容 |
| --- | --- |
| [docs/concept.md](docs/concept.md) | コンセプトと試作の進め方 |
| [case/a/](case/a/) | A案ケースの設計。形を作るPythonコード、STL、プレビュー画像、詳しい説明（[case/a/README.md](case/a/README.md)） |
| [case/a/omnis_a/params.py](case/a/omnis_a/params.py) | A案ケースの寸法と、版ごとの変更の記録 |
| [case/a/stl/](case/a/stl/) | 印刷用のSTLと、作ったときの寸法の記録（`build.json`） |
| [case/a/preview/](case/a/preview/) | レンダリング画像、断面図、内部の図。このREADMEの画像もここにある |
| [pcb/](pcb/) | 回路図、基板レイアウト、部品表、製造用データ（未着手） |
| [firmware/](firmware/) | ファームウェアのソース、基板設定、キーマップ（RMK を使う予定。未着手） |
| [LICENSE](LICENSE) | ライセンス（MIT License） |

## 3Dモデルの生成と検査

A案ケースのSTLは `case/a` のPythonコードから生成します。依存のパッケージは Python 3.15 で確かめた版を [requirements.txt](case/a/requirements.txt) に書いています。`python3` は環境によって別の版を選ぶので、下の例では Python 3.15 を名前で指定して仮想環境を作ります。検査の表やスライス結果などの使い捨ての出力は、環境変数 `OMNIS_SCRATCH` の場所に書きます（未設定なら `~/.cache/omnis-case-a`）。

```sh
cd case/a
python3.15 -m venv .venv
.venv/bin/pip install -r requirements.txt
export OMNIS_SCRATCH="$(mktemp -d /tmp/omnis-case-XXXXXX)"
.venv/bin/python build.py    # stl/ のSTLと build.json を作り直す
.venv/bin/python check.py    # 形、干渉、すき間、印刷のしやすさを検査する
.venv/bin/python render.py   # preview/ の画像を描き直す
```

`check.py` は設計値から外れた項目があると終了コード1で終わります。`estimate.py` は、STLの一式が記録どおりかを確かめたあと、BambuStudio のCLIで部品をスライスし、印刷時間とフィラメントの量を見積もります。macOS の所定の場所に BambuStudio 本体か、そのシステムプリセットのフォルダが見つからなければ、見積もりを省いて終了コード0で終わります。プリンターには何も送りません。手順の詳細と、試刷りで確かめる箇所は [case/a/README.md](case/a/README.md) を参照してください。

## ライセンス

このリポジトリは MIT License で公開しています。全文は [LICENSE](LICENSE) を参照してください。
