# Omnis

> [!NOTE]
> 開発中のプロジェクトです。いまは3Dプリントでケースを試作している段階で、回路・基板とファームウェアにはまだ着手していません。

Omnis（オムニス）はこれ一台あれば何でもできる、自分にとって理想のキーボードを自作するプロジェクトです。左右に分けた本体を大きく傾けて置き、右手に直径55 mmのトラックボール、左手にスクロールホイールを備えます。机にケーブルを出さずに使えるよう、単三電池での駆動と、Bluetoothなどの無線での接続を検討しています。

<img src="docs/images/a-5-3-3-35deg-seat.jpg" alt="左右に分かれた銀色のケース。左手の手前に銅色のキー、右手の手前内側の角に黒いトラックボールがある" width="100%">

現在の3Dモデル（`main`、版 A-5.3.3-35deg）を、座った目の高さから描いた図です。左手には銅色の音声入力キーとローラー型のホイール、右手の手前内側の角には直径55 mmのトラックボールがあります。

## 目指しているもの

自宅でもオフィスでも、普段のブラウジングから開発まで、マウスを出さずに一台で済ませたいと考えています。声を出せるときは音声入力が中心ですが、深夜や人の多いオフィスでは、キーだけで一日仕事ができる必要があります。

手元で使っている Lofree Flow 2、LaraPad Gen2、小人キー（17 mmピッチ版）、ZENAIM の気に入っているところを持ち寄り、それぞれの不満を解消する形を探しています。アルミの重みや机に置いて眺めたくなる外観、思ったとおりに自分の手足のように操作できることも、Omnisで大事にしたい質感です。

<img src="case/a/reference/chamfer-inner-wheel.jpg" alt="左右に分かれた銀色のキーボードのコンセプト画像。左手に銅色のキーとホイール、右手に黒いトラックボール" width="100%">

初期のデザイン検討で、画像生成によって作った外観のイメージです。実機の写真ではなく、トラックボールの位置なども現在の3Dモデルと異なります。

考えていることの詳細は [docs/concept.md](docs/concept.md) にまとめています。

## 主な特徴

「目指す姿」はコンセプトで考えている要件、「現在の3Dモデル」は `main` の設計（[case/a/README.md](case/a/README.md)、[params.py](case/a/omnis_a/params.py)）の値です。

| 項目 | 目指す姿 | 現在の3Dモデル（`main`） |
| --- | --- | --- |
| 左右分割 | 自宅でも左右を離して使う。左右の連結や無段階の角度調整は必須ではない | 左右別々のケース。左右をつなぐ部品はない |
| キー数と配列 | 17 mmピッチで、中指の列を奥、小指の列を手前にずらす。ファンクション列、独立した数字列と矢印キー、右端の Delete・Home・End・Page Up・Page Down、Caps Lock は省く | 34キー（左17・右17）。片手に文字キー3行×5列。親指キーは左が1.75uのSpace、右が1.5uのEnterと1uのキー。左手には音声入力キーもある |
| 数字・記号・矢印 | LaraPad の配列にならい、左Spaceを押している間に数字、右Enterを押している間に記号を打つ。矢印はレイヤー上の I・J・K・L 付近に置く。英語と日本語は文字キーの同時押しで切り替える | ファームウェアは未着手 |
| 角度 | 手元の小人キーは立てられる上限まで立てて使っている。手のひらが机に対して起きるほど楽で、もう少し立ててみたい。体感では「45度くらい」なので、試作では小人キーの実際の傾きを基準にする | 左右の傾き50°（内側が高い）、前後の傾き0° |
| 大きさ | 薄さや小ささは競わない。大きめの球を載せて片側が厚くなっても、輪郭がすっきりしていればよい | プレート、銀ケース、黒ベースを組んだ外寸は、左が幅104.9 × 奥行き85.2 × 高さ83.4 mm、右が110.3 × 95.5 × 83.4 mm（固定ピンを除く） |
| トラックボール | 大きめの球で、無理のない姿勢のまま数文字を狙って選び、目的の位置へドラッグする | 直径55 mmの球を右手の手前内側の角に置く。この角の面の外向きの法線は、平面上で35°、仰角15°。球はこの面から15.0 mm出ていて、中心は机から43.5 mm |
| スクロールホイール | Logicool MX Master のようなスクロールホイールで、左手からすぐに縦スクロールする。横スクロールの頻度は低い | Spaceの隣にローラー型のホイール（直径10.4 mm、長さ15.2 mm）を置く。開発中の左手（Draft PR #11）では、角に水平な円盤ダイヤル（刻みの山を含む外径20.4 mm、厚さ5.6 mm）を置く。どちらも指の届き方を確かめる印刷部品で、回し心地を左右するエンコーダーなどの部品は未選定 |
| 音声入力キー | 銅色の独立したキー。膝の上から左手を伸ばし、指一本で押す。短押しで開始・終了、長押しで押している間だけ入力する。各自が使うアプリのショートカットを割り当てる | 左手のキー面の手前外側に置く。Draft PR #11 では左手の角に1.75uで置く |
| 電源 | 交換式の単三電池が候補。毎日仕事で使い、電池交換が月1回程度で済むのが理想。消費電力とサイズが許せばボタン電池も試す。電池の種類と実際の持ちは未確定 | 右手の黒ベースに単三電池1本と両端のばね・接点を収める空間を確保。電池金具の形は仮置き |
| 無線と接続先 | Bluetooth などで、机にケーブルを出さない。自宅はMac、オフィスではMacとWindowsを頻繁に切り替えるので、接続先を手元で切り替える。コピーなどはどちらでも同じ位置で押し、記号はUS配列どおりに打つ | マイコン（XIAO nRF52840 級）、電源スイッチ、リセットスイッチの外形を仮置き。背面にUSB-Cの枠と開口。回路は未設計 |
| 質感と安定 | アルミの重みと、机に置いて眺めたくなる外観。打鍵で揺れたり角度が変わったりせず、持ち運んでも壊れにくい | PLAの3Dプリント。右手の黒ベースに5 gのウエイトを最大30枚（150 g）積める。ウエイト、仮部品、スイッチ、球まで含めた右手全体の推定質量は437 g |
| スイッチ | ZENAIM のような軽い押し始め。打鍵音はほどよく、押した感覚が残ればよい | Kailh Choc V2。プレートの穴は試刷りで決めた14.0 × 14.0 mm。仮基板は、ホットスワップソケット（Kailh CPG135001S30）の外形が収まる形にしている |

## 現在の3Dモデル

`main` にはA案ケースの版 A-5.3.3-35deg が入っています。右手は手前内側の角にトラックボールを置き、カップと球を背面から支えます。左手はSpaceの隣にローラー型のホイールを置いた従来の形です。設計の詳細、組み立て方、試刷りの見積もりは [case/a/README.md](case/a/README.md) にあります。

<table>
  <tr>
    <td width="50%"><img src="docs/images/a-5-3-3-35deg-layout.jpg" alt="左右のプレートを平らに置いて真上から見たキー配置"></td>
    <td width="50%"><img src="case/a/preview/right.jpg" alt="右手の角に収まった直径55 mmのトラックボール"></td>
  </tr>
  <tr>
    <td>キー配置（版 A-5.3.3-35deg）。プレートを平らに置いて真上から描いた図で、左右17キーずつです。</td>
    <td>右手の手前内側の角に置いた直径55 mmのトラックボール。</td>
  </tr>
</table>

右手の3Dモデルでは、ケースの中に仮基板、想定した配線、ウエイト、単三電池の外形を配置し、すき間を確かめています。仮基板は3Dプリントのモックで、電気回路はありません。配線は設計上想定している経路です。

<table>
  <tr>
    <td width="50%"><img src="case/a/preview/internal_cutaway.png" alt="右手のケースの内側と、仮メイン基板の裏に想定した配線"></td>
    <td width="50%"><img src="case/a/preview/section_vertical.png" alt="球の中心を通る垂直断面。カップ、背面のリブ、光学基板の位置"></td>
  </tr>
  <tr>
    <td>右手の内部（3Dモデル）。手前の壁とプレートの半分を取り除いた図と、仮メイン基板の裏に想定した配線の経路。</td>
    <td>球の中心を通る断面。カップと背面のリブで球を支え、光学センサーの位置を決めています。</td>
  </tr>
  <tr>
    <td width="50%"><img src="case/a/preview/wiring_weights.png" alt="想定した配線の経路と、右手の黒ベースのウエイトと単三電池の配置"></td>
    <td width="50%"><img src="docs/images/a-5-3-3-35deg-parts.jpg" alt="版 A-5.3.3-35deg で印刷する18部品を印刷の向きで並べた図"></td>
  </tr>
  <tr>
    <td>想定した配線の経路と、右手の黒ベースに収めるウエイトと単三電池の外形。</td>
    <td>版 A-5.3.3-35deg で印刷する18部品を、印刷する向きのまま並べた図。</td>
  </tr>
</table>

### STL

各STLは印刷する向きで出力しています。リンクを開くと、GitHubの画面で3Dモデルを回して見られます。

| 区分 | ファイル |
| --- | --- |
| 左手 | [left_plate.stl](case/a/stl/left_plate.stl)（プレート）、[left_base.stl](case/a/stl/left_base.stl)（銀ケース）、[left_foot.stl](case/a/stl/left_foot.stl)（黒ベース）、[left_wheel.stl](case/a/stl/left_wheel.stl)（ホイール） |
| 右手 | [right_plate.stl](case/a/stl/right_plate.stl)（プレート）、[right_base.stl](case/a/stl/right_base.stl)（銀ケース）、[right_foot.stl](case/a/stl/right_foot.stl)（黒ベース）、[right_ball_cup.stl](case/a/stl/right_ball_cup.stl)（球のカップ）、[right_lock_pin.stl](case/a/stl/right_lock_pin.stl)（割りピン） |
| 右手の仮部品 | [right_main_pcb_mock.stl](case/a/stl/right_main_pcb_mock.stl)（仮メイン基板）、[right_ball_pcb_mock.stl](case/a/stl/right_ball_pcb_mock.stl)（仮光学基板）、[right_sensor_mock.stl](case/a/stl/right_sensor_mock.stl)（センサー外形）、[right_aa_mock.stl](case/a/stl/right_aa_mock.stl)（単三電池の外形） |
| キーキャップ | [keycap_1u.stl](case/a/stl/keycap_1u.stl)、[keycap_space.stl](case/a/stl/keycap_space.stl)、[keycap_enter.stl](case/a/stl/keycap_enter.stl)、[keycap_voice.stl](case/a/stl/keycap_voice.stl) |
| 試刷り | [fit_test.stl](case/a/stl/fit_test.stl)（スイッチ穴の大きさを比べる板） |

## 開発中の左手（Draft PR #11）

この節の図はまだ `main` に入っていない [Draft PR #11](https://github.com/e-sp9/omnis-keyboard/pull/11)（版 A-5.4.3-35deg）のものです。試刷りとレビューの途中で、形や寸法は変わることがあります。

<table>
  <tr>
    <td width="50%"><img src="docs/images/a-5-4-3-35deg-draft-hero.jpg" alt="開発中の案。左手の角にダイヤルと銅色のキーとマクロキー、右手の角にトラックボール"></td>
    <td width="50%"><img src="docs/images/a-5-4-3-35deg-draft-left.jpg" alt="開発中の左手の角。上から水平なダイヤル、銅色の音声入力キー、マクロキー3個"></td>
  </tr>
  <tr>
    <td>開発中（Draft PR #11）の左右。左手の角の面を右手と同じ向き（外向きの法線が平面上で35°、仰角15°）にそろえています。</td>
    <td>開発中（Draft PR #11）の左手の角。上から水平な円盤ダイヤル、銅色の音声入力キー、マクロキー3個です。</td>
  </tr>
</table>

左手の手前内側にも右手と同じ35°の角を設け、上から水平な円盤ダイヤル、銅色の1.75uの音声入力キー、1uのマクロキー3個をまとめる案です。文字15キーと1.75uのSpaceはキー面に残し、Spaceの隣のローラーと、キー面の手前外側の音声入力キーは外します。左手は20キーになり、左右あわせて37キーです。

## 開発の現在地

| 領域 | 状態 | 内容 |
| --- | --- | --- |
| コンセプト | 検討を続けている | [docs/concept.md](docs/concept.md) に、使い方、配列、角度、無線・電源の要件をまとめている |
| 右手のケース | `main` に反映 | 版 A-5.3.3-35deg。実物の試刷りの結果をもとに、球の位置と固定を改めてきた（[#4](https://github.com/e-sp9/omnis-keyboard/issues/4)、固定を改めた経緯は [case/a/README.md](case/a/README.md) の「何が動いていたか」）。現在の版でも、実物で確かめる項目が残っている |
| 左手のケース | 開発中（[Draft PR #11](https://github.com/e-sp9/omnis-keyboard/pull/11)） | 左手の角を右手と同じ35°にそろえ、ダイヤル、音声入力キー、マクロキーをまとめる。`main` の左手は従来の形 |
| スイッチ穴 | `main` に反映 | `fit_test.stl` の試刷りで14.0 × 14.0 mmに決めた（[PR #7](https://github.com/e-sp9/omnis-keyboard/pull/7)）。この穴を持つ50°用のプレート本体はまだ実物で確かめていない |
| 仮基板 | 右手は `main` に反映、左手は Draft PR #11 | 3Dプリントのモックで、スイッチ、ケース、配線の位置とすき間を確かめるためのもの。電気回路はない |
| 回路・基板 | 未着手 | KiCadで設計する予定。[pcb/](pcb/) はまだ空 |
| ファームウェア | 未着手 | レイヤー、接続先の切り替え、音声入力キーの動作はこれから。[firmware/](firmware/) はまだ空 |
| 無線・電源 | 未着手 | マイコンと単三電池は、ケースに外形を仮置きしただけ |
| 実機の組み立て | 未着手 | 配線、実物のセンサーとエンコーダーを使った動作確認はこれから |

右手の球の位置を比べた25°の案（[Draft PR #5](https://github.com/e-sp9/omnis-keyboard/pull/5)）は、`main` に入っていません。

### これからの進め方

順番や内容は試作の結果を見て変えます。

1. 左手の35°の角（Draft PR #11）を試刷りして確かめ、`main` に反映する。
2. 左右のプレートに実物のスイッチとキーキャップを挿し、傾き、揺れ、親指の位置を確かめる。
3. 仮配線で普段の仕事に使い、文章の入力、Spaceを押しながらの数字入力、膝から左手を伸ばしての音声入力を試す。
4. トラックボールとホイールを実際に動かし、数文字のドラッグと、長いページを読んでから打鍵に戻る操作を試す。その結果を見て、球の大きさ、センサー、ホイールの位置を決める。
5. KiCadで回路と基板を設計する。実物のホットスワップソケットを使うには、プレート裏のざぐりか、薄いプレートへの変更が要る。
6. ファームウェアを作り、無線接続と電池での駆動を試す。電池の持ちもあわせて確かめる。

## リポジトリの構成

| 場所 | 内容 |
| --- | --- |
| [docs/concept.md](docs/concept.md) | コンセプトと試作の進め方 |
| [docs/images/](docs/images/) | このREADMEの画像 |
| [case/a/](case/a/) | A案ケースの設計。形を作るPythonコード、STL、プレビュー画像、詳しい説明（[case/a/README.md](case/a/README.md)） |
| [case/a/omnis_a/params.py](case/a/omnis_a/params.py) | A案ケースの寸法と、版ごとの変更の記録 |
| [case/a/stl/](case/a/stl/) | 印刷用のSTLと、作ったときの寸法の記録（`build.json`） |
| [case/a/preview/](case/a/preview/) | レンダリング画像、断面図、内部の図 |
| [pcb/](pcb/) | 回路図、基板レイアウト、部品表、製造用データ（未着手） |
| [firmware/](firmware/) | ファームウェアのソース、基板設定、キーマップ（未着手） |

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

`check.py` は設計値から外れた項目があると終了コード1で終わります。`estimate.py` は、macOS の所定の場所に BambuStudio とそのシステムプリセットがあれば、BambuStudio のCLIで部品をスライスし、印刷時間とフィラメントの量を見積もります。どちらかが見つからなければ、見積もりを省いて終了コード0で終わります。プリンターには何も送りません。手順の詳細と、試刷りで確かめる箇所は [case/a/README.md](case/a/README.md) を参照してください。
