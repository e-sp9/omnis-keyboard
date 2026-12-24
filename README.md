# Omnis

**A-5.13.0では17 mmピッチに合わせたキーキャップを39個、6種類に分けました。** 文字キーは前後左右の縁が中央より0.76 mm高い深皿形で、FとJには指で探せる突起があります。親指キーは奥から手前へなだらかに下がります。

A-5.12.0からの変更はキャップだけです。[07eで1個を試し刷り](case/a/3mf/07e_black_cap_fit.3mf)してから、黒38個の06aと銅色1個の06bを刷ってください。奥の側面を下にして立て、裏から支えます。[印刷設定と支えの外し方](case/a/README.md#キーキャップの印刷と支えの外し方)を確認してください。

A-5.11.0からは[06cのカップとベゼル](case/a/3mf/06c_black_ball_cup.3mf)も刷ります。右手のトラックボールを支える直径3 mmのセラミック球3個は、[ケースに取り付ける前に圧入](case/a/README.md#セラミック球を圧入する)してください。

**A-5.11.0（REV.0）では、銀ケースと黒ベースの外側の面をそろえ、合わせ目に出ていた水平な棚をなくしました。** 八角枠の下では、同じ平面が机まで続きます。奥と小指側の面も合わせ目の上と同じ傾きで下ろし、黒ベースの底から2.0 mmの高さで内側へ折りました。中では従来どおり2部品に分かれ、底から左右各3本のネジで固定します。[合わせ目の寸法と検査](case/a/README.md#銀ケースと黒ベースの合わせ目) ・ [合わせ目の試し刷り](case/a/3mf/07k_silver_seam_fit.3mf)

左右の角の操作部は八角形の枠で囲んでいます。左は裏側の爪4本で固定し、右は時計回りに18°回すと球を外せます。

[左の角の試し刷り](case/a/3mf/07j_black_corner_fit.3mf) ・ [左の分解図](case/a/preview/left_internal_exploded.png) ・ [球の着脱と清掃](case/a/README.md#球の着脱と清掃)

**A-5.10.0からは01a・01bと02c・02dも必要です。** 合わせ目の形が変わったので、左右の銀ケースと黒ベースを4枚とも刷ってください。

A-5.9.0以前から更新する場合は、プレート（02a・02b）、左の操作モジュール（03）と八角枠（03b）も刷ってください。仮組みには08a・08bの模型を使います。

**左右の主基板には、手前と奥の空き角を45°に落とした外形が必要です。** 取付穴、部品、配線は動かしません。基板側の改訂案に合わせて、ケースの検査用データを更新しました。[角の座標とすき間](case/a/README.md#基板の外形とすき間)を確認してください。

A-5.8.0以前のダイヤルは04で刷り直し、[耳付きの小基板](https://github.com/e-sp9/omnis-keyboard-pcb/pull/12)を用意します。A-5.7.7以前から更新する場合は、黒ベース（02c・02d）と電池室の部品（02e）も刷ってください。

> [!NOTE]
> 開発中のプロジェクトです。A-5.5.2-35degのモックを実物で確かめたあと、A-5.6.0で親指キーを左右3個ずつに増やし、A-5.7.0でケースと基板の固定をM2ネジに変えました。A-5.7.1では背面の開口を小さくしました。A-5.8.0では底面から工具なしで電池を交換できるようにしました。A-5.9.0で球を外から着脱できるようにし、A-5.10.0で左の角にも八角枠を付け、A-5.11.0で銀ケースと黒ベースの外側の面をそろえました。今回の形状、ベゼル、配列、締結部、背面、ゴム足は実物で未確認です。回路図と基板のデータはこのリポジトリに含めていません。[ファームウェアの試作版](firmware/) はビルドと単体テストを終え、実機での確認を残しています。

<img src="case/a/preview/hero.jpg" alt="A-5.11.0の左右のケース。左にダイヤルと銅色の音声入力キー、右に直径55 mmの球" width="100%">

<table>
  <tr>
    <td width="33%"><img src="docs/images/hero_su.jpg" alt="オフホワイトの配色で描いた左右のケースと、グレーのトラックボール"></td>
    <td width="33%"><img src="docs/images/detail_features.jpg" alt="左手の角の円盤ダイヤル、クリックキー2段、音声入力キーと、右手の角のトラックボールを近くから描いた2枚の図"></td>
    <td width="33%"><img src="docs/images/exploded_craft.jpg" alt="右手のケースを分解した図。球、カップ、ケース、仮メイン基板、スイッチを挿したプレート、キーキャップが離れて並ぶ"></td>
  </tr>
  <tr>
    <td>オフホワイトの配色。</td>
    <td>左手の角と右手の球の拡大。</td>
    <td>右手のケースを分解した図。</td>
  </tr>
</table>

冒頭の大きな画像は現在のケースです。横に並べた3枚は親指キーを増やす前のA-5.5.2-35degです。[現在の配置](case/a/preview/layout.jpg)と[着座時の見え方](case/a/preview/seat.jpg)も確認できます。

Omnis（オムニス）はこれ一台あれば何でもできる、自分にとって理想のキーボードを自作するプロジェクトです。左右に分けた本体を大きく傾けて置き、右手に直径55 mmのトラックボール、左手にスクロールホイールを備えます。机にケーブルを出さずに使えるよう、単三電池での駆動と、Bluetoothなどの無線での接続を検討しています。

## 目指しているもの

自宅でもオフィスでも、普段のブラウジングから開発まで、マウスを出さずに一台で済ませたいと考えています。声を出せるときは音声入力が中心ですが、深夜や人の多いオフィスでは、キーだけで一日仕事ができる必要があります。

手元で使っている Lofree Flow 2、LaraPad Gen2、小人キー（17 mmピッチ版）、ZENAIM の気に入っているところを持ち寄り、それぞれの不満を解消する形を探しています。アルミの重みや机に置いて眺めたくなる外観、思ったとおりに自分の手足のように操作できることも、Omnisで大事にしたい質感です。

考えていることの詳細は [docs/concept.md](docs/concept.md) にまとめています。

## 主な特徴

「目指す姿」にはコンセプトの要件を、「現在の3Dモデル」には[A-5.13.0-35deg](case/a/README.md)の[設計値](case/a/omnis_a/params.py)を示します。

| 項目 | 目指す姿 | 現在の3Dモデル |
| --- | --- | --- |
| 左右分割 | 自宅でも左右を離して使う。左右の連結や無段階の角度調整は必須ではない | 左右別々のケース。左右をつなぐ部品はない |
| キー数と配列 | 17 mmピッチで、中指の列を奥、小指の列を手前にずらす。ファンクション列、独立した数字列と矢印キー、右端の Delete・Home・End・Page Up・Page Down、Caps Lock は省く | 39キー（左21・右18）。片手に文字キー3行×5列と親指キー3個。親指キーは左右対称で、内側から1.25uの主キー（左Space・右Enter）、1uのキー2個が並ぶ。左手の角にはクリックキー2個（奥1u・手前1.75u）と14 mm角の音声入力キーがある。円盤ダイヤルはキー数に含めない |
| 数字・記号・矢印 | LaraPad の配列にならい、左Spaceを押している間に数字、右Enterを押している間に記号を打つ。矢印はレイヤー上の I・J・K・L 付近に置く。英語と日本語は文字キーの同時押しで切り替える | [試作版の配列](firmware/README.md#通常用の操作) では右の thumb2 と I・J・K・L で矢印、F と J の同時押しで言語を切り替える |
| 角度 | 手元の小人キーは立てられる上限まで立てて使っている。手のひらが机に対して起きるほど楽で、もう少し立ててみたい。体感では「45度くらい」なので、試作では小人キーの実際の傾きを基準にする | 左右の傾き50°（内側が高い）、前後の傾き0° |
| 大きさ | 薄さや小ささは競わない。大きめの球を載せて片側が厚くなっても、輪郭がすっきりしていればよい | プレート、銀ケース、黒ベースを組んだ外寸は、左右とも幅110.5 × 奥行き99.5 × 高さ82.45 mm |
| トラックボール | 大きめの球で、無理のない姿勢のまま数文字を狙って選び、目的の位置へドラッグする | 直径55 mmの球を右手の手前内側の角に置く。左右の角の面は左右対称で、外向きの法線は、上から見て各ケースの内側の向きから手前へ35°、水平から上へ15°。球はこの面から15.0 mm出ていて、中心は机から43.5 mm |
| スクロールホイール | Logicool MX Master のようなスクロールホイールで、左手からすぐに縦スクロールする。横スクロールの頻度は低い | 左手の角の上段に、机に水平な円盤ダイヤル（刻みの山を含む外径20.4 mm、谷の径19.52 mm、厚さ5.6 mm、刻み48本）を置く。EC12E2420301を想定。回し心地と軸のはまり具合は実物で確認する |
| 音声入力キー | 銅色の独立したキー。膝の上から左手を伸ばし、指一本で押す。短押しで開始・終了、長押しで押している間だけ入力する。各自が使うアプリのショートカットを割り当てる | 左手の角の上の段で、1uのクリックキーの隣に14 mm角で置く。キャップは `keycap_voice.stl`。ソケットを下に逃がすため、スイッチとソケットを180°回している |
| 電源 | 交換式の単三電池を使う。毎日仕事で使い、交換が月1回程度で済むのが理想。実際の持ちは未確認 | 左右に単三電池を各1本収納。底面のくぼみを押すと蓋が外れ、工具なしで交換できる |
| 無線と接続先 | Bluetooth などで、机にケーブルを出さない。自宅はMac、オフィスではMacとWindowsを頻繁に切り替えるので、接続先を手元で切り替える。コピーなどはどちらでも同じ位置で押し、記号はUS配列どおりに打つ | メイン基板の裏に無線モジュールの空間を設けた。USB-Cと電源スイッチは左右共通の背面基板に載せる想定 |
| 質感と安定 | アルミの重みと、机に置いて眺めたくなる外観。打鍵で揺れたり角度が変わったりせず、持ち運んでも壊れにくい | PLAの3Dプリント。黒ベースに5 gのウエイトを右20枚（100 g）、左35枚（175 g）積める。仮基板、ウエイト、スイッチを含む推定質量は右426.35 g（球を含む）、左403.83 g。電池と交換機構、締結金具、ゴム足の重さは除く |
| スイッチ | ZENAIM のような軽い押し始め。打鍵音はほどよく、押した感覚が残ればよい | Kailh Choc V2。プレートと左手の角のモジュールの穴は、試刷りで決めた14.0 × 14.0 mm。仮基板は、ホットスワップソケット（Kailh CPG135001S30）の外形が収まる形にしている |

## 現在の3Dモデル

[BambuStudio用の3MFを選ぶ](#bambustudioで印刷する) ・ [全27枚の配置図](case/a/preview/bambu_plates.png) ・ [STLの一覧](#stl)

A案ケースの現行版は **A-5.13.0-35deg** です。既定下穴径3.0 mmのSTLは51種類で、一式の指紋は `51f06eb41304` です。左右とも角の向きは35°で、右手には直径55 mmの球、左手には水平ダイヤルとクリックキー2個、14 mm角の音声入力キーがあります。

[左Spaceと右Enter](case/a/preview/layout.jpg)の手前に、暖色のステータスライトを反射する斜面を設けました。[07jの試験片](case/a/3mf/07j_black_corner_fit.3mf)で、八角枠の爪と受け、反射面、頂部の合わせ目を約23分で試せます。[07kの試験片](case/a/3mf/07k_silver_seam_fit.3mf)では、銀ケースと黒ベースの合わせ目、底ネジ、ゴム足のくぼみを約38分で試せます。

**[底面の蓋から単三電池を交換](case/a/README.md#電池を交換する)できます。** 丸いくぼみを押し、反対側の縁を持って蓋を外します。電池を負極のばね側へ少し寄せて負極側を押すと、正極側が浮く仕組みです。

![左手の電池蓋の開け方と単三電池の取り出し方](case/a/preview/battery_exchange.jpg)

原寸の試作品では蓋の開閉と電池の押し起こしを実物で確かめました。今回追加した小基板の受けと配線ガイドは、はんだ付けした実部品と合わせて確認します。

初回は片手ごとに正極端子IT-3SP、負極端子IT-3SM、電池用小基板を各1個と、受けを固定するUC-0205（M2×5）を4本使います。左エンコーダー小基板の耳に使う2本も含め、キーボード全体でM2×5が26本必要です。[部品表](case/a/README.md#用意する部品)と[取り付け方](case/a/README.md#組み立てる)を確認してください。

電池用小基板は左右ともヒューズのある面を上にします。黒ベースの背面を奥にすると、[左手](case/a/preview/left_battery_wiring.png)ではJ1が左手前です。[右手](case/a/preview/battery_wiring.png)では同じ基板を水平に180°回し、J1を右奥に向けます。

[配線の長さと曲げ半径](case/a/README.md#電池のプラス線とマイナス線)はケースを閉じた状態で測りました。正極端子から小基板のJ1までは左7.99 mm、右8.99 mm、小基板のJ2から主基板までは左84.67 mm、右83.20 mmです。負極端子から主基板までは左右とも107.80 mmです。線を切る前にはんだ付けと組み立てに必要な余裕を見込んでください。

[角窓の小さい屋根が造形中に折れ、背面の薄い壁がサポートと一緒に外れた問題](https://github.com/e-sp9/omnis-keyboard/issues/44)に対応し、角窓の内側には垂直から約41°の斜面を残しました。

その後、左の造形終盤にサポートが崩れたため、左右ともツリーで支えるようにしました。左を刷り直すときは[更新した01a](case/a/3mf/01a_silver_left_base.3mf)とTextured PEI Plateを使ってください。形状は同じなので、すでに刷り上がった部品はそのまま使えます。新しい設定での実機造形は未確認です。

銀ケースの背面に幅29.66 mmの四角い窓を1つ設けました。中央支柱、両端の薄い壁、切り取る底板はありません。目地から光が漏れないよう、黒ベースの内側の両端に厚い段を設けました。

本体を刷る前に、左ケースから切り出した2種類の試験片を同じPLAで試せます。[07f](case/a/3mf/07f_silver_roof_fit.3mf)では屋根のつなぎ目に隙間や垂れがないか、[07g](case/a/3mf/07g_silver_web_fit.3mf)ではくさび下面の垂れと縦リブ横の柱の外しやすさを調べます。造形時間は07fが約26分、07gが約27分です。

07fは屋根の接合部をサポートなしで刷ります。ノズルの移動設定は01aと同じです。07gは高さ4.16 mmのツリーでリブ横のくさびを支えます。試験片では長い幹の安定性やケース全体の反りは確認できません。

07bで背面の開口、遮光段、スライダーガイドを試せます。銀ケースとの目地は02c・02dと組み合わせて確認してください。

[左右の黒ベース](case/a/preview/feet.jpg)（02c・02d）の底面には直径8.6 mm、深さ0.6 mmのくぼみが各6か所あります。3M バンポン `SJ-5302`（直径7.9 mm、高さ2.2 mm）などのドーム形の粘着ゴム足を計12個貼ります。

底面のM2×6は左右各3本です。座面が平らで頭径3.8〜4.0 mm、頭高2.0 mm以下のネジを座金なしで使ってください。ばね座金を挟むと頭が底面から出るおそれがあります。電池交換のときは底ネジを外す必要がありません。

ゴム足の頂点だけが机に触れ、電池と交換機構の重さを除いた場合でも、キーキャップの外接矩形の角を押して倒れ始める力は左4.40 N、右4.17 Nです。右は想定する打鍵力の上限4 Nに近いため、実物でも確認します。[計算の前提と確認事項](case/a/README.md#ゴム足の接触範囲と倒れ始める力)

[背面の黒いベゼル](case/a/preview/rear.jpg)を黒ベースと一体にし、銀ケースとの目地を0.18 mmにそろえました。USB-Cのシェルは基板端から1.30 mm出し、9.60 × 4.00 mmの長丸穴に通します。USB-C直下の基板端を短くし、開口の下に厚さ1.00 mmの壁を残しました。

電源スイッチの上面の突起を黒いスライダーで挟み、背面から左右に動かします。通常はスイッチ内部のストッパーで突起が止まり、中心からの移動量は左右各1.00 mmです。幅5.10 mmのスリットはつまみの抜け止めと移動範囲の制限を兼ねます。ガイドの中でつまみが傾いても、突起を片側1.05 mm押せる設計です。

黒ベースを刷る前に、[背面試験片](case/a/stl/rear_fit_test.stl)（17分27秒、2.69 g）と[スライダー](case/a/stl/rear_switch_slider.stl)（1個7分41秒、0.16 g）を刷ります。スライダーを内側から先に入れてください。つまみに軽く指を添え、上下の中央か少し上に保つと、背面基板を奥まで滑らせやすくなります。基板をピンに下ろし、M2×5を2本締めます。実部品を載せてケーブルを抜き挿しし、スリットの奥が見えないか確認してください。つまみの先端の片側だけを爪で横に押しても、両端でカチッと切り替わることを確かめます。[試刷りの手順](case/a/README.md#黒ベースを刷る前に背面を試す)

仮メイン基板は左右とも18キー用で、左の角に別の基板で3キーを加えます。左右の主親指キー（左Space・右Enter）は1.25uです。[設計の詳細と組み立て方](case/a/README.md)を参照してください。

2026-12-12に[A-5.5.2-35deg](https://github.com/e-sp9/omnis-keyboard/pull/18)の3Dプリントのモックを組み、ケース全体の形、キー配置、キャップのはまり具合を実物で確かめて、当時のケースをこの形に決めました。この確認では組んだモック全体を見て判断しており、刷り上がり寸法の測定や、横長のキャップの端を押したときの引っかかりなど、項目ごとの検査は記録していません。A-5.6.0で変更した5点と、エンコーダーや基板などの実部品を使う項目はまだ実物で確かめていません。

下の表の図は `case/a` の `render.py` で描いたプレビューです。配色は旧版の3枚と違い、左手の角の図では音声入力キーを銅色で描いています。

<table>
  <tr>
    <td width="50%"><img src="case/a/preview/layout.jpg" alt="左右のプレートを真上から見たキー配置と、左右の角の操作部"></td>
    <td width="50%"><img src="case/a/preview/front.jpg" alt="左右のケースを正面から見た図。高さ82.45 mm、幅110.5 mm"></td>
  </tr>
  <tr>
    <td>キー配置。上はプレートを平らに置いて真上から描いた図、下は左右の角の操作部です。</td>
    <td>正面から見た左右のケース。キー面は左右50°、前後0°で、キャップを除く高さは82.45 mmです。</td>
  </tr>
  <tr>
    <td width="50%"><img src="case/a/preview/left.jpg" alt="左手の角。上から水平なダイヤル、黒いクリックキー2段、銅色の音声入力キー"></td>
    <td width="50%"><img src="case/a/preview/right.jpg" alt="右手の角に収まった直径55 mmのトラックボール"></td>
  </tr>
  <tr>
    <td>左手の角。水平な円盤ダイヤルと、奥の1uと手前の1.75uのクリックキー、銅色の音声入力キーです。</td>
    <td>右手の角に置いた直径55 mmのトラックボール。</td>
  </tr>
</table>

右手は実物の試刷りを重ねて改めてきました。試作では幅の広いキーのキャップが上から見て回った状態になったので、A-5.5.1で対策しました。A-5.5.1で変えたプレート、左手の角のモジュールと仮基板も、2026-12-12に組んだ版 A-5.5.2-35deg のモックで実物を確かめています。

左のクリックキー2個はスイッチとソケットを−90°回しています。スイッチや市販のMX互換キャップによっては十字の腕や穴の幅が縦と横で違います。実物ではまり具合を確認したのはA-5.5.2のキャップです。

プレート裏の段を削り、基板の上面を従来より1.15 mm上げました。スイッチの載せ面から基板までの距離は2.20 mmです。左のコーナー基板は音声入力キーの側でも支え、右の光学基板にはレンズの抜け止めを設けました。

仮基板は外形を確かめるための模型です。実物を使ってインサートの保持力、スイッチの挿抜、エンコーダーの脚と端子、レンズの位置、電池線とウエイトのすき間を確かめる必要があります。USB-Cを挿したまま電源を切り替えられるかも確認します。[組み立て方と検査結果](case/a/README.md)

<table>
  <tr>
    <td width="50%"><img src="case/a/preview/left_internal_cutaway.png" alt="左のエンコーダーと押さえの断面"></td>
    <td width="50%"><img src="case/a/preview/internal_cutaway.png" alt="右のトラックボールとレンズ受けの断面"></td>
  </tr>
  <tr>
    <td>左手の角のダイヤルと、エンコーダー小基板を支える押さえ。</td>
    <td>右手の球と、レンズの縁に掛かる段。</td>
  </tr>
  <tr>
    <td width="50%"><img src="case/a/preview/left_internal_exploded.png" alt="左手のプレートと基板、コーナー、ケースの分解図"></td>
    <td width="50%"><img src="case/a/preview/section_vertical.png" alt="右手の底面とプレートのネジを通る断面"></td>
  </tr>
  <tr>
    <td>左手の分解図。破線はネジの軸です。</td>
    <td>底面のざぐりと、プレートに固定したメイン基板。</td>
  </tr>
  <tr>
    <td width="50%"><img src="case/a/preview/left_wiring_weights.png" alt="左手の想定した配線の経路とウエイト"></td>
    <td width="50%"><img src="case/a/preview/parts.jpg" alt="A-5.13.0-35degのSTL全51種類"></td>
  </tr>
  <tr>
    <td>左手の配線とウエイト、メイン基板の部品面。</td>
    <td>仮基板と試験片を含むSTL全51種類の一覧です。</td>
  </tr>
</table>

### BambuStudioで印刷する

[設定済みの3MF一式](case/a/3mf/)と[全27枚の配置図](case/a/preview/bambu_plates.png)を用意しました。まず[試し刷りの手順](case/a/README.md#変更箇所の試し刷り)に沿って下穴径とダイヤルのはまり具合を確かめてください。

必要な `.3mf` をダウンロードしてダブルクリックし、BambuStudioで「プロジェクトとして開く」を選びます。「準備」で手元のPLAの色とスロットを選び、スライスします。向き、個数、配置は保存済みです。壁ループ5やArachneを手で設定する必要はありません。形状だけを読み込むと設定が引き継がれません。

プリセットを選び直すと、移動や冷却の設定が戻ることがあります。スライスの前に次の値を確認してください。

| 対象 | 設定 |
| --- | --- |
| 01a・01b・07f・07g | Zホップ `z_hop = 0.6` mm |
| 01a・01b・07f・07g | Zホップ方式 `z_hop_types = Normal Lift`、引き戻しの最小移動距離 `retraction_minimum_travel = 0` mm |
| 01a・01b・07f・07g | 充填時の引き戻しの抑制 `reduce_infill_retraction_mode = Disabled`、壁の横断回避 `reduce_crossing_wall = 0` |
| 01a・07g | サポートの速度70 mm/s、接触面の速度40 mm/s、XY間隔0.34 mm |
| 02c・02d | 底面28層、壁ループ5、Arachne |
| 02e・07h | 壁ループ4、Arachne、サポートなし |
| 03 | 上面と底面を各7層、壁ループ5、Arachne |
| 03b・07j | 壁ループ5、Arachne、サポートなし。八角枠と爪の試験片だけ `top_one_wall_type = not apply` |
| 07k | 底面28層、壁ループ5、Arachne、サポートなし |
| 08a・08b | 壁ループ2、Classic、疎充填の最小面積5,000 mm² |
| 07g | 最小層時間 2 秒（`slow_down_layer_time = 2`） |
| 01a・01b・06c・07f・07g・07i | Textured PEI Plate、初層・通常層とも65 °C |
| 05・06a・06b・07e | Textured PEI Plate 65 °C、積層0.08 mm、初層0.12 mm、壁ループ24、Arachne、Normal Lift 0.6 mm。自動サポートとブリムは無効 |
| 06c・07i | サポートなし、Zホップ0.6 mm、Normal Lift、最小移動距離0 mm、充填時の引き戻しの抑制はDisabled |

01a・01bは高さ54 mmまで0.20 mm、その上は0.12 mmで積層します。外周ブリムは幅8 mm、すき間0.15 mmです。左右ともサポートは `tree(manual)` です。

頂部の屋根を密に埋めるため、左右とも疎充填の最小面積を5,000 mm²に設定します。右は外壁の線幅を0.43 mmにします。

プレビューで、左右とも背面の3本の幹が高さ10.00 mmの支持面につながるか確認します。窓下の幹は縦リブ横（高さ59.40 mm）と屋根下（高さ73.56 mm）に枝分かれします。左の初層でリブ横と屋根下の脚が離れている場合は、更新した01aをプロジェクトとして開き直してください。

06cと07iではカップとベゼルを一緒に刷ります。カップは壁5周で、外周に幅5 mmのブリムを付けます。すき間の設定は0.15 mm、造形線で測ると06cは0.109 mm、07iは0.229 mmです。左右のソケットを含む高さ19.60〜20.80 mmだけ0.08 mmで積層します。ベゼルは表を下にして壁12周、ブリムなしで刷ります。目地を作る2層は0.25 mmと0.15 mm、橋の速度は25 mm/sです。

06cのカップは右の銀ケースの内側から差し込みます。窓裏の45°面に着座するまでの最後の1 mmを除くと、[取付経路での銀ケースとのすき間](case/a/README.md#右の八角ベゼルの寸法と検査)は最小0.150 mmです。

[取り外し図](case/a/preview/rear_trim.png)では緑がサポート、橙がブリムです。

1. 冷めたら、背面のサポートの両端より外側でブリムを切ります。左は窓下の幹の根元にもブリムが重なります。根元を引っ張らずにニッパーで切り離してください。
2. **窓下の太い幹を一度に引き抜かないでください。** 底からニッパーを入れ、縦リブと屋根を支えながら枝を小分けに切ります。左の爪の受けと右の窓裏の45°の斜面に刃を当てないでください。
3. 背面に残したブリムを切り離します。本体を支え、3本の幹と上の接触面を外します。窓の上辺に工具を掛けないでください。
4. 屋根と窓枠に欠けや垂れがないかを見て、黒ベース（左02c、右02d）に仮合わせします。浮きがないか、背面の目地がそろうか、電源スライダーが左右に動くかを確認してください。

下穴径を変えるときは、[変更したSTLから3MFを作り直してください](case/a/README.md#下穴径を変えて銀ケースを刷る)。同じ下穴径で黒ベースも作り直します。

A-5.12.0以前から更新する場合は、黒の06aと銅色の06bを各1回刷り、キャップ39個をすべて交換してください。A-5.11.0からは右のカップとベゼル（06c）も必要です。A-5.10.0からは合わせ目の形が変わったため、左右の銀ケース（01a・01b）と黒ベース（02c・02d）も4枚とも刷ってください。

A-5.9.0以前から更新する場合は、プレート（02a・02b）、左の操作モジュール（03）と八角枠（03b）も刷ってください。仮組みには08a・08bの模型を使います。

- **本体を一式刷る場合**は、01a〜04と06a〜06cを各1回刷ります。05の4個は06aに含まれます。
- 05はA-5.13.0の主親指用2個と副親指用2個だけを刷り直すときに使います。旧版のキャップ（高さ12.0 mm）のうち、この4個だけを05のキャップ（中央の高さ約9.1 mm）に交換すると、約2.9 mmの段差ができ、副親指用は新旧2個ずつになります。この組み合わせは検査対象外です。

06cには本体用のカップとベゼルが各1個入っています。07iのカップは確認用の脚とゲージが付いているため、銀ケースには入りません。どちらも組み立てには別売の直径3 mmのセラミック支持球が3個必要です。

04には段付きキーと電源スライダーの予備が各2個入っています。07a〜07kは試験片、08a・08bは仮組み用の模型です。

1ファイルに造形プレート1枚を収めました。表はBambuStudio 02.09.02.65で、`Bambu Lab A1 mini 0.4 nozzle`（180 × 180 mm）、`0.20mm Standard @BBL A1M`、`Bambu PLA Basic @BBL A1M` を使った見積もりです。時間には準備も含みます。環境により時間は数秒、重さは0.01 g程度変わることがあります。プリンターを変えるときは機種とノズルに合うプリセットに切り替え、表の壁設定とベッド内の配置を確認してから再スライスしてください。

27枚を各1回刷ると、試験片や仮組み用の模型、重複する部品を含めて42時間2分23秒、575.99 gの見込みです。

<details>
<summary>全27ファイルの部品、設定、時間、重さ</summary>

| ファイル | 収録部品と個数 | 壁ループ・壁ジェネレーター | 時間（時:分:秒） | 重さ（g） |
| --- | --- | --- | ---: | ---: |
| [01a_silver_left_base.3mf](case/a/3mf/01a_silver_left_base.3mf) | 左銀ケース×1（手動指定のツリーサポート付き） | 5・Arachne | 03:21:11 | 63.88 |
| [01b_silver_right_base.3mf](case/a/3mf/01b_silver_right_base.3mf) | 右銀ケース×1（手動指定のツリーサポート付き） | 5・Arachne | 03:01:33 | 60.53 |
| [02a_black_left_plate.3mf](case/a/3mf/02a_black_left_plate.3mf) | 左プレート×1 | 5・Arachne | 00:51:08 | 19.59 |
| [02b_black_right_plate.3mf](case/a/3mf/02b_black_right_plate.3mf) | 右プレート×1 | 5・Arachne | 00:51:03 | 19.58 |
| [02c_black_left_foot.3mf](case/a/3mf/02c_black_left_foot.3mf) | 左黒ベース×1 | 5・Arachne | 02:02:01 | 63.69 |
| [02d_black_right_foot.3mf](case/a/3mf/02d_black_right_foot.3mf) | 右黒ベース×1 | 5・Arachne | 02:16:55 | 69.12 |
| [02e_black_battery_parts.3mf](case/a/3mf/02e_black_battery_parts.3mf) | 左右の蓋、受け、板ばねを各1個 | 4・Arachne | 01:06:46 | 21.57 |
| [03_black_corner.3mf](case/a/3mf/03_black_corner.3mf) | 左の操作モジュール、エンコーダー押さえ各1 | 5・Arachne（上下各7層） | 01:08:34 | 21.74 |
| [03b_black_control_frame.3mf](case/a/3mf/03b_black_control_frame.3mf) | 左の八角枠1個 | 5・Arachne | 00:20:38 | 3.92 |
| [04_black_small.3mf](case/a/3mf/04_black_small.3mf) | 段付きキー×6、電源スライダー×4、窓枠押さえと左基板押さえ各2、ダイヤル×1 | 2・Classic | 00:17:44 | 2.77 |
| [05_black_cap_delta.3mf](case/a/3mf/05_black_cap_delta.3mf) | 主親指×2、副親指×2 | 24・Arachne | 01:51:30 | 7.06 |
| [06a_black_caps.3mf](case/a/3mf/06a_black_caps.3mf) | 通常×29、F・J各1、主親指×2、副親指×4、幅広クリック×1 | 24・Arachne | 14:55:44 | 59.61 |
| [06b_copper_voice.3mf](case/a/3mf/06b_copper_voice.3mf) | 音声入力キー×1 | 24・Arachne | 00:27:54 | 1.14 |
| [06c_black_ball_cup.3mf](case/a/3mf/06c_black_ball_cup.3mf) | 本体用カップと八角ベゼル各1個（ベゼルは壁12周） | 5・Arachne | 00:57:23 | 16.42 |
| [07a_black_insert_fit.3mf](case/a/3mf/07a_black_insert_fit.3mf) | 圧入試験片×1 | 5・Classic | 00:20:59 | 5.18 |
| [07b_black_rear_fit.3mf](case/a/3mf/07b_black_rear_fit.3mf) | 背面試験片×1 | 5・Arachne | 00:17:28 | 2.69 |
| [07c_black_dial_fit.3mf](case/a/3mf/07c_black_dial_fit.3mf) | ダイヤル試験片×1（2列10穴） | 2・Classic | 00:14:04 | 2.72 |
| [07d_black_fit.3mf](case/a/3mf/07d_black_fit.3mf) | スイッチ穴の試験片×1 | 2・Classic | 00:16:34 | 3.63 |
| [07e_black_cap_fit.3mf](case/a/3mf/07e_black_cap_fit.3mf) | 通常キー×1（支え付き） | 24・Arachne | 00:35:52 | 1.59 |
| [07f_silver_roof_fit.3mf](case/a/3mf/07f_silver_roof_fit.3mf) | 左銀ケースの屋根接合部×1 | 5・Arachne | 00:25:58 | 5.67 |
| [07g_silver_web_fit.3mf](case/a/3mf/07g_silver_web_fit.3mf) | 左銀ケースのリブ横×1（局所サポート付き） | 5・Arachne | 00:26:56 | 4.18 |
| [07h_black_battery_fit.3mf](case/a/3mf/07h_black_battery_fit.3mf) | 電池室の試験台と左の蓋、受け、板ばねを各1個 | 4・Arachne | 01:03:02 | 18.70 |
| [07i_black_ball_bezel_fit.3mf](case/a/3mf/07i_black_ball_bezel_fit.3mf) | 試験カップと八角ベゼル各1個（ベゼルは壁12周） | 5・Arachne | 01:21:23 | 22.79 |
| [07j_black_corner_fit.3mf](case/a/3mf/07j_black_corner_fit.3mf) | 八角枠の爪と受け、反射面、頂部の試験片各1個 | 5・Arachne | 00:22:36 | 5.02 |
| [07k_silver_seam_fit.3mf](case/a/3mf/07k_silver_seam_fit.3mf) | 合わせ目の試験片（銀ケース側・黒ベース側）各1個 | 5・Arachne | 00:37:43 | 18.89 |
| [08a_black_left_mock.3mf](case/a/3mf/08a_black_left_mock.3mf) | 左の仮メイン基板、仮コーナー基板、仮エンコーダー各1 | 2・Classic | 00:51:38 | 16.55 |
| [08b_black_right_mock.3mf](case/a/3mf/08b_black_right_mock.3mf) | 右の仮メイン基板、仮光学基板、センサー各1、背面基板と単三模型各2（左右共通） | 2・Classic | 01:38:06 | 37.76 |

</details>

### STL

下穴径2.9 mmを選んだ場合は03の疎充填の最小面積を50 mm²にします。[下穴径に合わせて3MFを作り直す](case/a/README.md#下穴径を変えて銀ケースを刷る)と、この設定も反映されます。

単体STLの見積もりは自動サポートを使わず、キャップには専用の支えを付けた場合の値です。銀ケースを刷るときは、背面、リブ横、小さい屋根のサポートを設定した[01a・01bの3MF](#bambustudioで印刷する)を使ってください。上の表では01a・01b・07gの見積もりにサポートを含めています。

`keycap_*.stl` は取り付け時の形状なので、印刷には支え付きの3MFを使ってください。必要数を個別に刷ると、試験片15種を含む92個で47時間59分17秒、520.24 g（予備を除く）の見込みです。カップとベゼルは部品ごとに設定が違うため、印刷には06cと07iを使います。ほかの部品も[部品別の設定](case/a/README.md#印刷する部品と見積もり)を確認してください。GitHubでSTLのリンクを開くと、3Dモデルを回して見られます。

[背面の拡大図](case/a/preview/rear.jpg)でUSB-Cの開口と電源つまみの位置を確認できます。仮メイン基板の穴は左右それぞれ18キー分の72穴、M2ネジ用の4穴、位置決め用の2穴です。[段付きキーの頭部](case/a/preview/left_section_vertical.png)はプレート裏から0.20 mm引っ込みます。基板をプレート裏に密着させ、ネジ4本と内壁の受け3か所で基板を支えます。[電池受けの断面図](case/a/preview/battery_section.jpg)には板ばねと押し起こしの支点を示しました。[左メイン仮基板の断面図](case/a/preview/left_main_pcb_thumb.png)

| 区分 | ファイル |
| --- | --- |
| 左手 | [left_plate.stl](case/a/stl/left_plate.stl)（プレート）、[left_base.stl](case/a/stl/left_base.stl)（銀ケース）、[left_foot.stl](case/a/stl/left_foot.stl)（黒ベース）、[left_corner_module.stl](case/a/stl/left_corner_module.stl)（角の操作モジュール）、[left_wheel.stl](case/a/stl/left_wheel.stl)（円盤ダイヤル）、[left_encoder_retainer.stl](case/a/stl/left_encoder_retainer.stl)（左エンコーダー押さえ）、[左の八角枠](case/a/stl/left_control_frame.stl) |
| 左手の仮部品 | [left_main_pcb_mock.stl](case/a/stl/left_main_pcb_mock.stl)（仮メイン基板）、[left_corner_pcb_mock.stl](case/a/stl/left_corner_pcb_mock.stl)（仮コーナー基板）、[left_encoder_mock.stl](case/a/stl/left_encoder_mock.stl)（仮エンコーダー） |
| 右手 | [right_plate.stl](case/a/stl/right_plate.stl)（プレート）、[right_base.stl](case/a/stl/right_base.stl)（銀ケース）、[right_foot.stl](case/a/stl/right_foot.stl)（黒ベース）、[right_ball_cup.stl](case/a/stl/right_ball_cup.stl)（球のカップ）、[right_ball_bezel.stl](case/a/stl/right_ball_bezel.stl)（八角ベゼル） |
| 右手の仮部品 | [right_main_pcb_mock.stl](case/a/stl/right_main_pcb_mock.stl)（仮メイン基板）、[right_ball_pcb_mock.stl](case/a/stl/right_ball_pcb_mock.stl)（仮光学基板）、[right_sensor_mock.stl](case/a/stl/right_sensor_mock.stl)（センサー外形） |
| 左の押さえ | [left_corner_washer.stl](case/a/stl/left_corner_washer.stl)（左基板押さえ）、[left_corner_clamp.stl](case/a/stl/left_corner_clamp.stl)（窓枠用）を各2個 |
| 左右共通 | [rear_switch_slider.stl](case/a/stl/rear_switch_slider.stl)（電源スライダー）は2個、予備を含めて4個を推奨。[rear_usb_pcb_mock.stl](case/a/stl/rear_usb_pcb_mock.stl)（背面基板）、[right_aa_mock.stl](case/a/stl/right_aa_mock.stl)（単三模型）を各2個、[plate_key.stl](case/a/stl/plate_key.stl)（段付きキー）を4個。紛失に備え、予備を含め6個ほどの印刷を推奨 |
| 電池室 | 左右の蓋（[左](case/a/stl/left_battery_cap.stl)・[右](case/a/stl/right_battery_cap.stl)）、受け（[左](case/a/stl/left_battery_roof.stl)・[右](case/a/stl/right_battery_roof.stl)）、板ばね（[左](case/a/stl/left_battery_leaf.stl)・[右](case/a/stl/right_battery_leaf.stl)）を各1個。[07h](case/a/3mf/07h_black_battery_fit.3mf)には[試験台](case/a/stl/battery_fit_test.stl)と左の3点が入ります。 |
| キーキャップ | [keycap_1u.stl](case/a/stl/keycap_1u.stl)（文字・修飾と奥のクリック計29個）、[keycap_home.stl](case/a/stl/keycap_home.stl)（F・J各1個）、[keycap_thumb_main.stl](case/a/stl/keycap_thumb_main.stl)（Space・Enter各1個）、[keycap_thumb_sub.stl](case/a/stl/keycap_thumb_sub.stl)（副親指4個）、[keycap_click.stl](case/a/stl/keycap_click.stl)（手前のクリック1個）、[keycap_voice.stl](case/a/stl/keycap_voice.stl)（音声入力1個） |
| 試刷り | [fit_test.stl](case/a/stl/fit_test.stl)（スイッチ穴の大きさを比べる板）、[cap_fit_test.stl](case/a/stl/cap_fit_test.stl)（支え付きの通常キー1個）、[insert_fit_test.stl](case/a/stl/insert_fit_test.stl)（インサートの下穴径と深さを選ぶ板）、[rear_fit_test.stl](case/a/stl/rear_fit_test.stl)（背面の開口と電源操作を試す部品）、[dial_fit_test.stl](case/a/stl/dial_fit_test.stl)（ダイヤルを実軸に合わせる2列10穴の試験片）、[屋根接合部](case/a/stl/roof_fit_test.stl)、[縦リブ横](case/a/stl/web_fit_test.stl)、[電池室の試験台](case/a/stl/battery_fit_test.stl)、[ベゼル試験カップ](case/a/stl/ball_bezel_fit_cup.stl)、[爪](case/a/stl/latch_fit_test.stl)、[受け](case/a/stl/landing_fit_test.stl)、[反射面](case/a/stl/light_fit_test.stl)、[頂部](case/a/stl/crest_fit_test.stl) |

<details>
<summary>単体STL全51種類の見積もり（自動サポートなし）</summary>

| STL | 必要数 | スライス設定 | 1個の時間（時・分・秒） | 1個の重さ（g） |
| --- | ---: | --- | ---: | ---: |
| [`left_plate.stl`](case/a/stl/left_plate.stl) | 1 | 壁ループ5 ＋ Arachne | 00:51:11 | 19.59 |
| [`right_plate.stl`](case/a/stl/right_plate.stl) | 1 | 壁ループ5 ＋ Arachne | 00:51:01 | 19.58 |
| [`left_base.stl`](case/a/stl/left_base.stl) | 1 | 壁ループ5 ＋ Arachne | 01:36:21 | 45.08 |
| [`right_base.stl`](case/a/stl/right_base.stl) | 1 | 壁ループ5 ＋ Arachne | 01:29:35 | 42.40 |
| [`left_foot.stl`](case/a/stl/left_foot.stl) | 1 | 壁ループ5 ＋ Arachne | 02:02:02 | 63.69 |
| [`right_foot.stl`](case/a/stl/right_foot.stl) | 1 | 壁ループ5 ＋ Arachne | 02:16:57 | 69.12 |
| [`left_battery_cap.stl`](case/a/stl/left_battery_cap.stl) | 1 | 壁ループ4 ＋ Arachne | 00:12:29 | 3.12 |
| [`left_battery_roof.stl`](case/a/stl/left_battery_roof.stl) | 1 | 壁ループ4 ＋ Arachne | 00:42:59 | 7.72 |
| [`left_battery_leaf.stl`](case/a/stl/left_battery_leaf.stl) | 1 | 壁ループ4 ＋ Arachne | 00:07:12 | 0.24 |
| [`right_battery_cap.stl`](case/a/stl/right_battery_cap.stl) | 1 | 壁ループ4 ＋ Arachne | 00:12:31 | 3.12 |
| [`right_battery_roof.stl`](case/a/stl/right_battery_roof.stl) | 1 | 壁ループ4 ＋ Arachne | 00:43:13 | 7.72 |
| [`right_battery_leaf.stl`](case/a/stl/right_battery_leaf.stl) | 1 | 壁ループ4 ＋ Arachne | 00:07:13 | 0.24 |
| [`right_ball_cup.stl`](case/a/stl/right_ball_cup.stl) | 1 | 壁ループ5 ＋ Arachne | 00:43:16 | 12.32 |
| [`right_ball_bezel.stl`](case/a/stl/right_ball_bezel.stl) | 1 | 壁ループ5 ＋ Arachne | 00:13:32 | 3.50 |
| [`ball_bezel_fit_cup.stl`](case/a/stl/ball_bezel_fit_cup.stl) | 1 | 壁ループ5 ＋ Arachne | 01:05:47 | 18.49 |
| [`left_wheel.stl`](case/a/stl/left_wheel.stl) | 1 | 標準（既定） | 00:12:24 | 1.36 |
| [`fit_test.stl`](case/a/stl/fit_test.stl) | 1 | 標準（既定） | 00:16:34 | 3.63 |
| [`keycap_1u.stl`](case/a/stl/keycap_1u.stl) | 29 | 壁ループ24 ＋ Arachne（支え込み） | 00:35:52 | 1.59 |
| [`keycap_home.stl`](case/a/stl/keycap_home.stl) | 2 | 壁ループ24 ＋ Arachne（支え込み） | 00:35:51 | 1.59 |
| [`keycap_thumb_main.stl`](case/a/stl/keycap_thumb_main.stl) | 2 | 壁ループ24 ＋ Arachne（支え込み） | 00:39:23 | 1.96 |
| [`keycap_thumb_sub.stl`](case/a/stl/keycap_thumb_sub.stl) | 4 | 壁ループ24 ＋ Arachne（支え込み） | 00:36:10 | 1.68 |
| [`keycap_click.stl`](case/a/stl/keycap_click.stl) | 1 | 壁ループ24 ＋ Arachne（支え込み） | 00:44:06 | 2.35 |
| [`keycap_voice.stl`](case/a/stl/keycap_voice.stl) | 1 | 壁ループ24 ＋ Arachne（支え込み） | 00:27:54 | 1.14 |
| [`cap_fit_test.stl`](case/a/stl/cap_fit_test.stl) | 1 | 壁ループ24 ＋ Arachne（支え込み） | 00:35:52 | 1.59 |
| [`right_main_pcb_mock.stl`](case/a/stl/right_main_pcb_mock.stl) | 1 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:41:08 | 12.54 |
| [`right_ball_pcb_mock.stl`](case/a/stl/right_ball_pcb_mock.stl) | 1 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:09:42 | 0.88 |
| [`insert_fit_test.stl`](case/a/stl/insert_fit_test.stl) | 1 | 壁ループ5 | 00:20:58 | 5.18 |
| [`rear_usb_pcb_mock.stl`](case/a/stl/rear_usb_pcb_mock.stl) | 2 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:11:45 | 1.65 |
| [`rear_switch_slider.stl`](case/a/stl/rear_switch_slider.stl) | 2 | 標準（既定） | 00:07:41 | 0.16 |
| [`rear_fit_test.stl`](case/a/stl/rear_fit_test.stl) | 1 | 壁ループ5 ＋ Arachne | 00:17:27 | 2.69 |
| [`left_corner_clamp.stl`](case/a/stl/left_corner_clamp.stl) | 2 | 標準（既定） | 00:08:07 | 0.30 |
| [`left_corner_washer.stl`](case/a/stl/left_corner_washer.stl) | 2 | 標準（既定） | 00:08:41 | 0.33 |
| [`right_aa_mock.stl`](case/a/stl/right_aa_mock.stl) | 2 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:37:47 | 10.27 |
| [`right_sensor_mock.stl`](case/a/stl/right_sensor_mock.stl) | 1 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:10:39 | 0.92 |
| [`plate_key.stl`](case/a/stl/plate_key.stl) | 4 | 標準（既定） | 00:06:43 | 0.08 |
| [`left_corner_module.stl`](case/a/stl/left_corner_module.stl) | 1 | 壁ループ5 ＋ Arachne | 00:53:32 | 17.17 |
| [`left_control_frame.stl`](case/a/stl/left_control_frame.stl) | 1 | 壁ループ5 ＋ Arachne（上面も同じ壁数） | 00:20:38 | 3.92 |
| [`left_encoder_mock.stl`](case/a/stl/left_encoder_mock.stl) | 1 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:13:14 | 1.97 |
| [`left_main_pcb_mock.stl`](case/a/stl/left_main_pcb_mock.stl) | 1 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:40:17 | 12.45 |
| [`left_corner_pcb_mock.stl`](case/a/stl/left_corner_pcb_mock.stl) | 1 | 壁ループ2、疎充填の最小面積5,000 mm² | 00:14:09 | 2.28 |
| [`left_encoder_retainer.stl`](case/a/stl/left_encoder_retainer.stl) | 1 | 壁ループ5 ＋ Arachne | 00:23:12 | 4.64 |
| [`dial_fit_test.stl`](case/a/stl/dial_fit_test.stl) | 1 | 標準（既定） | 00:14:04 | 2.72 |
| [`roof_fit_test.stl`](case/a/stl/roof_fit_test.stl) | 1 | 壁ループ5 | 00:17:13 | 5.36 |
| [`web_fit_test.stl`](case/a/stl/web_fit_test.stl) | 1 | 壁ループ5 | 00:17:46 | 3.70 |
| [`latch_fit_test.stl`](case/a/stl/latch_fit_test.stl) | 1 | 壁ループ5 ＋ Arachne（上面も同じ壁数） | 00:10:18 | 0.32 |
| [`landing_fit_test.stl`](case/a/stl/landing_fit_test.stl) | 1 | 壁ループ5 ＋ Arachne | 00:11:23 | 0.43 |
| [`light_fit_test.stl`](case/a/stl/light_fit_test.stl) | 1 | 壁ループ5 ＋ Arachne | 00:13:25 | 2.79 |
| [`crest_fit_test.stl`](case/a/stl/crest_fit_test.stl) | 1 | 壁ループ5 ＋ Arachne | 00:14:29 | 1.70 |
| [`seam_base_fit_test.stl`](case/a/stl/seam_base_fit_test.stl) | 1 | 壁ループ5 ＋ Arachne | 00:17:58 | 5.18 |
| [`seam_foot_fit_test.stl`](case/a/stl/seam_foot_fit_test.stl) | 1 | 壁ループ5 ＋ Arachne | 00:26:40 | 13.78 |
| [`battery_fit_test.stl`](case/a/stl/battery_fit_test.stl) | 1 | 壁ループ4 ＋ Arachne | 00:28:46 | 7.95 |

</details>

## 開発の現在地

| 領域 | 状態 | 内容 |
| --- | --- | --- |
| コンセプト | 検討を続けている | [docs/concept.md](docs/concept.md) に、使い方、配列、角度、無線・電源の要件をまとめている |
| 銀ケースと黒ベースの合わせ目 | A-5.11.0-35degで設計、実物は未確認 | [#56](https://github.com/e-sp9/omnis-keyboard/issues/56)で採用。合わせ目の上下で面の傾きをそろえ、水平な棚をなくした。07kで見え方、はまり具合、底ネジ、ゴム足を確かめてから、01a・01bと02c・02dを刷る |
| ケースの頂部と背面、左の八角枠 | A-5.10.0-35degで設計、実物は未確認 | [#54](https://github.com/e-sp9/omnis-keyboard/issues/54)で採用。07jで爪の掛かり、反射面、頂部の合わせ目を確認する。主基板2枚の角は基板側の改訂案に反映済み |
| 右手のケース | A-5.12.0-35degの圧入と回し心地は実機未確認 | [#58](https://github.com/e-sp9/omnis-keyboard/issues/58)で支持球をセラミックに変更し、ロック時の隙間を広げた。07iで回し心地を比べる。[旧版の試作記録](https://github.com/e-sp9/omnis-keyboard/issues/4) |
| 左コーナーのキー配置 | 確定（A-5.5.2-35deg） | 左手の角を右手と左右対称の35°にそろえ、ダイヤル、音声入力キー、マクロキーをまとめた（[PR #11](https://github.com/e-sp9/omnis-keyboard/pull/11)）。A-5.4.4で親指キーを右手と左右対称にし、A-5.5.0で角を1.75uのクリックキー2個、14 mm角の音声入力キー、ダイヤルの3段に組み直した。A-5.5.1でクリック2個の間を離した。版 A-5.5.2-35deg のモックで実物を確かめて確定した |
| 親指キー | A-5.6.0-35degで設計、実物は未確認 | [#23](https://github.com/e-sp9/omnis-keyboard/issues/23)で左右各3キーに変更。左右のプレートと仮メイン基板、右Enter・左Spaceのキャップを更新した |
| スイッチ穴 | `main` に反映 | `fit_test.stl` の試刷りで14.0 × 14.0 mmに決めた（[PR #7](https://github.com/e-sp9/omnis-keyboard/pull/7)） |
| キャップのはまり具合 | A-5.13.0は実機未確認 | [#63](https://github.com/e-sp9/omnis-keyboard/issues/63)で6種類のキャップを導入。07eで支えを外し、十字軸への抜き差しを試す |
| 黒ベースの底面 | A-5.7.4-35degで設計、実物は未確認 | [#38](https://github.com/e-sp9/omnis-keyboard/issues/38)でゴム足のくぼみを左右各6か所に変更。滑りにくさと接着状態を実物で確かめる |
| 銀ケースの角窓 | A-5.7.7-35degで設計、実物は未確認 | 01a・01bで屋根の反り、ノズルとの接触、柱の外しやすさを確かめる |
| 銀ケースと黒ベースの背面 | A-5.7.7-35degで設計、実物は未確認 | [#44](https://github.com/e-sp9/omnis-keyboard/issues/44)の対策。格子を外した後の窓枠と目地、USB-Cと電源スライダーの動作を確かめる |
| 左エンコーダー小基板の固定 | A-5.8.1-35degで設計、実物は未確認 | D-056で小基板に耳を足し、M2×5の2本で押さえに締める形に変更した。ダイヤルは穴の内側のパッド3か所で軸に圧入する。07cの奥の列で押し込みと滑りを、03の押さえで横向きの下穴とインサートを確かめる |
| 背面 | A-5.7.1-35degで設計、実物は未確認 | [#27](https://github.com/e-sp9/omnis-keyboard/issues/27)で黒ベースにベゼルを設け、USB-Cと電源つまみの開口を縮小 |
| ケースの締結と仮基板 | A-5.7.0-35degで設計、実物は未確認 | [#25](https://github.com/e-sp9/omnis-keyboard/issues/25)でインサートナットとネジによる締結に変更。仮基板でスイッチ、ケース、配線の位置とすき間を確認した |
| 回路・基板 | 全7基板の設計と製造データの検証を完了 | KiCadの設計と製造データは非公開のリポジトリで管理している。初期ロットの頒布後にこのリポジトリに統合する予定 |
| ファームウェア | 試作版を実装、実機は未確認 | Rust の [RMK](https://github.com/rmk-rs/rmk) を使い、左右のキー、レイヤー、接続先の切り替え、音声入力、トラックボール、ダイヤルと電源監視を実装した。[初回通電検査用のファームと手順](firmware/README.md#初回通電検査) も用意した |
| 無線・電源 | 設計書を検討中 | 電源の回路と電池の持ちの試算は、回路・基板の設計書の草案で検討している |
| 電池交換 | 試験台で開閉と押し起こしを確認 | 電池線をはんだ付けした状態で本体を組み、絶縁、保持力、無線動作を確かめる |
| 実機の組み立て | 未着手 | 試作基板、実際の配線、実物の光学センサー（PMW3610など）、エンコーダー、電源、無線（RMK）を使った動作確認はこれから。光学センサーが Perixx PERIPRO-304 のグレーの球の動きを追えるかも、この段階で確かめる。本基板を入れるときにケース側で同時に照合する点は「現在の3Dモデル」の節に書いた |

右手の球の位置を比べた25°の案（[Draft PR #5](https://github.com/e-sp9/omnis-keyboard/pull/5)）は、`main` に入っていません。

### これからの進め方

順番や内容は試作の結果を見て変えます。

1. 回路・基板の安全設計書（[Draft PR #19](https://github.com/e-sp9/omnis-keyboard/pull/19)）を見直して内容を決める。
2. KiCadで回路図と基板を設計し、ケースの3Dモデルとの干渉を確かめる。プレート裏のざぐりなど、「現在の3Dモデル」の節に書いたケース側の点も同時に照合する。
3. 試作基板と実部品で組み立て、通電と各部の基本的な動作を確かめる。
4. 初回通電検査と電圧の校正を済ませ、レイヤー、接続先の切り替え、トラックボール（数文字のドラッグなど）、ダイヤル、音声入力キーの操作と、無線接続、電池の持ちを普段の作業で確かめる。

## リポジトリの構成

| 場所 | 内容 |
| --- | --- |
| [docs/concept.md](docs/concept.md) | コンセプトと試作の進め方 |
| [docs/images/](docs/images/) | このREADMEの冒頭に載せたレンダリング画像 |
| [case/a/](case/a/) | A案ケースの設計。形を作るPythonコード、STL、プレビュー画像、詳しい説明（[case/a/README.md](case/a/README.md)） |
| [case/a/omnis_a/params.py](case/a/omnis_a/params.py) | A案ケースの各部の寸法と変更履歴 |
| [case/a/stl/](case/a/stl/) | 印刷用のSTLと、作ったときの寸法の記録（`build.json`） |
| [case/a/3mf/](case/a/3mf/) | BambuStudioで開ける未スライスのプロジェクト27件 |
| [case/a/preview/](case/a/preview/) | レンダリング画像、断面図、内部の図。このREADMEの「現在の3Dモデル」の節の画像もここにある |
| [pcb/](pcb/) | 回路図、基板レイアウト、部品表、製造用データ（`main` はまだ空。設計書の草案を [Draft PR #19](https://github.com/e-sp9/omnis-keyboard/pull/19) で検討中） |
| [firmware/](firmware/) | 左右の通常用・検査用ファームウェアのソース、キーマップ、テスト、書き込みと検査の手順 |
| [LICENSE](LICENSE) | ライセンス（CC BY-NC-SA 4.0） |

## 3Dモデルの生成と検査

A案ケースのSTLは `case/a` のPythonコードから生成します。動作を確認した環境は Python 3.15 と [requirements.txt](case/a/requirements.txt) に記載したパッケージの組み合わせです。`python3` で起動するバージョンは環境によって違うので、下の例では Python 3.15 を指定します。検査表やスライス結果の保存先は環境変数 `OMNIS_SCRATCH` で指定できます（未設定なら `~/.cache/omnis-case-a`）。

```sh
cd case/a
python3.15 -m venv .venv
.venv/bin/pip install -r requirements.txt
export OMNIS_SCRATCH="$(mktemp -d /tmp/omnis-case-XXXXXX)"
.venv/bin/python build.py    # stl/ のSTLと build.json を作り直す
.venv/bin/python check.py    # 形、干渉、すき間、印刷のしやすさを検査する
.venv/bin/python render.py   # preview/ の画像を描き直す
```

`check.py` は設計値から外れた項目があると終了コード1で止まります。`estimate.py` が見積もるのは、登録されたSTLをBambuStudioでスライスしたときの印刷時間とフィラメントの量です。macOSの所定の場所にBambuStudio本体やシステムプリセットがないときは、見積もりを省いて終了コード0で終わります。プリンターへの送信はありません。[再生成の手順と試し刷りで確かめる箇所](case/a/README.md)

## ライセンス

このリポジトリの3Dモデル（STL）、ケース生成コード、画像、設計資料は [CC BY-NC-SA 4.0（表示 - 非営利 - 継承 4.0 国際）](https://creativecommons.org/licenses/by-nc-sa/4.0/deed.ja) で公開しています。ライセンスの全文は [LICENSE](LICENSE) にあります。

Copyright (c) 2026 e-sp9

個人での自作、3Dプリント、改変は非営利の範囲で自由です。元のデータや改変したデータは、非営利の範囲で共有できます。改変したデータを共有するときは、同じ CC BY-NC-SA 4.0 で公開してください。共有する際は著作権者を表示し、ライセンスへのリンクを記載してください。改変した場合はその旨も示してください。

製造販売、有償頒布、有償での3Dプリント代行などの商用利用には著作権者の許可が必要です。

[firmware/](firmware/) 配下の Omnis のソースコードには [MIT License](firmware/LICENSE) を適用します。依存ライブラリと無線用バイナリのライセンスは [ファームウェアの説明](firmware/README.md#ライセンス) を参照してください。
