# 再生成と図の見方

## 比較試作を再現する

このディレクトリが入力です。製品側は同じチェックアウトの [case/a](../README.md) の形状、検査、レンダー関数を読みます。電池箱や端子、線の制御点、ウエイトとベースの基準は、公開試作 `d8025fca17a3c819d5d7bd0ba78c5901b2be338d` の `case/a/bayonet/rock/` から必要な範囲を取り出し、こちらの寸法に合わせました。別ブランチや以前の試作ディレクトリは不要です。

Python 3.15と [requirements.txt](../requirements.txt) の組み合わせを使いました。スライスにはmacOS版BambuStudio 02.09.02.65とBBL標準プリセットが要ります。リポジトリのルートから実行します。作業用の環境と出力はリポジトリの外に置きます。

```sh
export OMNIS_SCRATCH="$(mktemp -d "${TMPDIR%/}/omnis-scratch-shutter.XXXXXXXX")"
uv venv --python 3.15 "$OMNIS_SCRATCH/venv"
export PYTHON="$OMNIS_SCRATCH/venv/bin/python"
uv pip install --python "$PYTHON" -r case/a/requirements.txt
zsh case/a/shutter/replay.sh all
```

`all` は下表の順に進みます。最後の厳格な造形検査で4件の不合格を返すのがこの形状の結果です。実行エラーは別です。途中で止まった場合は同じ作業ディレクトリで、必要な段階だけを `all` の代わりに指定できます。

| 指定 | 入力と出力 |
| --- | --- |
| `geometry` | `make.py` で左右と試験片のSTL 13点、体積とSHA-256の一覧を生成 |
| `slice` | A1 miniの未スライス3MFを生成し、全点を開き直してG-codeを検査。質量、支持、ねじ座を集計 |
| `checks` | 形状、荷重、組み立て、帯、配線、誤差、異常対照を検査。上の2段階が必要 |
| `photos` | Mitsubaで15枚の比較図を生成。STLが必要 |
| `verify` | 同梱版と再生成版の形状、ファイルの指紋、軸位置、全点の造形判定を照合 |

結果は `$OMNIS_SCRATCH/shutter/` に出ます。各スクリプトの標準出力は `log/`、再スライスした3MFは `shutter/slice/部品名/check.3mf`、層別の判定は `shutter/部品名-print.json` に残ります。元の設定ファイルを書き換えず、スライサーは専用の設定ディレクトリで起動します。プリンターには接続しません。

- [build.json](build.json) のSTLのSHA-256を部品名順に連結し、そのSHA-256の先頭12桁を使った指紋は `dbe6f8b91ca5` です。全13点のSTLを再生成し、バイト単位で一致しました。
- [measurements.csv](measurements.csv) に同梱するSTLと未スライス3MFのSHA-256、グラム、秒、層数と不合格の内訳があります。3MFの内部IDや時刻は再生成時に変わるため、形状は頂点、面数、体積、原点、層指定で照合します。再生成時も全点の重量と造形判定は一致し、試験片の外枠だけ予測が1691秒から1695秒に変わりました。
- `controls-*.csv` は正負の線の制御点、`inputs/*-reachable.csv` は配線を比較する共通の箱・枠の試験姿勢です。`inputs/bundle*.npy` は2本の公開ハーネスの中間形状を調べるための数値配列です。接点は `omnis_a.harness` と照合します。これらは解析の入力で、合否の保存値ではありません。最新の箱の可動範囲は別に `contact.py` で計算します。

## 現行版の対照

作業前の `cb372be25ea20f2da1acf6c45d7f9d42b2cc6f1e` を基準にしました。現行の出力先を変えないため、次のようにアーカイブを作業用ディレクトリに展開して検査します。必要なパッケージは上の環境を使えます。

```sh
mkdir -p "$OMNIS_SCRATCH/current"
git archive HEAD case/a | tar -x -C "$OMNIS_SCRATCH/current"
(
  cd "$OMNIS_SCRATCH/current/case/a"
  "$PYTHON" build.py
  "$PYTHON" check.py
  "$PYTHON" -m unittest -v
  "$PYTHON" estimate.py --work "$OMNIS_SCRATCH/standard" --json "$OMNIS_SCRATCH/standard.json"
  "$PYTHON" check.py --rear-gcode "$OMNIS_SCRATCH/standard"
)
```

現行の指紋は `db1e075843dc` です。左右の生成、通常検査、背面の造形線を含む検査、単体テスト42件は合格しました。標準の33種類のスライスは340.81 g、16時間47分59秒です。この値を一枚扉の合格判定には使っていません。

## 図の順番

すべて [views.py](views.py) が [現行の描画関数](../render.py) を使って生成した計算画像です。色付きの指は幅18 mmの楕円体です。通常の外観は黒で統一し、仕組みを説明する図だけ扉や帯の色を変えました。

| 画像 | 左右と上下の順 |
| --- | --- |
| [底面](views/bottom.jpg)、[側面](views/side.jpg)、[着座](views/seat.jpg)、[低い視点](views/low.jpg) | 左列が左機、右列が右機。上が現行、下が今回。各組で同じ倍率、照明、材質。着座と側面は机をZ0に統一 |
| [斜光](views/oblique.jpg) | 左機、右機の順で上が閉、下が全開 |
| [開閉](views/motion.jpg) | 左機、右機の順で上から閉、押す、行きの途中、全開、帰りの途中、閉 |
| [くぼみ](views/finger.jpg) | 左機の閉じ側と全開側。上は指を離した状態、下は押した状態 |
| [極性](views/polarity.jpg) | 左機と右機。底を上に向け、溝を奥に置くと、−が奥、＋が手前 |
| [引き手](views/lift.jpg) | 左機と右機。上から収納、18°、60°、13 mm引き出す、21 mm引き出す、横へ10.25 mmずらす。戻す向きは下から上。途中の持ち替えが成立することを示す図ではありません |
| [挟み込み](views/pinch.jpg) | 左は収納、右は5°起きた例。薄い色は扉の通り道、橙は引き手。重なった部分は橙を優先して表示 |
| [分解](views/exploded.jpg) | 左機と右機。上から底ねじ、足と外枠、扉、受け、電池周辺、ベース本体。位置関係が分かるよう上下を離した図 |
| [断面](views/section.jpg) | 左が閉、右が全開。上は電池の中央、下は帯を通る断面。底側が上 |
| [記号の見切れ](views/tilt.jpg) | 左機、右機。上から正面、30°、50°。斜辺の上から＋を見る |
| [棒の到達](views/probe.jpg) | 左が公称、右が短い箱。短い箱で見つけた方向を固定した断面。公称でも別の向きで被覆に届く |
| [試験片](views/trial.jpg) | 上段は外枠と左扉、下段は受けとねじ座。造形時の向きで各部を拡大 |
