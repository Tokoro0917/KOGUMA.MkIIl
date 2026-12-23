# ブログの下書き

| フォルダ | 記事 |
|---|---|
| `docs/blog/`(ここ) | KOGUMA-CHAN.MkⅢ の機体紹介(マイクロマウス Advent Calendar 2026) |
| `docs/blog/carbon-frame/` | カーボンフレーム発注してみた |

`carbon-frame/` も同じ形(`draft.md`、`hatena.md`、`images/`)。`hatena.md` は `carbon-frame` で `python3 ../tools/to_hatena.py` を実行して作る。載せる手順は下と同じで、タイトルは `カーボンフレーム発注してみた`、画像は 5 枚。

## KOGUMA-CHAN.MkⅢ の機体紹介

- `draft.md`: 本文の下書き。【作者】と書いたところを書き足す。直すのはこのファイル
- `hatena.md`: `draft.md` を、はてなブログに貼れる形にしたもの。`python3 tools/to_hatena.py` で作り直す(手で直さない)
- `images/`: 記事に使う図
  - `cad_*.png`: `hardware/KOGUMA.Mk3.step` から作った CAD の図
  - `log_shortest.png`: `logs/20261018-174500_log.txt`(最短走行 2000)のグラフ
  - `sensor_distance.png`: `Core/Src/WallDistance.c` の実測の表
  - `viewer_*.png`: `tools/viewer.html` に `logs/20261018-174459_maze.txt` と `174500_log.txt` を読み込ませた画面
- `tools/`: 図を作り直すためのスクリプト
  - CAD: `step_mesh.py`(cadquery-ocp で STEP を三角形にして `mesh.json` を書く)→ `cad_render.html`(three.js で描く。`?view=iso|top|drive|bottom`)→ `cad_shot.js`(Playwright で撮る。`python3 -m http.server 8765` で `mesh.json` と `node_modules/three` のあるフォルダを配る)
  - グラフ: `python3 plots.py <ログ> <出力フォルダ>`(matplotlib、IPAGothic)
  - はてなブログ用: `python3 tools/to_hatena.py`(`docs/blog` で実行)
  - ビューア: `node viewer_shot.js <viewer.html の絶対パス> <出力フォルダ> <迷路> <ログ>`

## はてなブログに載せる手順

1. `draft.md` の【作者】のところを書き終えたら、`docs/blog` で `python3 tools/to_hatena.py` を実行する。`hatena.md` ができ、タイトルと画像の順番が画面に出る
2. はてなブログの「設定」→「基本設定」→「編集モード」が **Markdown モード** になっていることを確かめる(ほかのモードだと、`#` や表がそのまま文字で出る)
3. 「記事を書く」を開き、タイトル欄に `KOGUMA-CHAN.MkⅢ の機体紹介` を入れる
4. 本文に `hatena.md` の中身を全部貼る
5. 本文の中の【画像 1：…】の行を消して、その場所にカーソルを置き、右の「写真を投稿」から `images/` の画像をアップロードして貼る。【画像 1】から【画像 8】まで、同じようにする
   - 画像は、はてなフォトライフに上がり、本文には `[f:id:…:plain]` という行が入る
6. 【作者：…の写真】のところにも、同じやり方で写真を貼る
7. 「プレビュー」で確かめる。目次(`[:contents]` のところ)、表、Advent Calendar のカードが出ていれば成功
8. Advent Calendar の当日に「公開する」を押し、記事の URL を adventar の自分の日に登録する

はてなの Markdown では、`#` が大見出し、`##` が中見出しになる(記事のタイトルが上にあるので、1 段ずれる)。`hatena.md` はそれに合わせて見出しを 1 段上げてある。
