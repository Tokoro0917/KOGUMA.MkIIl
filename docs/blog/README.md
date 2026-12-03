# ブログの下書き(マイクロマウス Advent Calendar 2026)

- `draft.md`: 本文の下書き。【作者】と書いたところを書き足す
- `images/`: 記事に使う図
  - `cad_*.png`: `hardware/KOGUMA.Mk3.step` から作った CAD の図
  - `log_shortest.png`: `logs/20261018-174500_log.txt`(最短走行 2000)のグラフ
  - `sensor_distance.png`: `Core/Src/WallDistance.c` の実測の表
  - `viewer_*.png`: `tools/viewer.html` に `logs/20261018-174459_maze.txt` と `174500_log.txt` を読み込ませた画面
- `tools/`: 図を作り直すためのスクリプト
  - CAD: `step_mesh.py`(cadquery-ocp で STEP を三角形にして `mesh.json` を書く)→ `cad_render.html`(three.js で描く。`?view=iso|top|drive|bottom`)→ `cad_shot.js`(Playwright で撮る。`python3 -m http.server 8765` で `mesh.json` と `node_modules/three` のあるフォルダを配る)
  - グラフ: `python3 plots.py <ログ> <出力フォルダ>`(matplotlib、IPAGothic)
  - ビューア: `node viewer_shot.js <viewer.html の絶対パス> <出力フォルダ> <迷路> <ログ>`
