"""draft.md を、はてなブログ(Markdown モード)にそのまま貼れる形にして hatena.md に書く。

使い方: docs/blog で  python3 tools/to_hatena.py
変えるところ:
- いちばん上の # 見出し(記事のタイトル)は消す。はてなではタイトル欄に入れるので
- 見出しを 1 段上げる。はてなの Markdown は # が大見出し(h3)、## が中見出し(h4)
- 最初の見出しの前に目次 [:contents] を入れる
- Advent Calendar のリンクを、はてなのブログカード [URL:embed:cite] にする
- 画像 ![説明](images/xxx.png) を「ここに xxx.png を貼る」の目印と、説明の行にする
- 先頭の <!-- --> のメモは消す
"""
import re

src = open("draft.md", encoding="utf-8").read()

# 先頭のメモ(<!-- ... -->)を消す
src = re.sub(r"\A<!--.*?-->\s*", "", src, flags=re.S)

out = []
title = ""
images = []
contents_done = False
for line in src.splitlines():
    if line.startswith("# "):
        title = line[2:].strip()
        continue
    if line.startswith("#"):
        if not contents_done:
            out.append("[:contents]")
            out.append("")
            contents_done = True
        line = line[1:]
    m = re.match(r"!\[(.*)\]\(images/(.+)\)", line)
    if m:
        caption, name = m.group(1), m.group(2)
        images.append(name)
        out.append(f"【画像 {len(images)}：{name} をアップロードして、この行と置き換える】")
        out.append("")
        out.append(f"<span style=\"font-size: 80%; color: #666\">{caption}</span>")
        continue
    line = line.replace(
        "[マイクロマウス Advent Calendar 2026](https://adventar.org/calendars/13543)",
        "マイクロマウス Advent Calendar 2026",
    )
    out.append(line)

text = "\n".join(out).strip() + "\n"
# この記事は〜 の段落のあとにブログカードを入れる
text = text.replace("の記事です。\n", "の記事です。\n\n[https://adventar.org/calendars/13543:embed:cite]\n", 1)

# 貼るときに要らないメモ(<!-- -->)は入れない。はてなでは HTML のソースに残ってしまうので。
# タイトルと画像の順番は、ここで画面に出す
print("タイトル欄に入れる:", title)
print("画像は、次の順にアップロードする:")
for i, name in enumerate(images, 1):
    print(f"  {i}. images/{name}")

with open("hatena.md", "w", encoding="utf-8") as f:
    f.write(text)
print("hatena.md を書いた。画像", len(images), "枚")
