"""ブログ用のグラフ: 最短走行の速度・角速度・Duty・電池、センサ値と距離。"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

for f in font_manager.findSystemFonts():
    if "ipag" in f.lower() or "IPAGothic" in f:
        font_manager.fontManager.addfont(f)
plt.rcParams["font.family"] = ["IPAPGothic", "IPAGothic", "sans-serif"]
plt.rcParams["axes.spines.top"] = False
plt.rcParams["axes.spines.right"] = False
plt.rcParams["axes.grid"] = True
plt.rcParams["grid.color"] = "#e6e6e6"
plt.rcParams["font.size"] = 12

LOG = sys.argv[1]
OUT = sys.argv[2]

lines = open(LOG).read().splitlines()
cols = lines[1].split(",")
data = np.array([[float(x) for x in r.split(",")] for r in lines[2:] if r and not r.startswith("#")])
c = {name: data[:, i] for i, name in enumerate(cols)}
t = c["t"]
duty_l = np.abs(c["volt_L"]) / 200 * 100
duty_r = np.abs(c["volt_R"]) / 200 * 100
duty_max = np.maximum(duty_l, duty_r)
sat = duty_max >= 99.5
turn = c["phase"] == 4

# 走り始め〜止まるまでに絞る
moving = np.where(c["v_target"] > 0)[0]
t0 = t[moving[0]] - 0.05
t1 = t[moving[-1]] + 0.15
sel = (t >= t0) & (t <= t1)


def shade(ax, mask, color, label=None):
    first = True
    edges = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    starts = np.where(edges == 1)[0]
    ends = np.where(edges == -1)[0]
    for s, e in zip(starts, ends):
        ax.axvspan(t[s], t[min(e, len(t) - 1)], color=color, alpha=0.18, lw=0,
                   label=label if first else None)
        first = False


fig, axes = plt.subplots(4, 1, figsize=(11, 10), sharex=True,
                         gridspec_kw={"height_ratios": [1.2, 1, 1.1, 0.8]})
ax = axes[0]
shade(ax, turn & sel, "#f39c12", "ターン中")
ax.plot(t[sel], c["v_target"][sel], color="#999", lw=1.2, label="目標")
ax.plot(t[sel], c["v"][sel], color="#1f5fbf", lw=1.4, label="実際")
ax.set_ylabel("速度 [mm/s]")
ax.legend(loc="upper right", ncol=3, frameon=False)

ax = axes[1]
shade(ax, turn & sel, "#f39c12")
ax.plot(t[sel], c["w_target"][sel], color="#999", lw=1.2, label="目標")
ax.plot(t[sel], np.abs(c["w"][sel]), color="#c0392b", lw=1.2, label="実際（左右とも正に）")
ax.set_ylabel("角速度の大きさ\n[deg/s]")
ax.legend(loc="upper right", ncol=2, frameon=False)

ax = axes[2]
shade(ax, sat & sel, "#e74c3c", "Duty が 100% に張り付き")
ax.plot(t[sel], duty_l[sel], color="#2e86c1", lw=1.0, label="左")
ax.plot(t[sel], duty_r[sel], color="#28b463", lw=1.0, label="右")
ax.set_ylim(0, 105)
ax.set_ylabel("Duty [%]")
ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, frameon=False)

ax = axes[3]
ax.plot(t[sel], c["batt"][sel], color="#7d3c98", lw=1.4)
ax.set_ylabel("電池 [V]")
ax.set_xlabel("時間 [s]")
fig.suptitle("最短走行（コーナー 2000mm/s、直線の加速度 20000mm/s²）のログ", fontsize=14)
fig.tight_layout()
fig.savefig(f"{OUT}/log_shortest.png", dpi=150)
print("batt", c["batt"][sel].max(), c["batt"][sel].min(), "sat ratio", sat[sel].mean(),
      "duration", t1 - t0, "vmax", c["v"][sel].max(), "turn sat ratio", (sat & turn)[sel].sum() / max(1, turn[sel].sum()))

# センサ値と距離(WallDistance.c の実測の表)
tables = {
    "FL": ([60, 72, 84, 96, 108, 120, 132, 144, 156, 168, 180, 192, 204],
           [1366, 902, 645, 470, 356, 295, 230, 195, 167, 146, 132, 123, 112]),
    "FR": ([60, 72, 84, 96, 108, 120, 132, 144, 156, 168, 180, 192, 204],
           [1377, 940, 627, 461, 358, 281, 248, 204, 175, 155, 129, 120, 112]),
    "L": ([37, 49, 61, 73, 85, 97, 109, 121, 133], [910, 603, 415, 308, 237, 183, 150, 125, 105]),
    "R": ([37, 49, 61, 73, 85, 97, 109, 121, 133], [780, 522, 356, 262, 201, 160, 131, 110, 93]),
}
fig, axes = plt.subplots(1, 2, figsize=(11, 4.6))
style = {"FL": ("#2e86c1", "o"), "FR": ("#28b463", "s"), "L": ("#2e86c1", "o"), "R": ("#28b463", "s")}
for ax, names, title in ((axes[0], ["L", "R"], "横センサ（機体の中心線から横の壁まで）"),
                          (axes[1], ["FL", "FR"], "前センサ（機体の中心から前の壁まで）")):
    for n in names:
        mm, v = tables[n]
        ax.plot(mm, v, marker=style[n][1], color=style[n][0], lw=1.5, ms=5, label=n)
    ax.axvline(84, color="#888", ls="--", lw=1)
    ax.text(85, ax.get_ylim()[1] * 0.92, "区画中心 84mm", color="#555", fontsize=11)
    ax.set_xlabel("壁までの距離 [mm]")
    ax.set_ylabel("センサ値（AD の値）")
    ax.set_title(title, fontsize=12)
    ax.legend(frameon=False)
fig.tight_layout()
fig.savefig(f"{OUT}/sensor_distance.png", dpi=150)
