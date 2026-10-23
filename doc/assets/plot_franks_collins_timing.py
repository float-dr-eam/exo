"""Plot the current FranksCollinsHip timing, without changing firmware or SD.

Assumptions: settled, constant-duration gait; a valid positive duration; the
controller has already observed the start crossing. p is idealized as continuous
although Side::_calc_percent_gait currently returns an integer percentage.

At the last spline node, Controller.cpp leaves k=-1. This plot uses the continuous
zero limit there; it does not simulate that undefined out-of-bounds access.
"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


HERE = Path(__file__).resolve().parent
FONT = Path("C:/Windows/Fonts/msyh.ttc")
if FONT.exists():
    font_manager.fontManager.addfont(str(FONT))
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=str(FONT)).get_name()
plt.rcParams.update({"axes.unicode_minus": False, "font.size": 11})

ROWS = [
    [200, 4, 3, 84, 16.4, 26.2, 48.6, 1.6, 81.9, 24.7, 0, 0, 10, 0, 50],
    [200, 1, 1, 84, 16.4, 26.2, 48.6, 1.6, 81.9, 24.7, 0, 0, 10, 0, 50],
    [200, 1.7, 2, 52, 23, 79, 0, 0, 30, 25, 0, 0, 10, 0, 50],
]


def nodes(row):
    _, ext_amp, flex_amp, start, rise, ext_peak, mid, gap, flex_peak, fall, *_ = row
    ext = np.array([ext_peak - rise, ext_peak, mid - gap / 2], dtype=float)
    flex_shifted = np.array([mid + gap / 2, flex_peak, flex_peak + fall], dtype=float)
    flex = flex_shifted - (100 - start)
    return start, ext, flex_shifted, flex, -ext_amp, flex_amp


def spline(x, nd, amplitude):
    """Two zero-slope Hermite pieces, algebraically equal to the source inside."""
    x = np.asarray(x, dtype=float)
    if not nd[0] < nd[1] < nd[2]:
        raise ValueError("Spline nodes must increase strictly")
    result = np.zeros_like(x)
    for lo, hi, y0, y1 in (
        (nd[0], nd[1], 0, amplitude),
        (nd[1], nd[2], amplitude, 0),
    ):
        active = (x >= lo) & (x < hi)
        z = (x[active] - lo) / (hi - lo)
        result[active] = y0 + (y1 - y0) * (3 * z**2 - 2 * z**3)
    return result


def source_interior(x, nd, amplitude):
    """Independent transcription of the actual C++ interior polynomial."""
    y = [0.0, amplitude, 0.0]
    k = 0 if x < nd[1] else 1
    h = nd[k + 1] - nd[k]
    a = (y[k + 1] - y[k]) / h
    b, c = a / h, -a / h
    d = (c - b) / h
    return y[k] + (x - nd[k]) ** 2 * (b + (x - nd[k + 1]) * d)


start, ext_nodes, flex_shifted, flex_nodes, ext_amp, flex_amp = nodes(ROWS[0])
for nd, amplitude in ((ext_nodes, ext_amp), (flex_nodes, flex_amp)):
    sample = np.linspace(nd[0] + 1e-7, nd[2] - 1e-7, 1024)
    from_source = np.array([source_interior(value, nd, amplitude) for value in sample])
    np.testing.assert_allclose(spline(sample, nd, amplitude), from_source, atol=1e-12)

print("Assumption: constant period, after start synchronization; no hardware was driven.")
for i, row in enumerate(ROWS, 1):
    s, ext, fs, fp, ea, fa = nodes(row)
    valid = bool(np.all(np.diff(ext) > 0) and np.all(np.diff(fp) > 0))
    print(f"set {i}: start={s}; extension(q)={ext.tolist()}; flexion(q-unwrapped)={fs.tolist()}; flexion(p)={fp.tolist()}; ordered={valid}")
    if valid:
        print("  extension(p, wrapped)=", np.mod(s + ext, 100).round(4).tolist())
        print("  amplitude(Nm)=", ea, fa)


def broken_phase(x, phase):
    y = phase.copy()
    y[np.r_[False, np.diff(phase) < -50]] = np.nan
    return y


t = np.linspace(-20, 116, 13601)
p = np.mod(t, 100)
q = np.mod(t - start, 100)
extension = spline(q, ext_nodes, ext_amp)
flexion = spline(p, flex_nodes, flex_amp)

blue, orange = "#2166ac", "#d76a16"
red, purple = "#b72438", "#8550a1"
fig, axes = plt.subplots(
    3, 1, figsize=(14, 10.3), sharex=True,
    gridspec_kw={"height_ratios": [1, 1, 1.7], "hspace": 0.15},
)
fig.subplots_adjust(left=0.10, right=0.98, top=0.87, bottom=0.14)
fig.suptitle("FranksCollinsHip：为什么伸髋、屈髋使用不同的相位？", fontsize=20, y=0.98)
fig.text(0.10, 0.925, "第一组 SD 参数：start=84%，伸髋峰值 −4 N·m，屈髋峰值 +3 N·m；第二组只有幅值不同。", fontsize=12)
fig.text(0.10, 0.895, "共同横轴为连续时间（以步态周期 T 归一化）；x=0、100 是连续两次触地，x=−16、84 是 p=84%。", fontsize=11)

for ax in axes:
    ax.set_xlim(-20, 116)
    ax.grid(True, color="#dfe3e8", linewidth=0.7)
    ax.spines[["top", "right"]].set_visible(False)
    for heel in (0, 100):
        ax.axvline(heel, color=red, linestyle="--", linewidth=1.4)
    for shifted_reset in (-16, 84):
        ax.axvline(shifted_reset, color=purple, linestyle=":", linewidth=1.4)

axes[0].plot(t, broken_phase(t, p), color="#455367", linewidth=2.2)
axes[0].set_ylabel("原始相位 p / %")
axes[0].set_ylim(-5, 118)
axes[0].set_yticks([0, 50, 84, 100])
axes[0].text(2, 106, "触地：p 从 100 → 0", color=red, fontsize=11)
axes[0].text(50, 13, "屈髋用 p 计算", color=orange, fontsize=12, weight="bold")
axes[0].scatter([84], [84], s=32, color=purple, zorder=5)
axes[0].annotate("p=84%", xy=(84, 84), xytext=(66, 106),
                 arrowprops={"arrowstyle": "->", "color": purple}, color=purple)

axes[1].plot(t, broken_phase(t, q), color=blue, linewidth=2.2)
axes[1].set_ylabel("偏移相位 q / %")
axes[1].set_ylim(-5, 118)
axes[1].set_yticks([0, 16, 50, 100])
axes[1].scatter([0], [16], s=36, color=blue, zorder=5)
axes[1].annotate("触地时 q≈16%，继续计时", xy=(0, 16), xytext=(7, 6),
                 arrowprops={"arrowstyle": "->", "color": blue}, color=blue)
axes[1].text(12, 98, "伸髋用 q 计算", color=blue, fontsize=12, weight="bold")
axes[1].annotate("p 到 84%：q 重新归零", xy=(84, 1), xytext=(57, 33),
                 arrowprops={"arrowstyle": "->", "color": purple}, color=purple)

axes[2].fill_between(t, extension, 0, color=blue, alpha=0.17)
axes[2].fill_between(t, flexion, 0, color=orange, alpha=0.17)
axes[2].plot(t, extension, color=blue, linewidth=2.4, label="伸髋：spline(q)，负方向")
axes[2].plot(t, flexion, color=orange, linewidth=2.4, label="屈髋：spline(p)，正方向")
axes[2].axhline(0, color="#68717b", linewidth=0.9)
axes[2].set_ylim(-5.1, 4.7)
axes[2].set_ylabel("前馈目标力矩 / N·m")
axes[2].set_xlabel("连续时间 x = 100 × t / T （百分比点；当前周期原始 p=x，0≤x<100）", labelpad=12)
axes[2].set_xticks([-16, 0, 20, 40, 60, 84, 100, 116])
axes[2].legend(loc="upper left", frameon=False, fontsize=10)

points = [(-6.2, 0, "开始\np=93.8%", (-29, -47)),
          (10.2, -4, "伸髋峰值\np=10.2%", (12, 14)),
          (31.8, 0, "结束\n31.8%", (-49, -47)),
          (33.4, 0, "开始\n33.4%", (10, 30)),
          (65.9, 3, "屈髋峰值\np=65.9%", (-35, 23)),
          (90.6, 0, "结束\n90.6%", (-17, -48)),
          (93.8, 0, "下一次伸髋开始\n93.8%", (22, 32))]
for x, y, label, offset in points:
    color = blue if x in (-6.2, 10.2, 31.8, 93.8) else orange
    axes[2].scatter([x], [y], s=24, color=color, zorder=5)
    axes[2].annotate(label, xy=(x, y), xytext=offset, textcoords="offset points",
                     fontsize=9, color=color,
                     arrowprops={"arrowstyle": "-", "color": color, "lw": 0.8})

ext_at_heel = float(spline(np.array([16.0]), ext_nodes, ext_amp)[0])
flex_at_reset = float(spline(np.array([84.0]), flex_nodes, flex_amp)[0])
axes[2].annotate("伸髋跨触地，q 不归零", xy=(0, ext_at_heel), xytext=(-17, -3.0),
                 fontsize=10, color=blue,
                 arrowprops={"arrowstyle": "->", "color": blue})
axes[2].annotate("q 归零时，屈髋仍继续", xy=(84, flex_at_reset), xytext=(66, 2.0),
                 fontsize=10, color=orange,
                 arrowprops={"arrowstyle": "->", "color": orange})

fig.text(0.10, 0.065, "本组屈髋节点换算：p = u − (100−84) = u−16；u 为从某次 p=84% 起连续展开的设计位置。", fontsize=11)
fig.text(0.10, 0.038, "图为稳定周期下的数学示意，不是实机数据；样条末端取连续零值，原函数在恰好等于 node3 时有越界缺陷。", fontsize=10, color="#6f4c2c")

stem = HERE / "2026-10-22_FranksCollinsHip_时序图"
fig.savefig(stem.with_suffix(".png"), dpi=175, facecolor="white")
fig.savefig(stem.with_suffix(".svg"), facecolor="white")
plt.close(fig)
print("extension at p=0:", ext_at_heel)
print("flexion at p=84:", flex_at_reset)
print("PNG:", stem.with_suffix(".png"))
