"""用 12 月 2 日串口快照和 500 Hz 已知动作逐点比较改前、改后的生产算法。"""
import csv
import io
import math
import subprocess
import sys

import numpy as np
from scipy.signal import find_peaks

from analyze_dofc_bench_20261202 import ROOT, RAW, align, col, plt, save, serial, setup_plot

TEST = ROOT / "test/encoder_gait"
sys.path.insert(0, str(TEST))
from compare_replay import from_log

BUILD = ROOT / ".pio/bench_turn_replay"
REV = "2fd8a16"
LOG = "serial_rx_20261202_001808_B_8c11.log"


def compile_pair():
    old = BUILD / "headers"
    old.mkdir(parents=True, exist_ok=True)
    for name in ("EncoderDofc.h", "EncoderResearch.h", "EncoderGaitEstimator.h"):
        (old / name).write_bytes(subprocess.check_output(
            ["git", "show", f"{REV}:src/src/{name}"], cwd=ROOT))
    for name, include in (("before", old), ("after", ROOT / "src/src")):
        subprocess.run(["g++", "-std=c++11", "-O2", "-DENCODER_REPLAY_V2", "-DENCODER_REPLAY_BENCH",
                        f"-I{include}", str(TEST / "replay.cpp"), "-o", str(BUILD / f"{name}.exe")], check=True)


def compare(lines):
    data = "\n".join(lines)
    runs = []
    for name in ("before", "after"):
        result = subprocess.run([str(BUILD / f"{name}.exe")], input=data, text=True,
                                capture_output=True, check=True)
        rows = list(csv.DictReader(io.StringIO(result.stdout)))
        runs.append({key: col(rows, key).astype(float) for key in rows[0]})
    return runs


def known_motion():
    # 0.8 Hz，右髋在第九圈谷底停 260 ms，随后摆回；最后在相同姿态真正停止。
    yield "0.5"
    for i in range(8901):
        t = .002 * i
        motion = min(t, 10.625) + max(0, min(t, 17.135) - 10.885)
        angle = 2 * math.pi * .8 * motion
        q = .5 * math.cos(angle)
        v = -math.pi * .8 * math.sin(angle) if t < 10.625 or 10.885 <= t < 17.135 else 0
        us = 1000 + 2000 * i
        yield f"{us} 1 {-q} {-v} {i+1} 1 {us} 1 {q} {v} {i+1} 1 {us} 1"


def main():
    compile_pair()
    raw = serial(LOG)
    t = align(raw)
    recorded = compare(from_log(RAW / LOG, .5, 1))
    synthetic = compare(known_motion())
    ts = (synthetic[0]["us"] - 1000) / 1e6
    reg = (t >= 39) & (t < 62)
    assert np.array_equal(col(raw["GD"], "log_us"), recorded[0]["us"])
    assert all(np.array_equal(recorded[0][key], recorded[1][key])
               for key in ("g_l", "g_r", "control_l", "control_r"))
    for r, s in zip(recorded, synthetic):
        near = np.argmin(abs(t - 47.106))
        stopped = ts >= 17.135
        print("USB: reduced gate samples, gate/tau at 47.11s, final L/R cycles, tau at 66.52s, zero from",
              sum(r["gate"][reg] < 1), r["gate"][near], r["tau"][near],
              r["cycles_l"][-1], r["cycles_r"][-1], r["tau"][np.argmin(abs(t-66.522))],
              t[np.flatnonzero(r["tau"] != 0)[-1]+1])
        print("USB right increments near trough", t[1:][(np.diff(r["cycles_r"]) > 0) & (t[1:] > 57) & (t[1:] < 61)])
        for tag, key in (("M65", "cycles_l"), ("M33", "cycles_r")):
            peaks = t[find_peaks(col(raw[tag], "Pr"), distance=11, prominence=.25)[0]]
            events = t[1:][np.diff(r[key]) > 0]
            matches = np.abs(peaks[:, None] - events).argmin(axis=0)
            assert len(set(matches)) == len(events) and max(abs(events - peaks[matches])) < .23
        print("500 Hz: right count pre/post, first recovered valid, stop peak/integral/zero latency",
              s["cycles_r"][np.searchsorted(ts, 10.62)], s["cycles_r"][np.searchsorted(ts, 11.7)],
              ts[np.flatnonzero((ts > 10.885) & (s["control_r"] > 0))[0]],
              max(abs(s["tau"][stopped])), np.sum(abs(s["tau"][stopped]))*.002,
              ts[np.flatnonzero(stopped & (s["gate"] == 0))[0]]-17.135)
    setup_plot()
    fig, ax = plt.subplots(2, 2, figsize=(12, 6.6), constrained_layout=True)
    for r, s, label, color in zip(recorded, synthetic, ("旧代码回放", "新代码回放"), ("#ab6434", "#006b78")):
        ax[0, 0].plot(t, r["gate"], ".-", label=label, color=color)
        ax[1, 0].plot(t, r["tau"], ".-", color=color)
        ax[0, 1].step(t, r["cycles_r"], where="post", label=label, color=color)
        ax[1, 1].plot(ts-17.135, abs(s["tau"]), label=label, color=color)
    ax[0, 0].plot(t, col(raw["GD"], "gate"), "kx", label="旧固件实测")
    ax[1, 0].plot(t, col(raw["GD"], "cmdL"), "kx")
    for a in ax[:, 0]:
        a.set_xlim(46.85, 47.45)
        a.set_xlabel("距 00:18:00 的时间（s）")
    ax[1, 0].set_ylim(-.55, .45)
    ax[0, 0].set_title("台架快照回放 · 换向时门控何时收小")
    ax[0, 0].set_ylabel("门控 gate")
    ax[1, 0].set_ylabel("左髋命令（N·m）")
    ax[0, 1].set_xlim(57.75, 59.65)
    c = recorded[0]["cycles_r"][np.searchsorted(t, 58.3)]
    ax[0, 1].set_ylim(c-.7, c+1.7)
    ax[0, 1].set_yticks([c, c+1])
    angle = ax[0, 1].twinx()
    angle.plot(t, np.rad2deg(col(raw["M33"], "Pr")), ":", color="#586576")
    angle.set_ylabel("右髋实测角度（°）")
    ax[0, 1].axvspan(58.353, 58.958, color="#d8be6a", alpha=.25, label="实测 GC 无效")
    ax[0, 1].set_title("台架快照回放 · 谷底短停后再摆到正峰")
    ax[0, 1].set_ylabel("右 GC 累计圈数")
    ax[0, 1].set_xlabel("距 00:18:00 的时间（s）")
    ax[1, 1].set_xlim(0, .23)
    ax[1, 1].set_title("500 Hz 已知动作 · 在端点真正停下")
    ax[1, 1].set_ylabel("命令绝对值（N·m）")
    ax[1, 1].set_xlabel("从真停时刻起（s）")
    for a in ax.flat:
        a.grid(alpha=.2)
    for a in ax[0]:
        a.legend(fontsize=8, loc="best")
    save(fig, "05_turn_replay.png")


if __name__ == "__main__":
    main()
