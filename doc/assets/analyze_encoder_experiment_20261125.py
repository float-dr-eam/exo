"""Recover the original serial lines and plot the 2026-11-25 shadow trial."""
from collections import defaultdict
from datetime import datetime, timedelta, timezone
from hashlib import sha256
from pathlib import Path
import json
import re

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RAW = ROOT / "logs"
RECOVERED = RAW / "recovered_20261125"
ASSETS = ROOT / "doc/assets/encoder_experiment_20261125"
TZ = timezone(timedelta(hours=8))
SOURCES = {
    "k0_t": "serial_rx_20261125_205318_B_bfc1.log",
    "k0_n": "serial_rx_20261125_205320_A_d4fd.log",
    "k05_b": "serial_rx_20261125_205436_B_f625.log",
    "k05_a": "serial_rx_20261125_205438_A_5bb5.log",
}
# One-based inclusive physical lines. Last None means end of file.
PARTS = {
    "01_Teensy_K0.log": [("k0_t", 1, None)],
    "02_Nano_K0.log": [("k0_n", 1, None)],
    "03_Teensy_K05_before_reset.log": [
        ("k05_b", 1, 6247), ("k05_a", 23, 3166), ("k05_b", 6248, 6254)],
    "04_Nano_K05_before_reset.log": [("k05_a", 1, 22)],
    "05_Teensy_after_reset.log": [("k05_b", 6255, None)],
    "06_Nano_after_reset.log": [("k05_a", 3167, None)],
}
STAMP = re.compile(r"^(\d{2}):(\d{2}):(\d{2}\.\d{3}) > ")
TAG = re.compile(r"\[(M33|M65|G33|G65|GC33|GC65|GD|MC33|MC65|PE33|PE65|LOOP|T|I2CA|CAN|N|NBLE)\]")
FIELD = re.compile(r"\b(\w+)=([-+]?\d+(?:\.\d+)?)\b")
STEP_US = 50428


def recover():
    source_bytes = {key: (RAW / name).read_bytes() for key, name in SOURCES.items()}
    raw_lines = {key: raw.splitlines(keepends=True) for key, raw in source_bytes.items()}
    assert [len(raw_lines[k]) for k in SOURCES] == [10461, 29, 8052, 3210]
    records = {key: [] for key in SOURCES}
    recovered = {}
    for name, parts in PARTS.items():
        chunks = []
        for key, first, last in parts:
            end = last or len(raw_lines[key])
            records[key].extend(range(first, end + 1))
            chunks.extend(raw_lines[key][first - 1:end])
        data = b"".join(chunks)
        (RECOVERED / name).write_bytes(data)
        recovered[name] = {"lines": len(chunks), "sha256": sha256(data).hexdigest(),
                           "parts": [[SOURCES[key], first, last or len(raw_lines[key])]
                                     for key, first, last in parts]}
    for key, lines in records.items():
        assert sorted(lines) == list(range(1, len(raw_lines[key]) + 1))
    return {"sources": {SOURCES[k]: {"lines": len(raw_lines[k]), "sha256": sha256(v).hexdigest()}
                        for k, v in source_bytes.items()},
            "recovered": recovered}


def parse(name):
    groups = defaultdict(list)
    pending_g = []
    for line in (RECOVERED / name).read_text(encoding="utf-8", errors="replace").splitlines():
        stamp = STAMP.match(line)
        tag = TAG.search(line)
        if not (stamp and tag):
            continue
        h, m, s = (float(v) for v in stamp.groups())
        label = tag.group(1)
        row = {key: float(value) for key, value in FIELD.findall(line[tag.end():])}
        row["host_s"] = 3600*h + 60*m + s
        if label in ("G65", "G33"):
            pending_g.append((label, row))
        elif label == "GD":
            for key, gait in pending_g:
                if abs(gait["host_s"] - row["host_s"]) <= .3:
                    gait["log_us"] = row["log_us"]
                    groups[key].append(gait)
            pending_g.clear()
            groups[label].append(row)
        else:
            groups[label].append(row)
    return groups


def arr(rows, field):
    return np.array([row[field] for row in rows])


def clock_fit(one, two):
    gd = one["GD"] + two["GD"]
    x = arr(gd, "log_us") / 1e6
    y = arr(gd, "host_s")
    # Include full trial, trimming batched Web Serial delivery outliers.
    line = np.polyfit(x, y, 1)
    residual = y - np.polyval(line, x)
    good = np.abs(residual - np.median(residual)) < .065
    return np.polyfit(x[good], y[good], 1).tolist()


def format_host(seconds):
    return (datetime(2026, 11, 25, tzinfo=TZ) + timedelta(seconds=float(seconds))).strftime("%H:%M:%S.%f")[:-3]


def time_of(rows, line):
    return np.polyval(line, arr(rows, "log_us") / 1e6)


def plot_gap(time, values):
    idx = np.flatnonzero(np.diff(time) > .13) + 1
    return np.insert(time, idx, np.nan), np.insert(np.asarray(values, dtype=float), idx, np.nan)


def array_runs(mask):
    change = np.diff(np.r_[False, mask, False].astype(int))
    return list(zip(np.flatnonzero(change == 1), np.flatnonzero(change == -1)))


def initial_inspection(log, line):
    data = log["GD"]
    x = time_of(data, line)
    if np.any(np.diff(x) <= 0):
        raise ValueError("GD MCU timestamps must increase")
    sample_gaps = np.diff(arr(data, "log_us"))
    missing = np.maximum(np.rint(sample_gaps / STEP_US).astype(int) - 1, 0)
    for a,b in array_runs(arr(data, "active") == 1):
        if b-a >= 6:
            print("GD active", format_host(x[a]), format_host(x[b-1]), round(x[b-1]-x[a], 3))
    for key in ("G65", "G33", "GC65", "GC33"):
        if not log[key]:
            continue
        gx = time_of(log[key], line)
        for a,b in array_runs(arr(log[key], "ok") == 1):
            if b-a >= 5:
                print(key, format_host(gx[a]), format_host(gx[b-1]), "span", round(gx[b-1]-gx[a],3))
    active = np.abs(arr(data, "L")) > .00005
    print("GD nongain", len(data), "missing", sum(missing), "max gap", max(sample_gaps),
          "nonzero", np.sum(active), "max", max(abs(arr(data,"L"))))
    if np.any(active):
        print("nonzero first last", format_host(x[np.flatnonzero(active)[0]]), format_host(x[np.flatnonzero(active)[-1]]))
    return {"samples": len(data), "estimated_missing_gd_groups": int(np.sum(missing)),
            "largest_MCU_gap_s": float(max(sample_gaps)/1e6)}



def seconds(hms):
    h, m, s = map(float, hms.split(":"))
    return h * 3600 + m * 60 + s


def select(log, key, fit, start, end):
    return [row for row, stamp in zip(log[key], time_of(log[key], fit))
            if seconds(start) <= stamp < seconds(end)]


def summarize(log, fit, start, end):
    gd = select(log, "GD", fit, start, end)
    result = {"interval": [start, end], "samples": len(gd),
              "GD_ok": int(sum(arr(gd, "ok"))),
              "GD_peak_abs_nm": float(np.max(np.abs(arr(gd, "L")))),
              "GD_left_min_max_nm": [float(v) for v in [min(arr(gd, "L")), max(arr(gd, "L"))]],
              "GD_L_plus_R_max_abs_nm": float(np.max(np.abs(arr(gd, "L") + arr(gd, "R"))))}
    for tag in ("G65", "G33", "GC65", "GC33"):
        rows = select(log, tag, fit, start, end)
        valid = [row for row in rows if row["ok"] == 1]
        spans = []
        for row in valid:
            stamp = row["log_us"]
            if not spans or stamp - spans[-1][-1] > 1.5*STEP_US:
                spans.append([])
            spans[-1].append(stamp)
        result[tag] = {
            "ok": len(valid),
            "max_continuous_s": max(((span[-1]-span[0])/1e6 for span in spans), default=0),
        }
        if tag.startswith("GC"):
            result[tag]["max_cy"] = int(max(arr(rows, "cy")))
        elif valid:
            result[tag]["hz_when_ok"] = sorted(set(float(r["hz"]) for r in valid))
    return result


def gui_stats():
    import csv
    path = ROOT / "Python_GUI/Saved_Data/trial_20261125_205312.csv"
    with path.open(encoding="utf-8-sig", newline="") as file:
        rows = list(csv.DictReader(file))
    t = np.array([float(row["epoch"]) for row in rows])
    gaps = np.diff(t)
    return {
        "samples": len(rows), "span_s": float(t[-1]-t[0]), "rate_hz": float(len(gaps)/(t[-1]-t[0])),
        "first_last": [datetime.fromtimestamp(ts, TZ).isoformat(timespec="milliseconds") for ts in (t[0], t[-1])],
        "max_gap_ms": float(max(gaps)*1000),
        "both_desired_zero": all(float(row[f"Desired Torque ({s})"]) == 0 for row in rows for s in "LR"),
        "marks": sorted(set(row["mark"] for row in rows)),
        "source": {s: dict((value, sum(row[f"Torque Source ({s})"] == value for row in rows))
                         for value in sorted(set(row[f"Torque Source ({s})"] for row in rows))) for s in "LR"},
    }


def setup_plot():
    for path in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf"):
        if Path(path).exists():
            font_manager.fontManager.addfont(path)
            plt.rcParams["font.family"] = font_manager.FontProperties(fname=path).get_name()
            break
    plt.rcParams.update({"axes.unicode_minus": False, "axes.spines.top": False,
                         "axes.spines.right": False, "font.size": 11,
                         "axes.grid": True, "grid.alpha": .2, "axes.axisbelow": True})


LEFT, RIGHT, GD = "#136994", "#ba4a32", "#067568"


def series(ax, log, tag, fit, origin, fields, mask=None, **kwargs):
    rows = log[tag]
    t = time_of(rows, fit) - seconds(origin)
    values = fields(rows)
    if mask is not None:
        values = np.where(mask(rows), values, np.nan)
    ax.plot(*plot_gap(t, values), **kwargs)


def plot_overview(one, two, fit):
    fig, axes = plt.subplots(3, 2, figsize=(13.4, 8.0), sharex="col", layout="constrained")
    fig.suptitle("零输出往返试验　髋角、影子力矩和相位", fontsize=19, fontweight="bold")
    cases = [(one, "20:53:58", "第 1 轮 · K=0", (0, 35), (9.5, 14.8)),
             (two, "20:55:02", "第 2 轮 · K=0.5", (0, 42.8), (11, 15.4))]
    for col, (log, origin, title, xr, turn) in enumerate(cases):
        ax, torque, phase = axes[:, col]
        ax.set_title(title, loc="left", fontweight="bold")
        for side, color, label in [(65, LEFT, "左 65"), (33, RIGHT, "右 33")]:
            series(ax, log, f"M{side}", fit, origin, lambda r: arr(r,"Pr")*180/np.pi,
                   color=color, label=label)
            valid = lambda r: arr(r, "ok") == 1
            series(phase, log, f"G{side}", fit, origin, lambda r: arr(r,"ph")*100/(2*np.pi),
                   valid, color=color, marker=".", markersize=3, linewidth=.8, label=label)
        for field, color, label in [("L", LEFT, "左理论力矩"), ("R", RIGHT, "右理论力矩")]:
            series(torque, log, "GD", fit, origin, lambda r, f=field: arr(r,f),
                   color=color, linewidth=1.1, label=label)
        t = time_of(log["GD"], fit) - seconds(origin)
        enabled = arr(log["GD"], "ok") == 1
        torque.scatter(t[enabled], np.full(enabled.sum(), -.385), s=3.8, color=GD,
                       label="GD 有效")
        for panel in (ax, torque, phase):
            panel.axvspan(*turn, color="#facf73", alpha=.24, lw=0)
            panel.set_xlim(*xr)
        ax.text(np.mean(turn), .94, "折返附近", ha="center", va="top",
                transform=ax.get_xaxis_transform(), color="#784c00", fontsize=9)
        torque.set_ylim(-.41, .40)
        phase.set_ylim(-3, 103)
        phase.set_xlabel(f"距 {origin} 的时间（s）")
    axes[0,0].set_ylabel("段内髋角（°）")
    axes[1,0].set_ylabel("GD 理论力矩（N·m）")
    axes[2,0].set_ylabel("有效 G 相位（% 周期）")
    axes[0,1].legend(loc="upper right", ncol=2)
    axes[1,0].legend(loc="upper right", ncol=1, fontsize=9)
    fig.savefig(ASSETS / "01_walk_gain_comparison.png", dpi=170)
    plt.close(fig)


def plot_dofc(two, fit):
    fig, panels = plt.subplots(3, 2, figsize=(12.8, 7.1), sharex="col", layout="constrained")
    fig.suptitle("K=0.5　折返暂停、恢复与终点静止", fontsize=19, fontweight="bold")
    origin = "20:55:00"
    sections = [((13.35, 18.1), "折返附近", (13.745, 13.896, 14.855, 15.359, 17.275, 17.376)),
                ((28.4, 45), "终点附近", (29.529, 34.622, 35.177))]
    for col, (xr, name, events) in enumerate(sections):
        vel, torque, state = panels[:, col]
        vel.set_title(name, loc="left", fontweight="bold")
        for motor, color, leg in [(65, LEFT,"左"), (33, RIGHT,"右")]:
            series(vel, two, f"M{motor}", fit, origin, lambda r: arr(r,"V"), color=color, label=leg)
        series(torque, two, "GD", fit, origin, lambda r: arr(r,"L"), color=GD, marker=".", markersize=3)
        for idx, (tag, color, kind) in enumerate([("ok", GD, "有效"), ("warm", "#6363a3", "预热完成"),
                                                  ("mem", "#9a632b", "保留历史")]):
            series(state, two, "GD", fit, origin, lambda r, f=tag, j=idx: 1.2*j+.8*arr(r,f),
                   color=color, drawstyle="steps-post", label=kind)
        state.set_yticks([.4, 1.6, 2.8], ["有效", "预热完成", "保留历史"])
        for panel in (vel, torque, state):
            panel.set_xlim(*xr)
            for e in events:
                panel.axvline(e, color="#646a71", linestyle=":", linewidth=.8, alpha=.55)
        state.set_xlabel("20:55:00 后的秒数")
    panels[0,0].set_ylabel("髋部角速度（rad/s）")
    panels[0,0].legend(loc="upper left", ncol=2)
    panels[1,0].set_ylabel("左侧理论力矩（N·m）")
    panels[1,1].set_ylabel("左侧理论力矩（N·m）")
    fig.savefig(ASSETS / "02_turn_and_stop.png", dpi=170)
    plt.close(fig)


def plot_phase(two, fit):
    fig, panels = plt.subplots(2, 2, sharex="col", figsize=(12.2, 6),
                               layout="constrained")
    fig.suptitle("相位估计仍有效，但控制用相位已撤销", fontsize=17, fontweight="bold")
    origin = "20:55:00"
    for col, (motor, color, name, span, cutoff) in enumerate([
        (65, LEFT, "左 65", (7.72, 8.23), 7.996),
        (33, RIGHT, "右 33", (25.36, 25.88), 25.60),
    ]):
        angular_velocity, phase = panels[:,col]
        angular_velocity.set_title(name, loc="left", fontweight="bold")
        series(angular_velocity, two, f"M{motor}", fit, origin, lambda r: arr(r,"V"),
               color=color, linewidth=1.4, marker=".", label="角速度")
        series(phase, two, f"G{motor}", fit, origin, lambda r: arr(r,"ph"),
               lambda r: arr(r,"ok")==1, color=color, marker=".", label="G 估计相位")
        series(phase, two, f"GC{motor}", fit, origin, lambda r: arr(r,"ph"),
               lambda r: arr(r,"ok")==1, color="#248559", marker="o", markersize=3.5,
               linewidth=1.2, label="GC 可用相位")
        for ax in (angular_velocity, phase):
            ax.axvline(cutoff, color="#776186", linestyle=":", label="GC 撤销")
            ax.set_xlim(*span)
        phase.set_ylim(-.08, 1.55)
        angular_velocity.legend(loc="upper right", fontsize=9)
        phase.legend(loc="upper right", fontsize=9)
        phase.set_xlabel("20:55:00 后的秒数")
    panels[0,0].set_ylabel("角速度（rad/s）")
    panels[1,0].set_ylabel("相位（rad）")
    fig.savefig(ASSETS / "03_gait_phase_drop.png", dpi=170)
    plt.close(fig)


def main():
    RECOVERED.mkdir(exist_ok=True)
    ASSETS.mkdir(exist_ok=True)
    manifest = recover()
    (RECOVERED / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
                                             encoding="utf-8")
    one = parse("01_Teensy_K0.log")
    two = parse("03_Teensy_K05_before_reset.log")
    fit = clock_fit(one, two)
    print("Teensy clock relation", fit)
    metrics = {
        "time_mapping_mcu_to_wall": fit,
        "k0_capture": initial_inspection(one, fit),
        "k05_capture_before_reset": initial_inspection(two, fit),
        "k0_walk": summarize(one, fit, "20:53:58", "20:54:31"),
        "k05_all": summarize(two, fit, "20:54:59.72", "20:55:47"),
        "k05_outbound": summarize(two, fit, "20:55:03", "20:55:13"),
        "k05_turn": summarize(two, fit, "20:55:13", "20:55:17.4"),
        "k05_return": summarize(two, fit, "20:55:17.4", "20:55:27.3"),
        "k05_stop": summarize(two, fit, "20:55:34.7", "20:55:44.8"),
        "gui": gui_stats(),
        "recovery": manifest,
    }
    (ASSETS / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    setup_plot()
    plot_overview(one, two, fit)
    plot_dofc(two, fit)
    plot_phase(two, fit)


if __name__ == "__main__":
    main()
