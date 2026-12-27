"""12 月 17 日双髋角度频谱、离线 GC 回放与合成对照。只读取串口日志。"""
import io
import json
import subprocess
import sys

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.signal import find_peaks

from analyze_dofc_evening_20261215 import (
    BLUE, FILES, GREEN, INPUT, ORANGE, RED, ROOT, WINDOWS, combine, plt, sec,
    serial, setup_plot, stamp,
)

OUT = ROOT / "doc/assets/gc_angle_20261217"
EXE = ROOT / ".pio" / ("gc_20261217.exe" if sys.platform == "win32" else "gc_20261217")
BENCH = "serial_rx_20261202_001808_B_8c11.log"
NAMES = ("old", "angle", "no_sign", "peak_clock", "single", "strong", "asymmetric", "board")
SIDES = {"65": "左", "33": "右"}
TAU = 2*np.pi
GRAY = "#586979"


def build():
    EXE.parent.mkdir(exist_ok=True)
    subprocess.run(["g++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-O2",
                    "-I", "src/src", "test/angle_phase/replay.cpp", "-o", str(EXE)],
                   cwd=ROOT, check=True)


def inputs(d, side):
    # 实验外部传动比按 1 处理，Pr 和 V 已按左右髋方向修正。用日志中能看到的许可条件。
    m, n = "M"+side, "M"+("33" if side == "65" else "65")
    allowed = d["link"] == 1
    for tag in ("M65", "M33"):
        allowed &= (d[tag+"en"] == 1) & (d[tag+"st"] == 2)
    return np.column_stack((d["log_us"], d[m+"seq"], d[m+"ep"], d[m+"rx_us"],
                            (d[m+"valid"] == 1) & (d[m+"pv"] == 1), allowed,
                            d[m+"Pr"], d[m+"V"], d[n+"ep"], d[n+"rx_us"],
                            (d[n+"valid"] == 1) & (d[n+"pv"] == 1), d[n+"Pr"]))


def replay(mat, diagnostic=False):
    buf = io.StringIO()
    np.savetxt(buf, mat, fmt=["%d"]*6 + ["%.8f"]*2 + ["%d"]*3 + ["%.8f"])
    p = subprocess.run([str(EXE)], input=buf.getvalue(), text=True, capture_output=True, check=True)
    # 每组输出依次为有效性、相位 rad、频率 Hz、累计计数。整份日志从第一行开始推进。
    rows = np.loadtxt(io.StringIO(p.stdout))
    data = rows[:, :-1].reshape(len(mat), len(NAMES)-1, 4)
    return (data, rows[:, -1].astype(int)) if diagnostic else data


def spectrum(t, y):
    assert np.all(np.diff(t) > 0) and len(t) <= 8192
    grid = np.linspace(t[0], t[-1], len(t))
    z = np.interp(grid, t, y)
    win = np.hanning(len(z))
    signal = (z-np.average(z, weights=win))*win
    freq = np.fft.rfftfreq(8192, grid[1]-grid[0])
    power = abs(np.fft.rfft(signal, n=8192))**2
    power[0] = 0
    power[-1] /= 2
    return freq, power/power.sum()


def fft_windows(i, d):
    a, _, c, length = WINDOWS[i]
    result = []
    for start in [a, c]:
        k = (d["host"] >= sec(start)) & (d["host"] < sec(start)+length)
        t = d["log_us"][k]*1e-6
        f, p = spectrum(t, (d["M65Pr"]-d["M33Pr"])[k])
        f0 = f[p.argmax()]
        row = dict(start=start, duration=length, samples=len(t), rate=(len(t)-1)/np.ptp(t),
                   max_gap_ms=1000*np.diff(t).max(), fundamental=f0)
        for s in SIDES:
            t = d["M"+s+"rx_us"][k]*1e-6
            assert np.ptp(d["M"+s+"ep"][k]) == 0 and inputs(d, s)[k, 4:6].all()
            for name in ("Pr", "V"):
                f, p = spectrum(t, d["M"+s+name][k])
                row[s+name] = dict(peak_hz=f[p.argmax()],
                                   harmonic_pct=[100*p[abs(f-j*f0) <= .10].sum() for j in range(1, 5)],
                                   above_2hz_pct=100*p[f >= 2].sum())
        result.append(row)
    return result


def reference(q, t, k, sigma=1.6):
    # 只给评分使用。双向平滑和下一峰均不能传入在线估计器。
    peaks = find_peaks(gaussian_filter1d(q, sigma), distance=15, prominence=.16)[0]
    peaks = peaks[k[peaks]]
    ref = np.full(len(q), np.nan)
    if len(peaks) > 1:
        ref = np.interp(t, t[peaks], np.arange(len(peaks)), left=np.nan, right=np.nan)
        ref[peaks[-1]] = np.nan
    return peaks, ref


def match(t, peaks, events):
    # 只给有前一峰的终点计分。一个正峰最多配一次，超出当地周期的 35% 独立列出。
    ids, delays, rejected = [], [], []
    for e in events:
        j = int(np.argmin(abs(t[peaks]-t[e])))
        delta = t[e]-t[peaks[j]]
        if j == 0 or j in ids or abs(delta) > .35*(t[peaks[j]]-t[peaks[j-1]]):
            rejected.append(int(e))
        else:
            ids.append(j)
            delays.append(1000*delta)
    return dict(matched=len(ids), extra=len(rejected), missed=sorted(set(range(1, len(peaks)))-set(ids)),
                delay_ms=delays)


def error_pct(phase, ref):
    return abs((phase/TAU-ref+.5) % 1-.5)*100


def score(t, k, peaks, ref, r):
    ok, ph, _, cy = r.T
    ok = ok > 0
    delta = np.diff(cy, prepend=cy[0])
    assert delta[k].max() <= 1
    events = np.flatnonzero(k & (delta > 0))
    adjacent = k & ok & np.roll(ok, 1)
    change = np.diff(ph, prepend=ph[0])
    wraps = np.flatnonzero(adjacent & (change < -np.pi))
    m = dict(samples=k.sum(), valid=(ok & k).sum(), valid_pct=100*ok[k].mean(),
             events=len(events), backwards=(adjacent & (change < -1e-5) & (change >= -np.pi)).sum(),
             gaps=np.flatnonzero(k & ~ok & np.roll(ok, 1)).tolist())
    if len(peaks) > 1:
        err = error_pct(ph, ref)
        u = np.isfinite(ref)
        good = ok & u
        m.update(cycles=len(peaks)-1, scoring_samples=u.sum(), scored=good.sum(),
                 sum_error=err[good].sum(), within10=(good & (err <= 10)).sum(),
                 mae=err[good].mean() if good.any() else None,
                 p95=np.percentile(err[good], 95) if good.any() else None,
                 usable_pct=100*(good & (err <= 10)).sum()/u.sum(),
                 event_match=match(t, peaks, events), wrap_match=match(t, peaks, wraps))
    return m


def analyze(i, d, s):
    if i in WINDOWS:
        a, b = WINDOWS[i][:2]
    elif i == 2:
        a, b = "21:00:59", "21:01:55"
    else:
        a, b = "00:18:39", "00:19:02"
    h = d["host"]
    k = (h >= sec(a)) & (h < sec(b))
    mat = inputs(d, s)
    t, q = mat[:, 3]*1e-6, mat[:, 6]
    assert np.all(np.diff(t[k]) > 0) and mat[k, 4:6].all() and not np.ptp(mat[k, 2])
    data, reason = replay(mat, diagnostic=True)
    signed = mat.copy()
    signed[:, 7] = np.sign(mat[:, 7])
    assert np.array_equal(data[:, 1], replay(signed)[:, 1])
    predictions = dict(zip(NAMES[:-1], data.transpose(1, 0, 2)))
    gc = "GC"+s
    predictions["board"] = np.column_stack((d[gc+"ok"], d[gc+"ph"], d["G"+s+"hz"], d[gc+"cy"]))
    peaks, ref = reference(q, t, k)
    m = dict(start=a, end=b, peaks=[stamp(x) for x in h[peaks]], rate=(k.sum()-1)/np.ptp(t[k]),
             peak_counts=[len(reference(q, t, k, sigma)[0]) for sigma in (1, 1.6, 2.4)])
    for name, r in predictions.items():
        m[name] = score(t, k, peaks, ref, r)
        if name == "angle":
            labels = ["reset", "quiet", "single_timeout", "retreat", "overrun", "bad_peak",
                      "bad_travel", "late_peak"]
            m[name]["reasons"] = [labels[reason[x]] for x in m[name]["gaps"]]
        m[name]["gaps"] = [stamp(h[x]) for x in m[name]["gaps"]]
    new = predictions["angle"]
    assert m["angle"]["backwards"] == 0
    if i in WINDOWS:
        old = predictions["old"]
        smooth = gaussian_filter1d(q, 1.6)
        bottom = np.array([a+np.argmin(smooth[a:b]) for a, b in zip(peaks, peaks[1:])])
        m["trough_pct"] = (100*(ref[bottom] % 1)).tolist()
        for name in ("angle", "asymmetric"):
            r = predictions[name][bottom]
            m[name]["at_trough_pct"] = (100*r[r[:, 0] > 0, 1]/TAU).tolist()
        shared = (new[:, 0] > 0) & (old[:, 0] > 0) & np.isfinite(ref)
        m["common"] = dict(n=shared.sum(), old=error_pct(old[:, 1], ref)[shared].sum(),
                           angle=error_pct(new[:, 1], ref)[shared].sum())
        m["angle"]["frequency_hz"] = []
        for start in (a, WINDOWS[i][2]):
            u = (h >= sec(start)) & (h < sec(start)+WINDOWS[i][3]) & (new[:, 0] > 0)
            m["angle"]["frequency_hz"].append(np.median(new[u, 2]))
        # 窗口结束后才确认的最后一个正峰，另计，不加入主表。
        later = (h >= sec(b)) & (t <= t[peaks[-1]]+.35*(t[peaks[-1]]-t[peaks[-2]]))
        m["angle"]["late"] = [stamp(x) for x in h[later & (np.diff(new[:, 3], prepend=0) > 0)]]
    return m, (h, k, peaks, ref, predictions)


def stop_sweep(fs):
    # 在一圈内均匀选 12 个停止时刻，比较本侧停住时对侧是否继续摆动。
    t = np.arange(0, 13, 1/fs)
    rx = np.rint(t*1e6)+10000
    q = .25*np.cos(np.pi*t)
    one = np.ones(len(t))
    mat = np.column_stack((rx, np.arange(len(t))+1, one, rx, one, one, q, np.gradient(q, t),
                           one, rx, one, -q))
    result = {"one_ms": [], "both_ms": []}
    for j in range(12):
        cut = np.searchsorted(t, 8+j/6)
        for mode in result:
            test = mat.copy()
            test[cut:, 6] = q[cut]
            test[cut:, 7] = 0
            if mode == "both_ms":
                test[cut:, 11] = -q[cut]
            r = replay(test)[:, 1]
            off = cut+np.flatnonzero(r[cut:, 0] == 0)[0]
            assert r[cut-1, 0] and not r[off:, 0].any() and not np.ptp(r[cut:, 3])
            result[mode].append((t[off]-t[cut])*1000)
    return result


def aggregate(rows):
    scores = {}
    scores["trough_p05_median_p95"] = np.percentile(
        np.concatenate([r["trough_pct"] for r in rows]), [5, 50, 95]).tolist()
    for name in NAMES:
        z = [r[name] for r in rows]
        def total(key):
            return sum(r[key] for r in z)
        scores[name] = dict(valid_pct=100*total("valid")/total("samples"),
                            samples=total("samples"), valid=total("valid"),
                            mae=total("sum_error")/total("scored"),
                            usable_pct=100*total("within10")/total("scoring_samples"),
                            usable=total("within10"), scored=total("scoring_samples"),
                            events=total("events"), gaps=sum(len(r["gaps"]) for r in z),
                            cycles=total("cycles"))
        for key in ("event_match", "wrap_match"):
            times = np.concatenate([r[key]["delay_ms"] for r in z])
            scores[name][key] = dict(n=len(times), extra=sum(r[key]["extra"] for r in z),
                                     ms_p05_median_p95=np.percentile(times, [5, 50, 95]).tolist())
    common = {f: sum(r["common"][f] for r in rows) for f in ("n", "old", "angle")}
    scores["common"] = {key: common[key]/common["n"] for key in ("old", "angle")}
    scores["common"]["n"] = common["n"]
    return scores


def synthetic(fs, bend):
    # 已知真相位，频率和摆幅连续增减。三次谐波让速度在一圈内多次减速。
    t = np.arange(0, 40, 1/fs)
    ramp = np.interp(t, [0, 6, 18, 22, 34, 39], [0, 0, 1, 1, 0, 0])
    f = .5+.4*ramp
    phi = TAU*np.r_[0, np.cumsum(.5*(f[1:]+f[:-1])/fs)]
    q = .1+(.18+.18*ramp)*np.cos(phi+bend*np.sin(3*phi))
    v = np.gradient(q, t)
    rx = np.rint(t*1e6)+10000
    one = np.ones(len(rx))
    mat = np.column_stack((rx, np.arange(len(rx))+1, one, rx, one, one, q, v,
                           one, rx, one, .2-q))
    results = replay(mat)
    stats = {}
    for name, r in zip(NAMES[:-1], results.transpose(1, 0, 2)):
        k = (t >= 6) & (r[:, 0] > 0)
        err = error_pct(r[:, 1], phi/TAU)
        stats[name] = dict(valid_pct=100*k.sum()/(t >= 6).sum(),
                           mae=err[k].mean() if k.any() else None,
                           p95=np.percentile(err[k], 95) if k.any() else None,
                           within10_pct=100*(k & (err <= 10)).sum()/(t >= 6).sum())
    # 同一时刻分别停住一侧和双侧。撤销相位后，同侧一直不动就不能重新计数。
    cut = np.searchsorted(t, 10.25)
    assert results[cut-1, 1, 0] == 1
    for both in (True, False):
        test = mat[:np.searchsorted(t, 13)].copy()
        test[cut:, 6] = q[cut]
        test[cut:, 7] = 0
        if both:
            test[cut:, 11] = test[cut, 11]
        r = replay(test)[:, 1]
        off = cut+np.flatnonzero(r[cut:, 0] == 0)[0]
        assert not r[off:, 0].any() and not np.ptp(r[cut:, 3])
        stats["stop_both_ms" if both else "stop_one_ms"] = 1000*(t[off]-t[cut])
        assert stats["stop_both_ms" if both else "stop_one_ms"] <= (200 if both else 450)+1000/fs
    for idx, value in [(2, 2), (4, 0), (5, 0), (0, rx[cut]+100001), (1, 1)]:
        test = mat[:cut+1].copy()
        test[-1, idx] = value
        assert replay(test)[-1, 1, 0] == 0
    # 原样重复一次不前进；丢失超过 100 ms 的数据后重新捕获。
    assert np.array_equal(replay(mat[list(range(cut))+[cut-1]])[-1, 1], results[cut-1, 1])
    assert replay(mat[list(range(cut))+[cut+int(fs*.15)]])[-1, 1, 0] == 0
    return stats, (t, f, phi, results)


def run():
    build()
    logs = {j: combine(serial("serial_rx_20261215_"+FILES[j-1][0]+".log")) for j in (1, 2, 3)}
    logs[4] = combine(serial(BENCH))
    fft = {j: fft_windows(j, logs[j]) for j in WINDOWS}
    summary = dict(files=INPUT, fft=fft, segments={}, synthetic={})
    traces = {}
    for i, d in logs.items():
        for s in SIDES:
            m, traces[i, s] = analyze(i, d, s)
            summary["segments"][str(i)+"_"+s] = m
    walk = [summary["segments"][str(i)+"_"+s] for i in WINDOWS for s in SIDES]
    summary["walking"] = aggregate(walk)
    for fs in (19.83, 500):
        for bend in (0, .26):
            summary["synthetic"][f"{fs}_{bend}"], ramp_data = synthetic(fs, bend)
        summary["synthetic"][f"stops_{fs}"] = stop_sweep(fs)
    return summary, logs, traces, ramp_data


def convert(x):
    if isinstance(x, np.generic):
        return x.item()
    raise TypeError(type(x))


def save(fig, name):
    fig.savefig(OUT/name, dpi=160, bbox_inches="tight", pad_inches=.17, facecolor="white")
    plt.close(fig)


def plot_fft(summary, d):
    row = summary["fft"][3][0]
    k = (d["host"] >= sec(row["start"])) & (d["host"] < sec(row["start"])+row["duration"])
    t = d["M65rx_us"][k]*1e-6
    t -= t[0]
    f0 = row["fundamental"]
    fig, ax = plt.subplots(2, 2, figsize=(12.4, 6.5), layout="constrained")
    fig.suptitle("同一只髋、同一段慢走，角速度里有更多快变化", fontsize=18, weight="bold")
    for j, (tag, label, colour) in enumerate([("Pr", "相对角度 (°)", BLUE), ("V", "角速度 (rad/s)", RED)]):
        y = d["M65"+tag][k]
        if j == 0:
            y = np.degrees(y)
        X = np.column_stack([np.ones(len(t)), np.sin(TAU*f0*t), np.cos(TAU*f0*t)])
        fit = X @ np.linalg.lstsq(X, y, rcond=None)[0]
        a = ax[0, j]
        a.plot(t, y, ".-", lw=1.7, ms=4, color=colour, label="电机反馈")
        a.plot(t, fit, "--", color=GRAY, lw=2, label="只保留基频的拟合")
        a.set(xlim=(3, 10), ylabel=label, xlabel="距 21:03:31 的时间 (s)")
        a.legend(loc="upper center", ncol=2, fontsize=10)
        a.margins(y=.24)
        f, p = spectrum(t, y)
        a = ax[1, j]
        a.axvspan(f0-.10, f0+.10, color="#f0d08e", alpha=.42)
        a.fill_between(f, 0, p/(f[1]-f[0]), color=colour, alpha=.18)
        a.plot(f, p/(f[1]-f[0]), color=colour, lw=1.8)
        for n in range(1, 4):
            a.axvline(f0*n, ls=":", color=GRAY, lw=1)
            a.text(f0*n+.03, .91, ["基频", "2 倍", "3 倍"][n-1], transform=a.get_xaxis_transform(),
                   va="top", fontsize=10)
        a.set(xlim=(0, 4), ylim=(0, 12), xlabel="频率 (Hz)", ylabel="归一化谱密度 (1/Hz)")
        a.text(.96, .72, "基频附近占比\n%.1f%%" % row["65"+tag]["harmonic_pct"][0],
               ha="right", transform=a.transAxes, weight="bold", fontsize=14, color=colour)
    save(fig, "01_spectrum.png")


def plot_cycles(summary, logs, traces):
    # 按离线正峰对齐，比较相同进度下的位置和速度。每一圈单独去中心、除半幅。
    grid = np.linspace(0, 1, 101)
    curves = []
    for i in WINDOWS:
        for side in SIDES:
            _, _, peaks, _, _ = traces[i, side]
            t, q, v = inputs(logs[i], side)[:, [3, 6, 7]].T
            t = t*1e-6
            for a, b in zip(peaks, peaks[1:]):
                z = slice(a, b+1)
                T = t[b]-t[a]
                A = np.ptp(q[z])/2
                u = (t[z]-t[a])/T
                curves.append([np.interp(grid, u, (q[z]-q[z].min())/A-1),
                               np.interp(grid, u, v[z]*T/(TAU*A))])
    trough = summary["walking"]["trough_p05_median_p95"][1]
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.2), layout="constrained")
    fig.suptitle(f"{len(curves)} 个单髋周期对齐后，角度最低点比余弦波来得晚", fontsize=17, weight="bold")
    for j, (c, theory, label) in enumerate([(BLUE, np.cos(TAU*grid), "角度 / 半幅"),
                                           (RED, -np.sin(TAU*grid), "角速度 / 理论峰速")]):
        a = ax[j]
        low, middle, high = np.percentile(np.asarray(curves)[:, j], [10, 50, 90], axis=0)
        a.fill_between(100*grid, low, high, color=c, alpha=.16, label="10%～90%")
        a.plot(100*grid, middle, color=c, lw=2.3, label="实测中位数")
        a.plot(100*grid, theory, "--", color=GRAY, lw=1.7, label="理想曲线")
        a.axvline(trough, color=ORANGE, lw=1.5, ls=":")
        a.set(xlim=(0, 100), xlabel="从正峰到下一正峰的时间进度 (%)", ylabel=label)
        a.margins(y=.23)
        a.legend(loc="upper center", ncol=3, fontsize=9)
    ax[0].text(trough+1, .51, f"谷底中位数 {trough:.1f}%", color="#985711", fontsize=10)
    save(fig, "05_cycles.png")


def phase_line(a, x, phase, mask, colour, label, **kwargs):
    # 缺失处留白，100% 跨回 0% 时断开折线，避免产生一根假回退线。
    y = np.where(mask, phase*100, np.nan)
    cut = np.flatnonzero(abs(np.diff(y)) > 50)+1
    a.plot(np.insert(x, cut, np.nan), np.insert(y, cut, np.nan), color=colour, label=label, **kwargs)
    a.set(ylim=(-5, 105), yticks=[0, 25, 50, 75, 100], ylabel="相位 (%)")


def plot_detail(d, trace):
    h, _, peaks, ref, pred = trace
    k = (h >= sec("21:04:12.500")) & (h < sec("21:04:16.500"))
    x = (d["M65rx_us"]-d["M65rx_us"][k][0])*1e-6
    focus = [np.argmin(abs(h-sec(when))) for when in ("21:04:13.574", "21:04:13.624")]
    fig, ax = plt.subplots(4, 1, figsize=(12, 8.3), sharex=True, layout="constrained")
    fig.suptitle("第三轮左髋同一处减速，旧 GC 中断，新 GC 继续推进", weight="bold", fontsize=18)
    for a in ax:
        a.axvspan(x[focus[0]]-.03, x[focus[1]]+.03, color="#fae1a5", alpha=.77)
        a.set_xlim(0, x[k][-1])
        for p in peaks[k[peaks]]:
            a.axvline(x[p], color=GRAY, ls=":", lw=1)
    ax[0].plot(x[k], np.degrees(d["M65Pr"][k]), ".-", color=BLUE)
    ax[0].scatter(x[peaks], np.degrees(d["M65Pr"][peaks]), marker="v", color=GRAY, label="离线参考正峰")
    ax[0].set(ylabel="角度 (°)")
    ax[1].plot(x[k], d["M65V"][k], ".-", color=RED, label="电机角速度")
    ax[1].plot(x[k], d["G65vf"][k], lw=1.6, color=GRAY, label="旧 G 滤波速度")
    ax[1].set(ylabel="角速度 (rad/s)")
    phase_line(ax[2], x[k], d["G65ph"][k]/TAU, d["G65ok"][k] > 0, GRAY, "板上 G", lw=1.2, ls="--")
    for a, key, colour, lbl in [(ax[2], "board", RED, "板上旧 GC"), (ax[3], "angle", GREEN, "回放新 GC")]:
        r = pred[key][k]
        phase_line(a, x[k], r[:, 1]/TAU, r[:, 0] > 0, colour, lbl, lw=2.2, marker=".", ms=5)
    phase_line(ax[3], x[k], ref[k] % 1, np.isfinite(ref[k]), GRAY, "相邻正峰间线性进度", lw=1.5, ls="--")
    ax[2].text(x[focus[1]]+.07, 73, "旧 GC 失效，红线中断", color=RED, fontsize=11)
    before, after = 100*pred["angle"][focus, 1]/TAU
    ax[3].text(x[focus[1]]+.07, 73, f"{before:.1f}% → {after:.1f}%", color=GREEN, fontsize=11)
    for a in ax:
        a.legend(loc="center left", bbox_to_anchor=(1, .5), fontsize=10, frameon=False)
    ax[3].set_xlabel("从 "+stamp(h[k][0])+" 起的反馈时间 (s)    ·    竖虚线为正峰")
    save(fig, "02_phase.png")


def plot_walk(su, d, traces):
    fig, ax = plt.subplots(3, 1, figsize=(12, 7.7), height_ratios=[1, .95, 1.15], layout="constrained")
    fig.suptitle("快慢切换时，估计频率跟着变，计数仍有漏记", weight="bold", fontsize=18)
    for s, c in zip(SIDES, (BLUE, ORANGE)):
        h, k, peaks, ref, predictions = traces[1, s]
        r = predictions["angle"]
        t = (d["log_us"]-d["log_us"][k][0])*1e-6
        ax[0].plot(t[k], np.where(r[k, 0] > 0, r[k, 2], np.nan), color=c, lw=1.9, label=SIDES[s]+"髋估计")
        idx = np.where((np.diff(r[:, 3], prepend=0) > 0) & k)[0]
        y = 1 if s == "65" else 0
        ax[1].scatter(t[peaks[1:]], np.full(len(peaks)-1, y+.17), color=GRAY, marker="|", s=94,
                      label="参考周期终点" if y else None)
        ax[1].scatter(t[idx], np.full(len(idx), y-.09), color=GREEN, s=15,
                      label="新 GC 计数时刻" if y else None)
        miss = su["segments"]["1_"+s]["angle"]["event_match"]["missed"]
        ax[1].scatter(t[peaks[miss]], np.full(len(miss), y+.17), color=RED, marker="x", lw=1.6,
                      label="窗内未配对" if y else None)
    for a in ax[:2]:
        a.set_xlim(-1, 92)
        a.axvspan(0, 32, color=BLUE, alpha=.055)
        a.axvspan(49, 81, color=GREEN, alpha=.07)
    ax[0].set(ylabel="单髋周期频率 (Hz)", ylim=(.45, .83))
    ax[0].text(16, .77, "慢段", ha="center", color=BLUE)
    ax[0].text(65, .77, "快段", ha="center", color=GREEN)
    ax[0].legend(loc="lower right", ncol=2)
    ax[1].set(ylim=(-.4, 1.98), yticks=[0, 1], yticklabels=["右髋", "左髋"],
              xlabel="第一轮，距 20:56:59 的时间 (s)")
    ax[1].legend(loc="upper center", ncol=3, fontsize=10)
    names = ["旧 GC 回放", "仅本侧判停", "仅峰间计时校正", "去掉速度符号", "新 GC"]
    stats = [su["walking"][j] for j in ("old", "single", "peak_clock", "no_sign", "angle")]
    for ofs, key, col, label in [(-.17, "valid_pct", "#91b7ce", "有效占比"),
                                 (.17, "usable_pct", GREEN, "有效且误差 ≤ 10% 周期")]:
        values = [z[key] for z in stats]
        bars = ax[2].bar(np.arange(len(names))+ofs, values, width=.33, color=col, label=label)
        ax[2].bar_label(bars, fmt="%.1f", padding=2, fontsize=10)
    ax[2].set(xticks=np.arange(len(names)), xticklabels=names, ylabel="两轮合计 (%)", ylim=(0, 119))
    ax[2].legend(loc="upper left", fontsize=10)
    save(fig, "03_walk.png")


def plot_stops(traces, logs, synthetic_data):
    fig, ax = plt.subplots(2, 2, figsize=(12.5, 6.1), layout="constrained", sharex="col")
    fig.suptitle("两侧都出现平台时，仍可能把换向当成停步", weight="bold", fontsize=18)
    h, _, _, ref, p = traces[1, "65"]
    d = logs[1]
    index = np.argmin(abs(h-sec("20:57:18.042")))
    x = (d["log_us"]-d["log_us"][index])*1e-6
    k = (x >= -1.4) & (x < 2.4)
    for s, c in zip(SIDES, (BLUE, ORANGE)):
        ax[0, 0].plot(x[k], np.degrees(d["M"+s+"Pr"][k]), ".-", color=c, label=SIDES[s]+"髋", ms=4)
    ax[0, 0].set_title("实测第一轮  ·  双髋同时短停")
    phase_line(ax[1, 0], x[k], ref[k] % 1, np.isfinite(ref[k]), GRAY, "离线参考", ls="--")
    r = p["angle"][k]
    phase_line(ax[1, 0], x[k], r[:, 1]/TAU, r[:, 0] > 0, GREEN, "新 GC 左髋", lw=2.6)
    ax[1, 0].set_xlabel("相对 20:57:18.042 的时间 (s)")
    for a in ax[:, 0]:
        a.axvspan(-.2, 0, color="#f6dea4", alpha=.65)
        a.set_xlim(-1.4, 2.4)
    t, f, phi, result = synthetic_data
    k = (t >= 32.8) & (t <= 37.)
    q = .1+(.18+.18*(f-.5)/.4)*np.cos(phi+.26*np.sin(3*phi))
    ax[0, 1].plot(t[k], np.degrees(q[k]), color=BLUE, label="本侧")
    ax[0, 1].plot(t[k], np.degrees(.2-q[k]), color=ORANGE, label="对侧")
    ax[0, 1].set_title("500 Hz 合成  ·  角度在端点走得很慢")
    phase_line(ax[1, 1], t[k], (phi[k]/TAU) % 1, np.ones(k.sum(), bool), GRAY, "已知进度", ls="--")
    r = result[k, 1]
    phase_line(ax[1, 1], t[k], r[:, 1]/TAU, r[:, 0] > 0, GREEN, "新 GC 本侧", lw=2.6)
    for a in ax[:, 1]:
        a.set_xlim(32.8, 37)
        a.axvspan(34.066, 34.266, color="#f6dea4", alpha=.65)
    ax[1, 1].set_xlabel("合成信号时间 (s)")
    for a in ax[0]:
        a.set_ylabel("角度 (°)")
    for a in ax.flat:
        a.legend(loc="upper center", ncol=2, fontsize=9)
        a.margins(y=.23)
    save(fig, "04_pause.png")


def main():
    summary, logs, traces, ramp_data = run()
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT/"summary.json").write_text(json.dumps(summary, indent=2, default=convert,
                                                ensure_ascii=False, allow_nan=False)+"\n", encoding="utf-8")
    setup_plot()
    plot_fft(summary, logs[3])
    plot_cycles(summary, logs, traces)
    plot_detail(logs[3], traces[3, "65"])
    plot_walk(summary, logs[1], traces)
    plot_stops(traces, logs, ramp_data)
    print("GC replay finished", OUT)


if __name__ == "__main__":
    main()
