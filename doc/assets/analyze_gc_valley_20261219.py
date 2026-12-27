"""复核报告 2.7–2.8 节。只在内存中的离线原型副本里加入谷底临时周期。"""
import io
import json
import subprocess
import sys

import numpy as np
from scipy.ndimage import gaussian_filter1d

import analyze_gc_angle_20261217 as base

OUT = base.ROOT / ".pio" / "gc_valley_20261219"
EXE = OUT / ("valley.exe" if sys.platform == "win32" else "valley")
# 保留按完整周期更新的 period，不改变停步、计数和迟峰处理。
LOCAL_CLOCK = r"""
        float local_period = period;
        if (learn_split && have_valley && direction > 0) {
            const float hint = (valley_t - peak_t) * 1e-6f / fall_fraction;
            if (fabsf(hint - period) <= .35f * period)
                local_period = .5f * (period + hint);
            if (first == t && valley_t != t)
                std::fprintf(stderr, "%u %u %u %.9f %.9f %.9f\n",
                             t, peak_t, valley_t, fall_fraction, period, local_period);
        }
        const float omega = encoder_gait::two_pi / local_period;
"""


def build():
    OUT.mkdir(exist_ok=True, parents=True)
    base.build()
    folder = base.ROOT / "test/angle_phase"
    header = (folder / "AnglePhase.h").read_text(encoding="utf-8").replace("#pragma once", "")
    main = (folder / "replay.cpp").read_text(encoding="utf-8")
    anchor = "const float omega = encoder_gait::two_pi / period;"
    if header.count(anchor) != 1 or main.count('#include "AnglePhase.h"') != 1:
        raise RuntimeError("原型入口已改变，请复核局部周期插入点。")
    code = "#include <cstdio>\n" + main.replace('#include "AnglePhase.h"', header.replace(anchor, LOCAL_CLOCK))
    subprocess.run(["g++", "-std=c++14", "-O2", "-Wall", "-Wextra", "-Werror", "-I", "src/src",
                    "-x", "c++", "-", "-o", str(EXE)], input=code.encode(), cwd=base.ROOT, check=True)


def compare(mat):
    original = base.replay(mat)
    buf = io.StringIO()
    np.savetxt(buf, mat, fmt=["%d"]*6+["%.8f"]*2+["%d"]*3+["%.8f"])
    proc = subprocess.run([str(EXE)], input=buf.getvalue(), text=True, capture_output=True, check=True)
    outputs = np.loadtxt(io.StringIO(proc.stdout))[:, :-1].reshape(original.shape)
    # 仅 learn_split 实例启用新逻辑，其余实例的所有输出必须与原回放逐点相同。
    j = base.NAMES.index("asymmetric")
    np.testing.assert_array_equal(outputs[:, :j], original[:, :j])
    cases = {key: original[:, base.NAMES.index(key)] for key in ("peak_clock", "angle", "asymmetric")}
    cases["valley"] = outputs[:, j]
    trace = np.loadtxt(io.StringIO(proc.stderr), ndmin=2)
    return cases, trace


def walking():
    records, troughs, common = [], [], []
    for i, (a, b, c, length) in base.WINDOWS.items():
        d = base.combine(base.serial("serial_rx_20261215_"+base.FILES[i-1][0]+".log"))
        h = d["host"]
        window = (h >= base.sec(a)) & (h < base.sec(b))
        for side in base.SIDES:
            mat = base.inputs(d, side)
            t, q = mat[:, 3]*1e-6, mat[:, 6]
            cases, trace = compare(mat)
            # 实例取第三轮左髋实际确认回升的那一拍，时间单位为 Teensy 的微秒。
            if (i, side) == (3, "65"):
                row, = trace[trace[:, 0] == 84012982]
                example = dict(zip(("confirm_us", "peak_us", "valley_us", "r", "period", "local_period"), row))
            peaks, ref = base.reference(q, t, window)
            smooth = gaussian_filter1d(q, 1.6)
            bottom = [j+np.argmin(smooth[j:k]) for j, k in zip(peaks, peaks[1:])]
            for v in bottom:
                group = "slow" if h[v] < base.sec(a)+length else (
                    "fast" if base.sec(c) <= h[v] < base.sec(c)+length else "other")
                troughs.append((group, ref[v] % 1))
            both = np.isfinite(ref) & (cases["angle"][:, 0] > 0) & (cases["valley"][:, 0] > 0)
            common.append(np.column_stack([base.error_pct(cases[n][:, 1], ref)[both]
                                           for n in ("angle", "valley")]))
            scores = {n: base.score(t, window, peaks, ref, r) for n, r in cases.items()}
            records.append(scores)
    stats = {}
    for name in records[0]:
        def total(key):
            return sum(r[name][key] for r in records)
        stats[name] = dict(valid_pct=100*total("valid")/total("samples"),
                           mae_pct=total("sum_error")/total("scored"), cycles=total("cycles"),
                           matches=sum(r[name]["event_match"]["matched"] for r in records),
                           extra=sum(r[name]["event_match"]["extra"] for r in records),
                           within10_pct=100*total("within10")/total("scoring_samples"))
    paired = np.vstack(common)
    groups = {}
    for group in ("slow", "fast", "all"):
        values = [r for g, r in troughs if group == "all" or group == g]
        groups[group] = dict(count=len(values), median=np.median(values))
    return dict(example=example, troughs=groups, results=stats, common_points=len(paired),
                common_mae_pct=dict(zip(("angle", "valley"), paired.mean(axis=0))))


def slowdown():
    # 先走 6 圈 1.2 s，正峰处改为 1.5 s。0.617 仅用于生成信号，估计器仍自行学习。
    t = np.arange(-3600, 1651)/500
    T = np.where(t < 0, 1.2, 1.5)
    u, r = (t/T) % 1, .617
    theta = np.pi*np.where(u < r, u/r, 1+(u-r)/(1-r))
    q = .1+.3*np.cos(theta)
    v = -.3*np.sin(theta)*np.pi/np.where(u < r, r, 1-r)/T
    rx = np.round((t-t[0])*1e6)+1000
    one = np.ones(len(t))
    mat = np.column_stack((rx, np.arange(len(t))+1, one, rx, one, one, q, v, one, rx, one, .2-q))
    cases, _ = compare(mat)
    summary = {}
    for name, z in cases.items():
        ok, phase, _, cy = z.T
        # 排除上一圈尚未确认的正峰，只检查目标圈的第一次过零和计数。
        k = (t > .3) & (t <= 2)
        crossing = k & (ok > 0) & (np.roll(ok, 1) > 0) & (np.diff(phase, prepend=0) < -np.pi)
        first = t[crossing][0]
        summary[name] = dict(wrap_s=first, early_ms=round((1.5-first)*1000),
                             counts=int(np.sum(np.diff(cy, prepend=0)[k] > 0)))
    return summary


if __name__ == "__main__":
    build()
    data = dict(walk=walking(), slowdown=slowdown(), files=base.INPUT)
    output = base.OUT / "valley_summary.json"
    output.parent.mkdir(exist_ok=True)
    output.write_text(json.dumps(data, indent=2, default=base.convert, allow_nan=False)+"\n", encoding="utf-8")
    print(output)
