"""12 月 15 日晚三轮测试。仅读取项目归档，输出图和复核数据。"""
import csv
import json

import numpy as np
from scipy.signal import find_peaks

from analyze_dofc_bench_20261215 import (
    ROOT, GUI, INPUT, ZERO, serial, source, combine, rows, col, spans, sec, stamp,
    setup_plot, plt, BLUE, RED, GREEN,
)

OUT = ROOT / "doc/assets/dofc_evening_20261215"
FILES = [
    ("205607_B_0a85", "205609_A_a463", "205631", "205616", "205617"),
    ("210039_B_00ac", "210037_A_1011", "210057", "210030", "210031"),
    ("210242_B_6cbb", "210240_A_37b2", "210310", "210253", "210254"),
]
# 以连续交替动作选窗，保留窗内换向、零命令和停顿，不用速度筛掉不利样本。
WINDOWS = {
    1: ("20:56:59", "20:58:30", "20:57:48", 32),
    3: ("21:03:31", "21:04:28", "21:04:03", 20),
}
ORANGE = "#c67618"


def events(lines, phrase):
    return np.array([sec(s[11:23]) for s in lines if phrase in s])


def gui_table(day, suffix):
    f = source(GUI, f"trial_202612{day}_{suffix}.csv")
    with f.open(encoding="utf-8-sig", newline="") as fp:
        table = list(csv.DictReader(fp))
    clock = col(table, "epoch").astype(float) - ZERO - (day-14)*86400
    assert np.all(np.diff(clock) >= 0)
    return table, clock


def segment(d, start, stop, peaks):
    k = (d["host"] >= start) & (d["host"] < stop)
    p = peaks[k[peaks]]
    periods = np.diff(d["log_us"][p]) / 1e6
    T = np.median(periods)
    qdiff = np.degrees(d["M65Pr"] - d["M33Pr"])
    return dict(begin=stamp(start), end=stamp(stop), cycles=len(periods),
                period_s=T, steps_min=120/T, median_positive_peak_deg=np.median(qdiff[p]),
                rms_nm=np.mean(d["cmdL"][k]**2)**.5, peak_nm=max(abs(d["cmdL"][k])))


def estimate_gain(d,k):
    # 在串口两点间插值到 2 ms，再按 50 ms 低通和 100 ms 延迟重算。只拟合门控全开的样本。
    t = (d["log_us"]-d["log_us"][0])/1e6
    grid = np.arange(0,t[-1],.002)
    angles=[]
    for side in ("65","33"):
        q = np.interp(grid,t,d["M"+side+"Pr"])
        alpha = 1-np.exp(-.002/.05)
        for j in range(1,len(q)):
            q[j] = q[j-1]+alpha*(q[j]-q[j-1])
        angles.append(q)
    xx = np.interp(t-.100,grid,np.sin(angles[1])-np.sin(angles[0]))
    valid=k & (d["gate"]==1) & (d["ok"]==1)
    x,y = xx[valid], d["cmdL"][valid]
    return dict(gain=(x@y)/(x@x), mae_half=np.mean(abs(.5*x-y)), mae_one=np.mean(abs(x-y)), n=len(y))


def loop_timing(i, tags, d):
    # [LOOP] 在窗口末尾打印，切换状态会清掉未完成的窗口。用相邻 [T] 的 run 差核实完整性。
    loop, timer = tags["LOOP"], tags["T"]
    h, n = col(loop, "host"), col(loop, "n")
    assert np.allclose(h, col(timer, "host"), rtol=0, atol=.05)
    assert np.array_equal(col(loop, "st"), col(timer, "st"))
    assert np.all(np.diff(h) > 0)
    trial = (col(loop, "st") == 2) & (n > 0)

    def aggregate(mask):
        def average(field):
            return np.average(col(loop, field)[mask], weights=n[mask])
        period, work = average("dt_avg"), average("work_avg")
        return dict(windows=sum(mask), intervals=sum(n[mask]), dt_us=period,
                    hz=1e6/period, work_us=work, body_percent=100*work/period,
                    dt_max_us=max(col(loop, "dt_max")[mask]),
                    work_max_us=max(col(loop, "work_max")[mask]),
                    over_2ms=sum(col(loop, "over2")[mask]), over_2_5ms=sum(col(loop, "over25")[mask]))

    out = dict(trial=aggregate(trial), records=[dict(end=stamp(x["host"]),
               **{field:x[field] for field in ("n", "dt_avg", "dt_max", "work_avg", "work_max", "over2", "over25")})
               for x in loop if x["st"] == 2 and x["n"]])
    prev = np.r_[-np.inf, h[:-1]]
    complete = (np.diff(col(timer, "run"), prepend=0) == n) & trial
    if i in WINDOWS:
        start, end = map(sec, WINDOWS[i][:2])
        inside = complete & (prev >= start) & (h < end)
        sample = (d["host"] >= start) & (d["host"] < end)
        # 两行 G 共用同一次研究更新计时，不把左、右加两遍。
        assert np.array_equal(d["G65us"], d["G33us"])
        us = d["G65us"][sample]
        out["walk"] = dict(**aggregate(inside), start=stamp(prev[inside][0]), end=stamp(h[inside][-1]),
                           research_mean_us=np.mean(us), research_p95_us=np.percentile(us, 95),
                           research_max_us=max(us))
    else:
        lock = d["host"][d["lock"] == 1][0]
        out["before_lock"] = aggregate(trial & (h < lock))
        out["overruns"] = [dict(start=stamp(prev[j]), end=stamp(h[j]), line=loop[j]["line"])
                           for j in np.flatnonzero(trial & (col(loop, "over2") > 0))]
    return out


def phase_tracking(i, d, side, k):
    g, gc = "G"+side, "GC"+side
    h, us = d["host"], d["log_us"]
    gv, cv = d[g+"ok"] == 1, d[gc+"ok"] == 1
    raw, cy = d[g+"ph"], d[gc+"cy"]
    assert not np.any(k & cv & ~gv) and np.all(np.diff(cy[k]) >= 0)
    assert np.max(np.diff(us[k])) < 60000
    # 每段从首次 GC 有效算到首个无效采样。只在同段内展开 G，排除 100% 回到 0% 的正常绕圈。
    runs, drops = [], []
    for start, end in spans(k & cv):
        runs.append(dict(start=stamp(h[start]), end=stamp(h[end]),
                         duration_s=(us[end]-us[start])/1e6, cycles=cy[end-1]-cy[start]))
        if not k[end]:
            continue
        event = dict(at=stamp(h[end]), line=d[gc+"line"][end], kind="G_invalid")
        if gv[end]:
            ph = np.unwrap(raw[start:end+1])
            back = max(ph[:-1])-ph[-1]
            event.update(kind="back" if back > .35 else "other", back_rad=back,
                         slowing=abs(d[g+"vf"][end]) < abs(d[g+"vf"][end-1]))
        drops.append(event)

    def coverage(start, length):
        mask = (h >= start) & (h < start + length)
        return dict(G=np.mean(gv[mask]), GC=np.mean(cv[mask]), cy=cy[mask][-1]-cy[mask][0])

    slow, _, fast, length = WINDOWS[i]
    return dict(valid_samples=sum(k & cv), G_samples=sum(k & gv),
                slow=coverage(sec(slow), length), fast=coverage(sec(fast), length),
                longest=max(runs, key=lambda item:item["duration_s"]),
                loss_count=len(drops), G_invalid=sum(e["kind"] == "G_invalid" for e in drops),
                rollback=sum(e["kind"] == "back" for e in drops),
                slower=sum(e["kind"] == "back" and e["slowing"] for e in drops),
                remaining=sum(e["kind"] == "other" for e in drops), losses=drops)


def walking(i, d):
    a, b, c, length = WINDOWS[i]
    start, end, fast = map(sec, (a, b, c))
    clock, u = d["host"], d["cmdL"]
    k = (clock >= start) & (clock < end)
    peaks = find_peaks(d["M65Pr"] - d["M33Pr"], prominence=.32, distance=15)[0]
    assert not d["lock"][k].any() and np.allclose(u[k], -d["cmdR"][k])
    zero_ms = [(d["log_us"][z]-d["log_us"][j])/1e3 for j, z in spans(k & (u == 0))]
    out = dict(start=a, end=b, fit=estimate_gain(d,k), samples=sum(k), nonzero=sum(k & (u != 0)),
               reference_periods=sum(k[peaks])-1, both_GC=sum(k & (d["GC65ok"]==1) & (d["GC33ok"]==1)),
               max_zero_ms=max(zero_ms, default=0), locked=sum(d["lock"][k]),
               slow=segment(d, start, start+length, peaks), fast=segment(d, fast, fast+length, peaks))
    for side, lr in (("65", "L"), ("33", "R")):
        motor = "M"+side
        cmd, est = d["cmd"+lr][k], d[motor+"est"][k]
        out[lr] = dict(mae_nm=np.mean(abs(cmd-est)), r=np.corrcoef(cmd, est)[0, 1],
                       ep_changes=sum(np.diff(d[motor+"ep"][k]) != 0),
                       bad_feedback=sum(d[motor+"valid"][k] != 1),
                       hz=np.ptp(d[motor+"seq"][k])*1e6/np.ptp(d["log_us"][k]),
                       G_valid=np.mean(d["G"+side+"ok"][k]), GC_valid=np.mean(d["GC"+side+"ok"][k]),
                       cy_delta=np.ptp(d["GC"+side+"cy"][k]), phase=phase_tracking(i, d, side, k))
    return out


def load_trial(i, files):
    ts, ns, cs, app, dev = files
    t, n = [serial("serial_rx_20261215_"+name+".log") for name in (ts, ns)]
    d = combine(t)
    a = rows(source(GUI, f"app_crash_20261215_{app}.log"))
    manager = rows(source(GUI, f"device_manager_20261215_{dev}.log"))
    apply = events(a, "Applying settings:")
    writes = events(manager, "Torque parameters: writing")
    pauses = events(manager, "Motor OFF: writing")
    plays = events(manager, "Motor ON: writing")
    table, csv_t = gui_table(15, cs)
    missing = ~np.isfinite(col(table, "Torque Feedback (L)").astype(float))
    before = csv_t[csv_t < apply[0]]
    # 仅在点击之后查找第一次显著断流，第二轮停在末行，不能把末尾当作恢复。
    gaps = np.flatnonzero((np.diff(csv_t) > 1) & (csv_t[:-1] >= apply[0]))
    last = gaps[0] if gaps.size else len(csv_t)-1
    h = d["host"]
    u = d["cmdL"]
    locked = np.flatnonzero(d["lock"] == 1)
    after = (h > csv_t[last]) & (u != 0)
    enabled = (d["M65en"] == 1) & (d["M33en"] == 1)
    edges = np.flatnonzero(np.diff(enabled.astype(int)) == -1)+1
    assert not np.any(u[~enabled | (d["lock"] == 1)])
    jumps = {}
    for side in ("65", "33"):
        k = "M" + side
        dp = np.diff(d[k+"P"])
        both = (d[k+"valid"][1:] == 1) & (d[k+"valid"][:-1] == 1)
        jumps[side] = [(stamp(h[j+1]), int(d[k+"en"][j]), int(d[k+"en"][j+1]),
                       np.degrees(dp[j])) for j in np.flatnonzero(both & (abs(dp) > 5))]
    hz = np.diff(col(t["T"], "tx"))*1000/np.diff(col(t["T"], "ms"))
    summary = dict(csv_rows=len(csv_t), missing_feedback=sum(missing), sampled_jumps_deg=jumps,
                   pre_click_hz=(len(before)-1)/np.ptp(before), pre_click_max_gap_ms=1000*max(np.diff(before)),
                   clicks=list(map(stamp, apply)), click_payloads=[s.split("Applying settings: ")[-1] for s in a if "Applying settings:" in s],
                   write_span_ms=(writes[4::5]-writes[::5])*1000,
                   timeouts=list(map(stamp, events(a, "Parameter update timed out"))),
                   accepted=list(map(stamp, events(a, "Parameter update accepted"))),
                   last=stamp(csv_t[last]), delay_ms=(csv_t[last]-apply[0])*1e3,
                   gap_s=csv_t[last+1]-csv_t[last] if gaps.size else None,
                   pause=list(map(stamp, pauses)), play=list(map(stamp, plays)),
                   en_off=list(map(stamp, h[edges])), peak=max(abs(u)), after_count=sum(after),
                   after_peak=max(abs(u[after]), default=0), peak_time=stamp(h[np.argmax(abs(u))]),
                   after_last=stamp(h[after][-1]) if any(after) else None,
                   lock_time=stamp(h[locked[0]]) if locked.size else None,
                   lock_delay_s=h[locked[0]]-csv_t[last] if locked.size else None,
                   events=[(tag, stamp(x["host"]), x["why"], x["dP"]) for tag in ("PE65","PE33")
                           for x in t[tag] if x["host"] > apply[0]],
                   cfg_off=[stamp(h[j]) for j in np.flatnonzero(np.diff(d["cfg"]) < 0)+1],
                   i2c_hz=np.median(hz), loop_us=np.unique(col(t["LOOP"], "dt_avg")),
                   timeout=[stamp(x["host"]) for x in t["I2CA"] if x["timeout"]][:1])
    summary["loop"] = loop_timing(i, t, d)
    if i in WINDOWS:
        summary["walk"] = walking(i, d)
    if i == 2:
        # N、NBLE、NACL 不一定在同一轮全部打印，分别按时间筛选，不按数组下标拼接。
        for tag, field in (("N", "rx"), ("NBLE", "ok"), ("NBLE", "defer")):
            points = [x for x in n[tag] if sec("21:01:13") <= x["host"] < sec("21:01:54")]
            summary[tag+"_"+field] = [points[0][field], points[-1][field]]
        assert summary["NBLE_ok"] == [576, 576] and summary["N_rx"] == [692, 2543]
        assert len(pauses) == 2 and np.all(enabled[after]) and not len(edges)
    return dict(data=d, nano=n, loop=t["LOOP"], csv=csv_t, click=apply[0], pauses=pauses, plays=plays, stats=summary)


def save(fig, name):
    fig.savefig(OUT/name, dpi=165, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def gait(runs):
    fig, axes = plt.subplots(3, 2, figsize=(13, 7.7), layout="constrained", height_ratios=[.85, 1, 1.12])
    fig.suptitle("两轮行走都能跟随加速，左右命令始终等大反向", fontsize=18, weight="bold")
    for j, i in enumerate((1, 3)):
        r = runs[i]
        d, s = r["data"], r["stats"]["walk"]
        a, b, c = axes[:, j]
        start, stop = map(sec, (s["start"], s["end"]))
        t = d["host"]
        x = t - start
        k = (t >= start) & (t < stop)
        a.set_title(f"第{i}轮   {s['start']} 至 {s['end']}", weight="bold")
        for label, color in (("slow", BLUE), ("fast", ORANGE)):
            part = s[label]
            lo, hi = sec(part["begin"])-start, sec(part["end"])-start
            for ax in (a,b):
                ax.axvspan(lo,hi,alpha=.09,color=color)
            a.text((lo+hi)/2, 2.12, f"{part['period_s']:.2f} 秒 / 圈", color=color, ha="center", weight="bold")
        p = find_peaks(d["M65Pr"]-d["M33Pr"], prominence=.32, distance=15)[0]
        p = p[k[p]]
        a.plot(x[p[1:]], np.diff(d["log_us"][p])/1e6, ".-", color=BLUE, lw=1.5, ms=8)
        a.set(ylim=(1.05, 2.33), ylabel="单腿周期 (s)")
        b.plot(x[k], d["cmdL"][k], color=BLUE, lw=1.05)
        b.axhline(0, color="#555", lw=.6)
        b.set(ylabel="左髋命令 (N·m)", ylim=(-.37,.37), xlabel="距本段开始 (s)")
        for ax in (a,b):
            ax.set_xlim(0, stop-start)
        z = sec(s["fast"]["begin"])+4
        zz = (t>=z)&(t<z+6)
        c.plot(t[zz]-z, d["cmdL"][zz], color=BLUE, label="左命令", lw=2.2)
        c.plot(t[zz]-z, d["cmdR"][zz], color=RED, label="右命令", lw=1.5)
        c.plot(t[zz]-z, d["M65est"][zz], color=GREEN, ls="--", label="左电流估算", lw=1.8)
        c.set(xlim=(0,6), ylim=(-.39,.49), ylabel="力矩 (N·m)", xlabel="距 "+stamp(z)[:8]+" (s) · 快段放大")
        c.legend(loc="upper center", ncol=3, fontsize=9, frameon=False)
    save(fig,"01_walk.png")


def pause_and_loss(runs):
    fig, axes = plt.subplots(3, 1, figsize=(11,7.5), layout="constrained", height_ratios=[1,.75,1.2])
    fig.suptitle("第二轮  ·  波形停更后，Teensy 仍发出过非零命令", weight="bold", fontsize=17)
    r = runs[2]
    a,b,c = axes
    t0 = r["csv"][-1]
    d,n = r["data"],r["nano"]
    x = d["host"] - t0
    lock = r["stats"]["lock_delay_s"]
    for ax in axes:
        ax.axvspan(0,lock, color="#efbc51", alpha=.16)
        ax.axvline(0, color=RED, lw=1.4)
        ax.axvline(lock, color="#5b5165", lw=1.4)
        ax.set_xlim(-7,53)
    for tag, field, label, color in (("N", "rx", "Nano 收到 I²C", BLUE), ("NBLE","ok","Nano 成功提交的蓝牙整帧", RED)):
        v,h = col(n[tag],field),col(n[tag],"host")-t0
        k = np.flatnonzero(h>=0)[0]
        mask = (h>=-8)&(h<=45)
        a.plot(h[mask], v[mask]-v[k], "o-", color=color, ms=4, label=label)
    a.legend(loc="upper left", frameon=False, fontsize=10)
    a.set_ylabel("相对首个停更后采样的增量")
    a.text(28, 450, "I²C +1851 帧   蓝牙 +0 帧", ha="center", color=RED, weight="bold")
    b.step(x,d["M65en"]+2,where="post",color=BLUE,lw=2)
    b.step(x,d["lock"],where="post",color=RED,lw=2)
    b.set_yticks([0,1,3],["未锁止","已锁止","en = 1"])
    b.set_ylim(-.35,4.5)
    for seq, key in ((r["pauses"],"Pause"),(r["plays"],"Play")):
        for idx, h in enumerate(seq):
            b.axvline(h-t0, color=ORANGE if key=="Pause" else GREEN, ls=":", lw=1)
    b.text(np.mean(r["pauses"])-t0+1, 3.6, "两次 Pause / Play，en 未变", ha="center", color=RED,
           bbox=dict(facecolor="#fff5e1", edgecolor="none", pad=1))
    c.plot(x,d["cmdL"],color=BLUE,lw=1.5,label="左髋命令")
    c.plot(x,d["M65est"],color=GREEN,lw=1,alpha=.8,label="电流估计")
    u = np.argmax(abs(d["cmdL"]))
    c.annotate(f"{d['cmdL'][u]:.4f} N·m",xy=(x[u],d["cmdL"][u]),xytext=(9,-.049),
               arrowprops=dict(arrowstyle="->",color=RED),color=RED,weight="bold")
    c.text(.5,.028,"第 0 秒  CSV 停更",color=RED)
    c.text(lock-.6,.028,f"{lock:.2f} 秒  链路失效锁止",ha="right",color="#5b5165")
    c.set(ylim=(-.078,.05),xlabel="距 21:01:11.328 的时间 (s)",ylabel="左髋 (N·m)")
    c.legend(loc="lower right",frameon=False,fontsize=10)
    save(fig, "02_pause.png")


def updates(runs):
    fig,axes = plt.subplots(3,1,figsize=(11.5,5.9),layout="constrained")
    fig.suptitle("三轮都在首次点击改参后停更，串口仍在记录",fontsize=17,weight="bold")
    for i, ax in enumerate(axes,1):
        r = runs[i]
        s = r["stats"]
        for key,y,color,label in (("host",1,BLUE,"Teensy"),("csv",0,GREEN,"GUI")):
            x = (r["data"]["host"] if key=="host" else r[key])-r["click"]
            ax.vlines(x, y-.18,y+.18,color=color,lw=1)
        for z in s["clicks"]:
            xx=sec(z)-r["click"]
            ax.axvline(xx,color=RED,ls="--",lw=1.1)
        ax.axvline(5,color=ORANGE,ls=":")
        ax.set_yticks([0,1],["GUI CSV", "Teensy"])
        ax.set(xlim=(-4,30),ylim=(-.48,1.86),ylabel=f"第 {i} 轮")
        ax.text(.18,1.39,f"点击后 {s['delay_ms']:.0f} ms 停更",color=RED,fontsize=10)
        ax.text(5.15,1.39,"回执超时",color=ORANGE,fontsize=10)
        note = f"缺 {s['gap_s']:.2f} s，短暂恢复后又停" if s["gap_s"] else "之后再无 CSV 数据"
        ax.text(12, -.09,note,fontsize=10,color="#474e56")
    axes[-1].set_xlabel("相对各轮首次点击改参的时间 (s)    红虚线为每次改参，短竖线为实际记录")
    save(fig,"03_updates.png")


def timing_figure(runs):
    f, (a, b) = plt.subplots(2, 1, figsize=(11.8, 5.9), height_ratios=[.85, 1.8], layout="constrained")
    w = [runs[i]["stats"]["loop"]["walk"] for i in (1, 3)]
    interval, work = [np.average([r[key] for r in w], weights=[r["intervals"] for r in w])
                      for key in ("dt_us", "work_us")]
    a.set_title("行走时的一轮控制  ·  第一、三轮完整窗口的加权平均", loc="left", weight="bold")
    a.barh(0, interval, color="#dbe9f1", height=.42)
    a.barh(0, work, color=BLUE, height=.42)
    a.annotate(f"主体约 {work:.0f} μs", (work/2, .18), (175,.43),
               arrowprops=dict(arrowstyle="->", color=BLUE), color=BLUE, weight="bold")
    a.text((work+interval)/2, 0, f"距下次进入主体还有约 {(interval-work)/1000:.2f} ms",
           va="center", ha="center", color="#294c65")
    a.text(interval, .43, f"下一轮开始   {interval/1000:.3f} ms", ha="right", weight="bold")
    a.set(ylim=(-.32,.72), xlim=(0,1850), yticks=[], xticks=[0,450,900,1350,1801])
    a.set_xticklabels(["0","0.45","0.90","1.35","1.801 ms"])
    a.spines["left"].set_visible(False)
    loop = runs[2]["loop"]
    mask = col(loop, "st") == 2
    t = col(loop, "host")[mask] - sec("21:01:00")
    b.set_title("第二轮  ·  每个点汇总此前约 5 秒，长周期出现在锁止之后", loc="left", weight="bold")
    for key, color, label, marker in (("dt_max", BLUE, "最长起点间隔", "o"),
                                      ("work_max", ORANGE, "最长主体用时","^"),
                                      ("work_avg", GREEN, "平均主体用时",".")):
        b.plot(t, col(loop,key)[mask]/1000, marker=marker, color=color, lw=1.7, ms=5, label=label)
    b.axhline(2, color="#8b969f", ls="--", lw=1)
    b.text(0,2.23,"2 ms",color="#65727b")
    for x, txt in [(runs[2]["csv"][-1]-sec("21:01:00"), "GUI 停更"),
                   (sec(runs[2]["stats"]["lock_time"])-sec("21:01:00"),"首次锁止")]:
        b.axvline(x, color=RED, lw=1.2, ls=":")
        b.text(x+1, 3.1, txt, color=RED)
    b.text(t[-2]-2, 5.57, "间隔 5.750 ms\n主体 5.749 ms", ha="right", va="center", color=RED, weight="bold")
    b.set(xlim=(-1,90),ylim=(-.14,6.5), ylabel="时间 (ms)", xlabel="距 21:01:00 的时间 (s)")
    b.legend(ncol=3,loc="upper left",frameon=True,facecolor="white",framealpha=1,edgecolor="none",fontsize=10)
    save(f, "04_teensy.png")


def phase_line(ax, x, d, tag, color, label=None, percent=True, marker=".", size=2.5):
    # 失效时固件 ph 可为零。只画 ok=1 的实测点，既不补点也不跨越相位绕回连线。
    phase = d[tag+"ph"]
    y = np.where(d[tag+"ok"] == 1, phase, np.nan)
    breaks = np.flatnonzero(np.abs(np.diff(y)) > np.pi) + 1
    ax.plot(np.insert(x, breaks, np.nan), np.insert(y, breaks, np.nan)*(100/(2*np.pi) if percent else 1),
            color=color, label=label, marker=marker, ms=size, linewidth=1.2, markeredgewidth=.35)


def phase_figure(runs):
    f, axes = plt.subplots(4, 2, figsize=(14, 8.4), sharex="col", layout="constrained",
                           height_ratios=(1,1.25,1.25,.9))
    f.suptitle("角度反复摆动，GC 经常在一圈走完之前中断", fontsize=17, weight="bold")
    for j, i in enumerate((1,3)):
        r = runs[i]
        w, d = r["stats"]["walk"], r["data"]
        start, end = map(sec, (w["start"], w["end"]))
        x = d["host"]-start
        length = end-start
        a, b, c, e = axes[:,j]
        a.set_title(f"第 {i} 轮    {w['start']} 至 {w['end']}    参考周期 {w['reference_periods']} 圈", weight="bold")
        for ax in axes[:,j]:
            for name, color in (("slow",BLUE), ("fast",ORANGE)):
                block = w[name]
                ax.axvspan(sec(block["begin"])-start, sec(block["end"])-start, color=color, alpha=.065)
            ax.set_xlim(0,length)
        for side, lr, name, color, ax in (("65","L","左",BLUE,b),("33","R","右",RED,c)):
            a.plot(x,np.degrees(d["M"+side+"Pr"]),color=color,lw=1,label=name+"髋")
            phase_line(ax,x,d,"G"+side,"#8b99ac",label="G 运动相位",size=1.8)
            phase_line(ax,x,d,"GC"+side,GREEN,label="GC 控制相位",size=2.9)
            ax.set(ylim=(-6,133),yticks=[0,50,100],ylabel=name+"髋相位 (%)")
            ax.text(.985,.86, f"GC 有效 {w[lr]['GC_valid']:.1%}", color=GREEN,
                    transform=ax.transAxes, ha="right", fontsize=10, weight="bold")
            ax.legend(ncol=2,loc="upper left",fontsize=9,frameon=False,markerscale=2,handlelength=1.4)
            e.step(x,d["GC"+side+"cy"],where="post",color=color,lw=2,label=f"{name}髋 +{w[lr]['cy_delta']:.0f} 圈")
        a.set(ylabel="相对角 (°)",ylim=(-11,74))
        a.legend(ncol=2,loc="upper right",frameon=False,fontsize=9)
        e.set(ylabel="GC 计数 cy", ylim=(-.5,9), yticks=[0,2,4,6,8], xlabel="距本段起点的时间 (s)")
        e.legend(ncol=2, loc="upper left",frameon=False,fontsize=10)
    save(f, "05_gc.png")


def phase_detail(runs):
    d = runs[3]["data"]
    t = d["host"] - sec("21:04:13")
    s = np.flatnonzero((t>.60)&(t<.65))[0]
    before, after = s-1, s
    assert d["GC65ok"][before] == 1 and d["GC65ok"][after] == 0 and d["G65ok"][after] == 1
    f, ax = plt.subplots(3,2,figsize=(12.3,6.5),layout="constrained",sharex="col",width_ratios=(1,1.7))
    f.suptitle("第三轮左髋  ·  同一段行走里，先丢相位，再连续计入 6 圈", fontsize=16,weight="bold")
    a,b,c = ax[:,0]
    e,g,z = ax[:,1]
    a.set_title("放大 0.6 秒  ·  角度仍在减小",loc="left", weight="bold")
    e.set_title("拉长到 12 秒  ·  从下一个合格正峰重新跟踪",loc="left",weight="bold")
    for axis in (a,b,c):
        axis.set_xlim(.29,.89)
        axis.axvspan(t[before],t[after],color=ORANGE,alpha=.2)
    a.plot(t,np.degrees(d["G65q"]),"o-",ms=4,color=BLUE)
    a.set(ylabel="滤波角度 (°)",ylim=(11,39))
    b.plot(t,d["G65vf"],"o-",ms=4,color=RED)
    b.set(ylabel="滤波角速度 (rad/s)",ylim=(-1.48,.25))
    b.axhline(0,color="#667788",lw=.7)
    b.text(.875,-1.33,"角速度绝对值下降",color=RED,ha="right")
    phase_line(c,t,d,"G65",BLUE,"G",False,"o",4.5)
    phase_line(c,t,d,"GC65",GREEN,"GC",False,"s",4)
    delta = d["G65ph"][before]-d["G65ph"][after]
    c.annotate(f"回退 {delta:.3f} rad", xy=(t[after],d["G65ph"][after]), xytext=(.333,1.51),
               arrowprops=dict(arrowstyle="->",color=RED),color=RED, weight="bold")
    c.set(ylim=(-.12,1.97), ylabel="相位 (rad)", xlabel="距 21:04:13 的时间 (s)")
    c.legend(loc="lower left",ncol=2,frameon=False,fontsize=9)
    for axis in (e,g,z):
        axis.set_xlim(0,12)
        axis.axvspan(.29,.89,color=ORANGE,alpha=.15)
    e.plot(t,np.degrees(d["G65q"]),color=BLUE,lw=1.5)
    e.set(ylabel="滤波角度 (°)",ylim=(-9,46))
    phase_line(g,t,d,"G65","#8b99ac","G",size=2.8)
    phase_line(g,t,d,"GC65",GREEN,"GC",size=3.8)
    g.set(ylim=(-5,133),yticks=[0,50,100],ylabel="相位 (%)")
    g.legend(loc="upper left",ncol=2,frameon=False,fontsize=9)
    z.step(t,d["GC65cy"],where="post",color=GREEN,lw=2)
    z.set(ylabel="GC 计数 cy",ylim=(1,9),yticks=[2,4,6,8],xlabel="距 21:04:13 的时间 (s)")
    z.text(1,7.15,"2 → 8 圈",color=GREEN,weight="bold")
    save(f, "06_gc_detail.png")


def phase_distance(a, b):
    """从 b 到 a 的有符号短弧，避免把 2π 绕回当成回退。"""
    return (a-b+np.pi) % (2*np.pi) - np.pi


def cycle_comparison(runs):
    records, drops = [], []
    for i in WINDOWS:
        r = runs[i]
        d, walk = r["data"], r["stats"]["walk"]
        h = d["host"]
        k = (h >= sec(walk["start"])) & (h < sec(walk["end"]))
        for side, lr in (("65","L"), ("33","R")):
            g, gc, m = "G"+side, "GC"+side, "M"+side
            q, v, hz, ctr, ph = (d[g+name] for name in ("q","vf","hz","ctr","ph"))
            cv, cy = d[gc+"ok"] == 1, d[gc+"cy"]
            increment = np.diff(cy, prepend=cy[0]) == 1
            back_lines = {e["line"] for e in walk[lr]["phase"]["losses"] if e["kind"] == "back"}
            # 从 GC 首次有效或 cy 刚加一的点开始。计数和失效出现在同一个抽样间隔时不归入成功组。
            for a, b in spans(k & cv):
                starts = [a, *(a + 1 + np.flatnonzero(increment[a+1:b]))]
                for x, y in zip(starts, starts[1:]+[b]):
                    if not k[y]:
                        continue
                    if d[gc+"line"][y] in back_lines:
                        result = "rollback"
                        # 保留实测角度、中心和频率，只把最后一点的速度换成上一个采样值。
                        # 这是公式敏感性检查，不能代替 500 Hz 控制器回放。
                        held = np.arctan2(-v[y-1]/(2*np.pi*hz[y]), q[y]-ctr[y])
                        prev = d[gc+"ph"][y-1]
                        drops.append(dict(trial=i, side=side, time=stamp(h[y]),
                            descending=q[y] < q[y-1] and v[y] < 0 and v[y-1] < 0,
                            stable=ctr[y] == ctr[y-1] and hz[y] == hz[y-1],
                            before_center=q[y-1] > ctr[y-1] and q[y] > ctr[y],
                            after_center=q[y-1] < ctr[y-1] and q[y] < ctr[y],
                            slowing=abs(v[y]) < abs(v[y-1]),
                            sampled_gap=phase_distance(prev,ph[y]), held_gap=phase_distance(prev,held),
                            held_advance=phase_distance(held,ph[y-1])))
                    elif increment[y] and cv[y]:
                        result = "complete"
                    else:
                        continue

                    # 两组按同一规则选点，只到该圈结束或中断为止。找正峰后约 0.4 s 内减速最多的一对点。
                    j = np.arange(x+1,min(x+8,y)+1)
                    j = j[(v[j-1]<0) & (v[j]<0) & (q[j-1]>ctr[j-1]) & (q[j]>ctr[j])]
                    if not len(j):
                        continue
                    p = j[np.argmax(v[j]-v[j-1])]
                    seq_ok = np.array_equal(d[m+"seq"][p-1:p+1],d[g+"seq"][p-1:p+1])
                    period = 1/hz[x]
                    records.append(dict(trial=i,side=side,result=result, start=stamp(h[x]),
                        stop=stamp(h[y]), selected=stamp(h[p]), line=d[g+"line"][p],
                        period_s=period, amplitude_deg=np.degrees(d[g+"amp"][x]),
                        same_seq=seq_ok, matched=seq_ok and 1.35 <= period <= 1.55,
                        move_deg=np.degrees(abs(d[m+"Pr"][p]-d[m+"Pr"][p-1])),
                        speed_abs=abs(d[m+"V"][p]), speed_kept=abs(v[p]/v[p-1]),
                        elapsed_ms=(d["log_us"][p]-d["log_us"][p-1])/1000,
                        phase_drop=phase_distance(ph[p-1],ph[p]),
                        held_phase=np.arctan2(-v[p-1]/(2*np.pi*hz[p]), q[p]-ctr[p]),
                        gc_gap=phase_distance(d[gc+"ph"][p-1],ph[p])))
    assert len(drops) == sum(runs[i]["stats"]["walk"][lr]["phase"]["rollback"]
                             for i in WINDOWS for lr in ("L","R"))
    stats = dict(drops=len(drops), descending=sum(x["descending"] for x in drops),
                 stable=sum(x["stable"] for x in drops),
                 above_slow=sum(x["before_center"] and x["slowing"] for x in drops),
                 below_faster=sum(x["after_center"] and not x["slowing"] for x in drops),
                 held_advance=sum(x["held_advance"] > 0 for x in drops),
                 held_exceeds=sum(x["held_gap"] > .35 for x in drops))
    for kind in ("rollback", "complete"):
        group = [e for e in records if e["result"] == kind and e["matched"]]
        stats[kind] = dict(n=len(group), slow=sum(e["speed_abs"]<.05 for e in group),
            **{key:np.median([e[key] for e in group]) for key in
               ("period_s","amplitude_deg","move_deg","speed_abs","speed_kept","elapsed_ms")})
    return dict(summary=stats, attempts=records, checks=drops)


def consecutive_cycles(d, comparison):
    # 第三轮左髋连续两个正峰间隔，用板上 log_us 绘图，USB 记录时间只用于查找原始行。
    times = ["21:04:13.403", "21:04:14.837", "21:04:16.258"]
    anchors = [np.argmin(abs(d["host"]-sec(s))) for s in times]
    pair = []
    for j,(a,b) in enumerate(zip(anchors,anchors[1:])):
        assert d["GC65ok"][a] and d["GC65ok"][b] and d["GC65cy"][b]-d["GC65cy"][a] == j
        row, = [e for e in comparison["attempts"] if e["side"]=="65" and e["start"]==times[j]]
        assert row["result"] == ("rollback","complete")[j] and row["matched"]
        p, = np.flatnonzero(d["G65line"]==row["line"])
        assert d["GC65ok"][p]==j
        pair.append((a,b,p))
    return pair


def compare_waveforms(d, pair):
    fig, axes = plt.subplots(4,2,figsize=(13.4,8.2),layout="constrained",sharex="col",
                             height_ratios=[1,1,1.18,.42])
    fig.suptitle("第三轮左髋  ·  相邻两圈都减速，只有第一圈的 GC 中断", fontsize=17, weight="bold")
    for j,(a,b,p) in enumerate(pair):
        pos, vel, phase, status = axes[:,j]
        color, label = (RED, "中断") if not j else (GREEN, "成功")
        take = slice(a,b+1)
        t = (d["log_us"][take]-d["log_us"][a])/1e6
        t0,t1 = t[p-1-a],t[p-a]
        pos.set_title(f"{label}    {stamp(d['host'][a])} 起    {t[-1]:.3f} s / 圈",color=color,weight="bold")
        for ax in axes[:,j]:
            ax.axvspan(t0,t1,color=ORANGE,alpha=.16,zorder=0)
            ax.set_xlim(-.02,1.51)
        for ax,raw,filtered,scale,unit,ymin,ymax,names in (
                (pos,"M65Pr","G65q",180/np.pi,"位置 (°)",-4,50,("电机相对角 Pr","滤波角 q")),
                (vel,"M65V","G65vf",1,"速度 (rad/s)",-2.28,3.6,("电机速度 V","滤波速度 vf"))):
            ax.plot(t,d[raw][take]*scale,".--",color="#8191a3",lw=1.2,ms=4,label=names[0])
            ax.plot(t,d[filtered][take]*scale,".-",color=BLUE,lw=1.9,ms=5,label=names[1])
            ax.set(ylim=(ymin,ymax),ylabel=unit)
            ax.legend(ncol=2,loc="upper left",fontsize=9,frameon=False)
            ax.scatter([t0,t1],d[filtered][p-1:p+1]*scale,edgecolor="white",s=37,color=color,zorder=5)
        vel.axhline(0,lw=.8,color="#738090")
        subset = {key:d[key][take] for key in ("G65ph","G65ok","GC65ph","GC65ok")}
        phase_line(phase,t,subset,"G65",BLUE,"G 运动相位",size=4.8)
        phase_line(phase,t,subset,"GC65",GREEN,"GC 控制相位",marker="s",size=3.2)
        phase.set(ylabel="相位 (%)",ylim=(-7,123),yticks=(0,25,50,75,100))
        phase.legend(ncol=2,loc="upper left",fontsize=9,frameon=False)
        phase.annotate(("GC 中断，G 继续" if not j else "GC 短暂保持，随后继续"),
            xy=(t1,d["GC65ph" if j else "G65ph"][p]*100/(2*np.pi)),xytext=(.09,59),color=color,fontsize=10,
            arrowprops=dict(color=color,arrowstyle="->"))
        ok = d["GC65ok"][take]
        status.step(t,ok,where="post",lw=2,color=color)
        status.set(yticks=[0,1],yticklabels=["无效","有效"],ylim=(-.37,1.4),ylabel="GC")
        status.text(.79, .74 if not j else .03, "计数保持 2" if not j else "计数 2 → 3",
                    color=color,weight="bold",ha="center")
        status.set_xlabel("从本圈首次确认正峰起算 (s)")
        status.set_xticks(np.arange(0,1.51,.25))
    save(fig,"07_gc_cycles.png")


def compare_deceleration(d, pair, comparison):
    fig,axes=plt.subplots(2,2,figsize=(13.1,7.1),layout="constrained",height_ratios=[1.35,1])
    fig.suptitle("减速时，运动相位落后已发布的 GC 多少？",fontsize=17,weight="bold")
    for j,(a,b,p) in enumerate(pair):
        ax=axes[0,j]
        color, name = (RED,"中断") if not j else (GREEN,"成功")
        t = (d["log_us"]-d["log_us"][a])/1e6
        idx=np.arange(p-3,p+4)
        level=d["GC65ph"][p-1]
        limit=level-.35
        gap=level-d["G65ph"][p]
        ax.set_title(f"{name}    {gap:.3f} rad  {'>' if gap>.35 else '<'}  0.35 rad",color=color,weight="bold")
        ax.axvspan(t[p-1],t[p],alpha=.15,color=ORANGE)
        ax.plot(t[idx],d["G65ph"][idx],"o-",color=BLUE,label="G",lw=1.8,ms=6)
        ax.plot(t[idx],np.where(d["GC65ok"][idx],d["GC65ph"][idx],np.nan),
                "s--",color=GREEN,label="GC",lw=1.6,ms=4.5)
        ax.hlines(level,t[p-1],t[p]+.029,color=GREEN,ls=":",lw=1.4)
        ax.hlines(limit,t[p-1],t[p]+.15,color=RED,ls="--",lw=1.4)
        ax.annotate("",xy=(t[p]+.014,level),xytext=(t[p]+.014,d["G65ph"][p]),
                    arrowprops=dict(arrowstyle="<->",color=color,lw=1.6,shrinkA=0,shrinkB=0))
        ax.text(t[p]+.146,limit-.06,"上一点 GC − 0.35",ha="right",va="top",fontsize=9,color=RED)
        ax.text(t[p]-.004,level+.09,f"{level:.3f}",color=GREEN,ha="right",fontsize=10)
        ax.set(xlim=(.09,.414),ylim=(.05,1.65),ylabel="相位 (rad)",xlabel="从本圈正峰起算 (s)")
        ax.legend(loc="upper left",ncol=2,frameon=False,fontsize=9)
    for ax,key,title,unit,precision in (
            (axes[1,0],"move_deg","约 50 ms 内原始位置变化量","°",1),
            (axes[1,1],"speed_abs","减速后电机角速度绝对值"," rad/s",3)):
        groups=[[e[key] for e in comparison["attempts"] if e["matched"] and e["result"]==cat]
                for cat in ("complete","rollback")]
        ax.set_title(title+"   ·   菱形为中位数",fontsize=12,weight="bold")
        extent=max(max(x) for x in groups)
        for y,(values,colr) in enumerate(zip(groups,(GREEN,RED))):
            offsets=((np.arange(len(values))*7)%len(values)/len(values)-.5)*.46
            ax.scatter(values,y+offsets,s=32,color=colr,alpha=.48,edgecolor="none")
            med=np.median(values)
            ax.scatter([med],[y],c=colr,edgecolor="white",s=98,marker="D",zorder=4)
            ax.text(med,y+.32,f"{med:.{precision}f}{unit}",ha="center",va="bottom",color=colr,weight="bold")
        ax.set(yticks=[0,1],yticklabels=[f"成功  {len(groups[0])} 段",f"回退  {len(groups[1])} 段"],
               ylim=(-.41,1.77),xlim=(-extent*.105,extent*1.06),xlabel=f"单位   {unit.strip()}")
    save(fig,"08_gc_deceleration.png")


def main():
    OUT.mkdir(exist_ok=True)
    setup_plot()
    data = {i:load_trial(i,f) for i,f in enumerate(FILES,1)}
    gait(data)
    pause_and_loss(data)
    updates(data)
    timing_figure(data)
    phase_figure(data)
    phase_detail(data)
    comparison = cycle_comparison(data)
    left = data[3]["data"]
    pair = consecutive_cycles(left, comparison)
    compare_waveforms(left, pair)
    compare_deceleration(left, pair, comparison)
    app = rows(source(GUI, "app_crash_20261214_210333.log"))
    baseline = {"ack_ms":1000*(events(app,"Parameter update accepted")-events(app,"Applying settings:"))}
    for trial in ("210443","210654"):
        _,tc = gui_table(14,trial)
        baseline[trial] = dict(hz=(len(tc)-1)/np.ptp(tc), max_ms=np.max(np.diff(tc))*1000)
    report = dict(trials={i:r["stats"] for i,r in data.items()}, no_motor=baseline,
                  gc_comparison=comparison, sha256=INPUT)
    (OUT/"summary.json").write_text(json.dumps(report, ensure_ascii=False, indent=2,
        default=lambda x:x.tolist(), allow_nan=False)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
