"""复核 12 月 15 日无人台架及 14 日末轮。运行本文件生成统计和两张图，不访问设备。"""
from collections import defaultdict
import csv
from hashlib import sha256
import json
import re

import numpy as np
from analyze_dofc_walk_20261214 import (
    ROOT, RAW, GUI, FIG as OLD, STAMP, FIELD, TAG, ZERO, sec, stamp, rows,
    col, combine, spans, setup_plot, plt,
)

OUT = ROOT / "doc/assets/dofc_bench_20261215"
INPUT = {}
SIDES = (("65", -1), ("33", 1))  # 还原为电机的原始正方向
BLUE, RED, GREEN = "#11678a", "#b3422c", "#007562"


def source(folder, name):
    path = folder / name
    if not path.exists():
        path = next(folder.rglob(name))
    INPUT[str(path.relative_to(ROOT).as_posix())] = sha256(path.read_bytes()).hexdigest()
    return path


def serial(name):
    tags = defaultdict(list)
    for i, line in enumerate(rows(source(RAW, name)), 1):
        if not STAMP.match(line):
            continue
        for tag in TAG.finditer(line):
            fields = {k: float(v) for k, v in FIELD.findall(line[tag.end():])}
            tags[tag[1]].append(dict(fields, host=sec(line[:12]), line=i))
    return tags


def read_csv(day, suffix):
    path = source(GUI, f"trial_202612{day}_{suffix}.csv")
    with path.open(encoding="utf-8-sig", newline="") as f:
        table = list(csv.DictReader(f))
    # 沿用 14 日脚本的日内时钟，两个日期各自计算，绝不跨日插值。
    t = col(table, "epoch").astype(float) - ZERO - (day - 14) * 86400
    cmd, est, right, er = (col(table, k).astype(float) for k in (
        "Desired Torque (L)", "Torque Feedback (L)", "Desired Torque (R)", "Torque Feedback (R)"))
    dt = np.diff(t)
    assert min(dt) >= 0
    missing = ~np.isfinite(est) | ~np.isfinite(er)
    if day == 15:
        assert np.allclose(cmd, -right) and not np.any(cmd[missing])
    stats = dict(rows=len(t), hz=1/np.mean(dt), max_ms=max(dt)*1000, over_100ms=sum(dt > .1),
                 first=stamp(t[0]), last=stamp(t[-1]), missing=sum(missing),
                 missing_start=stamp(t[missing][0]) if missing.any() else None)
    return t, cmd, stats


def masks(d):
    on = (d["M65en"] == 1) & (d["M33en"] == 1) & (d["M65st"] == 2)
    moving = (on & (d["M65valid"] == 1) & (d["M33valid"] == 1)
              & (np.maximum(abs(d["M65V"]), abs(d["M33V"])) > .5))
    return on, moving


def bench_stats(b, d, events):
    t, us, cmd = d["host"], d["log_us"], d["cmdL"]
    on, mv = masks(d)
    dt = np.diff(us, append=us[-1])/1e6
    lock = d["lock"] == 1
    same = on[1:] & on[:-1]
    # 约 50 ms 中通常有 24–25 帧。只比较等长窗口，排除暂停、重启和串口抽样间隔变长。
    comparable = same & (np.diff(us) >= 49000) & (np.diff(us) <= 51500)
    few = np.zeros_like(same)
    assert np.array_equal(d["M65en"], d["M33en"])
    assert np.allclose(cmd, -d["cmdR"]) and not np.any(cmd[lock | ~on])
    a = dict(enabled_s=sum(dt[on]), samples=sum(on), motion=sum(mv),
             motion_cmd=sum(mv & (cmd != 0)), motion_over_005=sum(mv & (abs(cmd) >= .05)),
             motion_locked=sum(mv & lock), lock_starts=sum(np.diff(lock.astype(int)) > 0),
             config_or_link_lost=sum(on & ((d["cfg"] == 0) | (d["link"] == 0))),
             peak=max(abs(cmd)), skew_max_ms=max(abs(d["M65rx_us"][on]-d["M33rx_us"][on]))/1000,
             active_bins=sum(comparable), segments=[])
    for s, sign in SIDES:
        prefix = "M"+s
        raw = np.round(sign*np.degrees(d[prefix+"P"]), 1)
        seq = np.diff(d[prefix+"seq"])
        few |= comparable & (seq < 24)
        x = [float(e["prev_deg"]) for e in events if e["side"] == s]
        side_moving = mv & (abs(d[prefix+"V"]) > .5)
        nearest = np.min(abs(raw[side_moving, None]-np.array(x)[None, :]), axis=0)
        # 只比较同侧同一时刻的串口电流估计和命令，不将电流估计当作测力计。
        actual = d[prefix+"est"][cmd != 0]
        target = d["cmdL" if s == "65" else "cmdR"][cmd != 0]
        a[s] = dict(angle_deg=[min(raw[on]), max(raw[on])], vel_p95=np.percentile(abs(d[prefix+"V"][on]), 95),
                    age_max_ms=max(d[prefix+"age"][on]), invalid=sum(on & (d[prefix+"valid"] == 0)),
                    feedback_hz=seq[same].sum()/np.diff(us)[same].sum()*1e6,
                    ep_change_bins=sum(same & (np.diff(d[prefix+"ep"]) != 0)),
                    why4=sum(r["why"] == 4 and r["host"] <= t[-1] for r in b["PE"+s]),
                    near_old=sum(nearest <= .5), worst_nearest_deg=max(nearest),
                    command_estimate_mae=np.mean(abs(actual-target)),
                    command_estimate_r=np.corrcoef(actual, target)[0, 1])
    a["sparse_bins"] = sum(few)
    for i, j in spans(on):
        assert i > 0 and j < len(t)
        nz = np.flatnonzero(cmd[i:j]) + i
        a["segments"].append(dict(begin=stamp(t[i]), disabled=stamp(t[j]),
            first_cmd=stamp(t[nz[0]]), last_cmd=stamp(t[nz[-1]]), duration_s=sum(dt[i:j]),
            peak=max(abs(cmd[i:j])), ep_start=[d["M"+s+"ep"][i] for s, _ in SIDES],
            left_at_start=np.round(-np.degrees(d["M65P"][i-1:i+1]), 1).tolist(),
            right_at_start=np.round(np.degrees(d["M33P"][i-1:i+1]), 1).tolist()))
    return a


def comms(b):
    active = col(b["T"], "st") == 2
    hz = np.diff(col(b["T"], "tx"))*1000/np.diff(col(b["T"], "ms"))
    return dict(i2c_median_hz=np.median(hz[active[1:] & active[:-1]]),
                i2c_tx=max(col(b["T"], "tx")), i2c_max_us=max(col(b["T"], "max")),
                loop_intervals=np.unique(col(b["LOOP"], "dt_avg")[active]).tolist(),
                work_max_us=max(col(b["LOOP"], "work_max")[active]),
                **{tag+"_"+k: max(col(b[tag], k)) for tag, fields in (
                    ("I2CA", "drop timeout submit_max service_max"), ("T", "fail pack"),
                    ("CAN", "bad overrun"), ("MC65", "fail"), ("MC33", "fail")) for k in fields.split()})


def plot_output(data, stats):
    f, axes = plt.subplots(3, 1, figsize=(11, 8.4), height_ratios=(1, 1.25, 1.25), layout="constrained")
    a, b, c = axes
    a.set_title("明显运动采样中，左髋非零命令占多少？", loc="left", weight="bold", pad=12)
    for j, key in enumerate(stats):
        z = stats[key]
        rate, locked = (100*z[k]/z["motion"] for k in ("motion_cmd", "motion_locked"))
        a.barh(j, 100, height=.59, color="#e0e7ed")
        a.barh(j, rate, height=.59, color=GREEN)
        a.text(rate/2, j, f"{rate:.1f}%", color="white", ha="center", va="center", weight="bold")
        if locked:
            a.barh(j, locked, height=.59, left=100-locked, color=RED)
            a.text(100-locked/2, j, f"锁止  {locked:.1f}%", ha="center", va="center", color="white")
    a.set(yticks=[0,1,2], yticklabels=["12/14 行走末轮","12/15 台架一","12/15 台架二"],
          xlim=(0,100), ylim=(2.5,-.5), xticks=[])
    a.set_xlabel("绿色为非零命令，浅灰为未锁止的零命令。以双髋中任一侧速度超过 0.5 rad/s 的有效采样统计。", fontsize=10)
    d = data[-1]
    t = d["host"]-sec("14:50:44.000")
    sel = (t >= 0) & (t <= 10)
    for s, side, name, color in (("65","L","左髋",BLUE),("33","R","右髋",RED)):
        b.plot(t[sel], np.degrees(d["M"+s+"Pr"][sel]), color=color, lw=2, label=name)
        c.plot(t[sel], d["cmd"+side][sel], color=color, lw=1.9, label=name+"命令")
        c.scatter(t[sel], d["M"+s+"est"][sel], color=color, s=9, alpha=.55, label=name+"电流估计")
    b.set_title("台架二  |  14:50:44 起的双髋运动与输出", loc="left", weight="bold", pad=12)
    b.set(ylabel="相对角度 Pr (°)", xticks=range(11))
    c.set(ylabel="关节力矩 (N·m)", xlabel="经过时间 (s)", xticks=range(11), ylim=(-.7,.7))
    for a in (b,c):
        a.set_xlim(0,10)
        a.axhline(0, color="#80909d", lw=.7)
        a.legend(ncol=4, loc="upper right", fontsize=9, framealpha=.95)
    b.margins(y=.22)
    save(f,"01_output.png")


def plot_angle(data, events):
    f, axes = plt.subplots(2, 2, figsize=(11,6.5), height_ratios=(1.35,1), layout="constrained")
    prev, first, second = data
    for i,(d,zero,title) in enumerate(((prev, "17:33:21.019", "12/14 运行中，两次右髋采样之间出现跳变"),
                                       (first,"14:46:16.292","12/15 暂停时，右髋切换后保持新读数"))):
        a=axes[0,i]
        x=(d["host"]-sec(zero))*1000
        sel=abs(x)<255
        a.plot(x[sel], np.degrees(d["M33P"][sel]), "o", color=BLUE, ms=5)
        a.axvline(0, ls="--", color="#788798", lw=1)
        a.set_title(title, loc="left", weight="bold", fontsize=12)
        a.set(xlim=(-270,270), ylim=(-165,390), xlabel="相对事件时刻 (ms)", yticks=[-100,0,100,200,300])
        if not i:
            a.scatter([0],[290],marker="D",s=45,color=RED,zorder=3)
            a.text(0,325,"PE 原始帧  +290.0°",ha="center",color=RED,weight="bold")
            a.text(0,5,"M 采样在前后均为 −69.9°",ha="center",color=BLUE)
            a.set_ylabel("电机原始角度 (°)")
        else:
            a.text(-133,-42,"−104.6°",ha="center",color=BLUE)
            a.text(128,306,"+255.3°",ha="center",color=BLUE)
            a.text(0,105,"en 从 1 变为 0",ha="center",bbox=dict(facecolor="white",edgecolor="none"))
    for a, (s, sign), label in zip(axes[1], SIDES, ("左髋 65", "右髋 33")):
        x=np.array([float(r["prev_deg"]) for r in events if r["side"]==s])
        moving = masks(second)[1] & (abs(second["M"+s+"V"]) > .5)
        angles=np.round(sign*np.degrees(second["M"+s+"P"][moving]),1)
        a.set_title(label+"  |  昨日跳变前的角度，今天也经过", fontsize=11.8, loc="left", weight="bold")
        a.scatter(x,np.ones_like(x),color=RED,marker="|",s=340,lw=1.65)
        a.scatter(angles,np.zeros_like(angles),color=GREEN,marker="|",s=340,lw=1.1,alpha=.5)
        a.set(yticks=[0,1],yticklabels=["台架二运动","昨日跳变前"],ylim=(-.65,1.65),
              xlabel="同侧原始角度 (°)", xlim=(-165,-10),xticks=range(-160,0,20))
    save(f,"02_angle.png")


def plot_timing(data, series):
    f, grid = plt.subplots(2, 2, figsize=(11.5,5.15), sharex="col",
                          height_ratios=(1.35,1), layout="constrained")
    for i,(d,(tc,cmd,gui)) in enumerate(zip(data[1:],series[1:])):
        a,b=grid[:,i]
        t0=tc[0]
        t=d["host"]-t0
        end=tc[-1]-t0
        on, _ = masks(d)
        for start,stop in spans(~on):
            l=max(0,t[start])
            r=min(end,t[min(stop,len(t)-1)])
            if r-l>.5:
                for ax in (a,b):
                    ax.axvspan(l,r,color="#f6eacb",zorder=-1)
        a.plot(tc-t0,cmd,lw=1,color=BLUE)
        a.set(ylim=(-.84,.80),yticks=[-.5,0,.5],xlim=(0,end))
        a.set_title(f"台架{'一二'[i]}  |  {gui['first'][:8]} 起",weight="bold",loc="left")
        for k in np.flatnonzero(np.diff(on)!=0)+1:
            if t[k]<1: continue
            a.text(t[k],.59,"Play" if on[k] else "Pause",ha="right" if t[k]>end-20 else "center",
                   color="#775106",fontsize=10,weight="bold")
        dt=np.diff(tc)*1000
        b.scatter(tc[1:]-t0,dt,s=2,color=GREEN,alpha=.45,lw=0)
        b.set(ylim=(0,110),yticks=[0,25,50,75,100],xlabel="CSV 经过时间 (s)")
        b.axhline(100,c=RED,lw=1,ls="--")
        b.text(end*.49,81,f"最长间隔 {max(dt):.1f} ms",weight="bold",fontsize=10,color=GREEN)
        if gui["missing_start"]:
            x=sec(gui["missing_start"])-t0
            for ax in (a,b):
                ax.axvspan(x,end,color="#e79d92",alpha=.75)
            a.annotate("反馈值缺失，CSV 仍在写",xy=(x+.5,-.12),xytext=(end-43,-.68),
                       fontsize=9,ha="center",va="center",color="#832f20",
                       bbox=dict(facecolor="white",alpha=.95,edgecolor="none"),
                       arrowprops=dict(arrowstyle="->",color=RED, connectionstyle="angle,angleA=0,angleB=90"))
    grid[0,0].set_ylabel("GUI 左髋命令 (N·m)")
    grid[1,0].set_ylabel("相邻行间隔 (ms)")
    save(f,"03_gui.png")



def save(f,name):
    f.savefig(OUT/name, dpi=160,bbox_inches="tight",facecolor="white")
    plt.close(f)


def main():
    OUT.mkdir(exist_ok=True)
    with source(OLD,"angle_events.csv").open(encoding="utf-8") as file:
        events=list(csv.DictReader(file))
    prev = serial("serial_rx_20261214_173202_A_eccf.log")
    board = serial("serial_rx_20261215_144348_B_193f.log")
    nano = serial("serial_rx_20261215_144350_A_3897.log")
    app = rows(source(GUI/"logs","app_crash_20261215_144323.log"))
    ble = rows(source(GUI/"logs","device_manager_20261215_144325.log"))
    # 两轮共用两份串口文件，以 End 后板上时钟归零的位置切开。
    reset, = np.flatnonzero(np.diff(col(board["GD"],"log_us")) < 0) + 1
    cut = board["GD"][reset]["host"]
    boards = [{k: [r for r in v if (r["host"] < cut) == first] for k,v in board.items()}
              for first in (True,False)]
    data = [combine(b) for b in (prev, *boards)]
    series = [read_csv(14,"173255"), read_csv(15,"144453"), read_csv(15,"144849")]
    stats = {}
    for label, b, d, (times, cmd, gui) in zip(("walk_last","bench1","bench2"),(prev,*boards),data,series):
        a = stats[label] = bench_stats(b,d,events)
        a.update(csv=gui)
        if b is prev:
            continue
        a.update(communication=comms(b), buttons=[])
        t=d["host"]
        for line in app:
            msg = line.split("|")[-1].strip()
            ts = sec(line[11:23])
            if not t[0] <= ts <= t[-1]:
                continue
            if msg == "Ending trial...":
                state = d["M65st"] == 1
            elif msg in ("Turning motors ON","Turning motors OFF"):
                state = d["M65en"] == int(msg.endswith(" ON"))
            else:
                continue
            k = np.flatnonzero(state & (t >= ts))[0]
            row = dict(button=msg, time=stamp(ts), first_seen=stamp(t[k]),
                       log_line=int(d["M65line"][k]))
            if msg.endswith(" OFF"):
                row["prior_zero_s"]=ts-times[(times<ts)&(cmd!=0)][-1]
            a["buttons"].append(row)
        a["paused_moving"]=sum((d["M65en"]==0)&(d["M65st"]==2)&(d["M65valid"]==1)&
                               (d["M33valid"]==1)&(np.maximum(abs(d["M65V"]),abs(d["M33V"]))>.5))
        invalid = ((d["M65valid"]==0)&(d["M33valid"]==0)&(t>=times[0])&(t<=times[-1]))
        if any(invalid):
            k=np.flatnonzero(invalid)[0]
            a["invalid_start"] = dict(time=stamp(t[k]), seq=[d["M"+s+"seq"][k] for s,_ in SIDES])
    def between(k, idx):
        t=series[idx][0]
        return [x for x in nano[k] if t[0] <= x["host"] <= t[-1]]
    radio = dict(nano_logs_during_csv=[len(between("N", i)) for i in [1,2]],
                 connect_fail=[line[11:23] for line in ble if "Connect attempt failed" in line],
                 connected=[line[11:23] for line in ble if "Successfully connected" in line],
                 handshakes=[line[11:23] for line in app if "Handshake payload received" in line],
                 updates=sum("Applying settings" in line for line in app),
                 px_count=len(board["PX33"])+len(board["PX65"]),
                 nano2={tag: {k:max(x[k] for x in nano[tag] if cut<=x["host"]<sec("14:51:30.000"))
                              for k in keys.split()} for tag,keys in
                        [("N","rx bad ov"),("NBLE","ok fail defer"),("NACL","blocked")]})
    assert all(len(board[tag]) == len(board["GD"]) for tag in ("M65","M33","GC65","GC33"))
    setup_plot()
    plot_output(data,stats)
    plot_angle(data,events)
    plot_timing(data,series)
    (OUT/"summary.json").write_text(json.dumps(
        dict(results=stats,radio=radio,sha256=INPUT), ensure_ascii=False, indent=2,
        default=lambda x:x.item(), allow_nan=False)+"\n", encoding="utf8")
    for key,item in stats.items():
        print(key, item["motion_cmd"], "/", item["motion"], item.get("buttons"))
    print(radio)


if __name__ == "__main__":
    main()
