"""读取两轮原始记录，复算 12 月 2 日手动台架报告并绘图。"""
from collections import defaultdict
import csv
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path
import re

import numpy as np
from scipy.signal import find_peaks
from analyze_encoder_experiment_20261125 import FIELD, STAMP, array_runs, setup_plot, plt

ROOT = Path(__file__).resolve().parents[2]
RAW = ROOT / "logs"
SAVED = ROOT / "Python_GUI/Saved_Data"
FIG = ROOT / "doc/assets/dofc_bench_20261202"
ORIGIN = datetime(2026, 12, 2, tzinfo=timezone(timedelta(hours=8))).timestamp()
TAGS = re.compile(r"\[(\w+)\]")


def serial(name):
    grouped = defaultdict(list)
    for line in (RAW/name).read_text(encoding="utf-8", errors="replace").splitlines():
        ts, tag = STAMP.match(line), TAGS.search(line)
        if not (ts and tag):
            continue
        h, m, s = map(float, ts.groups())
        record = dict((k, float(v)) for k, v in FIELD.findall(line[tag.end():]))
        record["host"] = h*3600 + m*60 + s
        grouped[tag[1]].append(record)
    return grouped


def gui(suffix):
    with (SAVED/f"trial_20261202_{suffix}.csv").open(encoding="utf-8-sig", newline="") as f:
        records = list(csv.DictReader(f))
    cols = {k: np.array([r[k] for r in records], dtype=str if "Source" in k else float)
            for k in records[0]}
    cols["host"] = cols["epoch"] - ORIGIN
    return cols


def col(rows, key):
    return np.array([r[key] for r in rows])


def align(rows):
    # G 和紧随其后的 GC 携带同一 seq/ep，GC 自带 log_us。其余通道用板上打印时间精确联结。
    for side in ("65", "33"):
        gc = rows["GC"+side]
        g = rows["G"+side]
        assert len(g) == len(gc)
        for a, b in zip(g, gc):
            assert (a["seq"], a["ep"]) == (b["seq"], b["ep"])
            a["log_us"] = b["log_us"]
    x = col(rows["GD"], "log_us")/1e6
    host = col(rows["GD"], "host")
    assert np.all(np.diff(x) > 0)
    fit = np.polyfit(x, host, 1)
    resid = host - np.polyval(fit, x)
    good = np.abs(resid - np.median(resid)) < .05
    fit = np.polyfit(x[good], host[good], 1)
    for tag in ("M65", "M33", "G65", "G33", "GC65", "GC33"):
        assert np.array_equal(col(rows[tag], "log_us"), col(rows["GD"], "log_us")), tag
    return np.polyval(fit, x)-1080


def spans(t, mask, n=1):
    return [[round(float(t[a]), 3), round(float(t[b-1]), 3), int(b-a)]
            for a,b in array_runs(mask) if b-a>=n]


def nominal_torque(t, left, right):
    # 把 USB 抽样位置线性插值，再按台架默认参数复算门控全开时的命令。
    u = np.arange(t[0], t[-1], .002)
    def low_pass(position):
        raw = np.interp(u, t, position)
        y = raw.copy()
        alpha = -np.expm1(-.002/.05)
        for i in range(1, len(y)):
            y[i] = y[i-1] + alpha*(raw[i] - y[i-1])
        return y
    delta = np.sin(low_pass(right)) - np.sin(low_pass(left))
    target = np.clip(.5*np.interp(u-.1, u, delta), -.5, .5)
    y = np.zeros_like(target)
    for i in range(1, len(y)):
        y[i] = y[i-1] + np.clip(target[i]-y[i-1], -.01, .01)
    return np.interp(t, u, y)


def error_metrics(actual, ref):
    return {"mae":float(np.mean(abs(actual-ref))), "corr":float(np.corrcoef(actual,ref)[0,1])}


def motor_events():
    log = (SAVED/"logs/device_manager_20261202_000937.log").read_text(encoding="utf-8")
    events = []
    for line in log.splitlines():
        if "Motor OFF: writing" in line or "Motor ON: writing" in line:
            h,m,s = map(float,line[11:23].split(":"))
            events.append(3600*h+60*m+s)
    assert len(events)==3
    return events


def analyze():
    r = serial("serial_rx_20261202_001808_B_8c11.log")
    t = align(r)
    left, right = col(r["M65"],"Pr"), col(r["M33"],"Pr")
    gd = r["GD"]
    cmd = col(gd,"cmdL")
    assert np.array_equal(cmd, col(gd,"L")) and np.array_equal(-cmd, col(gd,"cmdR"))
    assert np.array_equal(-cmd, col(gd,"R"))
    assert all(np.all(col(gd,k)==val) for k,val in (("out",1),("cfg",1),("lock",0),("link",1)))
    d1, d2 = gui("001212"), gui("001803")
    for d in (d1,d2):
        assert np.allclose(d["Desired Torque (L)"],-d["Desired Torque (R)"])
    nominal = nominal_torque(t,left,right)
    steady = (t>=39)&(t<62)
    normal = steady & (col(gd,"gate")==1)
    active = (t>=37.8)&(t<=66.7)
    stop = np.flatnonzero(np.maximum(abs(col(r["M65"],"V")), abs(col(r["M33"],"V")))>.04)[-1]+1
    zero = np.flatnonzero(cmd!=0)[-1]+1
    m = {"snapshot_count":len(t),"max_gap_s": float(np.diff(t).max()),
         "median_gap_s":float(np.median(np.diff(t))),"reduced_gate_steady":int((steady&~normal).sum()),
         "steady_count":int(steady.sum()),
         "motion_angle_corr":float(np.corrcoef(left[steady],right[steady])[0,1]),
         "cmd_nonzero":int(np.count_nonzero(cmd)),"at_limit": int(np.sum(abs(cmd)==.5)),
         "valid_runs": spans(t,col(gd,"ok")==1), "theory":error_metrics(nominal[normal],cmd[normal]),
         "steady_gate1_count":int(normal.sum()),"stop_s":float(t[stop]),"zero_s":float(t[zero]),
         "stop_cmd":float(cmd[stop]),"zero_tail_s":float(t[-1]-t[zero]),"stop_max":float(max(abs(cmd[stop:]))),
         "gui2_sources":sorted(set(d2["Torque Source (L)"]))}
    peaks = {}
    for side,label in (("65","L"),("33","R")):
        mot,g,c = r["M"+side],r["G"+side],r["GC"+side]
        assert np.all(col(mot,"ep")==3) and all(np.all(col(mot,k)==1) for k in ("valid","pv","en"))
        pos=col(mot,"Pr")
        pk=find_peaks(pos,prominence=.25,distance=11)[0]
        for prominence in (.2,.3):
            assert len(find_peaks(pos,prominence=prominence,distance=11)[0])==len(pk)
        peaks[side]=pk
        ref=col(gd,"cmd"+label)
        est=col(mot,"est")
        go=col(g,"ok")==1
        co=col(c,"ok")==1
        assert np.array_equal(go,co)
        events=t[1:][np.diff(col(c,"cy"))==1]
        assert np.all(np.isin(np.diff(col(c,"cy")),[0,1]))
        # 每个计数事件配给最近的同侧角度正峰，检查是否有重复计数。
        closest=abs(events[:,None]-t[pk]).argmin(axis=1)
        power=ref*col(mot,"V")
        m[side]={"peak_times":t[pk].tolist(),"freq_peaks":float(1/np.median(np.diff(t[pk]))),
                 "freq_g":float(np.median(col(g,"hz")[go])), "phase_valid":spans(t,go),
                 "peak_count":len(pk),
                 "capture_after_first_peak":float(t[np.flatnonzero(go)[0]]-t[pk[0]]),
                 "cycles":int(col(c,"cy")[-1]),"unique_paired_peaks":int(len(set(closest))),
                 "phase_peak_match_absmax_s":float(np.max(abs(events-t[pk[closest]]))),
                 "phase_peak_match_median_s":float(np.median(events-t[pk[closest]])),
                 "est_tracking":error_metrics(est[active],ref[active]),
                 "est_range":[float(est.min()),float(est.max())],
                 "work_pos":float(np.trapezoid(np.maximum(power[steady],0),t[steady])),
                 "work_neg":float(np.trapezoid(np.minimum(power[steady],0),t[steady])),
                 "feedback_hz":float(np.ptp(col(mot,"seq"))*1e6/np.ptp(col(mot,"rx_us")))}
    ev=motor_events()
    h=d1["host"]; on=d1["Desired Torque (L)"]!=0
    pauses=[]
    for e,end in ((ev[0],ev[1]),(ev[2],h[-1]+.001)):
        during=(h>=e)&(h<end)
        z=np.flatnonzero(during & on)[-1]+1
        pauses.append({"event":e,"last_nonzero":float(d1["Desired Torque (L)"][z-1]),
                       "first_stable_zero_after_ms":float((h[z]-e)*1000),
                       "zero_records":int(np.sum(during & (h>=h[z]))),
                       "pre_1s_peak":float(np.max(abs(d1["Desired Torque (L)"][(h>=e-1)&(h<e)])))})
    m["pauses"]=pauses
    m["restart_nonzero_s"]=float(h[np.flatnonzero((h>ev[1])&on)[0]]-ev[1])
    # 比较两个独立传输通道，使用同一电脑墙钟，不强行将两条曲线移到完全重合。
    tg=d2["host"]-1080; sel=(tg>=39)&(tg<62)
    m["gui_serial"]=error_metrics(d2["Desired Torque (L)"][sel],np.interp(tg[sel],t,cmd))
    for label,d in (("trial1",d1),("trial2",d2)):
        m[label]={"rows":len(d["host"]), "first_s":float(d["host"][0]),"last_s":float(d["host"][-1]),
                  "max_gap":float(np.diff(d["host"]).max()), "peak":float(np.max(abs(d["Desired Torque (L)"])))}
        for side in ("L","R"):
            assert np.all(d[f"Gait/100 ({side})"]==-.01)
    return r,t,peaks,nominal,d1,d2,ev,m


def save(fig,name):
    fig.align_ylabels()
    fig.savefig(FIG/name,dpi=150,bbox_inches="tight",facecolor="white")
    plt.close(fig)


def figures(r,t,peaks,theory,d1,d2,ev,m):
    setup_plot()
    blue,red,green,gray="#17649a","#c44830","#138365","#5e6570"
    gd=r["GD"]; cmd=col(gd,"cmdL")
    def legend(ax):
        ax.legend(loc="upper right",ncols=2,fontsize=9,framealpha=.90)
    fig,axs=plt.subplots(3,1,figsize=(10.4,7.6),sharex=True,layout="constrained")
    fig.suptitle("第二轮 · 双髋手动交替与停止",weight="bold")
    for side,label,color in (("65","左",blue),("33","右",red)):
        axs[0].plot(t,np.degrees(col(r["M"+side],"Pr")),color=color,label=label+"髋")
    axs[1].plot(t,cmd,color=blue,label="左髋命令")
    axs[1].plot(t,-cmd,color=red,label="右髋命令")
    axs[1].axhline(.5,ls=":",c=gray); axs[1].axhline(-.5,ls=":",c=gray)
    axs[2].step(t,col(gd,"ok"),where="post",color=green,label="DOFC 有效")
    axs[2].set_yticks([0,1],["无效","有效"]); axs[2].set_ylim(-.14,1.3)
    axs[0].set_ylabel("相对角度（°）"); axs[1].set_ylabel("关节命令（N·m）")
    for ax in axs:
        ax.axvline(m["zero_s"],ls="--",c=gray,lw=1);legend(ax)
    axs[-1].set_xlim(34,72);axs[-1].set_xlabel("距 00:18:00 的时间（s）")
    save(fig,"01_wave.png")

    fig,axs=plt.subplots(3,1,figsize=(10.4,7.5),sharex=True,layout="constrained")
    fig.suptitle("取 5 秒看细节 · 双髋角度如何变成电机命令",weight="bold")
    for side,label,color in (("65","左",blue),("33","右",red)):
        axs[0].plot(t,np.degrees(col(r["M"+side],"Pr")),label=label+"髋",color=color)
    axs[1].plot(t,cmd,c=blue,lw=2.6,label="Teensy 左髋命令")
    axs[1].plot(t,theory,c="#e29a24",ls="--",label="按门控全开复算")
    i=np.argmin(abs(t-47.106))
    axs[1].annotate(f"门控降至 {col(gd,'gate')[i]:.2f}",xy=(t[i],cmd[i]),
                    xytext=(47.32,-.34),fontsize=9,arrowprops={"arrowstyle":"->","color":gray})
    axs[2].plot(t,cmd,c=blue,lw=2.2,label="左髋命令")
    axs[2].plot(t,col(r["M65"],"est"),c=green,label="左髋电流力矩估计")
    axs[2].scatter(d2["host"]-1080,d2["Desired Torque (L)"],s=6,c=gray,alpha=.65,label="GUI 收到的左髋命令")
    axs[0].set_ylabel("相对角度（°）")
    for ax in axs[1:]: ax.set_ylabel("力矩（N·m）")
    for ax in axs: legend(ax)
    axs[-1].set_xlim(45,50);axs[-1].set_xlabel("距 00:18:00 的时间（s）")
    save(fig,"02_tracking.png")

    fig,axes=plt.subplots(3,2,figsize=(12,8),sharex=True,layout="constrained")
    fig.suptitle("第二轮 · 用编码器角度正峰核对相位和计数",weight="bold")
    for j,(side,label,color) in enumerate((("65","左髋 65",blue),("33","右髋 33",red))):
        ax,bx,cx=axes[:,j]; ax.set_title(label)
        p=np.degrees(col(r["M"+side],"Pr")); idx=peaks[side]
        ax.plot(t,p,c=color);ax.scatter(t[idx],p[idx],c=color,s=17,label="角度正峰");legend(ax)
        for tag,name,style in (("G","G 原始相位",color),("GC","GC 控制相位",green)):
            data=r[tag+side]; good=col(data,"ok")==1
            phi=col(data,"ph")*100/(2*np.pi)
            if tag=="G":
                vals=np.where(good,phi,np.nan)
                vals[np.r_[False,np.abs(np.diff(phi))>50]]=np.nan
                bx.plot(t,vals,c=style,label=name,lw=1.7)
            else:
                bx.scatter(t[good],phi[good],label=name,s=6,alpha=.65,color=style)
        legend(bx); bx.set_yticks([0,50,100]);bx.set_ylim(-5,110)
        cy=col(r["GC"+side],"cy")
        cx.step(t,cy,where="post",c=green,label=f"最终 {int(cy[-1])} 圈");legend(cx)
        if side=="33":
            for panel in (ax,bx,cx):panel.axvspan(58.353,58.958,color="#e8b64e",alpha=.26)
        cx.set_xlabel("距 00:18:00 的时间（s）");cx.set_xlim(37,68)
    for ax,label in zip(axes[:,0],["相对角度（°）","有效相位（%）","GC 累计周期"]):ax.set_ylabel(label)
    save(fig,"03_phase.png")

    fig,axes=plt.subplots(1,2,figsize=(10.6,3.9),sharey=True,layout="constrained")
    fig.suptitle("第一轮 · GUI 发送 Pause 前后",weight="bold")
    for j,(ax,e) in enumerate(zip(axes,[ev[0],ev[2]])):
        x=d1["host"]-e; pick=(x>=-.55)&(x<=.4)
        for side,color in (("L",blue),("R",red)):
            ax.plot(x[pick],d1[f"Desired Torque ({side})"][pick],".-",c=color,label="左髋命令" if side=="L" else "右髋命令")
        ax.axvline(0,c=gray,ls="--");ax.set_title(f"第 {j+1} 次暂停 · 首个持续零值约 {m['pauses'][j]['first_stable_zero_after_ms']:.0f} ms")
        ax.set_xlabel("相对 GUI 发出 Motor OFF 的时间（s）");legend(ax)
    axes[0].set_ylabel("GUI 关节命令（N·m）")
    save(fig,"04_pause.png")


if __name__=="__main__":
    FIG.mkdir(parents=True,exist_ok=True)
    results=analyze()
    figures(*results)
    print(json.dumps(results[-1],ensure_ascii=False,indent=2))
