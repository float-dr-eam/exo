"""12 月 14 日五轮实验复核。用仓库根目录的 logs 和 Python_GUI/Saved_Data 原始副本重绘。"""
from collections import defaultdict
import csv
from datetime import datetime, timezone, timedelta
from hashlib import sha256
import json
from pathlib import Path
import re

import numpy as np
from analyze_encoder_experiment_20261125 import setup_plot, plt, STAMP, FIELD

ROOT = Path(__file__).resolve().parents[2]
RAW = ROOT / "logs"
GUI = ROOT / "Python_GUI/Saved_Data"
FIG = ROOT / "doc/assets/dofc_walk_20261214"
TZ = timezone(timedelta(hours=8))
ZERO = datetime(2026, 12, 14, 17, tzinfo=TZ).timestamp()
TAG = re.compile(r"\[(\w+)\]")
PAIRS = {1: ("170521", "170519"), 4: ("172743", "172741"), 5: ("173202", "173204")}
CSV = ("170604", "171441", "172147", "172828", "173255")
APPS = ("170507", "171422", "172124", "172748", "173230")


def sec(s):
    h, m, t = map(float, s.split(":"))
    return (h-17)*3600 + m*60 + t


def stamp(t):
    return datetime.fromtimestamp(ZERO+round(float(t), 3), TZ).strftime("%H:%M:%S.%f")[:-3]


def rows(path):
    return path.read_text(encoding="utf-8-sig", errors="replace").splitlines()


def serial(suffix):
    path, = RAW.glob(f"serial_rx_20261214_{suffix}_*.log")
    tags = defaultdict(list)
    params = []
    for no, line in enumerate(rows(path), 1):
        if not STAMP.match(line):
            continue
        t = sec(line[:12])
        p = re.search(r"joint_id: (\d+), CONTROLLER_ID: 11, PARAM_INDEX: (\d+), PARAM_VALUE: ([\d.]+)", line)
        if p:
            params.append((line[:12], int(p[1]), int(p[2]), float(p[3])))
        tag = TAG.search(line)
        if tag:
            r = {k: float(v) for k,v in FIELD.findall(line[tag.end():])}
            tags[tag[1]].append(dict(r, host=t, line=no))
    return tags, params


def col(r, key):
    return np.array([x[key] for x in r])


def spans(mask):
    edges = np.diff(np.r_[0, np.asarray(mask, int), 0])
    return list(zip(np.flatnonzero(edges==1), np.flatnonzero(edges==-1)))


def read_gui(suffix, app):
    with (GUI / f"trial_20261214_{suffix}.csv").open(encoding="utf-8-sig", newline="") as f:
        r = list(csv.DictReader(f))
    t = col(r, "epoch").astype(float) - ZERO
    cmd = col(r, "Desired Torque (L)").astype(float)
    rt = col(r, "Desired Torque (R)").astype(float)
    log = rows(GUI / "logs" / f"app_crash_20261214_{app}.log")
    events = [(sec(l[11:23]),l.split("|")[-1].strip()) for l in log if l.startswith("2026-12-14")]
    dt = np.diff(t)
    i = dt.argmax()
    assert np.all(dt >= 0)
    close = [x for x,msg in events if "CSV file closed" in msg]
    meta = dict(start=stamp(t[0]), end=stamp(t[-1]), rows=len(r), hz=(len(t)-1)/np.ptp(t),
                max_gap_s=dt[i], gap=[stamp(t[i]),stamp(t[i+1])], over_100ms=int(sum(dt>.1)),
                over_250ms=int(sum(dt>.25)), peak=max(abs(cmd)), peak_R=max(abs(rt)),
                close_after_last_s=close[0]-t[-1] if close else None, marks=sorted(set(col(r,"mark"))))
    return t,cmd,events,meta


def combine(tags):
    # 采集末尾两板重启。以板上时钟回退切开启动段，保留实验中的第一次启动。
    gd = tags["GD"]
    restart = np.flatnonzero(np.diff(col(gd,"log_us")) < 0)
    if restart.size:
        gd = gd[:restart[0]+1]
    d = {k: col(gd, k) for k in gd[0]}
    us = d["log_us"]
    assert np.all(np.diff(us)>0)
    for side in ("65","33"):
        for prefix in ("M","GC","G"):
            tag = prefix+side
            group = tags[tag][:len(gd)]
            if prefix=="G":
                assert all(np.array_equal(col(group, k),d["GC"+side+k]) for k in ("seq","ep"))
            else:
                assert np.array_equal(col(group,"log_us"),us)
            for k in group[0]:
                d[tag+k] = col(group,k)
    return d


def windows(d):
    # 只计双侧使能且处于试验中的采样，停机后仍在打印的记录单独处理。
    t, us, cmd = d["host"], d["log_us"], d["cmdL"]
    on = (d["M65en"]==1)&(d["M33en"]==1)&(d["M65st"]==2)
    lock = d["lock"]==1
    assert np.all(cmd[lock]==0) and np.all(d["cmdR"][lock]==0)
    assert np.allclose(cmd,-d["cmdR"])
    dt = np.diff(us, append=us[-1])/1e6
    stats = []
    for a,b in spans(on):
        inds = np.arange(a,b)
        hits = inds[lock[a:b]]
        k = int(hits[0]) if hits.size else b
        nz = inds[cmd[a:b]!=0]
        item = dict(start=stamp(t[a]), last=stamp(t[b-1]), rows=b-a,
                    peak=max(abs(cmd[a:b])), nz_samples=len(nz),
                    nz_s=dt[nz].sum(), active_s=dt[a:b][d["ok"][a:b]==1].sum(),
                    first_nz=stamp(t[nz[0]]) if nz.size else None, last_nz=stamp(t[nz[-1]]) if nz.size else None,
                    locked_s=dt[hits].sum(), en_s=dt[a:b].sum(), lock=None)
        if k < b:
            assert np.all(lock[k:b])
            item.update(lock=stamp(t[k]), line=d["line"][k], after_play_s=(us[k]-us[a])/1e6,
                        skew_ms=abs(d["M65rx_us"][k]-d["M33rx_us"][k])/1000,
                        ep=[d[tag+"ep"][k]-d[tag+"ep"][k-1] for tag in ("M65","M33")],
                        link_at_lock=d["link"][k], cfg_at_lock=d["cfg"][k])
        stats.append(item)
    return stats


def metrics(tags,d):
    on = (d["M65en"]==1)&(d["M33en"]==1)&(d["M65st"]==2)
    valid = on & (d["M65valid"]==1)&(d["M33valid"]==1)
    t = d["host"]
    mask = valid & (np.maximum(abs(d["M65V"]),abs(d["M33V"]))>.5)
    dt = np.diff(d["log_us"],append=d["log_us"][-1])/1e6
    result = dict(windows=windows(d), motion_n=int(mask.sum()), motion_locked=int(d["lock"][mask].sum()),
                  total_en=dt[on].sum(), locked=dt[on & (d["lock"]==1)].sum(),
                  median_dt_ms=np.median(dt[on])*1000, max_dt_ms=dt[on].max()*1000,
                  offlink_en=int(np.sum(on & (d["link"]==0))),
                  mismatch=[[stamp(t[a]),stamp(t[b-1])] for a,b in spans(on & (d["cfg"]==0))])
    result["motion_sensitivity"] = {}
    for limit in (.2,.5,1.0):
        moving = valid & (np.maximum(abs(d["M65V"]),abs(d["M33V"]))>limit)
        result["motion_sensitivity"][str(limit)] = [int(d["lock"][moving].sum()),int(moving.sum())]
    result["enabled"] = int(on.sum())
    result["locked_frames"] = int(d["lock"][on].sum())
    result["nonzero_frames"] = int(np.count_nonzero(d["cmdL"][on]))
    for side in ("65","33"):
        phase = "GC"+side
        result[phase] = dict(gc_valid=int(d[phase+"ok"][mask].sum()), g_valid=int(d["G"+side+"ok"][mask].sum()),
                             cy_rises=int(np.count_nonzero((np.diff(d[phase+"cy"],prepend=0)>0)&on)))
        jumps = [j for j in tags["PE"+side] if j["why"]==4 and j["host"]<=t[-1]]
        result["jump"+side] = dict(n=len(jumps),delta_deg=np.rad2deg([j["dP"] for j in jumps]).tolist())
    return result


def comms(tags, nano, d, events):
    # GUI 时间来自电脑。这里只核对按钮后 0.5 秒内是否采到两侧 en=0，不当成机械撤力时间。
    checks = []
    for t,msg in events:
        if msg not in ("Turning motors OFF","Ending trial..."):
            continue
        after=(d["host"]>=t)&(d["host"]<t+.5)
        seen=after & (d["M65en"]==0)&(d["M33en"]==0)
        checks.append(dict(at=stamp(t),event=msg,frames=after.sum(),both_off=bool(seen.any())))
    stats=dict(stop_checks=checks,last_sample=stamp(d["host"][-1]),last_en=d["M65en"][-1],
               i2c_timeout=max(col(tags["I2CA"],"timeout")), i2c_drop=max(col(tags["I2CA"],"drop")),
               can_overrun=max(col(tags["CAN"],"overrun")),
               can_tx_fails=[max(col(tags["MC"+s],"fail")) for s in ("65","33")],
               loop_avg_us=[r["dt_avg"] for r in tags["LOOP"] if r["st"]==2])
    # 只纳入试验中连续多个诊断窗口都没有发完一条消息、同时 I2C 计数在增加的时段。
    stats["stall"]=[]
    ble=nano["NBLE"]
    for i,j in spans(np.diff(col(ble,"ok"))==0):
        a,b=ble[i],ble[j]
        if b["host"]-a["host"]<9 or a["host"]<events[0][0]:
            continue
        rx=[r for r in nano["N"] if a["host"]-.1<=r["host"]<=b["host"]+.1]
        if len(rx)<2 or rx[0]["rx"]>=rx[-1]["rx"]:
            continue
        stats["stall"].append(dict(start=stamp(a["host"]),last=stamp(b["host"]),ok=a["ok"],
            i2c=[rx[0]["rx"],rx[-1]["rx"]],defer=[a["defer"],b["defer"]],
            full=[stamp(r["host"]) for r in nano["NACL"] if a["host"]-.1<=r["host"]<=b["host"]+.1
                  and r["pending"]==r["capacity"]]))
    return stats


def active_bout(d, restart):
    # 取一次启动后非零命令的首尾两帧，保留中间的零命令，绝不跨 Pause 或换段积分。
    nz = np.flatnonzero((d["host"]>sec(restart)) & (d["cmdL"]!=0))
    ix = slice(nz[0],nz[-1]+1)
    us, c = d["log_us"][ix],d["cmdL"][ix]
    t = (us-us[0])*1e-6
    assert max(np.diff(t))<.06 and not d["lock"][ix].any()
    for s in ("M65","M33"):
        assert d[s+"valid"][ix].all() and np.ptp(d[s+"ep"][ix])==0
    p = c*(d["M65V"][ix]-d["M33V"][ix])  # 两侧关节同号约定，右髋命令为左髋的相反数。
    summary = dict(start=stamp(d["host"][nz[0]]),end=stamp(d["host"][nz[-1]]),
                   span_s=t[-1], n=len(c), lo=c.min(), hi=c.max(), mean=c.mean(),
                   positive_J=np.trapezoid(np.maximum(p,0),t), negative_J=np.trapezoid(np.minimum(p,0),t),
                   net_J=np.trapezoid(p,t))
    for s,ref in (("M65",c),("M33",-c)):
        est = d[s+"est"][ix]
        summary[s]=dict(corr=np.corrcoef(est,ref)[0,1],mae=np.mean(abs(ref-est)),peak_est=max(abs(est)))
    return summary


def triggers(tags,d):
    events = []
    for k in np.where(np.diff(d["lock"])==1)[0]+1:
        # 用 Teensy 自身的微秒时钟找前后两次快照之间的原始 PE，避免电脑串口时间抖动。
        a,b = d["log_us"][k-1:k+1]
        ev = dict(at=stamp(d["host"][k]),gd_line=d["line"][k], board_us=b,
                  skew_ms=abs(d["M65rx_us"][k]-d["M33rx_us"][k])/1000,pe=[])
        for side in ("65","33"):
            for r in tags["PE"+side]:
                if a<r["rx_us"]<=b:
                    ev["pe"].append(dict(side=side,line=r["line"],why=r["why"],deg=np.degrees(r["dP"])))
            if d["M"+side+"age"][k]>40:
                nxt=next(r for r in tags["PE"+side] if r["rx_us"]>b)
                ev["next_pe"]=dict(side=side,why=nxt["why"],line=nxt["line"],
                    gap_ms=(nxt["rx_us"]-d["M"+side+"rx_us"][k])/1000)
        events.append(ev)
    return events


BLUE, RED, TEAL, GRAY, GOLD = "#166299","#b53732","#087968","#485d70","#ae6101"
PINK, PALE = "#fce7e5","#e6eaf0"


def label_axis(ax, t0, ticks):
    ax.set_xticks(ticks, [stamp(t0+x)[3:8] for x in ticks])
    ax.set_xlabel("电脑时间  17 时（分:秒）")


def finish(fig, filename):
    fig.savefig(FIG / (filename+".png"),dpi=160,facecolor="white",bbox_inches="tight",pad_inches=.16)
    plt.close(fig)


def overview(d):
    start=sec("17:32:56")
    x=d["host"]-start
    fig,ax=plt.subplots(3,1,figsize=(12.4,5.8),height_ratios=[1,1,.34],sharex=True,layout="constrained")
    ax[0].set_title("末轮  |  机构仍在动，五次锁止后两髋命令都归零",loc="left",fontsize=17,pad=30,weight="bold")
    ax[0].text(0,1.075,"红底为锁止，灰底为暂停。圆点标出首次采到锁止的时间，数字与表格对应。",transform=ax[0].transAxes,color=GRAY)
    valid=(d["M33valid"]==1)&(d["M65valid"]==1)
    speed=np.maximum(abs(d["M65V"]),abs(d["M33V"]))
    for j,(a,b) in enumerate(spans(d["lock"]==1),1):
        for q in ax[:2]:
            q.axvspan(x[a],x[b],color=PINK,lw=0)
            q.axvline(x[a],lw=1,c=RED)
        ax[0].text(x[a],.91,str(j),color="white",weight="bold",ha="center",va="center",
                   transform=ax[0].get_xaxis_transform(),bbox=dict(boxstyle="circle,pad=.18",fc=RED,ec="none"))
    for a,b in spans(d["M65en"]==0):
        for q in ax[:2]:
            q.axvspan(x[a],x[min(b,len(x)-1)],color=PALE,lw=0)
    ax[0].plot(x,np.where(valid,speed,np.nan),color=GRAY,lw=1)
    ax[0].set_ylabel("两髋较大绝对速度\n(rad/s)")
    ax[0].set_ylim(0,1.32*np.max(speed[(x>=0)&(x<318)&valid]))
    ax[1].axhline(0,c="#aab3bc",lw=.9)
    ax[1].plot(x,d["cmdL"],color=BLUE,lw=1.2)
    ax[1].set(ylim=(-.38,.69),ylabel="左髋命令\n(N·m)")
    ax[1].annotate("两侧参数已配齐，锁止仍在",xy=(sec("17:35:31.384")-start,0),xytext=(103,.42),
                   arrowprops={"arrowstyle":"->","color":GRAY},color=GRAY)
    ax[1].annotate("峰值 0.553",xy=(sec("17:37:59.192")-start,.553),xytext=(250,.51),
                   arrowprops={"arrowstyle":"->","color":BLUE},color=BLUE)
    for a,b in spans(d["cfg"]==0):
        ax[2].axvspan(x[a],x[b],fc="#f7dca6",lw=0)
        ax[2].text((x[a]+x[b])/2,.5,"调参中",ha="center",va="center",color=GOLD)
    ax[2].text(61,.5,"启动参数   K = 0.5，限幅 0.5 N·m",ha="center",va="center",color=GRAY)
    ax[2].text(237,.5,"两侧   K = 1，限幅 1 N·m",ha="center",va="center",color=TEAL)
    ax[2].set(yticks=[],xlim=(0,318.45),ylim=(0,1),ylabel="配置")
    label_axis(ax[2],start,np.arange(4,318,30))
    finish(fig,"01_lock")


def zoom(d,tags):
    fig,aa=plt.subplots(2,2,figsize=(12.5,5.6),height_ratios=[1,.78],layout="constrained")
    entries=np.where(np.diff(d["lock"])==1)[0]+1
    for j,k in enumerate(entries[:2]):
        t=(d["log_us"]-d["log_us"][k])/1e3
        m=(t>=-285)&(t<=285)
        for ax in aa[:,j]:
            ax.set(xlim=(-285,285),xticks=[-250,-125,0,125,250])
            ax.axvspan(0,285,fc=PINK,lw=0)
            ax.axvline(0,color=RED,lw=1)
        top,bottom=aa[:,j]
        bottom.plot(t[m],d["cmdL"][m],"o-",color=BLUE,ms=4,lw=1.8)
        bottom.set(xlabel="距首次采到锁止的时间 (ms)",ylabel="左髋命令 (N·m)")
        bottom.text(120,.77,"lock = 1",ha="center",transform=bottom.get_xaxis_transform(),color=RED)
        bottom.margins(y=.16)
        if not j:
            top.set_title("①  17:33:21  |  右髋一帧跳了 359.9°",loc="left",weight="bold",fontsize=14,pad=10)
            top.plot(t[m],np.degrees(d["M33P"][m]),"o-",color=TEAL,ms=4)
            pe=next(r for r in tags["PE33"] if r["why"]==4)
            at=(pe["rx_us"]-d["log_us"][k])/1000
            top.scatter([at],[np.degrees(pe["P"])],marker="D",s=47,color=RED,zorder=5)
            top.annotate("PE33 事件  +290.0°",(at,290),xytext=(28,248),color=RED,
                         arrowprops={"arrowstyle":"->","color":RED})
            top.text(-260,-27,"常规抽样  −69.9°",color=TEAL)
            top.text(28,-27,"−69.9°",color=TEAL)
            top.text(26,111,"位置段  4 → 5 → 6",color=GRAY)
            top.set(ylabel="右髋反馈 P (°)",ylim=(-111,344))
        else:
            top.set_title("②  17:36:32  |  右髋反馈停更 163.9 ms",loc="left",weight="bold",fontsize=14,pad=10)
            gaps=abs(d["M33rx_us"]-d["M65rx_us"])/1000
            top.plot(t[m],gaps[m],"o-",color=GOLD,ms=4)
            top.axhline(40,color=GRAY,ls="--")
            top.text(-265,49,"配对上限 40 ms",color=GRAY)
            top.annotate("已差 57.6 ms",(0,gaps[k]),xytext=(-182,115),color=GOLD,
                         arrowprops={"arrowstyle":"->","color":GOLD})
            top.set(ylabel="双髋采样时间差 (ms)",ylim=(-10,192))
        top.tick_params(labelbottom=False)
    finish(fig,"02_causes")


def link_plot(nano,gui,d):
    start=sec("17:07:25")
    tt=gui[0]-start
    fig,axes=plt.subplots(3,1,sharex=True,figsize=(12.5,6.1),height_ratios=[1,1,.7],layout="constrained")
    a,b,c=axes
    a.set_title("第一轮  |  电脑停收时，Nano 仍收到双髋数据",loc="left",fontsize=16,pad=28,weight="bold")
    a.text(0,1.075,"橙底为 CSV 中断。下图按串口计数器每约 5 秒的增量统计，BLE 计数含状态消息。",transform=a.transAxes,color=GRAY)
    stop=sec("17:10:19.406")-start
    lo=sec(gui[-1]["gap"][0])-start
    hi=sec(gui[-1]["gap"][1])-start
    for ax in axes:
        ax.axvspan(lo,hi,fc="#ffebc9",lw=0)
        ax.axvspan(tt[-1],stop,fc="#ffebc9",lw=0)
        ax.axvline(tt[-1],color=RED,lw=.9)
    a.hist(tt,bins=np.arange(0,int(stop)+1),color=BLUE)
    a.set(ylim=(0,79),ylabel="GUI 写入行数 / 秒")
    a.text((lo+hi)/2,57,"20.06 s",ha="center",color=GOLD,weight="bold")
    a.text((tt[-1]+stop)/2,57,"至关文件 41.27 s",ha="center",color=GOLD,weight="bold")
    a.text((tt[-1]+stop)/2,30,"再无新行",ha="center",color=RED)
    for key,field,color,label in (("N","rx",TEAL,"Nano 收到 I²C"),("NBLE","ok",BLUE,"Nano 发完 BLE 消息")):
        x=col(nano[key],"host")-start
        y=np.diff(col(nano[key],field))/np.diff(x)
        b.stairs(y,x,baseline=None,color=color,label=label,lw=2)
    b.set(ylabel="计数增量 / 秒",ylim=(-4,71))
    b.legend(loc="upper center",ncol=2,frameon=False)
    b.text(153,17,"已连接标志仍为 1",color=RED,ha="center")
    c.step(d["host"]-start,d["M65en"],where="post",color=GRAY,lw=2)
    c.set(xlim=(0,stop),ylim=(-.35,1.68),yticks=[0,1],yticklabels=["0","1"],ylabel="Teensy\nen")
    for at in ("17:07:34.093","17:08:14.574","17:09:38.082","17:10:05.406"):
        val=sec(at)-start
        c.scatter(val,1.02,marker="v",color=RED,zorder=4,s=35)
        c.text(val,1.27,"Pause",ha="center",color=RED,fontsize=10)
    c.text(79,.28,"仅此处采到 en = 0（约 4 秒）",color=GRAY,ha="center")
    c.annotate("",xy=(51,.2),xytext=(61,.38),arrowprops=dict(arrowstyle="->",color=GRAY))
    label_axis(c,start,np.arange(5,stop,20))
    finish(fig,"03_ble")


def output_plot(d,gui):
    start=sec("17:37:54.65")
    fig,axes=plt.subplots(3,1,sharex=True,figsize=(12.4,6.6),layout="constrained")
    a,b,c=axes
    t=d["host"]-start
    ix=(t>=0)&(t<18)
    x=t[ix]
    lock=x[np.flatnonzero(d["lock"][ix])[0]]
    for ax in axes:
        ax.axvspan(lock,18,fc=PINK,lw=0)
        ax.axvline(lock,c=RED,lw=1)
        ax.axhline(0,color="#919ba6",lw=.8)
    a.set_title("最后一次 Play  |  命令归零后，两侧仍有明显运动",loc="left",fontsize=16,weight="bold",pad=12)
    a.plot(x,d["M65V"][ix],c=BLUE,label="左髋")
    a.plot(x,d["M33V"][ix],c=GOLD,label="右髋")
    a.set_ylabel("速度 (rad/s)")
    a.legend(ncol=2,loc="upper left",frameon=False)
    b.plot(x,d["cmdL"][ix],color=BLUE,label="左髋命令",lw=2.2)
    b.plot(x,d["M65est"][ix],color=TEAL,label="电流估计",lw=1.6)
    mask=(gui[0]>=start)&(gui[0]<start+18)
    b.scatter(gui[0][mask]-start,gui[1][mask],s=6,color=GRAY,label="GUI 命令",alpha=.5)
    b.set_ylabel("力矩 (N·m)")
    b.set_ylim(-.32,.78)
    b.legend(ncol=3,loc="upper left",frameon=False)
    b.text(lock+.45,.39,"17:38:06.856  锁止",color=RED)
    p=d["cmdL"][ix]*(d["M65V"][ix]-d["M33V"][ix])
    c.fill_between(x,p,where=p>=0,interpolate=True,color=TEAL,alpha=.9,label="合计正功率")
    c.fill_between(x,p,where=p<0,interpolate=True,color=GOLD,alpha=.85,label="合计负功率")
    c.legend(ncol=2,frameon=False,loc="upper right")
    c.set(ylabel="双髋命令功率 (W)",xlim=(0,18),xlabel="距 17:37:54.650 的时间 (s)",xticks=np.arange(0,19,2))
    finish(fig,"04_output")


def main():
    FIG.mkdir(exist_ok=True, parents=True)
    setup_plot()
    plt.rcParams.update({"legend.fontsize":10,"axes.spines.left":False,"axes.labelpad":8})
    report,boards,guis={}, {}, {}
    for i,(trial,applog) in enumerate(zip(CSV,APPS),1):
        gui=guis[i]=read_gui(trial,applog)
        entry=report[trial]=dict(csv=gui[-1],events=[(stamp(x),msg) for x,msg in gui[2]
            if msg.startswith(("Applying settings","Turning motors","Parameter update","Real-time telemetry","Handshake length"))])
        if i not in PAIRS:
            continue
        teensy,nano=PAIRS[i]
        tags,params=serial(teensy)
        d=combine(tags)
        boards[i]=tags,d
        entry.update(board=metrics(tags,d),parameters=params,triggers=triggers(tags,d),
                     comms=comms(tags,serial(nano)[0],d,gui[2]))
        if i==5:
            # 四项参数均已写入之后才归入双侧 K=1 组，包含首次暂停前尚未解除的锁止。
            m=(d["host"]>=sec(params[-1][0])) & (d["M65en"]==1) & (d["M33en"]==1)
            entry["K1"]=dict(enabled=m.sum(),locked=d["lock"][m].sum(),nonzero=np.count_nonzero(d["cmdL"][m]))
        if i in (1,5):
            entry["bout"]=active_bout(d,"17:08:18" if i==1 else "17:37:54.64")
    tags,d=boards[5]
    overview(d)
    zoom(d,tags)
    link_plot(serial(PAIRS[1][1])[0],guis[1],boards[1][1])
    output_plot(d,guis[5])
    # 下午的原件清单固定到 16、17 时，晚间无电机对照单独复核。
    files=sorted(f for directory in [RAW,GUI,GUI/"logs"]
                 for f in directory.glob("*_20261214_1[67]*") if f.is_file())
    report["sha256"]={f.relative_to(ROOT).as_posix():sha256(f.read_bytes()).hexdigest() for f in files}
    (FIG/"summary.json").write_text(json.dumps(report,ensure_ascii=False,indent=2,
        default=lambda x: x.item(), allow_nan=False)+"\n",encoding="utf-8")
    print("Trials",len(CSV),"files",len(files),"figures",len(list(FIG.glob("*.png"))))


if __name__=="__main__":
    main()
