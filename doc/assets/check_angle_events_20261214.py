"""对照 12 月 14 日下午与晚上的通信，检查原始角度表示。仅离线分析，不向电机发送数据。"""
import csv
import re
import numpy as np
from analyze_dofc_walk_20261214 import RAW, GUI, CSV, PAIRS, FIG, rows, serial, col, stamp, setup_plot, plt


def comms():
    # 用收到的行估算应用层长度。当前 13 项，电池通道关闭，不可用力矩在传输时为 0。
    names = {"legacy/unknown": 0, "sensor": 100, "current_estimate": 200, "unavailable": 300}
    for trial in (*CSV,"210443","210654"):
        with (GUI/f"trial_20261214_{trial}.csv").open(encoding="utf-8-sig",newline="") as f:
            table=list(csv.reader(f))[1:]
        t=np.array([float(r[0]) for r in table])
        lengths=[]
        for row in table:
            ints=[round(float(x)*100) if x.lower()!="nan" else 0 for x in row[2:12]]
            ints.extend([0,names[row[12]],names[row[13]]])
            lengths.append(5+sum(len(str(k))+1 for k in ints))
        print(trial, len(t), "rows, %.2f Hz, max %.1f ms" % ((len(t)-1)/np.ptp(t),1000*np.diff(t).max()),
              "bytes",min(lengths),max(lengths),"chunks",sorted(set((n+18)//19 for n in lengths)))
    for name,_ in [*PAIRS.values(),("210408","210410")]:
        tags,_=serial(name)
        times=col(tags["T"],"ms")
        delta=np.diff(times)
        freq=np.diff(col(tags["T"],"tx"))*1000/np.where(delta>0,delta,np.nan)
        # 只取连续两个五秒报告均在 Trial 中的区间，排除开关试验和重启。
        on=col(tags["T"],"st")==2
        ok=on[1:]&on[:-1]&(delta>0)
        print(name,"I2C median",round(np.median(freq[ok]),2),
              "timeouts",max(col(tags["I2CA"],"timeout")),"drops",max(col(tags["I2CA"],"drop")))


def examine():
    result=[]
    enabled=[]
    disabled=[]
    for trial,(name,_) in PAIRS.items():
        tags,_=serial(name)
        path,=RAW.glob(f"serial_rx_20261214_{name}_*.log")
        text=rows(path)
        switches={}
        for side,flip in (("65",-1),("33",1)):
            m=tags["M"+side]
            # 排除末轮 End 后的重启，避免跨启动按微秒数查找。
            us=col(m,"log_us")
            reset=np.flatnonzero(np.diff(us)<0)
            if reset.size:
                m=m[:reset[0]+1]
                us=us[:len(m)]
            # 同一轮的左右 M 共用 log_us。切换后角度可能到第二个快照才换表示。
            changes=np.flatnonzero(np.diff(col(m,"en"))!=0)+1
            switches[side]=[(us[k],m[k]["en"]) for k in changes]
            jumps=[round(flip*np.degrees(m[k+1]["P"]-m[k-1]["P"]),1) for k in changes]
            print(name,side,"en changes",len(changes),"angle differences (deg)",jumps)
            for r in m:
                if r["valid"]:
                    (enabled if r["en"] else disabled).append(flip*np.degrees(r["P"]))
            for e in tags["PE"+side]:
                if e["why"]!=4 or e["host"]>m[-1]["host"]:
                    continue
                data=bytes.fromhex(re.search(r"data=([A-F0-9]{16})",text[e["line"]-1])[1])
                raw=int.from_bytes(data[:2],"big",signed=True)/10
                assert abs(raw-flip*np.degrees(e["P"]))<.001
                # dP 取自连续两帧，不能用前一个低频 M 快照代替。
                old=round(flip*np.degrees(e["P"]-e["dP"]),1)
                delta=round(raw-old,1)
                residual=round(delta-360*round(delta/360),1)
                k=np.searchsorted(us,e["rx_us"])
                assert 0<k<len(m)
                result.append(dict(trial=trial, time=stamp(e["host"]), side=side, line=e["line"],
                    rx_us=int(e["rx_us"]),raw_hex=data.hex().upper(), prev_deg=old,event_deg=raw,
                    delta_deg=delta,residual_deg=residual, driver_fault=data[-1],
                    en_before=int(m[k-1]["en"]),en_event=int(e["en"]),en_after=int(m[k]["en"]),
                    valid_before=int(m[k-1]["valid"]),valid_after=int(m[k]["valid"]),
                    snapshot_ep_delta=int(m[k]["ep"]-m[k-1]["ep"])))
        assert switches["65"]==switches["33"]
        print(name,"max CAN overrun",max(col(tags["CAN"],"overrun")),
              "max TX fail 65/33",[max(col(tags["MC"+s],"fail")) for s in ("65","33")])
    result.sort(key=lambda x:(x["trial"],x["rx_us"]))
    # 用主控分发时刻配对，不把 USB 到达电脑的时刻当作总线帧时刻。
    for r in result:
        r["other_hip_within_20ms_us"]=min((abs(r["rx_us"]-s["rx_us"]) for s in result
            if s["trial"]==r["trial"] and s["side"]!=r["side"] and abs(r["rx_us"]-s["rx_us"])<=20000),
            default=None)
    print("pairs within 20 ms",sum(r["side"]=="33" and r["other_hip_within_20ms_us"] is not None for r in result))
    print("en before/event/after all on",sum(r["en_before"]==r["en_event"]==r["en_after"]==1 for r in result))
    for label,values in (("en=1",enabled),("en=0",disabled)):
        print(label,len(values),"in negative branch",sum(np.array(values)<0),
              "in high branch",sum(np.array(values)>180))
    with (FIG/"angle_events.csv").open("w",newline="",encoding="utf8") as f:
        writer=csv.DictWriter(f,fieldnames=result[0].keys())
        writer.writeheader()
        writer.writerows(result)
    return result


def plot(events):
    setup_plot()
    f,(a,b)=plt.subplots(1,2,figsize=(11.4,4.1),width_ratios=(1,1.25),layout="constrained")
    x=col(events,"prev_deg")
    y=col(events,"event_deg")
    z=col(events,"residual_deg")
    print(len(events),"frames",np.count_nonzero(abs(z)<=.5),"within 0.5 deg")
    print("outside", [r for r in events if abs(r["residual_deg"])>.5])
    a.set_title("跳变发生在多个角度，远离零点",loc="left",weight="bold",fontsize=13,pad=11)
    a.plot([-98,-48],[262,312],ls="--",c="#678097",lw=1.5,label="前一帧 + 360°")
    for side,colour,marker in (("65","#11689B","o"),("33","#C75A21","^")):
        mask=col(events,"side")==side
        a.scatter(x[mask],y[mask],s=28,alpha=.82,marker=marker,color=colour,label="左髋 65" if side=="65" else "右髋 33")
    a.legend(frameon=False,fontsize=9,loc="upper left")
    a.set(xlabel="前一帧角度 (°)",ylabel="事件帧角度 (°)")
    b.set_title("减去一整圈后的角度增量",loc="left",weight="bold",fontsize=13,pad=11)
    b.axhspan(-.5,.5,fc="#d8f1e9")
    b.axhline(0,lw=1,color="#629389")
    ix=np.arange(1,len(z)+1)
    b.scatter(ix,z,c=np.where(abs(z)>.5,"#b13131","#116A62"),s=23)
    b.set(xlim=(0,len(z)+1),ylim=(-3.85,1.05),xlabel="按接收顺序排列的 PE 事件",ylabel="减去 360° 后的增量 (°)")
    b.text(25,.68,"47 / 48 在 ±0.5° 内",ha="center",color="#116A62")
    out=np.argmax(abs(z))
    b.annotate("仍差 −3.2°，需核实帧间隔",xy=(out+1,z[out]),xytext=(14,-2.25),
               color="#b13131",arrowprops=dict(arrowstyle="->",color="#b13131"))
    f.savefig(FIG/"05_angle.png",dpi=155,bbox_inches="tight")
    plt.close(f)


if __name__=="__main__":
    FIG.mkdir(parents=True,exist_ok=True)
    comms()
    plot(examine())
