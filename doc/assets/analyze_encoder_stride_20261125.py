"""Recreate the supplementary phase and mechanical-work figures from the recovered logs and original MP4."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from analyze_encoder_experiment_20261125 import (
    ASSETS, LEFT, RIGHT, array_runs, clock_fit, np, parse, plt, seconds, setup_plot,
)

ORIGIN = seconds("20:55:00")
VIDEO_SHA = "d22bb7d89a59eec3a2a17b0d9172088f3ea53e0d2c4b6985d4b588fba02bce59"
# Original-frame PTS in milliseconds, waist-to-foot crop; facing the camera.
PHOTO_CROPS = {
    121200: (60, 360, 360, 875), 121700: (180, 360, 480, 875),
    122200: (115, 360, 415, 875), 122700: (95, 365, 395, 880),
}
CONTROL = "#218158"
GAIN_WINDOW = (7.79, 9.69)  # Left G stays valid over this entire run of printed samples.


def paired(log, tags, fit):
    records = []
    for tag in tags:
        rows = {row["log_us"]: row for row in log[tag]}
        if len(rows) != len(log[tag]):
            raise ValueError(f"Duplicate {tag} timestamp")
        records.append(rows)
    stamps = np.array(sorted(set.intersection(*(set(rows) for rows in records))))
    t = np.polyval(fit, stamps / 1e6) - ORIGIN
    return t, [{key: np.array([rows[u][key] for u in stamps])
                for key in rows[stamps[0]]} for rows in records]


def phase_figure(trial, fit):
    fig, panels = plt.subplots(3, 2, figsize=(12, 7.5), layout="constrained",
                               gridspec_kw={"height_ratios": [2.5, 1.6, 1]})
    fig.suptitle("G 接近一整圈，GC 在圈内已经中断", fontsize=19, weight="bold")
    metrics = {}
    for col, (side, name, span, zoom) in enumerate([
        ("65", "左髋 65 · 截图中的第一段", (7.70, 9.78), (7.78, 8.064)),
        ("33", "右髋 33 · 返程", (25.35, 27.16), (25.43, 25.66)),
    ]):
        t, (g, gc, m) = paired(trial, ["G"+side, "GC"+side, "M"+side], fit)
        # Match the time origin of the user's screenshot (20:55:02).
        x = t - 2
        g_ok, gc_ok = g["ok"] == 1, gc["ok"] == 1
        raw, ctrl = g["ph"], gc["ph"]
        top, detail, status = panels[:, col]
        top.set_title(name, loc="left", weight="bold")
        for ax, lim, scale in [(top, span, 100/(2*np.pi)), (detail, zoom, 1)]:
            for ok, ph, style, label in [(g_ok, raw, "o-", "G 原始相位"),
                                         (gc_ok, ctrl, "s--", "GC 控制相位")]:
                mask = (t >= lim[0]-.06) & (t <= lim[1]+.06) & ok
                # Never connect across a wrap, an invalid row, or a missing USB group.
                ax.plot([], [], style, color=LEFT if label.startswith("G ") else CONTROL, label=label)
                for a,b in array_runs(mask):
                    split = np.where((np.diff(t[a:b]) > .08) | (abs(np.diff(ph[a:b])) > np.pi))[0]+1
                    for ii in np.split(np.arange(a,b), split):
                        ax.plot(x[ii], ph[ii]*scale, style, color=LEFT if label.startswith("G ") else CONTROL,
                                ms=4 if style=="o-" else 6, mfc="white" if style=="s--" else LEFT, lw=1.5)
            ax.set_xlim(lim[0]-2, lim[1]-2)
        top.axvspan(zoom[0]-2, zoom[1]-2, color="#f3db9e", alpha=.35)
        top.set_ylim(-5,105)
        top.legend(loc="upper left", fontsize=9)
        detail.set_title("放大起始回退", loc="left", fontsize=10)
        detail.set_ylim(-.08,1.03)
        detail.set_ylabel("相位（rad）")
        top.set_ylabel("相位（%）")
        status.set_xlim(span[0]-2, span[1]-2)
        for level, mask, color, tag in [(1,g_ok,LEFT,"G"),(0,gc_ok,CONTROL,"GC")]:
            idx=(t >= span[0]) & (t <= span[1])
            status.scatter(x[idx], np.full(idx.sum(),level), c="#d4dadd", s=18)
            status.scatter(x[idx&mask], np.full((idx&mask).sum(),level), c=color, s=18)
        status.set_title("彩色点有效，灰点无效。两侧 cy 始终为 0", loc="left", fontsize=9)
        status.set_yticks([0,1],["GC","G"])
        status.set_ylim(-.5,1.5)
        status.set_xlabel("距 20:55:02 的时间（s）")
        window = np.where((t>=zoom[0]) & (t<=zoom[1]))[0]
        last = window[np.flatnonzero(gc_ok[window])[-1]]
        first_off = last+1
        before_drop = window[window <= last]
        peak = before_drop[np.argmax(raw[before_drop])]
        detail.annotate(f"回退 {raw[peak]-raw[first_off]:.4f} rad",
                        (x[first_off],raw[first_off]), xytext=(.41,.78 if col==0 else .20),
                        textcoords="axes fraction", arrowprops={"arrowstyle":"->","color":"#303f4b"},
                        fontsize=10)
        valid = (t>=span[0]) & (t<=span[1]) & g_ok
        indices = np.flatnonzero(valid)
        metrics[side] = {"g_first_last_seconds":t[indices[[0,-1]]].tolist(),
            "g_first_last_pct":(raw[indices[[0,-1]]]*100/(2*np.pi)).tolist(),
            "all_gc_valid_samples":int(gc_ok.sum()), "max_cycle":int(gc["cy"].max()),
            "detail": [{"seconds":float(t[i]),"G_rad":float(raw[i]),"GC_ok":int(gc_ok[i]),
                        "GC_rad_if_valid":float(ctrl[i]) if gc_ok[i] else None,
                        "V_rad_s":float(m["V"][i])} for i in sorted({peak,last,first_off})]}
    fig.savefig(ASSETS/"04_g_gc_cycle.png",dpi=155)
    plt.close(fig)
    return metrics


def phase_vectors(trial, fit):
    """Reconstruct the phase-plane ordinate; November logs did not print filtered speed."""
    t, (g,) = paired(trial, ["G65"], fit)
    fig, ax = plt.subplots(figsize=(6.8, 3.7), layout="constrained")
    for second, color in [(7.901, LEFT), (7.951, "#aa7517"), (8.002, CONTROL)]:
        i = np.argmin(abs(t-second))
        x = g["q"][i] - g["ctr"][i]
        y = x*np.tan(g["ph"][i])
        ax.annotate("", (x,y), (0,0), arrowprops={"arrowstyle":"-|>", "color":color,"lw":2})
        ax.annotate(f'{t[i]-2:.3f} s  ·  {np.rad2deg(g["ph"][i]):.1f}°',
                    (x,y), xytext=(6,0), textcoords="offset points", va="center",color=color)
    ax.axhline(0,color="#55616c",lw=.8)
    ax.set(xlim=(-.012,.50),ylim=(-.025,.217),aspect="equal", xlabel="距周期中心的滤波髋角 x（rad）",
           ylabel="由已记录相位反算的 y（rad）", title="左髋 G 回退的 101 ms：箭头转回水平")
    fig.savefig(ASSETS/"06_phase_vectors.png",dpi=155)
    plt.close(fig)


def video_frames(path):
    from PySide6.QtCore import QCoreApplication, QTimer, QUrl
    from PySide6.QtGui import QImage
    from PySide6.QtMultimedia import QMediaPlayer,QVideoSink
    if sha256(path.read_bytes()).hexdigest() != VIDEO_SHA:
        raise ValueError("Supply the original 2026-11-25 MP4")
    app = QCoreApplication([])
    player, sink = QMediaPlayer(), QVideoSink()
    photos = {}
    def collect(frame):
        if not frame.isValid():
            return
        ms = round(frame.startTime()/1000)
        if ms not in PHOTO_CROPS:
            return
        image = frame.toImage().convertToFormat(QImage.Format.Format_RGB888)
        rgb = np.frombuffer(image.constBits(),np.uint8).reshape(image.height(),image.bytesPerLine())
        rgb = rgb[:, :3*image.width()].reshape(image.height(),image.width(),3)
        l,t,r,b = PHOTO_CROPS[ms]
        photos[ms] = rgb[t:b,l:r,:].copy()
        if len(photos) == len(PHOTO_CROPS):
            app.quit()
    def loaded(status):
        if status == QMediaPlayer.MediaStatus.LoadedMedia:
            player.setPosition(min(PHOTO_CROPS)-700)
            player.play()
    player.setVideoSink(sink)
    sink.videoFrameChanged.connect(collect)
    player.mediaStatusChanged.connect(loaded)
    player.errorOccurred.connect(lambda err, reason: app.quit())
    player.setSource(QUrl.fromLocalFile(str(path.resolve())))
    QTimer.singleShot(20000, app.quit)
    app.exec()
    player.stop()
    if photos.keys() != PHOTO_CROPS.keys():
        raise RuntimeError(f"Missing original frames at {PHOTO_CROPS.keys()-photos.keys()} ms")
    return photos


def work(t, q, velocity, torque, span):
    take = (t>=span[0]) & (t<span[1])
    t,q,v,tau = t[take],q[take],velocity[take],torque[take]
    p = v*tau
    dt = np.diff(t)
    contiguous = dt < .08
    a,b,h = p[:-1][contiguous],p[1:][contiguous],dt[contiguous]
    def positive_area(a,b):
        # Integrate the positive part of a linearly interpolated power trace.
        area = (np.maximum(a,0)+np.maximum(b,0))*h/2
        cross = a*b < 0
        area[cross] *= np.maximum(a[cross],b[cross])/abs(b[cross]-a[cross])
        return area.sum()
    plus,minus = positive_area(a,b),positive_area(-a,-b)
    check = ((tau[:-1]+tau[1:])/2*np.diff(q))[contiguous].sum()
    assert np.isclose(plus-minus, ((a+b)*h/2).sum())
    return {"samples":int(t.size),"covered_s":float(h.sum()),"skipped_gaps":int((~contiguous).sum()),
            "W_pos_J":float(plus),"W_neg_magnitude_J":float(minus),"net_J":float(plus-minus),
            "net_via_angle_J":float(check)}


def mechanical_figure(trial,fit,photos):
    t, (left,right,gd) = paired(trial,["M65","M33","GD"],fit)
    window=(t>=GAIN_WINDOW[0]) & (t<=GAIN_WINDOW[1])
    assert np.max(np.diff(t[window]))<.052
    outbound=(t>=3)&(t<13)
    assert all(np.all(m["valid"][outbound]*m["pv"][outbound]*m["en"][outbound]==1)
               and len(set(m["ep"][outbound]))==1 for m in (left,right))
    assert np.max(np.abs(gd["L"]+gd["R"]))==0 and np.max(np.abs(gd["out"]))==0
    fig=plt.figure(figsize=(11,11),layout="constrained")
    grid=fig.add_gridspec(5,4,height_ratios=[2.5,1,1,1,1.1])
    fig.suptitle("同一次去程 · 四帧真实步态与双髋理论功率",fontsize=18,weight="bold")
    for col,(ms,title) in enumerate(zip(PHOTO_CROPS,["左脚在前","右腿向前迈","右脚在前","左腿再迈前"])):
        ax=fig.add_subplot(grid[0,col])
        ax.imshow(photos[ms]); ax.axis("off")
        ax.set_title(f"{ms/1000:.2f} s  {title}",fontsize=11)
    examples=[8.103,8.708,9.111]
    axes=[fig.add_subplot(grid[i,:]) for i in range(1,5)]
    for ax,label in zip(axes,["段内位置（°）","角速度（rad/s）","GD 理论力矩（N·m）","理论功率（W）"]):
        ax.axhline(0,color="#616970",lw=.9)
        for ts in examples:
            ax.axvline(ts,color="#999999",linestyle=":",lw=1)
        ax.set_xlim(7.76,9.72); ax.set_ylabel(label)
    stats = {}
    for m,side,field,color in [(left,"左髋 65","L",LEFT),(right,"右髋 33","R",RIGHT)]:
        q,v,tau = m["Pr"],m["V"],gd[field]  # external hip gearing = 1
        for ax,val in zip(axes,[np.rad2deg(q),v,tau,v*tau]):
            ax.plot(t[window],val[window],".-",ms=4,color=color,lw=1.5,label=side)
        stats[field] = {key:work(t,q,v,tau,span) for key,span in
                        [("detail",GAIN_WINDOW),("outbound",(3,13)),("return",(17.4,27.3))]}
        stats[field]["examples"]=[]
        for ts in examples:
            i=np.argmin(abs(t-ts))
            stats[field]["examples"].append({"t":float(t[i]),"q_deg":float(np.rad2deg(q[i])),
                       "v_rad_s":float(v[i]),"tau_Nm":float(tau[i]),"power_W":float(v[i]*tau[i])})
    for ts,mark in zip(examples,"ABC"):
        axes[0].text(ts,.97,mark,transform=axes[0].get_xaxis_transform(),va="top",ha="center",
                     weight="bold",bbox={"facecolor":"white","edgecolor":"none","pad":1})
    axes[0].set_title("视频为近似对时。下方曲线按 Teensy 时间对齐，A、B、C 对应正文",loc="left",fontsize=11)
    axes[0].legend(ncol=2,loc="lower right")
    for ax in axes[:-1]:
        ax.tick_params(labelbottom=False)
    axes[-1].set_xlabel("20:55:00 后的秒数（s）")
    fig.savefig(ASSETS/"05_video_torque_power.png",dpi=150)
    plt.close(fig)
    return stats


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("video",type=Path)
    args=parser.parse_args()
    setup_plot()
    first=parse("01_Teensy_K0.log")
    second=parse("03_Teensy_K05_before_reset.log")
    fit=clock_fit(first,second)
    phase_vectors(second,fit)
    result={"clock_fit":fit,"video_sha256":VIDEO_SHA,"frame_PTS_ms":list(PHOTO_CROPS),
            "phase":phase_figure(second,fit),"work":mechanical_figure(second,fit,video_frames(args.video))}
    (ASSETS/"stride_metrics.json").write_text(json.dumps(result,indent=2)+"\n",encoding="utf-8")
