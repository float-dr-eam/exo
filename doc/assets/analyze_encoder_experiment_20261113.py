"""Reproduce the 2026-11-13 shadow experiment report from local, ignored logs.

Run from any cwd with Python + numpy/scipy/matplotlib. Raw files are read-only.
Outputs: derived figures/metrics beside this script; dense intermediates in .pio.
No interpolation across epochs; time statistics use log timestamps, not row counts.
"""
from pathlib import Path
import csv, hashlib, json, re
from collections import defaultdict
import numpy as np
from scipy.signal import find_peaks
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / 'encoder_experiment_20261113'
TMP = ROOT / '.pio/encoder_experiment_20261113'
OUT.mkdir(exist_ok=True); TMP.mkdir(parents=True, exist_ok=True)
for font in ['C:/Windows/Fonts/msyh.ttc', '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc']:
    if Path(font).exists():
        font_manager.fontManager.addfont(font)
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=font).get_name()
        break
plt.rcParams.update({'axes.unicode_minus': False, 'font.size': 11, 'axes.spines.top': False,
    'axes.spines.right': False, 'savefig.facecolor': 'white', 'figure.facecolor': 'white'})
BLUE, RED, GREEN, ORANGE = '#2563a6', '#c5474e', '#16806d', '#d08616'
FILES = ['logs/device-monitor-261113-172706.log', 'logs/device-monitor-261113-173017.log']
# Boundaries inferred from large-angle bouts and the user's action order, NOT video labels.
BOUTS = [ [('左侧摆动',20,32.5),('右侧摆动',32.5,44.5),('双侧交替',47,56.5)],
          [('左侧摆动',79,90.5),('右侧摆动',90.5,101),('双侧交替',105,114.5)] ]

def parse(file):
    tags = defaultdict(list)
    for lineno,line in enumerate((ROOT/file).read_text(encoding='utf-8-sig',errors='replace').splitlines(),1):
        tm=re.match(r'(\d\d):(\d\d):(\d\d\.\d+) >',line)
        host=sum(float(v)*s for v,s in zip(tm.groups(),[3600,60,1])) if tm else None
        for hit in re.finditer(r'\[([A-Z][A-Z0-9]*)\]\s*([^\[]*)',line):
            row={'host':host,'line':lineno}
            for k,v in re.findall(r'(\w+)=([^\s]+)',hit[2]):
                try: row[k]=float(v)
                except ValueError: row[k]=v
            if len(row)>2: tags[hit[1]].append(row)
    origin=tags['M65'][0]['log_us']/1e6
    # G belongs to the following GD logging block. rx_us remains the input time.
    assert len(tags['G65']) == len(tags['G33']) == len(tags['GD'])
    for side in ['65','33']:
        for g,gd in zip(tags['G'+side],tags['GD']):
            assert 0 < gd['line']-g['line'] <= 3
            g['log_us']=gd['log_us']
    for rows in tags.values():
        for r in rows:
            if 'log_us' in r: r['t']=r['log_us']/1e6-origin
            elif 'rx_us' in r: r['t']=r['rx_us']/1e6-origin
            elif 'ms' in r: r['t']=r['ms']/1000-origin
            if 'rx_us' in r: r['sample_t']=r['rx_us']/1e6-origin
    return {'file':file,'origin':origin,'tags':dict(tags)}

def a(rows,key): return np.array([r[key] for r in rows],float)
def spans(t,mask):
    # Each observation represents [t_i, t_i+1). Last has zero duration.
    edges=np.r_[0,np.flatnonzero(np.diff(mask.astype(int)))+1,len(mask)]
    return [(float(t[s]),float(t[min(e,len(t)-1)])) for s,e in zip(edges[:-1],edges[1:]) if mask[s]]
def coverage(rows,key,start,end):
    t=a(rows,'t');dt=np.maximum(0,np.minimum(np.r_[t[1:],t[-1]],end)-np.maximum(t,start))
    return float(np.sum(dt*a(rows,key))/(end-start)*100)
def peaks(rows,start,end):
    t=a(rows,'sample_t');q=a(rows,'Pr')
    # Search with context outside each bout to avoid losing endpoint peaks.
    idx,_=find_peaks(q,prominence=.20,distance=8)
    idx=idx[(t[idx]>=start)&(t[idx]<=end)]
    return t[idx],q[idx]
def save(fig,name):
    fig.savefig(OUT/(name+'.png'),dpi=165,bbox_inches='tight')
    plt.close(fig)
def style(ax): ax.grid(alpha=.18);ax.set_axisbelow(True)
def shade(ax,t,mask,color=ORANGE,alpha=.12):
    for s,e in spans(t,mask): ax.axvspan(s,e,color=color,alpha=alpha,lw=0)

sessions=[parse(f) for f in FILES]
stats=[]
for n,s in enumerate(sessions):
    tags=s['tags'];gd=tags['GD'];end=tags['M65'][-1]['t']
    stat={'file':s['file'],'duration_s':end,'motor_rows_per_side':len(tags['M65']),
          'bouts':[],'phase_valid_spans':{},'phase_stationary_entries':{},'pe':{},'quality':{}}
    for side in ['65','33']:
        m,g=tags['M'+side],tags['G'+side]
        stat['phase_valid_spans'][side]=spans(a(g,'t'),a(g,'ok')==1)
        stat['phase_stationary_entries'][side]=[float(g[i]['t']) for i in range(1,len(g)) if g[i]['st']==1 and g[i-1]['st']!=1]
        stat['pe'][side]=tags['PE'+side]
        stat['quality'][side]={'all_motor_valid':bool(np.all(a(m,'valid')==1)),
            'max_age_ms':float(max(a(m,'age'))),'invalid_position_rows':int(np.sum(a(m,'pv')==0)),
            'log_dt_median_ms':float(np.median(np.diff(a(m,'t')))*1000),
            'log_dt_max_ms':float(max(np.diff(a(m,'t')))*1000),
            'zero_command_all_mc':bool(np.all(a(tags['MC'+side],'cmd')==0)),
            'enabled_spans':spans(a(m,'t'),a(m,'en')==1)}
    for name,start,stop in BOUTS[n]:
        row={'name':name,'start_s':start,'end_s':stop,'phase':{},'dofc_ok_percent':coverage(gd,'ok',start,stop)}
        for side in ['65','33']:
            m,g=tags['M'+side],tags['G'+side];pt,pq=peaks(m,start,stop)
            valid=(a(g,'t')>=start)&(a(g,'t')<stop)&(a(g,'ok')==1)
            row['phase'][side]={'ok_percent':coverage(g,'ok',start,stop),
                'large_peak_times_s':pt.tolist(),'peak_periods_s':np.diff(pt).tolist(),
                'peak_frequency_hz':float(1/np.median(np.diff(pt))) if len(pt)>1 else None,
                'online_hz_median':float(np.median(a(g,'hz')[valid])) if any(valid) else None,
                'stationary_entries':sum(start<=t<stop for t in stat['phase_stationary_entries'][side])}
            phase_delta=(np.diff(a(g,'ph'))+np.pi)%(2*np.pi)-np.pi
            pairs=valid[1:]&valid[:-1]
            row['phase'][side]['max_backward_step_percent']=float(max(0,-np.min(phase_delta[pairs]))/2/np.pi*100) if any(pairs) else None
        stat['bouts'].append(row)
    stat['gd']={'left_min_nm':float(min(a(gd,'L'))),'left_max_nm':float(max(a(gd,'L'))),
        'antisymmetry_max_nm':float(max(abs(a(gd,'L')+a(gd,'R')))),
        'cfg_bad_spans':spans(a(gd,'t'),a(gd,'cfg')==0),
        'active_spans':spans(a(gd,'t'),a(gd,'active')==1),
        'valid_spans':spans(a(gd,'t'),a(gd,'ok')==1),
        'invalid_output_all_zero':bool(np.all(a(gd,'L')[a(gd,'ok')==0]==0))}
    stat['research_us']={'median':float(np.median(a(tags['G65'],'us'))),'max':float(max(a(tags['G65'],'us')))}
    stat['quiet_checks']=[]
    for start,stop in ([(1,5),(16,19),(61,63)] if n==0 else [(55,60),(72,78),(121.5,123.3)]):
        stat['quiet_checks'].append({'start':start,'end':stop,
            'g65_ok_percent':coverage(tags['G65'],'ok',start,stop),
            'g33_ok_percent':coverage(tags['G33'],'ok',start,stop),
            'gd_ok_percent':coverage(gd,'ok',start,stop),
            'gd_max_abs_nm':float(max(abs(a(gd,'L')[(a(gd,'t')>=start)&(a(gd,'t')<=stop)])))})
    stat['phase_backtrack']={}
    for side in ['65','33']:
        g=tags['G'+side];p=a(g,'ph');valid=a(g,'ok')==1
        delta=(np.diff(p)+np.pi)%(2*np.pi)-np.pi
        keep=valid[1:]&valid[:-1]
        stat['phase_backtrack'][side]={'max_one_log_step_percent':float(max(0,-np.min(delta[keep]))/2/np.pi*100) if any(keep) else None,
            'valid_span_total_s':float(sum(e-b for b,e in stat['phase_valid_spans'][side]))}
    stat['i2c_last']=tags['I2C'][-1];stat['can_last']=tags['CAN'][-1]
    stats.append(stat)

# Full trial overview: no use of GUI's legacy FSR gait channel.
for n,s in enumerate(sessions):
    tags=s['tags'];fig,ax=plt.subplots(4,1,figsize=(13.8,10.3),sharex=True,
        gridspec_kw={'height_ratios':[2.2,1,1,1.5]})
    for side,color,label in [('65',BLUE,'左髋 65'),('33',RED,'右髋 33')]:
        m,g=tags['M'+side],tags['G'+side]
        ax[0].plot(a(m,'t'),np.rad2deg(a(m,'Pr')),color=color,lw=1.4,label=label)
        ax[1 if side=='65' else 2].step(a(g,'t'),a(g,'st'),where='post',color=color,lw=1.2)
    for axis in ax[1:3]: axis.set_yticks([1,2,3],['静止','捕获','相位有效']);axis.set_ylim(.7,3.3)
    ax[1].set_ylabel('G65');ax[2].set_ylabel('G33');ax[0].set_ylabel('段内角度 Pr（°）')
    gd=tags['GD'];ax[3].plot(a(gd,'t'),a(gd,'L'),color=BLUE,label='GD 左理论力矩')
    ax[3].plot(a(gd,'t'),a(gd,'R'),color=RED,label='GD 右理论力矩')
    ax[3].axhline(0,color='#333',ls='--',lw=1,label='电机命令 = 0')
    ax[3].set_ylabel('力矩（N·m）');ax[3].set_ylim(-.43,.43)
    for name,start,end in BOUTS[n]:
        for axis in ax: axis.axvspan(start,end,color=GREEN,alpha=.07)
        ax[0].text((start+end)/2,63,name,ha='center',fontsize=10)
    ax[0].set_ylim(-16,72);ax[0].legend(loc='upper left',ncol=2)
    ax[3].legend(loc='upper left',ncol=3,fontsize=10)
    if n==1:
        ax[0].axvline(19.16,color='#555',ls=':');ax[0].text(19.16,55,'启动 / 换 ep',rotation=90,va='top',fontsize=9)
        for axis in ax: axis.axvspan(53.6,63.3,color=ORANGE,alpha=.13)
        ax[0].text(58.45,42,'依次改增益\n两侧暂不一致',ha='center',fontsize=9)
    else: ax[3].text(2,.20,'未启动：en=0，DOFC 没有获得计算许可',color='#555')
    for axis in ax: style(axis)
    ax[-1].set_xlim(0,tags['M65'][-1]['t']);ax[-1].set_xlabel('相对本次首条 M 日志的 MCU 时间（s）')
    fig.suptitle(f'第{n+1}次实测：'+('未连接 GUI，G 在工作，DOFC 未运行' if n==0 else 'GUI 启动后，K=0.5 让 GD 理论力矩可见'),fontsize=17,y=.99)
    fig.text(.5,.005,'绿色区间按角度曲线与动作顺序近似划分；Pr 是本次位置段的相对角度，不是已标定的人体站立零角。',ha='center',fontsize=10,color='#555')
    fig.tight_layout(rect=(0,.025,1,.96));save(fig,f'0{n+1}_overview')

# Phase interruption example: actual state is the authoritative observation.
s=sessions[1];tags=s['tags'];m=tags['M65'];g=tags['G65']
fig,ax=plt.subplots(3,1,figsize=(13.5,8.5),sharex=True,gridspec_kw={'height_ratios':[2,1.5,1]})
t=a(m,'t');gt=a(g,'t');st=a(g,'st')
ax[0].plot(t,np.rad2deg(a(m,'Pr')),color=BLUE,label='左髋实际角度 Pr')
ax[0].plot(gt,np.rad2deg(a(g,'q')),color='#8295b0',ls='--',label='G 内部滤波角度 q')
ax[0].legend(ncol=2);ax[0].set_ylabel('角度（°）')
ax[1].plot(t,a(m,'V'),color=BLUE,lw=1,label='实测速度 V')
ax[1].axhspan(-.02,.02,color=ORANGE,alpha=.5,label='静止速度带 ±0.02 rad/s')
ax[1].set_ylabel('速度（rad/s）');ax[1].legend(ncol=2,loc='lower left')
ax[2].step(gt,st,where='post',color=BLUE)
ax[2].set_yticks([1,2,3],['静止→清周期历史','捕获','相位有效']);ax[2].set_ylim(.8,3.3)
for axis in ax:
    shade(axis,gt,st==1);style(axis);axis.set_xlim(80,90.8)
ax[0].text(80.25,58,'橙色：代码已进入“静止”，累计周期被清空',color='#945c0a')
ax[0].set_ylim(-3,65);ax[2].set_xlabel('第二次实验相对时间（s）')
fig.suptitle('人看见多次往返，G 却在端点反复“重新数周期”',fontsize=17)
fig.text(.5,.01,'G 要累计两个合格周期才有效；原始/滤波速度低、位置稳定持续 250 ms 时，会清除已有周期。',ha='center',fontsize=11)
fig.tight_layout(rect=(0,.035,1,.95));save(fig,'03_phase_resets')

# Walking-like portions: show only valid phase, invalid values are not a real zero phase.
fig,ax=plt.subplots(3,2,figsize=(14.5,9.2),sharex='col')
for n,s in enumerate(sessions):
    tags=s['tags'];start,end=BOUTS[n][2][1:]
    for side,color,label in [('65',BLUE,'左 65'),('33',RED,'右 33')]:
        m,g=tags['M'+side],tags['G'+side]
        ax[0,n].plot(a(m,'t'),np.rad2deg(a(m,'Pr')),color=color,label=label)
        phase=np.where(a(g,'ok')==1,a(g,'ph')/2/np.pi*100,np.nan)
        ax[1,n].plot(a(g,'t'),phase,color=color,lw=1.4)
        ax[2,n].plot(a(g,'t'),np.where(a(g,'ok')==1,a(g,'hz'),np.nan),color=color)
    ax[0,n].set_title(f'第{n+1}次：双侧交替片段');ax[0,n].legend(ncol=2)
    for axis in ax[:,n]:style(axis);axis.set_xlim(start,end)
    ax[1,n].set_ylim(-5,105);ax[2,n].set_ylim(.35,.65);ax[2,n].set_xlabel('本次相对时间（s）')
    ax[1,n].text(start+.2,90,'空白 = 无有效相位；不是相位为 0',fontsize=10,color='#555')
ax[0,0].set_ylabel('Pr（°）');ax[1,0].set_ylabel('有效运动相位（%）');ax[2,0].set_ylabel('有效频率（Hz）')
fig.suptitle('双侧交替中：左侧后半程锁定，右侧未提供有效相位',fontsize=17)
fig.text(.5,.01,'这里的 0% 是正角度峰值附近，不是脚跟着地；无视频/足底真值，不能计算真实步态事件误差。',ha='center',fontsize=10)
fig.tight_layout(rect=(0,.03,1,.95));save(fig,'04_walking_phase')

# Mathematical DOFC reconstruction from thinned motor logs, independent of gate.
# It is deliberately not advertised as an exact firmware replay (missing raw frames).
tags=sessions[1]['tags'];gd=tags['GD'];dtg=a(gd,'t');target=a(gd,'sample_t')-.1
filtered=[]
for side in ['65','33']:
    m=tags['M'+side];q=a(m,'Pr');t=a(m,'sample_t');ep=a(m,'ep');f=q.copy()
    for i in range(1,len(q)):
        if ep[i]==ep[i-1]: f[i]=f[i-1]+(-np.expm1(-(t[i]-t[i-1])/.05))*(q[i]-f[i-1])
    # Analysis window is wholly ep=2, well after parameter updates and filter initialization.
    filtered.append(np.interp(target,t,f))
theory=.5*(np.sin(filtered[1])-np.sin(filtered[0]))
good=(dtg>=79)&(dtg<128)&(a(gd,'ok')==1)
# Exclude initial 150 ms after each warm-up for a cleaner continuous-model comparison.
core=good.copy()
for start,end in spans(dtg,a(gd,'ok')==1): core &= ~((dtg>=start)&(dtg<start+.15))
error=a(gd,'L')[core]-theory[core]
stats[1]['dofc_formula_check']={'core_samples':int(sum(core)),'rmse_nm':float(np.sqrt(np.mean(error**2))),
    'mae_nm':float(np.mean(abs(error))),'correlation':float(np.corrcoef(a(gd,'L')[core],theory[core])[0,1]),
    'method':'20Hz logged Pr; 50ms exponential LP; GD pair rx_us minus 100ms interpolation delay; gate-free formula; omit first 150ms after ok rises'}
fig,ax=plt.subplots(3,1,figsize=(13.8,10),sharex=True,gridspec_kw={'height_ratios':[1.5,2,1]})
for side,color,label in [('65',BLUE,'左髋'),('33',RED,'右髋')]:
    m=tags['M'+side];ax[0].plot(a(m,'t'),np.rad2deg(a(m,'Pr')),color=color,label=label)
ax[0].set_ylabel('Pr（°）');ax[0].legend(ncol=2)
ax[1].plot(dtg,theory,color='#777',ls='--',lw=1.7,label='连续公式：K[sin(qRf)−sin(qLf)] 延迟 100 ms')
ax[1].plot(dtg,a(gd,'L'),color=BLUE,lw=1.7,label='实测 GD：左理论力矩（含活动门控）')
ax[1].axhline(0,color='#222',ls=':',lw=1.6,label='实际电机命令：0')
shade(ax[1],dtg,a(gd,'active')==0)
ax[1].set_ylabel('左侧力矩（N·m）');ax[1].legend(loc='lower left',fontsize=9)
ax[1].set_ylim(-.42,.18)
ax[2].step(dtg,a(gd,'active'),where='post',color=ORANGE,label='active：检测到活动')
ax[2].step(dtg,a(gd,'ok')*.85,where='post',color=GREEN,label='ok：历史已预热，可给理论值')
ax[2].set_yticks([0,1],['否','是']);ax[2].set_ylim(-.1,1.7);ax[2].legend(ncol=2,loc='upper left',fontsize=10)
for axis in ax:style(axis);axis.set_xlim(80,90.8)
ax[2].set_xlabel('第二次实验相对时间（s）')
fig.suptitle('DOFC 已算出理论力矩，但端点停顿反复切断它',fontsize=17)
fig.text(.5,.01,'灰虚线由稀疏日志近似重算，未加活动门控；橙色区间活动撤销，真实 GD 清零并需重新积累 100 ms 历史。',ha='center',fontsize=10)
fig.tight_layout(rect=(0,.035,1,.95));save(fig,'05_dofc_gating')

# Valid-time comparison: different outputs, not an accuracy leaderboard.
fig,axes=plt.subplots(1,2,figsize=(13.8,5.2),sharey=True)
for n,axis in enumerate(axes):
    x=np.arange(3);width=.23
    for delta,key,color,label in [(-width,'65',BLUE,'G65 相位有效'),(0,'33',RED,'G33 相位有效'),(width,'gd',GREEN,'GD 理论值有效')]:
        values=[b['dofc_ok_percent'] if key=='gd' else b['phase'][key]['ok_percent'] for b in stats[n]['bouts']]
        bars=axis.bar(x+delta,values,width,color=color,label=label)
        for bar,v in zip(bars,values):axis.text(bar.get_x()+width/2,v+2,f'{v:.0f}%',ha='center',fontsize=10)
    axis.set_xticks(x,[b[0] for b in BOUTS[n]]);axis.set_title(f'第{n+1}次');axis.set_ylim(0,100);style(axis)
    if n==0:axis.text(1,75,'DOFC 未启动\n0% 不代表算法失败',ha='center',color='#555')
axes[0].set_ylabel('近似动作区间内，有效状态占时（%）')
handles,labels=axes[1].get_legend_handles_labels();fig.legend(handles,labels,loc='lower center',ncol=3)
fig.suptitle('能持续提供结果吗？——相位与理论力矩的可用时间',fontsize=17)
fig.tight_layout(rect=(0,.08,1,.92));save(fig,'06_availability')

# GUI is a zero-command cross-check, never treated as phase or biological torque ground truth.
csvfile='Python_GUI/Saved_Data/trial_20261113_173038.csv'
with (ROOT/csvfile).open(encoding='utf-8-sig',newline='') as f: gui=list(csv.DictReader(f))
gui_stats={'rows':len(gui),'file':csvfile}
for side in ['L','R']:
    desired=np.array([float(r[f'Desired Torque ({side})']) for r in gui])
    feedback=np.array([float(r[f'Torque Feedback ({side})']) for r in gui])
    available=np.isfinite(feedback)
    gui_stats[side]={'desired_max_abs_nm':float(max(abs(desired))),
        'feedback_max_abs_nm':float(max(abs(feedback[available]))),'feedback_rms_nm':float(np.sqrt(np.mean(feedback[available]**2))),
        'feedback_nonfinite_count':int(sum(~available)),
        'torque_source':sorted(set(r[f'Torque Source ({side})'] for r in gui)),
        'legacy_gait_unique':sorted(set(float(r[f'Gait/100 ({side})']) for r in gui))}
gui_stats['mark_unique']=sorted(set(r['mark'] for r in gui))

inputs=FILES+['logs/device-monitor-261113-172712.log','logs/device-monitor-261113-173015.log',
    csvfile,'Python_GUI/Saved_Data/logs/device_manager_20261113_172922.log']
manifest=[{'path':p,'sha256':hashlib.sha256((ROOT/p).read_bytes()).hexdigest(),'bytes':(ROOT/p).stat().st_size} for p in inputs]
result={'sessions':stats,'gui':gui_stats,'inputs':manifest,
    'limitations':['No video or foot-contact ground truth','Logs are thinned snapshots, not full-rate samples',
                   'Pr is epoch-relative, not anatomical standing zero','No nonzero actuation in either experiment']}
(OUT/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
(TMP/'parsed.json').write_text(json.dumps(sessions,ensure_ascii=False),encoding='utf-8')
(TMP/'formula_check.csv').write_text('time_s,theory_left_nm,logged_left_nm,core\n'+'\n'.join(
    f'{t:.6f},{u:.8f},{v:.8f},{int(k)}' for t,u,v,k in zip(dtg,theory,a(gd,'L'),core)),encoding='utf-8')
for n,stat in enumerate(stats):
    print('TRIAL',n+1,'duration',stat['duration_s'],'phase_valid_spans',stat['phase_valid_spans'])
    for b in stat['bouts']:print(json.dumps(b,ensure_ascii=False))
    print('quality',stat['quality'],'research',stat['research_us'])
print('FORMULA',stats[1]['dofc_formula_check']);print('GUI',gui_stats)
print('Wrote',OUT)
