"""Reproduce communication/encoder plots from copied Nov 19 laptop evidence.

Raw files are read-only. Figures + metrics live next to this script. Times use
MCU clocks within a board; GUI/board alignment is approximate host-clock alignment.
"""
from pathlib import Path
from collections import defaultdict
from datetime import datetime, timezone, timedelta
import csv
import hashlib
import json
import os
import re
import numpy as np
from scipy.signal import find_peaks
os.environ.setdefault('MPLCONFIGDIR', str(Path(__file__).resolve().parents[2] / '.pio/matplotlib_cache'))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / 'encoder_experiment_20261119'
OUT.mkdir(exist_ok=True)
FONT = Path('C:/Windows/Fonts/msyh.ttc')
if FONT.exists():
    font_manager.fontManager.addfont(str(FONT))
    plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(FONT)).get_name()
plt.rcParams.update({'font.size': 11, 'axes.unicode_minus': False,
                     'axes.spines.top': False, 'axes.spines.right': False})
B, R, O, G = '#2563a6', '#c5474e', '#d08616', '#16806d'
FILES = ['logs/device-monitor-261119-215342.log',
         'logs/device-monitor-261119-215346.log',
         'Python_GUI/Saved_Data/logs/device_manager_20261119_214749.log',
         'Python_GUI/Saved_Data/logs/app_crash_20261119_214748.log',
         'Python_GUI/Saved_Data/trial_20261119_215418.csv']

def seconds(s):
    h, m, sec = map(float, s.split(':'))
    return h*3600 + m*60 + sec

START = seconds('21:54:19.229')
PAUSE = seconds('21:54:57.265') - START
PLAY = seconds('21:55:03.774') - START
DISCONNECT = seconds('21:55:13.799') - START

def parse(file):
    tags = defaultdict(list)
    for lineno, line in enumerate((ROOT/file).read_text(encoding='utf-8-sig', errors='replace').splitlines(), 1):
        tm = re.match(r'(\d\d:\d\d:\d\d\.\d+) >', line)
        if not tm:
            continue
        host = seconds(tm[1])
        for hit in re.finditer(r'\[([A-Z][A-Z0-9]*)\]\s*([^\[]*)', line):
            row = {'host': host, 't': host-START, 'line': lineno}
            for key, value in re.findall(r'(\w+)=([^\s]+)', hit[2]):
                try:
                    if key in ('data', 'id', 'last', 'unk'):
                        row[key] = value
                        continue
                    row[key] = float(value)
                except ValueError:
                    row[key] = value
            if len(row) > 3:
                tags[hit[1]].append(row)
    return tags

def a(rows, key):
    return np.array([r[key] for r in rows], float)

def ranges(rows, key):
    return {'min': float(min(a(rows, key))), 'max': float(max(a(rows, key)))}

def span(rows, key):
    return [float(r['t']) for r in rows if r.get(key) == 1]

def interval_stats(tags, lo, hi):
    rows = [r for r in tags['T'] if lo <= r['t'] < hi]
    assert len(rows) >= 2
    first, last = rows[0], rows[-1]
    dt = (last['ms']-first['ms'])/1000
    return {'from_s': first['t'], 'to_s': last['t'], 'duration_s': dt,
            'control_hz': (last['run']-first['run'])/dt,
            'upload_hz': (last['tx']-first['tx'])/dt,
            'upload_period_ms': 1000*dt/(last['tx']-first['tx']) if last['tx'] > first['tx'] else None}

teensy, nano = parse(FILES[0]), parse(FILES[1])
# G records share the subsequent GD log_us; avoid treating cached rx_us as log time.
for side in ('65', '33'):
    assert len(teensy['G'+side]) == len(teensy['GD'])
    for row, gd in zip(teensy['G'+side], teensy['GD']):
        assert 0 < gd['line']-row['line'] <= 3
        row['log_us'] = gd['log_us']
offset = float(np.median([r['host']-r['log_us']/1e6 for r in teensy['M65']]))
for rows in teensy.values():
    for r in rows:
        if 'log_us' in r:
            r['t'] = r['log_us']/1e6 + offset - START
        elif 'ms' in r:
            r['t'] = r['ms']/1000 + offset - START

with (ROOT/FILES[-1]).open(encoding='utf-8-sig', newline='') as f:
    csv_rows = list(csv.DictReader(f))
assert csv_rows
local = timezone(timedelta(hours=8))
for row in csv_rows:
    row['t'] = seconds(datetime.fromtimestamp(float(row['epoch']), local).strftime('%H:%M:%S.%f')) - START

metrics = {
    'events_relative_start_s': {'pause': PAUSE, 'play': PLAY, 'gui_session_closed': DISCONNECT},
    'alignment': 'median USB host minus MCU log time; no synchronized video; boundaries approximate',
    'before_start': interval_stats(teensy, -100, 0),
    'start_before_pause': interval_stats(teensy, 0, PAUSE),
    'after_resume_request': interval_stats(teensy, PLAY, 1000),
    'loops': {}, 'motor': {}, 'gait': {}, 'dofc': {}, 'csv': {},
    'sources': {file: hashlib.sha256((ROOT/file).read_bytes()).hexdigest() for file in FILES},
}
loop = [r for r in teensy['LOOP'] if r['n'] > 0]
metrics['loops'] = {'n': int(sum(r['n'] for r in loop)),
    'active_dt_max_us': max(r['dt_max'] for r in loop if r['st'] == 2),
    'all_dt_max_us': max(r['dt_max'] for r in loop),
    'over2': int(sum(r['over2'] for r in loop)),
    'over25': int(sum(r['over25'] for r in loop)),
    'work_max_us': max(r['work_max'] for r in loop),
    'active_work_avg_us_range': ranges([r for r in loop if r['st'] == 2], 'work_avg')}
metrics['i2c_final'] = {tag: teensy[tag][-1] for tag in ('T', 'I2CA', 'I2C')}
metrics['nano_final'] = {tag: nano[tag][-1] for tag in ('N', 'NBLE')}
metrics['can_final'] = teensy['CAN'][-1]
metrics['boot_encoder_parameters'] = {}
for match in re.finditer(r' > v,(65|33),10,([^\r\n]+)', (ROOT/FILES[0]).read_text(encoding='utf-8', errors='replace')):
    metrics['boot_encoder_parameters'][match[1]] = list(map(float, match[2].split(',')))
for side in ('65', '33'):
    m, g, mr = teensy['M'+side], teensy['G'+side], teensy['MR'+side]
    subset = [r for r in mr if 0 < r['t'] < PAUSE]
    # MR rows have host timestamps at 5 s intervals (not a sample clock).
    dt = subset[-1]['host']-subset[0]['host']
    invalid = [r for r in m if r['valid'] != 1 or r['pv'] != 1]
    metrics['motor'][side] = {'feedback_hz_before_pause': (subset[-1]['ok']-subset[0]['ok'])/dt,
        'angle_rad': ranges(m, 'Pr'), 'max_age_ms': max(a(m, 'age')),
        'invalid_logged_rows': len(invalid), 'rows': len(m),
        'cmd_all_zero': bool(np.all(a(teensy['MC'+side], 'cmd') == 0)),
        'epochs': sorted(set(a(m, 'ep').astype(int).tolist())),
        'position_events': teensy.get('PE'+side, [])}
    idx, _ = find_peaks(a(m, 'Pr'), prominence=.15, distance=14)
    metrics['motor'][side]['large_peak_times_s'] = [float(m[i]['t']) for i in idx if 0 < m[i]['t'] < PAUSE]
    metrics['gait'][side] = {'valid_rows': int(sum(r['ok'] == 1 for r in g)), 'rows': len(g),
        'valid_from_s': min(span(g, 'ok')) if span(g, 'ok') else None,
        'valid_to_s': max(span(g, 'ok')) if span(g, 'ok') else None,
        'frequency_valid_hz': ranges([r for r in g if r['ok'] == 1], 'hz') if span(g, 'ok') else None}
gd = teensy['GD']
metrics['dofc'] = {'L': ranges(gd, 'L'), 'R': ranges(gd, 'R'),
                   'valid_rows': int(sum(r['ok'] == 1 for r in gd)),
                   'active_rows': int(sum(r['active'] == 1 for r in gd)), 'rows': len(gd)}
ct = a(csv_rows, 't')
metrics['csv'] = {'rows': len(csv_rows), 'start_s': ct[0], 'last_s': ct[-1],
    'row_hz': (len(ct)-1)/(ct[-1]-ct[0]),
    'interarrival_median_ms': float(np.median(np.diff(ct))*1000),
    'interarrival_max_ms': float(max(np.diff(ct))*1000),
    'desired_R_all_zero': all(float(r['Desired Torque (R)']) == 0 for r in csv_rows),
    'desired_L_all_zero': all(float(r['Desired Torque (L)']) == 0 for r in csv_rows)}

def events(ax):
    for t, name, color in [(0, 'Start', G), (PAUSE, 'Pause', O), (PLAY, 'Play请求', R),
                            (DISCONNECT, 'GUI结束会话', '#777777')]:
        ax.axvline(t, color=color, linestyle='--', alpha=.75, linewidth=1)
    ax.grid(alpha=.18)
    ax.set_axisbelow(True)

def finish(fig, name):
    fig.tight_layout()
    fig.savefig(OUT/name, dpi=165, facecolor='white')
    plt.close(fig)

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle('接上两台电机后：上传仍耗时，但控制循环没有等待整包', fontsize=16)
t = a(loop, 't')
axes[0].plot(t, a(loop, 'dt_avg')/1000, 'o-', color=B, label='控制间隔均值')
axes[0].plot(t, a(loop, 'dt_max')/1000, '.--', color=R, label='控制间隔最大值')
axes[0].axhline(2, color='#777777', linestyle=':', label='500 Hz = 2 ms')
axes[0].set_ylim(1.7, 2.08); axes[0].set_ylabel('控制间隔 (ms)'); axes[0].legend(ncol=3)
tr = teensy['T']
axes[1].plot(a(tr, 't'), a(tr, 'us')/1000, 'o-', color=O, label='上传最近一包经过时间')
axes[1].plot(a(tr, 't'), a(tr, 'max')/1000, '--', color=R, label='上传累计最大值')
axes[1].plot(t, a(loop, 'work_max')/1000, '.-', color=G, label='控制循环体最大耗时')
axes[1].set_ylabel('耗时 (ms)'); axes[1].legend(ncol=2)
rates = np.diff(a(tr, 'tx'))/np.diff(a(tr, 'ms'))*1000
axes[2].plot(a(tr, 't')[1:], rates, 'o-', color=B, label='Teensy上传成功包/秒')
nr = nano['N']
axes[2].plot(a(nr, 't')[1:], np.diff(a(nr, 'rx'))/np.diff(a(nr, 'ms'))*1000,
             's--', color=G, label='Nano接收包/秒')
axes[2].axhline(50, color='#777777', linestyle=':', label='配置目标50 Hz')
axes[2].set_ylabel('速率 (Hz)'); axes[2].set_xlabel('相对Start命令的时间 (s)'); axes[2].legend(ncol=3)
for ax in axes: events(ax)
finish(fig, '01_communication.png')

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle('G相位估计：实际摆动输入与有效性（USB约20 Hz抽样）', fontsize=16)
for side, color, name in [('65', B, '左65'), ('33', R, '右33')]:
    m, g = teensy['M'+side], teensy['G'+side]
    q = a(m, 'Pr')*180/np.pi
    ep_change = np.r_[False, np.diff(a(m, 'ep')) != 0]
    q[ep_change] = np.nan  # Never draw through a reference reset.
    axes[0].plot(a(m, 't'), q, color=color, label=name)
    phase = a(g, 'ph')/2/np.pi*100
    ok = a(g, 'ok') == 1
    axes[1].plot(a(g, 't'), np.where(ok, phase, np.nan), '.', color=color, label=name+'有效相位')
    axes[2].step(a(g, 't'), a(g, 'st'), where='post', color=color, label=name+'状态')
axes[0].set_ylabel('段内相对角度 (°)'); axes[0].legend(ncol=2)
axes[1].set_ylabel('有效相位 (%)'); axes[1].set_ylim(-5, 105); axes[1].legend(ncol=2)
if not any(r['ok'] == 1 for side in ('65','33') for r in teensy['G'+side]):
    axes[1].text(.5, .5, '本次没有有效相位段；不能把无效值0画成锁相结果', ha='center', transform=axes[1].transAxes)
axes[2].set_yticks([0,1,2,3], ['无效', '静止', '捕获', '周期有效'])
axes[2].set_ylabel('G状态'); axes[2].legend(ncol=2); axes[2].set_xlabel('相对Start命令的时间 (s)')
for ax in axes: events(ax)
axes[0].set_xlim(-3, PLAY+5)
finish(fig, '02_gait_phase.png')

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle('GD理论力矩与实际软件目标：两条路径分别审查', fontsize=16)
axes[0].plot(a(gd, 't'), a(gd, 'L'), color=B, label='GD左理论力矩')
axes[0].plot(a(gd, 't'), a(gd, 'R'), color=R, label='GD右理论力矩')
axes[0].set_ylabel('理论力矩 (N·m)'); axes[0].legend(ncol=2)
axes[0].text(.5, .8, '启动参数：两侧K=0，Delay=100 ms，Filter=50 ms；所以GD理论力矩也为0',
             ha='center', transform=axes[0].transAxes, fontsize=10)
for key, color, name in [('active', O, '活动'), ('warm', G, '延迟预热完成'), ('ok', B, '理论结果有效')]:
    axes[1].step(a(gd, 't'), a(gd, key), color=color, where='post', label=name)
axes[1].set_ylabel('GD标志'); axes[1].set_ylim(-.08,1.22); axes[1].legend(ncol=3)
for side, color, name in [('L', B, '左'), ('R', R, '右')]:
    axes[2].plot(ct, a(csv_rows, 'Desired Torque ('+side+')'), color=color, label='GUI '+name+'目标')
axes[2].set_ylabel('软件目标 (N·m)'); axes[2].set_ylim(-.1,.1); axes[2].legend(ncol=2)
axes[2].set_xlabel('相对Start命令的时间 (s)')
for ax in axes: events(ax)
axes[0].set_xlim(-3, PLAY+5)
finish(fig, '03_dofc.png')

fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
fig.suptitle('故障时间线：Pause已执行，Play时BLE停流，I2C与控制仍继续', fontsize=16)
nb = nano['NBLE']
axes[0].plot(a(nr, 't'), a(nr, 'rx'), 'o-', color=B, label='Nano I2C累计接收')
axes[0].plot(a(nb, 't'), a(nb, 'ok'), 's-', color=G, label='Nano BLE完成通知帧')
axes[0].plot(a(nb, 't'), a(nb, 'defer'), '.--', color=R, label='BLE帧未能入队次数')
axes[0].set_ylabel('累计计数'); axes[0].legend(ncol=3)
for side, color in [('65', B), ('33', R)]:
    m = teensy['M'+side]
    axes[1].step(a(m, 't'), a(m, 'en'), where='post', color=color, label='M'+side+'软件使能')
axes[1].set_ylim(-.08,1.25); axes[1].set_ylabel('软件输出许可'); axes[1].legend(ncol=2)
axes[2].plot(ct[1:], np.diff(ct)*1000, '.', markersize=2, color=O, label='GUI CSV相邻行间隔')
axes[2].axvspan(ct[-1], a(nr,'t')[-1], color=R, alpha=.08, label='GUI已无新CSV数据')
axes[2].set_ylabel('CSV间隔 (ms)'); axes[2].set_xlabel('相对Start命令的时间 (s)'); axes[2].legend(ncol=2)
for ax in axes:
    events(ax)
    ax.set_xlim(0, a(nr,'t')[-1])
for x, name in [(PAUSE,'Pause'),(PLAY,'Play'),(DISCONNECT,'GUI结束会话')]:
    axes[0].text(x+.3, axes[0].get_ylim()[1]*.9, name, rotation=90, va='top', fontsize=9)
finish(fig, '04_pause_failure.png')

(OUT/'metrics.json').write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps({k:v for k,v in metrics.items() if k != 'sources'}, ensure_ascii=False, indent=2))
