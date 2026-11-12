"""Reproduce the review figures using production C++ replay CSVs in .pio/."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
FONT = Path('C:/Windows/Fonts/msyh.ttc')
if FONT.exists():
    font_manager.fontManager.addfont(str(FONT))
    FAMILY = font_manager.FontProperties(fname=str(FONT)).get_name()
else:
    FAMILY = 'DejaVu Sans'
plt.rcParams.update({'font.family': FAMILY, 'font.size': 12, 'axes.titlesize': 14,
    'axes.labelsize': 12, 'axes.unicode_minus': False, 'svg.fonttype': 'none',
    'axes.spines.top': False, 'axes.spines.right': False, 'figure.facecolor': 'white',
    'savefig.facecolor': 'white', 'mathtext.fontset': 'dejavusans'})
BLUE, RED, GREEN, ORANGE = '#2463a8', '#c74c48', '#13836b', '#c27913'

def save(fig, name):
    for suffix in ['png', 'svg']:
        fig.savefig(OUT / f'{name}.{suffix}', dpi=180, bbox_inches='tight')
    plt.close(fig)

u = np.linspace(0, 1, 500)
theta = 2*np.pi*u
fig, axes = plt.subplots(1, 2, figsize=(11.8, 4.8), gridspec_kw={'width_ratios': [1.12, 1]})
fig.suptitle('相位 = 在一次完整往返中的位置；同一角度需要速度来区分', fontsize=15, y=1.02)
ax = axes[0]
ax.plot(u*100, np.cos(theta), color=BLUE, lw=2.6, label=r'$x=(q-b)/A$')
ax.plot(u*100, np.sin(theta), color=RED, lw=2.3, label=r'$y=-\dot q/(2\pi f A)$')
ax.axhline(0, color='#a8b0b8', lw=.8)
ax.set(xlim=(0,100), ylim=(-1.4,1.5), xlabel='运动学周期 (%)', ylabel='归一化角度 / 负角速度')
ax.set_xticks([0,25,50,75,100]); ax.grid(alpha=.17)
ax.legend(loc='upper center', ncol=2, fontsize=11, frameon=False)
for phase, label in [(25,'q=b，速度 < 0'), (75,'q=b，速度 > 0')]:
    ax.axvline(phase, color='#b8c0c9', ls='--', lw=1)
    ax.annotate(label, (phase,0), xytext=(phase-15,-1.25), fontsize=11,
        arrowprops={'arrowstyle':'->', 'color':'#66717c'})
ax = axes[1]
ax.plot(np.cos(theta), np.sin(theta), color=BLUE, lw=2.5)
ax.axhline(0, color='#b8c0c9', lw=.8); ax.axvline(0, color='#b8c0c9', lw=.8)
labels = [(0,'0%\n正向极值',(1.11,.03),'left'),
          (.25,'25%\n回落过中心',(.10,1.22),'left'),
          (.5,'50%\n反向极值',(-1.1,-.03),'right'),
          (.75,'75%\n上升过中心',(-.10,-1.22),'right')]
for phase, label, location, ha in labels:
    x, y = np.cos(2*np.pi*phase), np.sin(2*np.pi*phase)
    ax.scatter([x],[y],s=52,color=ORANGE,zorder=5)
    ax.text(*location,label,ha=ha,va='center',fontsize=11)
for angle in [.15*np.pi,.65*np.pi,1.15*np.pi,1.65*np.pi]:
    ax.annotate('', (np.cos(angle+.17),np.sin(angle+.17)), (np.cos(angle),np.sin(angle)),
        arrowprops={'arrowstyle':'->','color':BLUE,'lw':2})
ax.text(0,0,r'$\phi=\mathrm{atan2}(y,x)$',ha='center',va='center',fontsize=13,
    bbox={'facecolor':'white','edgecolor':'none','alpha':.9})
ax.set(xlim=(-1.7,1.7),ylim=(-1.4,1.4),xlabel=r'$x$',ylabel=r'$y$',aspect='equal')
ax.set_xticks([-1,0,1]); ax.set_yticks([-1,0,1])
fig.text(.5,-.045,'数学示意；0%是配置正向角度的极大点，不自动对应足跟触地。',ha='center',fontsize=11,color='#555f6b')
fig.tight_layout()
save(fig,'encoder_phase_plane')

d = np.genfromtxt(ROOT/'.pio/encoder_review_delay.csv',delimiter=',',names=True)
mask = (d['t']>=2) & (d['t']<=4)
t = d['t'][mask]-2
fig, axes = plt.subplots(2,1,figsize=(11.4,6.3),sharex=True)
fig.suptitle('DOFC：不先估相位；把双髋运动差延迟后变成理论力矩',fontsize=15)
axes[0].plot(t,np.rad2deg(d['q_l'][mask]),color=BLUE,lw=2.4,label='左角度')
axes[0].plot(t,np.rad2deg(d['q_r'][mask]),color=RED,lw=2.2,label='右角度')
axes[0].set_ylabel('输入角度 (°)'); axes[0].legend(loc='upper right',ncol=2,frameon=False)
axes[0].set_ylim(-27,34)
for field,label,color in [('tau_0','额外延迟 0 ms',GREEN),('tau_100','额外延迟 100 ms',BLUE),('tau_250','额外延迟 250 ms',ORANGE)]:
    axes[1].plot(t,d[field][mask],label=label,color=color,lw=2.3)
axes[1].axhline(0,color='#9aa4af',lw=.8)
axes[1].set(xlabel='时间 (s)',ylabel='左侧理论力矩 (N·m)',ylim=(-.43,.53))
axes[1].legend(loc='upper right',ncol=3,frameon=False,fontsize=11)
for ax in axes: ax.grid(alpha=.18); ax.set_xlim(0,2)
fig.text(.5,.015,'生产代码合成回放：1 Hz、幅度0.4 rad；三条曲线均含50 ms低通，示意增益0.5；影子模式软件命令为0。',ha='center',fontsize=10.5,color='#555f6b')
fig.tight_layout(rect=[0,.045,1,.96])
save(fig,'encoder_dofc_delay')

fig, ax = plt.subplots(figsize=(12.5,6.1))
ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
ax.set_title('当前实际接线：两条研究算法并行；真实发送由独立零命令路径约束',pad=16,fontsize=15)
def box(x,y,w,h,text,fc,ec='#9eb1c5',size=12):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0.012,rounding_size=.015',fc=fc,ec=ec,lw=1.2))
    ax.text(x+w/2,y+h/2,text,ha='center',va='center',fontsize=size,linespacing=1.5)
def arrow(start,end):
    ax.add_patch(FancyArrowPatch(start,end,arrowstyle='-|>',mutation_scale=17,lw=1.6,color='#536d85'))
box(.015,.60,.22,.27,'CAN + 位置参考段\nseq / rx_us / ep / pv\nPr / gearing，V / gearing','#edf4fc')
box(.315,.60,.22,.27,'EncoderResearch\n固定双侧快照\n仅新seq推进算法','#edf4fc')
box(.655,.75,.31,.17,'相平面 + 周期估计\n→ [G65] / [G33]','#eef7f2')
box(.655,.47,.31,.17,'DOFC延迟 + 活动门控\n→ [GD] 理论力矩','#eef7f2')
arrow((.248,.735),(.302,.735)); arrow((.548,.80),(.642,.835)); arrow((.548,.66),(.642,.555))
ax.plot([0,1],[.39,.39],ls='--',color='#a4aeb9',lw=1)
ax.text(.02,.94,'研究结果：记录，不接真实力矩',fontsize=11,color=GREEN)
ax.text(.02,.32,'实际发送路径（仅选中ID10的髋）',fontsize=11,color=ORANGE)
box(.015,.075,.25,.17,'EncoderShadow，ID10\ncalc_motor_cmd() = 0','#fff5e6',ec='#ddbc88')
box(.365,.075,.25,.17,'发送前再次覆盖\np = v = kp = kd = τ = 0','#fff5e6',ec='#ddbc88')
box(.715,.075,.25,.17,'CAN零命令\n不等于独立硬件撤力','#fff5e6',ec='#ddbc88')
arrow((.278,.16),(.352,.16)); arrow((.628,.16),(.702,.16))
fig.tight_layout()
save(fig,'encoder_shadow_flow')

r = np.genfromtxt(ROOT/'.pio/encoder_review_replay.csv',delimiter=',',names=True)
fig, axes = plt.subplots(4,1,figsize=(11.5,9.4),sharex=True,gridspec_kw={'height_ratios':[1,1,1.3,1.05]})
fig.suptitle('生产代码合成回放：左侧7 s换段；12 s停止；影子软件命令全程为0',fontsize=15)
axes[0].plot(r['t'],r['raw_l'],color=ORANGE,lw=2); axes[0].set_ylabel('原始 P (rad)')
axes[0].annotate('左侧坐标 +2π；ep 1→2',(7,10.28),xytext=(7.7,8.4),fontsize=11,
    arrowprops={'arrowstyle':'->','color':'#6f7882'})
axes[1].plot(r['t'],r['pr_l'],color=BLUE,lw=1.9,label='段内 Pr')
axes[1].plot(r['t'],r['q_l'],color='#939ca4',lw=1,ls='--',label='合成真实运动')
axes[1].set_ylabel('段内角度 (rad)'); axes[1].legend(loc='upper right',ncol=2,frameon=False,fontsize=10)
ph_l=np.where(r['ok_l']>0,r['phase_l']/(2*np.pi)*100,np.nan)
ph_r=np.where(r['ok_r']>0,r['phase_r']/(2*np.pi)*100,np.nan)
axes[2].plot(r['t'],ph_l,color=BLUE,lw=1.8,label='左相位（仅有效段）')
axes[2].plot(r['t'],ph_r,color=RED,lw=1.2,alpha=.65,label='右相位')
axes[2].set(ylabel='相位 (%)',ylim=(-5,105)); axes[2].legend(loc='upper right',ncol=2,frameon=False,fontsize=10)
axes[3].plot(r['t'],r['theory_l'],color=GREEN,lw=1.9,label='DOFC理论：增益0.5')
axes[3].plot(r['t'],r['shadow_command'],color='#333a43',ls='--',lw=1.8,label='影子软件命令：0')
axes[3].set(xlabel='时间 (s)',ylabel='力矩 (N·m)'); axes[3].legend(loc='upper right',ncol=2,frameon=False,fontsize=10)
for ax in axes:
    ax.axvline(7,color=ORANGE,lw=1,ls='--'); ax.axvline(12,color='#6d7883',lw=1,ls='--')
    ax.grid(alpha=.16); ax.set_xlim(0,14)
first_lock=float(r['t'][(r['ok_l']>0)&(r['t']<7)][0])
relock=float(r['t'][(r['ok_l']>0)&(r['t']>7.01)][0])
stop_phase=float(r['t'][(r['state_l']==1)&(r['t']>=12)][0])
stop_dofc=float(r['t'][(r['theory_active']==0)&(r['t']>=12)][0])
fig.text(.5,.012,f'合成输入，不是人体数据。此例首次捕获 {first_lock:.2f}s；换段后重捕获 {relock-7:.2f}s；停动后相位静止 {stop_phase-12:.2f}s、DOFC取消 {stop_dofc-12:.2f}s。',ha='center',fontsize=10,color='#555f6b')
fig.tight_layout(rect=[0,.035,1,.97])
save(fig,'encoder_shadow_replay')
assert np.max(np.abs(r['default_theory']))==0 and np.max(np.abs(r['shadow_command']))==0
metrics={'input':'synthetic 0.4rad, 1Hz sine, 50Hz samples; left raw +2pi at 7s; stop at 12s',
    'first_lock_s':first_lock,'relock_after_jump_s':relock-7,'phase_stationary_after_stop_s':stop_phase-12,
    'dofc_cancel_after_stop_s':stop_dofc-12,'default_gain_torque_max':float(np.max(np.abs(r['default_theory'])))}
(ROOT/'.pio/encoder_review_metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(metrics,ensure_ascii=False))
