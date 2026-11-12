"""Measured gait / production DOFC figures. Run replay_gait_reference.cpp first.

Retained CSV + JSON contain attribution and provenance; MAT is not required here.
Scientific figures are deterministic, not generated images or measured assistance.
"""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon, Circle, Ellipse

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
font = Path('C:/Windows/Fonts/msyh.ttc')
if font.exists():
    font_manager.fontManager.addfont(str(font))
    family = font_manager.FontProperties(fname=str(font)).get_name()
else:
    family = 'DejaVu Sans'
plt.rcParams.update({'font.family': family, 'font.size': 11, 'axes.unicode_minus': False,
    'axes.spines.top': False, 'axes.spines.right': False, 'svg.fonttype': 'none',
    'mathtext.fontset': 'dejavusans', 'figure.facecolor': 'white', 'savefig.facecolor': 'white'})
BLUE, RED, GREEN, GOLD, GRAY = '#2463a8', '#cc5555', '#13836b', '#cc8312', '#616d79'
d = np.genfromtxt(OUT/'gait_reference_p1_trial20.csv', delimiter=',', names=True)
r = np.genfromtxt(ROOT/'.pio/gait_reference/replay.csv', delimiter=',', names=True)
meta = json.loads((OUT/'gait_reference_p1_trial20.json').read_text(encoding='utf-8'))
ts, te = meta['stride_start_s'], meta['stride_end_s']
T = te-ts
toe = 100*(meta['left_toeoff_s']-ts)/T
time = d['time_s']
pct = (time-ts)/T*100
mask = (pct>=0)&(pct<=100)
x = pct[mask]
assert len(r)==len(d) and np.allclose(time, r['time_s'])

def save(fig, name):
    for ext in ['png', 'svg']:
        fig.savefig(OUT/f'{name}.{ext}', dpi=180, bbox_inches='tight')
    plt.close(fig)

def point(side, name, at):
    # Forward is -lab Y for this participant; Z vertical.
    return np.array([-np.interp(at,time,d[f'{side}_{name}_y_m']),
                     np.interp(at,time,d[f'{side}_{name}_z_m'])])

def limb(ax, p, q, widths, color, x0, xcenter, alpha=1):
    v=q-p; normal=np.array([-v[1],v[0]])/np.linalg.norm(v)
    uv=np.linspace(0,1,24)
    radius=np.interp(uv,[0,.25,.6,1],widths)
    line=p[None,:]+uv[:,None]*v
    poly=np.vstack([line+radius[:,None]*normal, (line-radius[:,None]*normal)[::-1]])
    poly[:,0]=(poly[:,0]-xcenter)*12+x0
    ax.add_patch(Polygon(poly,closed=True,facecolor=color,edgecolor='white',lw=.5,alpha=alpha))

def person(ax, percentage):
    at=ts+percentage/100*T
    hips={s:point(s,'hip',at) for s in ['l','r']}
    mid=(hips['l']+hips['r'])/2
    shoulders={s:point(s,'shoulder',at) for s in ['l','r']}
    shoulder=(shoulders['l']+shoulders['r'])/2
    xcenter=mid[0]
    # Limbs follow measured markers; widths and head are explanatory illustration.
    for side,color in [('r',RED),('l',BLUE)]:
        hip=hips[side]; knee=point(side,'knee',at); ankle=point(side,'ankle',at)
        limb(ax,hip,knee,[.075,.080,.061,.045],color,percentage,xcenter)
        limb(ax,knee,ankle,[.040,.057,.037,.022],color,percentage,xcenter)
        limb(ax,point(side,'heel',at),point(side,'toe',at),[.040,.050,.042,.026],color,percentage,xcenter)
        for joint in [hip,knee,ankle]:
            ax.plot((joint[0]-xcenter)*12+percentage,joint[1],'o',color='white',ms=2.5)
    limb(ax,mid,shoulder,[.085,.075,.10,.10],'#a6afb7',percentage,xcenter)
    for side in ['r','l']:
        elbow=point(side,'elbow',at); wrist=point(side,'wrist',at)
        limb(ax,shoulders[side],elbow,[.028,.036,.030,.025],GRAY,percentage,xcenter,alpha=.6)
        limb(ax,elbow,wrist,[.025,.027,.020,.016],GRAY,percentage,xcenter,alpha=.6)
    head=shoulder+np.array([.015,.19])
    ax.add_patch(Ellipse(((head[0]-xcenter)*12+percentage,head[1]),2.1,.24,
                        facecolor='#a6afb7',edgecolor='white',lw=.5))
    ax.plot([percentage-5,percentage+5],[0,0],color='#b8c0c7',lw=1)
    ax.text(percentage,-.12,f'{percentage:g}%',ha='center',va='top',fontsize=11)

fig, axes=plt.subplots(5,1,figsize=(15,15.3),gridspec_kw={'height_ratios':[1.45,1,1.05,1.1,.8]})
fig.subplots_adjust(left=.09,right=.97,top=.91,bottom=.105,hspace=.55)
fig.suptitle('把步态、人体发力和 DOFC 放到同一条时间轴上',fontsize=22,y=.982)
fig.text(.5,.951,f'真实公开数据：参与者 1 · 跑台 1.25 m/s · 一个左腿周期 {T:.3f} s；蓝＝左腿，红＝右腿',ha='center',fontsize=13,color=GRAY)
ax=axes[0]
for pc in [0,20,40,60,80,100]: person(ax,pc)
ax.set(xlim=(-7,107),ylim=(-.27,1.87)); ax.axis('off')
ax.text(0,1.04,'A  实测坐标重建的姿态（身体轮廓为示意；非真人连拍）',transform=ax.transAxes,fontsize=13)
ax.annotate('行进方向',xy=(.97,1.04),xytext=(.86,1.04),xycoords='axes fraction',
            arrowprops={'arrowstyle':'->','color':GRAY},color=GRAY,va='center')
for ax in axes[1:]:
    ax.set_xlim(-7,107); ax.set_xticks([0,20,40,60,80,100])
    ax.axvspan(0,toe,color=BLUE,alpha=.045)
    ax.axvspan(toe,100,color=GOLD,alpha=.06)
    ax.axvline(toe,color=GRAY,lw=.9,ls=':')
    ax.axhline(0,color='#9ba7b1',lw=.8); ax.grid(axis='y',alpha=.16)
    for pc in [0,20,40,60,80,100]: ax.axvline(pc,color='#dfe4e9',lw=.65,zorder=0)
    ax.tick_params(labelsize=10)

ax=axes[1]
ax.set_title('B  髋角度：站立参考姿态为 0°；向前屈髋为正',loc='left',fontsize=13,pad=14)
ax.plot(x,d['l_hip_angle_deg'][mask],color=BLUE,lw=2.7,label='左髋')
ax.plot(x,d['r_hip_angle_deg'][mask],color=RED,lw=2.3,label='右髋')
ax.set_ylabel('髋角度 (°)'); ax.set_ylim(-27,49)
ax.text(toe/2,42,'左腿支撑',color=BLUE,ha='center')
ax.text((toe+100)/2,42,'左腿摆动',color=GOLD,ha='center')
ax.legend(loc='lower right',ncol=2,frameon=False)

ax=axes[2]
ax.set_title('C  无外骨骼时的髋净关节力矩：逆动力学结果，不是单块肌肉的力矩',loc='left',fontsize=13,pad=14)
ax.plot(x,d['l_hip_moment_nm_kg'][mask],color=BLUE,lw=2.7,label='左髋人体净力矩')
ax.plot(x,d['r_hip_moment_nm_kg'][mask],color=RED,lw=2.1,alpha=.8,label='右髋人体净力矩')
ax.plot(x,.2*d['l_hip_moment_nm_kg'][mask],color=GREEN,lw=2,ls='--',label='分担左髋 20% 的目标示例')
ax.set_ylabel('净力矩 (N·m/kg)'); ax.set_ylim(-1.1,1.4)
ax.legend(loc='upper center',ncol=3,fontsize=10,frameon=False)
ax.text(1,-1.01,'正：屈髋方向    负：伸髋方向；20% 仅解释“分担”概念，不是当前控制律。',fontsize=10,color=GRAY)

ax=axes[3]
ax.set_title('D  当前 DOFC 代码离线算出的左髋候选力矩：形状不等于 C 中的 20% 目标',loc='left',fontsize=13,pad=14)
for key,label,color in [('u0_nm','Delay 0 ms',GREEN),('u100_nm','Delay 100 ms',BLUE),('u250_nm','Delay 250 ms',GOLD)]:
    ax.plot(x,r[key][mask],lw=2.4,color=color,label=label)
ax.plot([0,100],[0,0],color='#303943',lw=1.5,ls='--',label='ID10 软件输出约束 = 0')
ax.set_ylabel('候选力矩 (N·m)'); ax.set_ylim(-.52,.60)
ax.legend(loc='upper center',ncol=4,fontsize=10,frameon=False)
ax.text(1,-.46,'回放增益 K=0.5，低通 50 ms，右髋候选力矩 = −左髋；部署默认 K=0。',fontsize=10,color=GRAY)

ax=axes[4]
measured_velocity=np.deg2rad(d['l_hip_vel_deg_s'])
p=r['u100_nm']*measured_velocity
ax.set_title(r'E  判断是否顺着腿做功：$P_{exo}=\tau_{exo}\dot q$（100 ms 候选）',loc='left',fontsize=13,pad=14)
ax.plot(x,p[mask],color=BLUE,lw=2)
ax.fill_between(x,0,p[mask],where=p[mask]>=0,color=GREEN,alpha=.2,label='正功率：向该关节输入能量')
ax.fill_between(x,0,p[mask],where=p[mask]<0,color=GOLD,alpha=.25,label='负功率：吸收能量 / 制动')
ax.set_ylabel('假设施加时的功率 (W)');ax.set_xlabel('左腿步态周期 (%)：左脚接触地面 → 下一次左脚接触地面',labelpad=10)
ax.legend(loc='upper center',ncol=2,fontsize=10,frameon=False)
lo,hi=ax.get_ylim();ax.set_ylim(lo,max(hi,.65))
fig.text(.09,.027,'数据：van der Zee et al., Scientific Data (2022), DOI 10.1038/s41597-022-01817-1；CC BY 4.0，选段与重绘。\n此图不是本机人体实验；姿态与 B/C 来自实测，D/E 是代码回放。净力矩分担与正功率均不能直接证明代谢收益。',fontsize=10,color=GRAY)
save(fig,'gait_dofc_measured_cycle')

# Isolate the mechanism with an exactly solvable anti-phase sinusoid, no filtering.
u=np.linspace(0,1,1001);theta=2*np.pi*u
q=np.cos(theta);v=-np.sin(theta)
fig,axes=plt.subplots(2,1,figsize=(12.5,7.7),sharex=True)
fig.subplots_adjust(left=.09,right=.97,top=.86,bottom=.13,hspace=.48)
fig.suptitle('为什么延迟会把“回拉”变成“顺势推”？',fontsize=21,y=.98)
fig.text(.5,.915,'理想解释：左右反相正弦、小角度、K>0；这里暂不加低通与限幅',ha='center',color=GRAY)
ax=axes[0]
ax.plot(u*100,q,color=GRAY,lw=2,label=r'位置 $q/A$')
ax.plot(u*100,v,color=BLUE,lw=2.5,label=r'速度 $\dot q/(A\omega)$')
ax.set_ylabel('归一化位置 / 速度');ax.set_ylim(-1.45,1.65)
ax.legend(loc='upper center',ncol=2,frameon=False)
for pc,label in [(0,'最前'),(25,'向后经过中立'),(50,'最后'),(75,'向前经过中立'),(100,'最前')]:
    ax.text(pc,-1.28,label,ha='center',fontsize=10)
ax=axes[1]
ax.plot(u*100,-q,color=GREEN,lw=2,label='零延迟：像回位弹簧，完整周期净功为 0')
ax.plot(u*100,-np.cos(theta-np.pi/2),color=BLUE,lw=2.8,label='延迟 T/4：力矩与速度同向，持续输入能量')
ax.plot(u*100,-np.cos(theta-3*np.pi/2),color=GOLD,lw=1.8,ls='--',label='延迟 3T/4：力矩与速度反向，吸收能量')
ax.set_ylim(-1.45,1.3);ax.set_ylabel(r'归一化力矩 $\tau/(2KA)$')
ax.legend(loc='upper center',bbox_to_anchor=(.5,1.37),fontsize=10,frameon=False,ncol=1)
ax.set_xlabel('理想运动周期 (%)；0% = 左髋角度最大，不是上一图的足接触零点')
for ax in axes:
    ax.set_xlim(-4,104);ax.set_xticks([0,25,50,75,100]);ax.axhline(0,color='#b2bbc5',lw=.8);ax.grid(alpha=.15)
fig.text(.5,.025,'“T/4”用于说明能量机制，不是人体最优延迟处方。实际步态、滤波、符号、增益和稳定性都要另外核验。',ha='center',fontsize=10,color=GRAY)
save(fig,'dofc_delay_energy_mechanism')

metrics={'stride_s':T,'left_toeoff_percent':toe,'delay100_percent_stride':.1/T*100,
         'phase_angle_at_left_contact_rad':float(np.interp(ts,time,r['g_phase_rad'])),
         'phase_valid_at_left_contact':bool(r['g_valid'][np.searchsorted(time,ts)]),
         'candidate_peak_abs_nm':{key:float(np.max(np.abs(r[key][mask]))) for key in ['u0_nm','u100_nm','u250_nm']},
         'candidate_left_work_j':{key:float(np.trapezoid((r[key]*measured_velocity)[mask],time[mask])) for key in ['u0_nm','u100_nm','u250_nm']}}
(ROOT/'.pio/gait_reference/metrics.json').write_text(json.dumps(metrics,indent=2)+'\n',encoding='utf-8')
print(json.dumps(metrics,indent=2))
