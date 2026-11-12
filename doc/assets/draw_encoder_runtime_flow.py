"""Render the current firmware call/data flow, without running device code."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

out = Path(__file__).resolve().parent
font = Path('C:/Windows/Fonts/msyh.ttc')
if font.exists():
    font_manager.fontManager.addfont(str(font))
    family = font_manager.FontProperties(fname=str(font)).get_name()
else:
    family = 'DejaVu Sans'
plt.rcParams.update({'font.family':family,'svg.fonttype':'none','figure.facecolor':'white'})
fig, ax = plt.subplots(figsize=(17,13))
fig.subplots_adjust(left=.025,right=.975,top=.91,bottom=.06)
ax.set(xlim=(0,100),ylim=(0,100)); ax.axis('off')
blue,green,orange,gray = '#2463a8','#13836b','#bf721b','#526171'

def box(x,y,w,h,title,body,color=blue,fs=11):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.45,rounding_size=.8',
        facecolor=color+'0D',edgecolor=color,lw=1.6))
    ax.text(x+w/2,y+h-1.45,title,ha='center',va='top',fontsize=12.2,color=color,fontweight='bold')
    ax.text(x+w/2,y+h-3.5,body,ha='center',va='top',fontsize=fs,color='#233344',linespacing=1.35)

def arrow(p,q,color=blue):
    ax.add_patch(FancyArrowPatch(p,q,arrowstyle='-|>',mutation_scale=16,color=color,lw=1.5))

fig.suptitle('电机地址 65 / 33 → 两种算法；控制策略编号 10 → 零命令',fontsize=23,y=.976)
box(3,92,94,7,'主循环｜src/ExoCode.cpp → src/src/Exo.cpp',
    'loop() → Exo::run()：先统一更新研究结果，再运行左侧和右侧，最后抽样记录',gray,12)
ax.text(30,88.9,'① 反馈与研究计算：同一轮固定左右快照',ha='center',fontsize=12,color=blue)
ax.text(82,88.9,'② 实际执行路径：两髋均选策略 10',ha='center',fontsize=12,color=orange)
arrow((30,92),(30,85.5));arrow((81,92),(81,85.5),orange)
box(3,77,55,8,'Exo.cpp｜Exo::_update_encoder_research()',
    '先调用 CAN.cpp::CAN::poll()\n按电机地址派发：65 → 左髋，33 → 右髋',blue)
arrow((30,77),(30,74))
box(3,64,55,10,'Motor.cpp｜_CANMotor::_receive_feedback()',
    'MotorFeedback.h 解包 P / V / I，更新 seq / rx_us\nMotorPosition.h::update() 管理 ep / pv / Pr\n存入左右各自的 ExoData → hip.motor',blue)
arrow((30,64),(30,61))
box(3,53,55,8,'Exo.cpp｜encoder_input() / encoder_parameters()',
    'q = Pr / gearing，qdot = V / gearing\n携带 seq / ep / rx_us / valid；取得各侧 DOFC 三参数',blue)
arrow((30,53),(30,50))
box(3,41,55,9,'EncoderResearch.h｜Engine::update()',
    '协调器：调用两个单侧估计器＋一个双侧 DOFC\n检查选择/参数一致性/理论许可，管理重置；不发送CAN',green)
arrow((18,41),(16,37),green);arrow((43,41),(45,37),green)
box(3,26,26,11,'EncoderGaitEstimator.h',
    'EncoderGaitEstimator::update()\n左一份＋右一份\n输出相位 / 频率 / 状态\n没有力矩输出',green,10.5)
box(32,26,26,11,'EncoderDofc.h',
    'Baseline::update(left, right, now)\n一份双侧实例\n输出理论 τL / τR\n不使用左边的相位',green,10.5)
arrow((16,26),(16,22),green);arrow((45,26),(45,22),green)
box(3,10,55,12,'ExoData::encoder_research → Exo.cpp',
    '保存 left / right / dofc 的最新研究结果\nExo::_log_encoder_research() → Teensy USB串口\n[G65] / [G33]：相位；[GD]：理论力矩\n约20 Hz抽样；尚未进入GUI相位图/普通CSV',green)

box(65,77,32,8,'Side.cpp → Joint.cpp',
    'run_side() → update_motor_cmds()\nHipJoint::run_joint() / set_controller(10)',orange,10.3)
arrow((81,77),(81,74),orange)
box(65,62,32,12,'Controller.cpp',
    'EncoderShadow::calc_motor_cmd()\n清目标、增益、积分；返回 0\ncontroller.setpoint = 0\n不把 GD 写入命令',orange,10.7)
arrow((81,62),(81,57),orange)
box(65,44,32,13,'Motor.cpp → MotorCommand.h',
    '_CANMotor::transaction(0)\n→ send_data(0)\n→ command_for_output(..., shadow=true)\n打包前再次将 p/v/kp/kd/torque 清零',orange,10.3)
arrow((81,44),(81,39),orange)
box(65,28,32,11,'CAN::send() → 原来的两台电机',
    '仍发往 65 / 33，不是发往“电机10”\n允许发送时，发送完整零命令\nread_data() 又轮询反馈，供后续轮使用',orange,10.5)
ax.text(81,18,'G / GD 没有连到这条执行链\n当前不提供主动助力\n机构运动由外部人工带动',ha='center',va='center',fontsize=13,color=orange,linespacing=1.7)
ax.text(50,3,'无FSR分支：SideData.h::uses_fsr() 在“仅髋＋策略10”侧返回false；Side.cpp跳过足底采样/步态处理。',
        ha='center',fontsize=11,color=gray)
fig.text(.5,.025,'图中“零命令”描述软件请求；不代表物理零阻力或独立断能。没有人为改变33/65电机地址。',ha='center',fontsize=11,color=gray)
for ext in ['png','svg']:
    fig.savefig(out/f'encoder_runtime_dataflow.{ext}',dpi=180,bbox_inches='tight')
plt.close(fig)
