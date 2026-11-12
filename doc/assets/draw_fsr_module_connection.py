"""Generate the module-interface reference drawing; no vendor circuit is inferred.

Run from any directory. PNG rendering uses render_pcb_reference.ps1 -SvgNames.
"""
from draw_pcb_fsr_reference import Drawing


def module_connection():
    d = Drawing(1500, 1080, 'RP-C20ST-K100＋成品AO模块：四路接线与控制流程',
                '2026-11-07 · 逻辑连接提案；模块排针顺序、封装与耗流按实物确认，非制造原理图')
    d.box(40, 130, 315, 360, '脚底：4片RP-C20ST-K100', [
        'CH1：左足跟 LH', '', 'CH2：左前掌 LT', '',
        'CH3：右足跟 RH', '', 'CH4：右前掌 RT',
        '每片双线 → 对应模块输入对'])
    d.box(515, 130, 400, 360, '四路线性电压转换模块', [
        'IN1双端 → 模拟输出 AO1', '',
        'IN2双端 → 模拟输出 AO2', '',
        'IN3双端 → 模拟输出 AO3', '',
        'IN4双端 → 模拟输出 AO4',
        '每路增益可调；内部电路不展开'])
    d.box(1090, 130, 365, 360, 'Teensy 4.1', [
        '38 / A14 ← AO1 / 左跟', '',
        '39 / A15 ← AO2 / 左前掌', '',
        '17 / A3  ← AO3 / 右跟', '',
        '16 / A2  ← AO4 / 右前掌',
        '12位ADC，0～4095'])
    for i, y in enumerate((190, 244, 298, 352), 1):
        d.line((355, y-4), (515, y-4))
        d.line((355, y+4), (515, y+4))
        d.text(435, y-17, f'CH{i}双线', 16, anchor='middle')
        d.line((915, y), (1090, y))
        d.text(1000, y-13, f'AO{i}', 17, anchor='middle', weight='bold')
    d.text(515, 540, '模块VCC ← 3V3_T；模块GND ↔ GND_LOGIC ↔ Teensy GND', 21, weight='bold')
    d.text(515, 576, '先测AO上电/空载/按压范围，再接ADC；调增益后重新标定。', 19)
    d.text(515, 612, '本方案不接DO，不分配FSR_EXC_EN，不控制模块脉冲供电。', 19)
    d.box(40, 655, 1415, 350, '采样到控制：保留连续AO，软件判断接触', [
        '受力↑ → 传感器电阻↓ → 模块AO↑ → ADC原始码',
        '每路独立标定卸载/参考加载端点 → 接触强度 x=0～1（不是N）',
        '有效输入 → 软件双阈值保持接触状态 → ground_strike / toe_off → 步态相位',
        '所选髋控制器 → 目标扭矩 → CAN电机命令；Step台架动作不能验证FSR闭环。',
        '',
        'PCB保留：模块供电/四路AO接口、固定位置、测试点及保护/滤波焊盘。',
        '不自制：运放、0.5V参考、反馈增益及激励开关；Nano D2 PGOOD按电源页保留。',
        '模块输入断线可能与卸载相同；标定失败/数据失效不得当作可靠摆动期。'])
    d.save('pcb_fsr_module_connection.svg')


if __name__ == '__main__':
    module_connection()
    print('Generated pcb_fsr_module_connection.svg')
