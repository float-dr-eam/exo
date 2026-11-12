"""Generate editable reference circuit SVGs; no third-party packages required.

Run from any directory. Outputs sit beside this script. These are engineering
reference drawings, not an EDA netlist or a released manufacturing schematic.
"""
from pathlib import Path
from html import escape

OUT = Path(__file__).resolve().parent


class Drawing:
    def __init__(self, width, height, title, subtitle):
        self.width, self.height = width, height
        self.items = [f'<rect width="{width}" height="{height}" fill="white"/>']
        self.text(40, 45, title, 27, "#16324f", weight="bold")
        self.text(40, 78, subtitle, 16, "#526575")

    def text(self, x, y, s, size=17, color="#16324f", anchor="start", weight="normal"):
        self.items.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}" text-anchor="{anchor}" font-weight="{weight}">{escape(s)}</text>')

    def line(self, *pts, color="#176b67", width=2.5):
        p = " ".join(f"{x},{y}" for x, y in pts)
        self.items.append(f'<polyline points="{p}" fill="none" stroke="{color}" stroke-width="{width}"/>')

    def dot(self, x, y):
        self.items.append(f'<circle cx="{x}" cy="{y}" r="4" fill="#176b67"/>')

    def box(self, x, y, w, h, title, lines=()):
        self.items.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="7" fill="#f3f8fc" stroke="#7992aa" stroke-width="1.5"/>')
        self.text(x+16, y+30, title, 20, weight="bold")
        for i, s in enumerate(lines):
            self.text(x+16, y+60+i*27, s, 17)

    def resistor(self, x1, y1, x2, y2, label, vertical=False):
        if vertical:
            mid = (y1+y2)/2
            self.line((x1,y1),(x1,mid-25))
            self.items.append(f'<rect x="{x1-9}" y="{mid-25}" width="18" height="50" fill="white" stroke="#176b67" stroke-width="2.5"/>')
            self.line((x1,mid+25),(x2,y2))
            self.text(x1+16,mid+6,label,16)
        else:
            mid = (x1+x2)/2
            self.line((x1,y1),(mid-32,y1))
            self.items.append(f'<rect x="{mid-32}" y="{y1-9}" width="64" height="18" fill="white" stroke="#176b67" stroke-width="2.5"/>')
            self.line((mid+32,y1),(x2,y2))
            self.text(mid,y1-22,label,16,anchor="middle")

    def capacitor(self, x1, y1, x2, y2, label, vertical=True):
        if vertical:
            mid = (y1+y2)/2
            self.line((x1,y1),(x1,mid-5))
            self.line((x1-15,mid-5),(x1+15,mid-5))
            self.line((x1-15,mid+5),(x1+15,mid+5))
            self.line((x1,mid+5),(x2,y2))
            self.text(x1+21,mid+6,label,16)
        else:
            mid=(x1+x2)/2
            self.line((x1,y1),(mid-5,y1))
            self.line((mid-5,y1-15),(mid-5,y1+15))
            self.line((mid+5,y1-15),(mid+5,y1+15))
            self.line((mid+5,y1),(x2,y2))
            self.text(mid,y1-22,label,16,anchor="middle")

    def ground(self,x,y):
        self.line((x,y),(x,y+9))
        for dy,w in [(9,17),(16,11),(23,5)]:
            self.line((x-w,y+dy),(x+w,y+dy))

    def opamp(self,x,y,label,plus_pin,minus_pin,out_pin):
        self.items.append(f'<polygon points="{x},{y-65} {x},{y+65} {x+125},{y}" fill="#f3f8fc" stroke="#16324f" stroke-width="2.5"/>')
        self.text(x+12,y-23,"+",23)
        self.text(x+12,y+36,"−",23)
        self.text(x+55,y-82,label,18,anchor="middle",weight="bold")
        self.text(x-8,y-37,plus_pin,14,anchor="end")
        self.text(x-8,y+51,minus_pin,14,anchor="end")
        self.text(x+137,y-10,out_pin,14)

    def save(self,name):
        svg = f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.width}" height="{self.height}" viewBox="0 0 {self.width} {self.height}"><g font-family="Segoe UI, Microsoft YaHei, sans-serif">' + "\n".join(self.items) + '</g></svg>\n'
        (OUT/name).write_text(svg, encoding="utf-8")


def fsr_circuit():
    d=Drawing(1500,1150,"国产电阻式FSR：单电源四通道前端参考图", "2026-11-07 · DOMESTIC_CONDUCTANCE：先核对SKU激励条件，再验证单路、四路及鞋内结构")
    d.text(40,120,"A. 共享低压参考与激励选择（全板一套）",21,weight="bold")
    d.text(55,180,"3V3_T",18)
    d.resistor(130,175,320,175,"R1 56k 0.1%")
    d.dot(320,175)
    d.resistor(320,175,320,320,"",True)
    d.text(300,255,"R2 10k 0.1%",16,anchor="end")
    d.ground(320,320)
    d.line((320,175),(480,175))
    d.dot(410,175)
    d.capacitor(410,175,410,320,"C1 1µF")
    d.ground(410,320)
    d.text(320,146,"VREF_RAW ≈ 0.500V",17)
    d.box(550,145,250,180,"U3 SN74LVC1G3157",["1 B2 ← VREF_RAW","3 B1 ← GND","4 A → U2A+","5 VCC=3V3_T / 2 GND"])
    d.line((480,175),(550,175))
    d.line((800,205),(880,205),(880,240),(940,240))
    d.opamp(940,270,"U2A MCP6002","3","2","1")
    d.line((1065,270),(1180,270))
    d.dot(1120,270)
    d.line((1120,270),(1120,350),(890,350),(890,300),(940,300))
    d.text(1180,263,"VBIAS",19,weight="bold")
    d.text(1180,291,"0V / 0.5V",17)
    d.line((680,325),(680,378))
    d.text(680,405,"6 S ← 100Ω ← Teensy 2（新分配）",17,anchor="middle")
    d.text(680,432,"S 加 100k 下拉：LOW=关闭 / HIGH=激励",17,anchor="middle")
    d.text(40,465,"B. 下图复制四份（LH / LT / RH / RT），只共享 VBIAS、3V3_T 与 GND",21,weight="bold")
    d.text(65,555,"VBIAS",18)
    d.line((140,550),(690,550))
    d.opamp(690,580,"U1A MCP6004","3","2","1")
    d.line((815,580),(1010,580))
    d.dot(900,580)
    d.text(921,555,"OUT_LH",17)
    d.resistor(1010,580,1190,580,"RADC 1k")
    d.line((1190,580),(1380,580))
    d.dot(1190,580)
    d.text(1380,570,"ADC_LH",18,anchor="end",weight="bold")
    d.text(1380,606,"Teensy 38 / A14",17,anchor="end")
    d.capacitor(1190,580,1190,750,"CADC 10nF")
    d.ground(1190,750)
    d.line((550,610),(690,610))
    d.dot(600,610)
    d.line((600,610),(600,735))
    d.resistor(600,735,900,735,"RF_LH 10k（起步）")
    d.line((900,735),(900,580))
    d.dot(600,735)
    d.line((600,735),(600,825))
    d.capacitor(600,825,900,825,"CF_LH 47pF",False)
    d.line((900,825),(900,735))
    d.dot(900,735)
    d.resistor(310,610,550,610,"RIN_LH 1k")
    d.text(170,584,"J_FSR_LH.1",17)
    d.line((170,610),(310,610))
    d.resistor(170,610,170,760,"国产FSR / RS",True)
    d.text(55,798,"J_FSR_LH.2",17)
    d.resistor(170,760,170,905,"RRET_LH 1k",True)
    d.ground(170,905)
    d.box(330,890,1080,210,"供电、映射与限制",[
        "U1：pin4=3V3_T，pin11=GND；U2：pin8=3V3_T，pin4=GND；每片就近 100nF。",
        "U1 A/B/C/D 输出 pin1/7/8/14 → 1k+10nF → Teensy 38/39/17/16。",
        "ON：VOUT ≈ VBIAS × [1 + RF / (RS + 2k)]；开路约0.5V，按压上升。",
        "短时直流先验证；可选脉冲须按实际SKU和稳定时间设计，非国产厂家统一规范。",
        "图中未画连接器 ESD 保护；钳位、漏电与掉电反灌须另行校核后定版。"
    ])
    d.save("pcb_fsr_domestic_reference.svg")


def system_circuit():
    d=Drawing(1500,1000,"OpenExo PCB：连接与电源域参考", "信号引脚已对照当前源码；端子针序为新板提案，必须建立独立封装映射。")
    d.box(50,125,290,180,"Teensy 4.1",["35 TX8 / 34 RX8","18 SDA / 19 SCL","22 CTX1 / 23 CRX1","USB / VIN 5V / 3V3_T"])
    d.box(890,125,450,180,"Arduino Nano 33 BLE",["D0 RX / D1 TX","A4 SDA / A5 SCL（3.3V）","USB / VIN 5V / 独立3.3V稳压","天线区域全层禁铜：按模块要求复核"])
    for y,l in [(163,"35 TX → D0 RX；34 RX ← D1 TX"),(206,"18 SDA ↔ A4；19 SCL ↔ A5"),(250,"GND ↔ GND；不并联两板3.3V输出")]:
        d.line((340,y),(890,y))
        d.text(610,y-9,l,16,anchor="middle")
    d.text(610,340,"I²C 上拉预留 4.7k；核查 Nano 已有上拉后决定装配",17,anchor="middle")
    d.box(50,400,290,205,"四路 FSR 成品AO模块",["LH AO → 38 / A14","LT AO → 39 / A15","RH AO → 17 / A3","RT AO → 16 / A2","3V3_T供电；不分配激励GPIO"])
    d.line((190,305),(190,400))
    d.box(450,400,330,205,"现有3.3V CAN模块",["TXD ← Teensy 22","RXD → Teensy 23","VCC=3V3_T；GND=GND_LOGIC","实物芯片型号待确认","SN65HVD230脚号仅作参考"])
    d.line((340,290),(400,290),(400,435),(450,435))
    d.box(890,400,450,205,"CAN 主干 → 双电机",["H / L 双绞 + 参考地","仅总线物理两端各装120Ω","主板终端做跳线；电机侧先查内置终端","大电流由线束/独立电源分配承担","电机接口视图、编号须实物通断核对"])
    d.line((780,455),(890,455))
    d.line((780,480),(890,480))
    d.text(835,443,"CANH / L",16,anchor="middle")
    d.box(50,700,620,210,"动力支路（独立于小信号主板）",["电池 → 保险 → 直流额定切断装置 → 电机电源","按满充电压、峰值/持续电流、堵转与回生选型","切断电源后的残余运动、再生过压须验证","独立撤力不由 GPIO enabled 或 GUI Stop 替代"])
    d.box(750,700,650,210,"逻辑支路：当前实现按第2.4节",["35.75～54.6V → LM5164 Buck → 两板VIN","非隔离共地；1A为验收目标；未完成实机验收","Teensy 3.3V → CAN/FSR模块；核算模块耗流","BAT−与逻辑共地；动力独立回流；USB须防倒灌"])
    d.line((1060,605),(1060,670),(350,670),(350,700))
    d.text(700,653,"电机大电流不经过 FSR/MCU 连接器",17,anchor="middle")
    d.text(50,958,"注意：Teensy 34 已用于 UART，不能再接旧 irq；16/17 已用于 FSR，不能直接改作 Wire1。",19,"#9b3b25")
    d.save("pcb_system_reference.svg")


def pw2815_circuit():
    d=Drawing(1700,1230,"PW2815：48V级电池降5V的非隔离参考接线", "2026-11-06 · 依据原厂PW2815_3.3与用户BOM；未核对开源工程网表；不作为投产原理图")
    d.text(50,125,"正常输入35.75～54.6V；芯片工作上限80V，绝对最大85V不是工作额定。",20,weight="bold")
    d.text(50,160,"保险、反接、输入瞬态处理及输出故障过压保护另行设计；图中VIN表示保护之后的输入。",18,"#9b3b25")
    d.box(600,220,340,400,"U1 PW2815 / SOP8-EP")
    for y,s in [(290,"1 VIN"),(390,"3 EN"),(510,"4 FB")]:
        d.text(617,y+6,s,20)
    for y,s in [(290,"7 BS"),(390,"8 SW")]:
        d.text(922,y+6,s,20,anchor="end")
    d.text(770,556,"2 / 5 NC：不连接",18,anchor="middle")
    d.text(770,590,"6 GND / 9散热焊盘",18,anchor="middle")
    d.line((80,290),(600,290))
    d.text(80,260,"VIN（经支路保护）",18,weight="bold")
    d.capacitor(180,290,180,700,"")
    d.text(200,505,"C1 100nF/100V",17)
    d.capacitor(360,290,360,700,"")
    d.text(380,545,"C2 100µF/100V",17)
    for x in (180,360,480):
        d.dot(x,290)
    d.line((480,290),(480,390))
    d.resistor(480,390,600,390,"REN 100k")
    d.line((520,510),(600,510))
    d.text(512,516,"FB",18,anchor="end",weight="bold")
    d.line((940,290),(1020,290))
    d.capacitor(1020,290,1020,390,"")
    d.text(1043,322,"C3 100nF/50V",17)
    d.text(1043,347,"跨BS-SW",16)
    d.line((940,390),(1200,390))
    d.dot(1020,390)
    import math
    coil = []
    for n in range(4):
        coil.extend((1200+n*30+15*(1-math.cos(t*math.pi/12)),
                     390-18*math.sin(t*math.pi/12)) for t in range(13))
    d.line(*coil)
    d.text(1260,363,"L1 33µH",18,anchor="middle")
    d.line((1320,390),(1630,390))
    d.text(1630,361,"+5V候选输出",20,anchor="end",weight="bold")
    d.text(1630,424,"→ 两块开发板VIN",17,anchor="end")
    d.dot(1120,390)
    d.line((1120,390),(1120,505))
    d.line((1099,515),(1099,505),(1141,505),(1141,495))
    d.items.append('<polygon points="1100,550 1140,550 1120,505" fill="white" stroke="#176b67" stroke-width="2.5"/>')
    d.line((1120,550),(1120,700))
    d.text(1147,495,"K",16)
    d.text(1147,571,"A",16)
    d.text(1034,620,"D1 SS310B",17,anchor="end")
    d.text(1034,647,"3A / 100V",16,anchor="end")
    d.capacitor(1440,390,1440,700,"")
    d.dot(1440,390)
    d.text(1470,520,"C4～C6：3×22µF",17)
    d.text(1470,549,"实际MPN为10V！",17,"#9b3b25",weight="bold")
    d.text(1470,578,"C7 100nF并在输出",16)
    d.line((770,620),(770,700))
    d.line((80,700),(1630,700))
    for x in (180,360,770,1120,1440):
        d.dot(x,700)
    d.ground(770,700)
    d.text(80,750,"输入负极 = 芯片地 = 输出负极：共地，所以不具备输入输出电隔离。",21,"#9b3b25",weight="bold")
    d.box(50,810,1580,195,"FB反馈支路（同名网相连；实际从输出电容端取样）")
    d.text(85,920,"+5V",19,weight="bold")
    d.line((155,915),(245,915))
    d.resistor(245,915,600,915,"R上：R16 90.9k（原BOM）")
    d.dot(660,915)
    d.line((600,915),(740,915))
    d.resistor(740,915,1080,915,"R下：R17 17.4k（原BOM）")
    d.line((1080,915),(1120,915))
    d.ground(1120,915)
    d.text(660,954,"FB → U1 pin4",18,anchor="middle",weight="bold")
    d.text(1180,915,"名义输出约5.054V",18)
    d.text(85,984,"可评估改为R上89.8k、R下17.4k，均0.1%：名义约5.003V；详细公差见文档。",17)
    d.box(50,1045,1580,140,"制板前必须关闭的问题",[
        "130mA为用户实测；300mA为预算。原厂Ilim最小1.0A，33µH下不能由规格保证连续输出1A。",
        "核对C4～C6实际为10V、有效电容、L1的Isat/Irms、二极管方向、散热焊盘，以及VIN/SW尖峰。"
    ])
    d.save("pcb_pw2815_review.svg")


def tps54560_circuit():
    import math
    d=Drawing(1750,1430,"TPS54560：选定单路固定5V、非隔离参考连接", "2026-11-07 · 以TI EVM-515为基线，按1A目标验收；不是三路开源工程位号映射或投产原理图")
    d.text(50,125,"正常输入35.75～54.6V；芯片工作上限60V，65V绝对最大不能作为工作额定。",20,weight="bold")
    d.text(50,163,"输入保险/反接/瞬态处理、5V独立故障保护与磁件/环路仍须定型；图中VIN为保护后输入。",18,"#9b3b25")
    d.box(540,220,430,490,"U_PWR TPS54560DDAR")
    for y,s in [(280,"2 VIN"),(380,"3 EN"),(480,"4 RT/CLK"),(580,"5 FB"),(660,"6 COMP")]:
        d.text(560,y+6,s,20)
    for y,s in [(280,"1 BOOT"),(380,"8 SW")]:
        d.text(950,y+6,s,20,anchor="end")
    d.text(810,686,"7 GND / 9 PowerPAD",18,anchor="middle")
    d.line((60,280),(540,280))
    d.text(60,253,"VIN（保护后）",19,weight="bold")
    d.capacitor(180,280,180,760,"")
    d.dot(180,280)
    d.text(205,520,"CIN：4×2.2µF",17)
    d.text(205,548,"100V / X7R",17)
    d.text(205,576,"核对偏置有效容量",16)
    for y,s in [(380,"EN"),(480,"RT_CFG"),(580,"FB"),(660,"COMP")]:
        d.line((465,y),(540,y))
        d.text(455,y+6,s,18,anchor="end",weight="bold")
    d.line((970,280),(1040,280))
    d.capacitor(1040,280,1040,380,"")
    d.text(1061,308,"CBOOT 100nF",17)
    d.text(1061,335,"跨BOOT-SW",16)
    d.line((970,380),(1200,380))
    d.dot(1040,380)
    coil=[]
    for n in range(4):
        coil.extend((1200+n*30+15*(1-math.cos(t*math.pi/12)),
                     380-18*math.sin(t*math.pi/12)) for t in range(13))
    d.line(*coil)
    d.text(1260,345,"L_PWR 7.2µH（基线）",17,anchor="middle")
    d.line((1320,380),(1660,380))
    d.text(1660,350,"+5V → 两板VIN",20,anchor="end",weight="bold")
    d.text(1660,416,"能力验收目标1A",17,anchor="end")
    d.dot(1120,380)
    d.line((1120,380),(1120,505))
    d.line((1099,515),(1099,505),(1141,505),(1141,495))
    d.items.append('<polygon points="1100,550 1140,550 1120,505" fill="white" stroke="#176b67" stroke-width="2.5"/>')
    d.line((1120,550),(1120,760))
    d.text(1147,495,"K",16)
    d.text(1147,571,"A",16)
    d.text(1160,625,"D_PWR B5100C",17)
    d.text(1160,653,"5A / 100V；替换B560C",17,"#9b3b25")
    d.capacitor(1460,380,1460,760,"")
    d.dot(1460,380)
    d.text(1490,530,"COUT 3×47µF",17)
    d.text(1490,558,"16V / X5R / 1210",17)
    d.text(1490,586,"核对有效容量/环路",16)
    d.line((810,710),(810,760))
    d.line((60,760),(1660,760))
    for x in (180,810,1120,1460):
        d.dot(x,760)
    d.ground(810,760)
    d.text(60,812,"BAT− = Buck GND = GND_LOGIC；动力回流走独立粗线，不穿过MCU/FSR/USB。",21,"#9b3b25",weight="bold")
    d.box(50,850,815,185,"FB：反馈从输出电容端取样，电阻均0.1%")
    d.text(75,952,"+5V",18,weight="bold")
    d.line((130,946),(170,946))
    d.resistor(170,946,420,946,"53.6k")
    d.line((420,946),(490,946))
    d.dot(455,946)
    d.resistor(490,946,740,946,"10.2k")
    d.ground(740,946)
    d.text(455,982,"FB → pin5",18,anchor="middle",weight="bold")
    d.text(75,1012,"VOUT ≈ 0.8×(1+53.6/10.2) = 5.0039V",17)
    d.box(895,850,805,185,"EN：沿用参考启动分压，不是13串欠压保护")
    d.text(920,952,"VIN",18,weight="bold")
    d.line((970,946),(1000,946))
    d.resistor(1000,946,1250,946,"442k")
    d.line((1250,946),(1320,946))
    d.dot(1285,946)
    d.resistor(1320,946,1570,946,"90.9k")
    d.ground(1570,946)
    d.text(1285,982,"EN → pin3",18,anchor="middle",weight="bold")
    d.text(920,1012,"参考约6.5V开启 / 5V关闭；电池低压由BMS等处理",17)
    d.box(50,1075,1650,190,"RT、COMP与磁件约束：同名网相连",[
        "RT_CFG（pin4）→ 243kΩ → GND：约400kHz。",
        "COMP（pin6）→ 16.9kΩ → 4.7nF → GND；另COMP → 47pF → GND。",
        "L可按8.2µH方向替代审核；补齐Isat/Irms/DCR，改变L/COUT/ESR后复核环路和启动。",
        "7 GND与9 PowerPAD可靠接地、散热；VIN/SW/输入旁路/续流二极管回路紧凑，远离FSR。"
    ])
    d.text(60,1320,"关键：芯片开关限流最高8.8A，负载只用1A不会自动变成1A短路限流。",21,"#9b3b25",weight="bold")
    d.text(60,1360,"100V外围不提高芯片60V工作上限；必须实测热插拔、刹车回生和BMS相关工况的VIN尖峰。",20,"#9b3b25")
    d.save("pcb_tps54560_reference.svg")


if __name__ == "__main__":
    fsr_circuit()
    system_circuit()
    pw2815_circuit()
    tps54560_circuit()
    print("Generated domestic FSR, system, PW2815 and TPS54560 reference SVGs")
