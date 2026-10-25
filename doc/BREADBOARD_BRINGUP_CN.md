# OpenExo 面包板先验证方案（未打样 PCB）

适用于：手上只有 Teensy 4.1 + Arduino Nano 33 BLE + AK70-9 V3.0 电机 + 面包板/杜邦线/串口转 CAN 模块，**还没有 PCB**。
目标：**不等 PCB，先用面包板复刻 PCB 的全部信号功能**，把"两块板能不能跑通、SD/BLE/GUI/CAN/电机能不能通"验证完，再决定打样。

配套文档：`GETTING_STARTED_CN.md`（电机型号、烧录、控制器、故障排查都在那里）；本文只讲"没有 PCB 怎么搭"。

2026-10-25 路径约定：固件、GUI和SD文件分别在当前仓库 `src/`、`Python_GUI/`、`SDCard/` 修改。本文保留早期搭建背景，下一轮验收按[角度/速度与FSR助力流程](双髋角度速度验收与FSR助力测试流程.md)执行；当前急停采样未启用，不将面包板功能跑通视为穿戴助力验收。

---

## 〇、先回答三个问题

### 1. PCB 到底干了什么？面包板能替代吗？

PCB 在本项目里**只是"两块 MCU 的插座 + 信号转接 + 电源分配"**，没有任何必须由 PCB 实现的功能（仓库里也**没有 KiCad/立创工程文件**，只有 `Documentation/` 文档）。对照如下：

| 功能 | PCB 上的做法 | 面包板替代 | 代码依据 |
| --- | --- | --- | --- |
| Teensy↔Nano 串口 | 板上走线 Serial8↔Serial1 | 3 根杜邦线（TX/RX 交叉 + GND） | `UARTHandler.h:40,42`、`SendBulkChar.cpp:11`、`GetBulkChar.cpp:43` |
| Teensy→电机 CAN | CAN 收发器芯片 + CAN 座 | **3.3V CAN 收发器模块**（SN65HVD230 等） | `CAN.h:22` `FlexCAN_T4<CAN1>`、`Board.h:357-358`（CTX=22/CRX=23）、`CAN.h:77` 1 Mbps |
| micro SD | Teensy 板载卡槽 | **不需要接线**，插 Teensy 自带卡槽 | `ParseIni.h` `SD_SELECT BUILTIN_SDCARD` |
| 蓝牙 GUI | Nano 板载天线 | **不需要接线** | `ExoBLE.*` |
| 状态灯 | PCB 上 LED | Teensy 侧可选接 3 个 LED；**Nano 侧用板载 RGB，不用接** | Teensy `Board.h:404-406`（14/25/24，低电平亮）；Nano `Board.h:446-449`（22/23/24 = `LEDR/LEDG/LEDB` 板载灯） |
| FSR 输入 | 分压电阻网络 | 电阻 + FSR 自己搭（**首测不需要**） | `Board.h:361-364` A14/A15/A3/A2 |
| 扭矩传感器 | 模拟前端 | **无此硬件，跳过** | `Board.h:369,372` A16/A6 |
| 电池电压检测 | 分压/INA 芯片 | **默认关闭，不用接** | `Config.h:26` `BATTERY_SENSOR 0`、`Battery.cpp:9` 注释"当前版 PCB 无该电路" |
| 急停 | 按实际PCB/开关接法验证 | 当前固件采样关闭；穿戴前需要可操作的独立驱动撤力/断电方式，不用临时扯电池线代替 | `Exo.cpp` 的 `estop=0`、`Board.h` 的 `motor_stop_pin` |
| 电机使能 GPIO | 板上走线 | **AK 电机用不上，悬空即可** | `Board.h:430-431`（左 28/29、右 8/7），`Motor.cpp:366` 只是 `digitalWrite` |

结论：**面包板能把全部"功能"走通**；PCB 只在布线可靠性、紧凑性、电源分配上更强。这正好符合"先验证功能，再打样"的工程顺序。

### 2. "PCB 上丝印的版本有问题"——`BOARD_VERSION` 怎么办？

`BOARD_VERSION` 不是"读 PCB 丝印"，而是**编译期选引脚表**（`Config.h:24` `#define BOARD_VERSION AK_Board_V0_5_1` → `Board.h:343` 起的 `#elif` 分支）。

**推荐做法：保持 `AK_Board_V0_5_1` 不动，面包板按它的引脚表布线**（见下文第三节）。好处：

- 代码零改动，烧录流程、`systemCheck` 自检 sketch、将来真正打样的 PCB 全都对得上；
- 不污染上游 git diff。

只有当面包板布线实在绕不开某些引脚（比如 A16/A6/34/35）时，才按 `Documentation/AddingNew/AddingNewBoard.md` 新增一个板型：`Config.h` 里加编号宏、`Board.h` 里加一个 `#elif BOARD_VERSION == Your_Breadboard` 分支——**不要直接改 0.5.1 分支的值**。

### 3. 手里的"串口转 CAN 模块"能替代 CAN 收发器吗？

**不能。** 串口/USB 转 CAN（USBCAN、CANable 之类）是**PC 端的一个 CAN 节点**，接在电脑上；Teensy 需要的是它**自己的 CAN 收发器**（把 Teensy 的 TX/RX 电平转成 CANH/CANL 差分）。

串口转 CAN 模块的正确用途（强烈建议利用起来）：

1. **总线嗅探**：和电机并联，PC 上看报文，确认 1 Mbps、扩展帧 ID（左 65 / 右 33）、`(8<<8)|id` 控制帧；
2. **脱离固件测电机**：手动发使能/力矩帧，先证明电机+线缆没问题，再排查固件；
3. 对照 `Motor.cpp` 抓帧格式，定位"协议错配"类问题。

---

## 一、总策略：分阶段，每阶段有验收门槛

**不建议一上来全连。** 顺序如下（任何一阶段不过，不进下一阶段）：

| 阶段 | 内容 | 验收标准（gate） |
| --- | --- | --- |
| P0 | 两块板分别烧录，USB 串口冒烟 | Teensy 串口 115200 有启动打印；Nano 上电 LED 正常 |
| P1 | SD 卡 config.ini 读取 | 串口打印的 config 数组**不全为 0**（`ExoCode.ino:78-84`） |
| P2 | Teensy↔Nano UART（面包板 3 线） | 握手成功：不再卡 9 秒；`systemCheck/UART` 双向通 |
| P3 | Nano BLE + GUI | Start Scan→Connect→Start Trial 成功，GUI 出曲线 |
| P4 | CAN 收发器 + **单台**电机（悬空、限流） | `systemCheck/Motor` 使能成功；嗅探到正确 ID/波特率 |
| P5 | 双电机 + 完整 step 试验 | GUI 全流程跑通，step 幅值从 1 起步 |
| P6 | （可选）FSR 分压 / 急停 / 扭矩口 | 需要时再加；通过后 → 打样决策 |

`systemCheck` 用法（`ExoCode/systemCheck/README.md`）：把主程序 `ExoCode/src` **拷贝进对应 sketch 文件夹**再编译，别提交这个 src 副本。可用 sketch：`UART`、`Motor`、`MotorEnable`、`StatusLed`、`SyncLed`、`Fsr`、`TorqueSensor`、`SPI`、`ThighIMU`、`MotorValidation`。

---

## 二、接线总表（按 `AK_Board_V0_5_1`）

### 1. Teensy 4.1 ↔ Nano 33 BLE（UART，必接）

| 信号 | Teensy 4.1 | Nano 33 BLE |
| --- | --- | --- |
| TX→RX | **35**（Serial8 TX） | **D0 / RX**（Serial1 RX） |
| RX←TX | **34**（Serial8 RX） | **D1 / TX**（Serial1 TX） |
| GND | GND | GND（共地，必须） |

- 握手阶段 115200（`SendBulkChar.cpp:11`、`GetBulkChar.cpp:43`）：Nano 反复发 `R`，Teensy 收到后把 SD 卡配置参数一次性发过去；运行期 256000（`UARTHandler.h:28`、`UARTHandler.cpp:33`）。
- **不接这三根线的症状**：Teensy 启动卡约 9 秒（`SendBulkChar.cpp:16` 9 秒超时）、Nano 卡 10 秒（`GetBulkChar.cpp:34`），之后 BLE 还能连，但**配置进不了 Nano**——所以这组线是硬要求。
- 引脚 34 同时是 `irq_pin`（`Board.h:422`），但全代码**没有任何地方使用 `irq_pin`**，无冲突；`speed_check_pin=33`、`motor_stop_pin=9` 悬空即可。

### 2. Teensy 4.1 → CAN 收发器 → 电机（必接）

| 信号 | Teensy 4.1 | 3.3V CAN 收发器模块 |
| --- | --- | --- |
| CAN TX | **22**（CTX1，`Board.h:358`） | D（模块 TX 入） |
| CAN RX | **23**（CRX1，`Board.h:357`） | R（模块 RX 出） |
| 电源 | 3.3V / GND | VCC=**3.3V**、GND |
| 总线 | — | CANH / CANL → 电机 CAN 线；两端各 120Ω（多数模块自带或有跳线） |

- 波特率 **1 Mbps**，`FlexCAN_T4` 的 `CAN1` 实例（`CAN.h:22,77`）。**`FlexCAN_T4` 库不在仓库 `Libraries/` 里**，需在 Arduino IDE 库管理器自行安装。
- 电机侧：AK70-9 V3.0 的 XT30 2+2 四合一（1+ / 2− / 3 CAN_H / 4 CAN_L），电源与 CAN 合在一根线（见 `GETTING_STARTED_CN.md` 第一节第 2 条）。
- 电机 ID：**左髋 65、右髋 33**（`ParseIni.h:135,143`），CubeMars Tool V3.0 + RUBIK LINK 设置。
- 电机**电源不经过面包板**（峰值数安培，面包板接触电阻扛不住）：电池 → XT30 直达电机。

### 3. 电源与地

| 域 | 来源 | 说明 |
| --- | --- | --- |
| Teensy 逻辑 | USB micro-B（接 PC） | 同时给串口监视器供电 |
| Nano 逻辑 | USB micro-B（接 PC） | 两块板的 GND 通过面包板跳线连起来（与 CAN 模块 GND 共地） |
| 电机 | 电池 → XT30 直连电机 | **不走面包板**；先不接，P4 再上 |
| 共地 | 电池负极 ↔ 逻辑地 ↔ CAN 模块 GND | CAN 收发器必须有共同参考地，否则收不到帧 |

> 两块板都由 PC USB 供电即可完成 P0–P3；P4 起才需要电池。**上电顺序：先 USB 逻辑、后电池；断电相反。**

### 4. 可选外设（首测可全部不接）

| 外设 | 引脚 | 说明 |
| --- | --- | --- |
| Teensy 状态 RGB | R=14、G=25、B=24（低电平亮，`Board.h:404-406,413`） | 阳极接 3.3V，阴极经 ~1kΩ 接引脚；不接无任何影响 |
| Sync LED | `Board.h:377` pin 15（低电平亮） | 可不接；`systemCheck/SyncLed` 可验证 |
| Nano 状态 RGB | 板载 `LEDR/G/B` = 22/23/24 | **不用接线**，固件直接用（`GetBulkChar.cpp:53,62`） |
| FSR | 左 heel A14 / 左 toe A15 / 右 heel A3 / 右 toe A2（`Board.h:361-364`） | 分压电路见 wiki FSR 页；代码做 min/max 归一化（`FSR.cpp:171-184`），注意按压时电压要变化且 ≤3.3V。首测不需要 |
| 扭矩传感器 | 左 A16 / 右 A6（`Board.h:369,372`） | 无硬件 → `hipUseTorqueSensor = 0`（只能是 0 或 `yes`） |
| 急停 | pin 9（`Board.h:427`） | 代码默认禁用（`Exo.cpp:80`）；要启用需改回 `digitalRead(...)` 并重烧；面包板期用**拔电池**当急停 |
| 电池电压 | `Config.h:26` `BATTERY_SENSOR 0` | 关闭 → 不需要 INA219/260、不需要分压 |
| 电机使能 | 左 28/29、右 8/7（`Board.h:430-431`） | AK 电机无使能脚，悬空 |
| SPI follower | mosi 11 / cs 10 / irq 34 / rst 4（`Board.h:418-423`） | 未使用的从机功能，悬空 |

---

## 三、物料清单（BOM）

**已有**：Teensy 4.1、Nano 33 BLE、AK70-9 V3.0 ×2、电池、CAN 线、面包板、杜邦线、串口转 CAN 模块、micro SD、两根 USB 线（确认 Teensy 4.1 是 micro-B）。

**需购（都很便宜）**：

| 物品 | 数量 | 用途 |
| --- | --- | --- |
| **3.3V CAN 收发器模块（SN65HVD230/MCP2562 等，标称 3.3V 供电）** | 1 | Teensy 接 CAN（**关键**） |
| 120Ω 电阻 | 1–2 | CAN 终端（模块无内置终端时） |
| 杜邦线（公对母/母对母） | 若干 | 信号互连 |
| 面包板 | 1–2 | 分区布逻辑与 CAN |
| 1kΩ 电阻 + LED | 各 3 | Teensy 状态灯（可选） |
| 10kΩ 电阻 | 4 | FSR 分压（P6 才用） |
| 万用表 | — | 通断/电压核对（应已有） |

**可选**：逻辑分析仪（查 UART/CAN 时序）、带限流的可调电源（P4 替代电池，更安全）、XT30 转接端子 + 船型开关（当物理急停）。

> ⚠️ 买收发器时**看供电电压**：TJA1050/MCP2551 是 5V 器件，RX 输出 5V，**Teensy 4.1 与 Nano 33 BLE 引脚都不耐 5V**——要么换 3.3V 模块（SN65HVD230、TJA1051-3、MCP2562-FD 等），要么加电平转换。

---

## 四、安全与工程实践

1. **电机第一次上电必须悬空**（不穿戴、不夹紧），幅值最小（`step.csv` amplitude=1），手随时准备拔电池。
2. **面包板只走信号和小电流**；电机动力线、电池线一律端子/XT30 直连，绝不经面包板。
3. **共地**：逻辑地、CAN 模块地、电池负极必须连在一起，否则 CAN 无参考电平。
4. **CAN 布线**：CANH/CANL 双绞、台架上 <1 m、两端 120Ω；先用串口转 CAN 模块确认 1 Mbps + 扩展帧 + ID 65/33 再跑固件。
5. **3.3V only**：所有模块 I/O 不得超过 3.3V；别接 HC-05、5V 继电器、5V 电平的 USBCAN 到 Teensy 引脚。
6. **上电/断电顺序**：逻辑先上、后上电池；断电先拔电池、后拔 USB。
7. **BLE 天线**（Nano 板载）远离电机线与电源线，台架上留空旷。
8. 接线用万用表通断档**逐根核对**再上电（CAN_H/CAN_L 接反是最常见翻车点）。

---

## 五、打样前 checklist

打样前应已全部通过：

- [✅️] P0–P3 全绿：烧录、SD 配置、UART 握手、BLE+GUI 曲线
- [✅️] P4–P5 全绿：单电机→双电机，step 全流程，方向/限位正确，无超时错误（`MotorTimeoutError`）
- [ ] 记录下面包板上**实际用到的引脚**（= 本次真实需求清单）
- [ ] 明确 PCB 必须新增的东西：电源分配（电池→逻辑的 5V/3.3V 稳压）、螺丝端子、急停接口、状态灯、FSR 分压（若上）、机械固定与走线
- [ ] 确认电机峰值电流 → 选端子/线径/铜厚；确认电池电压与 `CRITICAL_BATT_VAL=18V`（`Config.h:27`）匹配
- [ ] 有了这些，再按 wiki 的 PCB 页/打样流程下单（仓库本身不含 PCB 工程文件）

---

## 六、待验证/不确定点（做到对应阶段时确认）

1. **Serial8 引脚 34/35**：按 PJRC 引脚表 Serial8 = TX35/RX34，但**首次用 `systemCheck/UART` 实测**再定论；`irq_pin=34` 全代码未使用（已 grep 确认）。
2. **FSR 分压阻值与拓扑**：wiki FSR 页 / PCB Guide 嵌在 Google Doc 里抓不到原文；`FSR.cpp:272` 出现 `10 * 3.3 * raw / 4095`（含 10× 换算），说明分压比是按固定比例设计的——**具体阻值以 wiki 为准**，别猜。
3. **PCB 电源架构**（电池→5V/3.3V 稳压、端子定义）：同样在 PCB Guide Google Doc 里，人工打开 wiki 页面查看：https://wiki.theopenexo.org/electrical/can-motor-pcb/openexo-pcb-guide
4. **急停电气接法**（常开/常闭、上拉）：默认禁用，P6 再看 PCB Guide 的 "Emergency Stop"。
5. **CAN 收发器选型**：按第三节的 3.3V 要求买；到货后先用串口转 CAN 模块做回环/嗅探测试。
