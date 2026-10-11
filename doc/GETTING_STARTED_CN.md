# OpenExo 上手运行方案（双侧髋关节 / AK70-9 V3.0 KV60）

适用于：PCB + Teensy 4.1 + Arduino Nano 33 BLE + 扭矩传感器 + 电机/电池/CAN线 + micro SD（暂无 FSR）。
> 电机为 CubeMars **AK70-9 V3.0**，代码暂无对应配置项，**必须先看第二节第 1 条**。

## 官方资源

| 内容 | 链接 |
| --- | --- |
| 硬件 Wiki（装配/接线） | https://wiki.theopenexo.org |
| 接线细节 | Wiki → Hardware → Hip Device → Electrical Assembly → Making the Connections |
| PCB 端口/急停说明 | Wiki → Electrical → OpenExo PCB Guide |
| 电机 CAN ID 配置 | Wiki → Hip Device → Electrical Assembly → Configuring the Motors；V3.0 用 **CubeMars Tool V3.0 + RUBIK LINK V3.0**（https://www.cubemars.com/article.php?id=261 ） |
| 首次启动教程（图文+视频） | https://theopenexo.readthedocs.io/en/latest/FirstTimeStartup.html |
| 视频版教程 | https://www.youtube.com/watch?v=cLuNKUZSZRY |
| 软件文档 | https://theopenexo.readthedocs.io/en/latest/index.html |
| 源码 | https://github.com/naubiomech/OpenExo |
| YouTube 频道 | https://www.youtube.com/@TheOpenExo |

---

## 一、接线（双侧髋，电机：AK70-9 V3.0 KV60）

1. **单片机**：Teensy 4.1、Nano 33 BLE 按 PCB 丝印方向插牢。Teensy 负责控制运算 + SD 卡，Nano 负责蓝牙与 GUI 通信。
2. **CAN 线**：电机 CAN 口接 PCB 同侧 CAN 座；左右按穿戴侧区分，近端→远端排列。
   > 最常见故障点是白色连接器根部断线，出问题先检查这里。
   > AK70-9 **V3.0** 电机端是 **XT30 2+2 四合一**（1+ 红 / 2− 黑 / 3 CAN_H 白 / 4 CAN_L 蓝，电源与 CAN 合在一根线里），另有一个白色 CJT-3pin 串口口（调试用，接 RUBIK LINK V3.0）。PCB 侧仍是"电源端子 + CAN 座"，**上电前先核对转接线引脚与 PCB 一一对应**（用万用表通断档确认 CAN_H/CAN_L 没接反）。参考 wiki "Assembling the CAN Wire" 与 "Power Wires"。
3. **电源线**：电机电源线接 PCB 输出端子，电池接输入端；**接线时保持电源开关关闭**。
4. **扭矩传感器**：左侧接左侧 torque sensor 口，右侧接右侧（`AK_Board_V0_5_1` 下左 = A16、右 = A6，见 `ExoCode/src/Board.h:366`）。
5. **FSR 暂时不接**：首测用的 `step`（以及 `constantTorque`/`chirp`/`zeroTorque`）完全不依赖 FSR，只靠 `millis()` 定时。
   > 注意：`franksCollinsHip`、`spline` 依赖由 FSR 触发算出的 `percent_gait` 步态相位；`phmc` 状态机直接读 `toe_fsr`/`heel_fsr` 判支撑/摆动；踝关节 `PJMC`/`TREC`/`SPV2` 同样依赖 FSR。没有 FSR 时这些控制器不可用（`franksCollinsHip`/`spline` 可开 `sim_gait` 参数用 1 秒仿真周期，但与真实步态不同步）。
6. **micro SD 卡**：先在电脑上把 `SDCard/` 文件夹全部内容拷到卡根目录，再插进 Teensy 卡槽。
7. **急停**：新版代码默认禁用急停（wiki 2025/8/29 更新）。若电机无法使能，检查急停两脚是否短接，见 PCB Guide 的 "Emergency Stop"。
8. **电机 ID（Driver ID）**：左髋 = **65**、右髋 = **33**（`ExoCode/src/ParseIni.h:135,143` 的注释 "Set Motor ID to: 65/33"）。V3.0 用 **CubeMars Tool V3.0 + RUBIK LINK V3.0** 设置；该值就是扩展帧 ID 的低 8 位（`Motor.cpp:245`：`(8 << 8) | id`），0–255 合法。两台必须不同。

```bash
& "C:\Users\86135\.platformio\penv\Scripts\platformio.exe" device monitor -e nano33ble
```

```bash
& "C:\Users\86135\.platformio\penv\Scripts\platformio.exe" device monitor -e teensy41
```
---

## 二、软件配置

### 1. 电机型号：AK70-9 V3.0（关键，先看这里）

**本分支已新增 `AK70v3` 配置项；不要把 AK70-9 V3.0 配成旧款 `AK70`。**

- `hip = AK70` ❌：代码里的 `AK70` 类是给**老款 AK70-10（V1.0 驱动、10:1）**用的（`Motor.h` 类注释 "AK70 V1.0"，`Motor.cpp:609` `kt = 0.13 * 10`），走**标准帧老协议**（`Motor.cpp:257`）。AK70-9 V3.0 应使用新增的 `AK70v3`，走 **V3.0 扩展帧协议**（Control Mode ID=8 力控 + Driver ID）。
- 代码里唯一实现 V3.0 协议的是 `hip = AK60v3`，但它是按 **AK60-6（6:1）** 标定的（`Motor.cpp:623`：`_I_MAX=10.3, _V_MAX=48, kt=0.185*6`）。
- 已核对上游 `naubiomech/OpenExo` main 分支（2026-10）：motor 枚举仍只有 `AK60/AK80/AK60v1.1/AK70/AK60v3/AK45_36/AK45_10`，**没有 AK70v3**。

三条路（按推荐顺序）：

| 选项 | 做法 | 适用 |
| --- | --- | --- |
| A. 先问官方 | 给 [naubiomech/OpenExo](https://github.com/naubiomech/OpenExo) 提 issue，问是否已有 AK70-9 V3.0 支持 | 不改代码 |
| B. 使用已新增的 `AK70v3` 类 | 已按 `Documentation/AddingNew/AddingNewCanMotor.md` 接入枚举、映射、CAN 类、V3 扩展帧路径和全部 Joint case；参数见下表 | 正式试验 |
| C. 临时 `hip = AK60v3` | 协议一致，可直接验证 CAN 通信与整条指令链路；但 Kt/I/V 是 6:1 电机的值，力矩标定约偏 +29%，只用于冒烟 | 首次通电自检 |

新增 `AK70v3` 的参数（AK V3.0 手册 + CubeMars 规格：峰值扭矩 29.2 Nm、峰值电流 23.8 ADC、Kt 0.159 Nm/A、空载 320 rpm、`hipGearRatio` 仍填 1，9:1 计在电机类里）：

| 参数 | 值 | 依据 |
| --- | --- | --- |
| `kt` | `0.159 * 9` = 1.431 | Kt(电机侧)×9，与 `AK60v3` 写法一致 |
| `_I_MAX` | `23.8` | 峰值电流 23.8 ADC（与 `AK60v3` 用峰值电流的做法一致） |
| `_V_MAX` | `33.5`（或手册力控范围 30） | 空载 320 rpm = 33.5 rad/s；`AK70` 旧类的 15.5 即对应 AK70-10 输出转速 |
| `_P_MAX` | `12.5`（保持默认） | 手册位置范围 ±12.56 rad |
| `_KP_MAX` / `_KD_MAX` | `500` / `5`（保持默认） | V3.0 MIT 力控输入范围 |

新增类还要两处"沿用 AK60v3 的行为"：

1. **收发帧格式**：`Motor.cpp` 里 `bool is_ak60v3 = (motor_type == config_defs::motor::AK60v3)`（约 :162、:242）要扩展成"是否 V3 协议"，否则新类仍走标准帧；
2. **跳过老式 enable**：`Joint.cpp:670-676` 对 AK60v3 不发 enable（V3.0 上电自动使能），新类同样跳过（`Joint.cpp` 共 5 处 `is_AK60v3` 判断）。

做完后 `config.ini` 填 `hip = AK70v3`，并 **Teensy 重新编译烧录**（电机类是编译期决定的，不像控制器能运行时切换）。

### 2. Config.h 板型
`ExoCode/src/Config.h:24`：

```cpp
#define BOARD_VERSION AK_Board_V0_5_1 // 改成你 PCB 上丝印的版本
```

改完后 **Teensy 和 Nano 都要重新烧录**。

### 3. SD 卡 config.ini（改卡里那份，不是仓库里的）

```ini
[Exo]
name = Hip                  ; 或 bilateralHip
sides = bilateral
hip = AK70v3                ; 新增类后；冒烟阶段可临时用 AK60v3。AK70 是老款 AK70-10，不能用
hipGearRatio = 1            ; 直驱或减速在电机内的填 1（AK70-9 的 9:1 计在电机类里）
hipDefaultController = step ; 首测用 step，不依赖任何传感器
hipUseTorqueSensor = 0      ; 首测先关，跑通后再按需开启
knee = 0
ankle = 0
elbow = 0
```

### 4. 控制器参数 `SDCard/hipControllers/step.csv`

| 参数 | 建议值 | 含义 |
| --- | --- | --- |
| Amplitude | 1 | 力矩设定值 (Nm)，轻量起步 |
| Duration | 2 | 每次出力时长 (s) |
| Repetitions | 5 | 次数 |
| Spacing | 2 | 间隔 (s) |
| PID flag | 0 | 不用 PID（首测无需扭矩闭环） |

---

## 三、烧录（两块板都要烧）

依赖：`Libraries/` 目录内容复制到 `C:\Users\[USER]\Documents\Arduino\libraries\`。

1. 打开 `ExoCode/ExoCode.cpp`。
2. USB 连 Teensy → Board 选 **Teensy 4.1** → 选对应 COM 口（口名右侧带板名）→ 点上传。
3. USB 连 Nano → Board 选 **Arduino Nano 33 BLE** → 选对应 COM → 上传（Nano 编译明显更慢）。
4. 报错就在输出窗口搜 `error`，定位文件与行号后修复再传。

---

## 四、分系统自检（强烈建议先做）

`ExoCode/systemCheck/` 下有独立测试 sketch：

- `Motor` — 电机通信
- `MotorEnable` — 电机使能
- `TorqueSensor` — 扭矩传感器读数
- `UART` — Teensy ↔ Nano 通信
- `StatusLed` — 状态灯

用法（见 `ExoCode/systemCheck/README.md`）：把 `ExoCode/src` 拷贝进对应 sketch 目录后再编译。逐项验证通过后再烧主程序。


### LED 灯光速查（面包板上看灯就知道卡在哪一步）

四颗灯各管一件事，顺序也正好是上电启动顺序。

#### 1. 同步灯 Sync LED（Teensy pin 15，低电平亮）

- 用途：给动作捕捉系统打时间同步脉冲（`Exo.h:50`），与外骨骼控制无关。
- 亮灭极性：`sync_led_on_state = LOW`（`Board.h:399-400`），即**接 GND 才亮**。
- pin 5（`sync_default_pin`）不是灯，是"默认亮/灭"选择脚，`INPUT_PULLUP` 实时读取（`SyncLed.cpp:81-82,99`）：**悬空（内部上拉）→ 灭；短接到 GND → 常亮**。可拿它当开关用。
- 主程序里 `sync_led.trigger()` 从未被调用，所以正常跑起来这颗灯**恒为默认态、不会闪**；当前灯态被记进 `data->sync_led_state`（`Exo.cpp:76`）。
- 想看闪烁序列必须烧 `systemCheck/SyncLed` sketch：触发后先给一个 500ms 长脉冲（起、止各一次），中间 4Hz 方波（半周期 125ms，`Config.h:50-51`）。

#### 2. 状态灯 Status LED（Teensy 板载 RGB：R=14、G=25、B=24，PWM 低电平亮）

每个控制周期（500Hz，`Exo.cpp:94`）按当前 `status` 刷新，颜色/图案表在 `StatusLed.h:133-166`：

| 状态 | 颜色 | 图案 | 何时出现 |
| --- | --- | --- | --- |
| `off` | 灭 | 常灭 | 系统关闭 |
| `trial_off` | 蓝 | 常亮 | 上电默认（`ExoData.cpp:17`）、GUI 点 **Stop** |
| `trial_on` | 绿 | 呼吸（500ms） | GUI 点 **Start Trial** |
| `fsr_calibration` | 品红 | 常亮 | Start Trial 后自动的 5 秒 FSR 标定 |
| `fsr_refinement` | 品红 | 呼吸（250ms） | FSR 微调阶段 |
| `torque_calibration` | 黄 | 常亮 | 扭矩标定命令 `H` |
| `test` | 绿 | 彩虹（4s） | 自检/标定过渡 |
| `motor_start_up` | 橙 | 呼吸（4s） | 开机电机唤醒延时，现仅 10ms（`ExoCode.ino:393`），基本看不到 |
| `error` | 红 | 快闪（250ms） | 任一错误码（全部映射到同一显示，`StatusLed.h:47-82`） |
| `warning` | 橙 | 快闪（250ms） | 警告码 |

无电机面包板的预期节奏：**蓝常亮 → Start Trial 后绿呼吸 → 5 秒品红 → 绿呼吸 → Stop 后回蓝常亮**。若直接红快闪，说明固件进了 error 状态，看串口日志。

#### 3. 启动握手指示灯

- **Teensy 板载 LED（pin 13）**：开机**亮 = 正在等 `R`**（`SendBulkChar.cpp:13-19`）；收到 `R` 立即灭；随后发 SD 配置载荷时再亮一次、发完灭（`:58,69`）。**复位后 9 秒仍亮 = 没收到 `R`** → 两板没在约 9 秒内同时复位，或 UART 三线接反/不通。
- **Nano 板载 RGB（LEDR/G/B = 22/23/24，低电平亮）**，握手阶段由 `GetBulkChar.cpp` 直接点灯：
  - **绿灯亮**（`:53-55`）：正在广播 `R` 等 Teensy，最长 10 秒（`kReadyTimeoutMs`）；
  - **青色（绿+蓝）**（`:62-64`）：已收到字节，正在收配置帧；
  - **全灭**（`:171-173`）：帧收完，随后由 `setup()` 定色：**黄 = UART 配置超时，绿 = 成功**（`ExoCode.ino:771,776`）。
- **运行期 Nano RGB**：绿/蓝脚每 100 次主循环翻转一次，肉眼看是**心跳闪烁**（`ComsLed.cpp:45-56`，`ComsMCU.cpp:109`）；蓝灯灭 = 正在广播、亮 = 已连接（`ExoBLE.cpp:216,228`）。**灯完全静止不动 = 主循环卡死**（很可能 SD/`config.ini` 导致的死循环）。
- 电机上的红灯只表示电机侧电源/状态，见第七节故障排查表。

---

## 五、跑第一次试验

```powershell
cd Python_GUI
python GUI_install_dependencies.py   # 仅首次需要
python GUI.py
```

1. 穿戴并固定好外骨骼（立柱一定要绑紧，防止失控摆动）。
2. 电池接上，**开电**。
3. GUI 点 **Start Scan** → 选出设备 → **Save and Connect** → **Start Trial**。
4. 预期现象：感到 5 次短暂轻量力矩；曲线窗口橙线为 `ff_setpoint`（指令力矩）。
5. 试验数据保存在 `Python_GUI/Saved_Data/`。

### step 是怎么"知道"步态的？——它根本不知道

`step` 是**纯开环定时发生器**（`ExoCode/src/Controller.cpp:1754`），完全不看 FSR、不看扭矩、不看角度：

- 只用 `millis()` 从试验开始计时：`Duration` 秒内输出 `Amplitude` Nm → `Spacing` 秒内输出 0 → 重复 `Repetitions` 次（`Controller.cpp:1783-1810`），到点自动停。
- 力矩怎么到电机：`cmd_ff` → 电机类换算 `current = torque / Kt`（`Motor.cpp:225`）→ CAN 报文 → 电机内部电流环闭环跟踪，所以即使你只发"前馈"，电机内部仍在闭环控力矩。
- `PID Flag=1` 时才叠加扭矩传感器 PID；首测设 0 就是纯前馈。
- **真正的"感知步态"是另一条链**：FSR → 触地沿（`Side.cpp:103-137`）→ `percent_gait`（`Side.cpp:315`）→ 曲线型控制器（`franksCollinsHip`/`spline`）。`step` 跳过整条链，正因如此它才适合做首测——不管外骨骼穿没穿、脚在哪个时相，指令都照发，能干净地验证"GUI → Nano(BLE) → UART → Teensy → 控制器 → CAN → 电机"这条链路。

---

## 六、没有 FSR 怎么办：只改 SD 卡，不用改代码、不用重烧

控制器是**运行时从 SD 卡读取**的，所以换控制器只动 SD 卡即可。

### 1. 髋关节控制器对 FSR 的依赖

| 控制器 | 依赖 FSR？ | 说明 |
| --- | --- | --- |
| `step` | ❌ 不依赖 | 纯 `millis()` 定时开环，首选首测（`Controller.cpp:1754`） |
| `constantTorque` | ❌ 不依赖 | 恒定力矩；仅在开试验后 5 s 的 FSR 标定窗内输出 0（`Controller.cpp:1163`） |
| `chirp` | ❌ 不依赖 | 扫频正弦力矩 |
| `zeroTorque` | ❌ 不依赖 | 需扭矩传感器 + `use_pid=1` 才有闭环输出，否则输出 0 |
| `franksCollinsHip` | ⚠️ 间接依赖 | 用 FSR 触发算出的 `percent_gait`；可把 csv 的 `sim %gait` 设 1 用 1 秒仿真周期开环跑 |
| `spline` | ⚠️ 间接依赖 | 同上，有 `sim gait` 参数 |
| `phmc` | ✅ 强依赖 | 状态机直接判 `toe_fsr`/`heel_fsr`（`Controller.cpp:1979`），无 FSR 不可用 |

### 2. 改动步骤

1. 编辑 **SD 卡上** 的 `config.ini`：
   ```ini
   hipDefaultController = step        ; 或 constantTorque / chirp / zeroTorque
   ```
2. 编辑对应的参数文件 `hipControllers/<控制器名>.csv`（**默认值全是 0，不改就没有力矩输出**）：
   - `step.csv`：`Amplitude=1, Duration=2, Repetitions=5, Spacing=2, PID Flag=0`
   - `constantTorque.csv`：`Amplitude=1, Direction=0/1, PID Flag=0`
   - `chirp.csv`：`Amplitude=6, StartFreq=0, EndFreq=2, Duration=10, PID Flag=0`
   - `zeroTorque.csv`：列顺序 `use_pid,p_gain,i_gain,d_gain`，建议起始 `1,1,0,0`（详见下面"零力矩控制器怎么给值"）
3. 保存 → 弹出 SD 卡 → 断电重启外骨骼（配置在上电时读取）。
4. 也可以不重启：GUI 设置页有控制器矩阵，可运行中切换控制器/改参数（`ble_commands.h:328`）。

### 3. 必须注意的坑

- **每次 Start Trial 固件都会自动做一次 5 秒的 FSR 初始标定**（`ble_commands.h:192` 发 `update_cal_fsr`，`FSR.h:103` `_cal_time=5000`）。没接 FSR 时它读的是悬空脚噪声，**无害**，状态灯会显示 `fsr_calibration` 约 5 秒；`step` 不受影响，`constantTorque` 这 5 秒输出 0。
- **不要在 GUI 里点 FSR 标定/Refine 按钮**：Refinement 会把悬空脚噪声当成有效标定值，之后噪声就可能被误判为"触地"，让 `percent_gait` 乱跳。不做 refine 时 `_ground_contact` 恒为 false（`FSR.cpp:200`），步态相位保持无效，反而安全。
- `phmc` 不要选；`franksCollinsHip` 要么接 FSR，要么把 csv 第 10 列 `sim %gait` 改成 `1`（开环 1 秒周期，不与真实步态同步）。

### 4. zeroTorque（零力矩/透明关节）怎么给值

`zeroTorque` 的 `cmd_ff` 恒为 0（`Controller.cpp:316`），输出完全来自 PID：`cmd = −P·torque_reading − I·∫ − D·dT/dt`（`Controller.cpp:207-268`），即**把扭矩传感器读数压到 0**。

**两个前提（缺一个就恒输出 0）：**

1. `config.ini` 里 `hipUseTorqueSensor = yes`（注意字面量只能是 `0` 或 `yes`，写 `1` 解析不了 → `ParseIni.h:554`）。没有它，扭矩传感器引脚直接判为未接（`Joint.cpp:133`）→ 永不标定 → `torque_offset_reading == 0` → `_pid` 第一行就短路返回 0（`Controller.cpp:210`）。改完**必须断电重启**（配置只在上电读取）。
2. **开一次试验**，固件会自动做扭矩传感器基线标定（`ExoData::start_pretrial_cal`，`ExoData.cpp:195`），标定时别施力、别让腿压着外骨骼。

**建议值（SD 卡 `hipControllers/zeroTorque.csv` 最后一行）：**

```csv
use_pid,p_gain,i_gain,d_gain
1,1,0,0
```

| 参数 | 建议 | 理由 |
| --- | --- | --- |
| `use_pid` | `1` | 0 时 `cmd = cmd_ff = 0`，永远没输出 |
| `p_gain` | 从 `1` 起，按 `1 → 2 → 4 → 6` 逐级加 | 量纲是 Nm 输出 / Nm 读数；仓库自带的力矩 PID 例子（`ankleControllers/PJMC.csv`）用到 `p=6`。出现高频抖动/啸叫就退回上一档 |
| `i_gain` | `0` | 代码注释明说不建议用 I（`Controller.cpp:222`），且**无抗饱和**，只有暂停/试验结束才清零（`Controller.cpp:240`），有稳态偏差时会持续积分把电机推飞 |
| `d_gain` | `0` | `zeroTorque` 传给 `_pid` 的是**未滤波**的 `torque_reading`（不像 `constantTorque`/`step` 有 `Alpha` 滤波参数，`zeroTorque.csv` 也没有），500 Hz 下微分会放大噪声；仓库 PJMC 的 `d=0.03` 是配了 `torque_alpha` 滤波的 |

- 参考量级：`constantTorque.csv` 里也带一组 `P=10, D=50`，但那行 `PID Flag=0`（未启用）且有滤波，**不要照抄到 zeroTorque**。
- 无控制器级力矩限幅，只有电机侧 `±I_MAX·Kt` 兜底（AK60v3 占位类 ≈11.4 Nm，正式 AK70v3 类 ≈34 Nm），所以**从最小 P 开始**。
- 生效方式：改 SD 卡后重启；或在 GUI 控制器面板**运行时**改（`ble_commands.h:328` 起的参数下发）。
- 看效果要看 `torque_reading` 曲线（应被压向 0），`ff_setpoint`/`desired_torque` 恒为 0（`Controller.cpp:328-331`），别误判成"没输出"。

---

## 七、故障排查

| 现象 | 原因与处理 |
| --- | --- |
| 无扭矩，且 GUI 无曲线 | SD 卡配置错误，回第二节核对 `config.ini` 与 `step.csv` |
| 有曲线但无扭矩 | 电机型号/协议错配（`hip = AK70` vs AK70-9 V3.0，见第二节）→ CAN 线故障 / 电机 ID 配错 / 电机未使能 |
| 电机红灯亮、绿灯不亮 | 未使能，先查 CAN 线（尤其白色连接器根部） |
| 疑似急停被触发 | 急停两脚短接问题，见 PCB Guide "Emergency Stop" |
| 需要日志定位 | Teensy 串口监视器 **115200**（`ExoCode.ino:54`），必要处加 `Serial.print` |
| 状态灯含义 | 见 `ExoCode/src/StatusLed.h` 的 `status_led_defs` 命名空间 |

---

## 八、跑通之后

- 打开 `hipUseTorqueSensor = yes`（`config.ini`，只能填 `0` 或 `yes`），开一次试验让固件自动标定扭矩传感器基线。
- 逐步尝试其他**不依赖 FSR** 的髋关节控制器：`zeroTorque`（带 PID）、`constantTorque`、`chirp`。
- 买了 FSR 之后：按 wiki 的 FSR 页面接线 → GUI 做 FSR 标定 → 再解锁 `phmc`、`franksCollinsHip`（真实步态相位）、踝关节 `PJMC`/`TREC`/`SPV2`。
- 想改 GUI 实时绘制的变量：看 `ExoCode/src/uart_commands.h` 中 `get_real_time_data`（约 330 行）的注释。
