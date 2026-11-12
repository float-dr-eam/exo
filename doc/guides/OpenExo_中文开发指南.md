# OpenExo 双单片机固件 · 中文开发指南

> **读者对象**：第一次接触本仓库、需要在两块单片机（Teensy 4.1 + Arduino Nano 33 BLE）上完成编译下载、理解系统数据流与控制算法、并进行二次开发的工程师。
>
> **本文档基于**：本仓库源码静态阅读及官方资料。当前固件入口为 `src/ExoCode.cpp`，核心实现为 `src/src/`，GUI 为 `Python_GUI/`，SD 文件源为 `SDCard/`。旧上游路径和行号保留处代表编写时位置，核对时以当前文件和符号为准。

**官方资源**

| 资源 | 地址 |
|---|---|
| 软件文档（Read the Docs） | https://theopenexo.readthedocs.io/en/latest/ |
| 硬件 Wiki | https://wiki.theopenexo.org |
| 源码仓库 | https://github.com/naubiomech/OpenExo |
| 官网 | https://theopenexo.nau.edu |
| 视频教程 | YouTube @TheOpenExo |
| 本地英文总文档 | `doc/Documentation/README.md` |
| 本地编译下载 | `doc/Documentation/BUILD_AND_FLASH.md` |
| 源码仓库本地位置 | `F:\86135\Documents\PlatformIO\Projects\openexo` |

2026-10-25 起，固件、GUI 与 SD 文件统一在本工作区修改。旧外部副本不再作为开发位置；电脑中的 SD 文件需复制到实物卡后才生效。下一次实验以[双髋角度速度验收与 FSR 助力流程](双髋角度速度验收与FSR助力测试流程.md)为操作入口。
---

```powershell
& "C:\Users\86135\.platformio\penv\Scripts\platformio.exe" run -e teensy41 -e nano33ble
python .\Python_GUI\GUI.py
```

## 目录

1. [项目速览：两块单片机到底怎么分工](#1-项目速览两块单片机到底怎么分工)
2. [开发环境搭建与编译下载](#2-开发环境搭建与编译下载)
3. [项目结构图](#3-项目结构图)
4. [系统数据流程](#4-系统数据流程)
5. [系统算法](#5-系统算法)
6. [二次开发必掌握的关键代码与流程](#6-二次开发必掌握的关键代码与流程)
7. [调试、排错与已知问题](#7-调试排错与已知问题)
8. [附录：速查表](#8-附录速查表)

---

## 1. 项目速览：两块单片机到底怎么分工

OpenExo 是一套开源外骨骼平台（机械 / 电路 / 固件 / 控制 / 上位机全开放）。固件采用**双 MCU 架构**，两块板子跑的是**同一份工程** `ExoCode/ExoCode.cpp`，靠编译期宏区分：

```
ExoCode/ExoCode.cpp
 ├─ #if  defined(ARDUINO_TEENSY36) | defined(ARDUINO_TEENSY41)       → Teensy 分支 (ExoCode.cpp:8)
 ├─ #elif defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)
 │                                                                   → Nano 分支   (ExoCode.cpp:675)
 └─ #else                                                            → 报错死循环   (ExoCode.cpp:839-847)
```

> **关键认知**：在 Arduino IDE 里**切换 Board**，编译器就自动只编译对应的那一半代码。`src/` 下每个 `.cpp` 自己也带板卡宏保护（如 `ComsMCU.cpp:14`、`ExoBLE.cpp:1`、`Exo.cpp:16`），所以两个固件共用一个目录而不会互相污染。

### 1.1 职责划分

| | **Teensy 4.1（控制 MCU）** | **Arduino Nano 33 BLE（通信 MCU）** |
|---|---|---|
| 角色 | 实时控制主控 | 蓝牙网关 + 软实时 |
| 主循环 | `Exo::run()`，500 Hz 硬节拍（`Config.h:31`） | 5 个固定函数顺序调用（`ExoCode.cpp:820-824`） |
| 独占外设 | SD 卡、CAN、扭矩/FSR/角度传感器、状态灯 | BLE GATT、通信板 RGB 灯 |
| 配置来源 | **权威方**：从 SD 卡 `config.ini` 解析（`ExoCode.cpp:66`） | 通过 UART 向 Teensy 索取（`ExoCode.cpp:758`） |
| 代码入口 | `ExoCode.cpp:50`(setup) / `:101`(loop) | `ExoCode.cpp:735`(setup) / `:786`(loop) |

### 1.2 三条物理链路

```
 ┌───────────────────────────┐        UART 256000 baud         ┌──────────────────────────┐
 │  Teensy 4.1               │ Serial8 ───────────── Serial1   │  Arduino Nano 33 BLE     │
 │  · SD / CAN / 传感器       │ (UARTHandler.h:40/42)           │  · BLE GATT Server       │
 │  · 500Hz 控制环            │ ◄──────────────────────────►    │  · ComsMCU 主循环         │
 │                           │  命令 / 配置 (SLIP 帧)           │                          │
 │                           │ ────────────────────────────►   │                          │
 │                           │  实时数据 (I2C 从机 0x02, 9ms)   │                          │
 └───────────────────────────┘  Config.h:30  REAL_TIME_I2C=1   └────────────┬─────────────┘
                                                                             │ BLE NUS
                                                                             ▼
                                                                    手机 / 桌面 GUI
                                                        (Python_GUI / Andriod_App / IOS_App)
```

| 链路 | 载体 | 参数 | 定义处 |
|---|---|---|---|
| Teensy ↔ Nano 命令/配置 | UART | 256000 baud；Teensy=`Serial8`，Nano=`Serial1` | `UARTHandler.h:28,40,42` |
| Teensy → Nano 控制器参数 bulk | 同一 UART，**临时切 115200** | — | `SendBulkChar.cpp:11`、`GetBulkChar.cpp:43` |
| Teensy → Nano 实时数据 | **I2C**（默认，从机 `0x02`） | `REAL_TIME_I2C=1` | `RealTimeI2C.cpp:24-25`、`Config.h:30` |
| Nano ↔ 上位机 | BLE NUS | 连接间隔 6×1.25 ms | `ExoBLE.cpp:198` |

### 1.3 上位机（三套，任选其一）

| 目录 | 技术栈 | 说明 |
|---|---|---|
| `Python_GUI/` | PyQt | 官方主推，v2.0 起为默认 GUI（`MainWindow.py`、`services/QtExoDeviceManager.py`） |
| `Andriod_App/` | Kotlin | `BleManager.kt` 内含 NUS UUID 与握手解析 |
| `IOS_App/` | Swift | `BLEManager.swift` |

---

## 2. 开发环境搭建与编译下载

> 本节整理自 `Documentation/BUILD_AND_FLASH.md` 与官方 First Time Startup 指南，并补充源码层面的注意事项。

### 2.1 安装清单

| # | 组件 | 版本/说明 |
|---|---|---|
| 1 | **Arduino IDE** | **1.8.19**（`BUILD_AND_FLASH.md:2`，官方给了 Google Drive 备份） |
| 2 | **Teensyduino** | **1.56**，装好后才有 Teensy 4.1 板型与上传器（`BUILD_AND_FLASH.md:3`） |
| 3 | **Arduino Nano 33 BLE 板支持包** | `Tools → Board → Boards Manager` 搜索 "Arduino Mbed OS Nano Boards" 安装 |
| 4 | **仓库自带库 `Libraries/`** | 见 2.2，**必须手动拷贝** |
| 5 | **Arduino 库管理器库** | 见 2.3 |
| 6 | **SD 卡内容** | 见 2.5 |

### 2.2 仓库自带库（必须手动安装）

把仓库 `Libraries/` 下的**所有文件夹**整体复制到：

```
Windows:  C:\Users\<你>\Documents\Arduino\libraries\
macOS:    ~/Documents/Arduino/libraries/
Linux:    ~/Arduino/libraries/
```

自带库清单（`Libraries/README.md` 记录了来源 commit 与**已做的本地改动**，不要用库管理器的同名版本覆盖）：

| 库 | 用途 | 已做的本地修改 |
|---|---|---|
| `SPISlave_T4` | Teensy 4.x SPI 从机 | `SPISlave_T4.tpp` 改中断函数名，避免重复定义 |
| `TSPISlave` | Teensy SPI 从机 | 无 |
| `IniFile` | 解析 SD 卡 `config.ini` | 无 |
| `ArduinoBLE` | Nano 的 BLE 栈 | 无 |
| `Adafruit_BNO055` / `Adafruit_BusIO` / `Adafruit_Sensor` | IMU | 无 |
| `Adafruit_INA219` / `Adafruit_INA260` | 电流/电量计 | 无 |
| `Adafruit_BluefruitLE_nRF51` | 旧方案遗留 | SPI 速率降为 1 MHz（Teensy 速度问题） |

### 2.3 需从 Arduino 库管理器安装

官方 readthedocs 列出：

```
Adafruit BNO055 by Adafruit
Arduino BLE by Arduino
SD by Arduino / SparkFun
Arduino_LPS22HB by Arduino      ← Nano 上的气压计（WaistBarometer）
```

### 2.4 编译前必改的两处配置

**① PCB 版本号** —— `ExoCode/src/Config.h:24`

```c
//可用版本（Config.h:17-21）
#define AK_Board_V0_1            1
#define AK_Board_V0_3            2
#define AK_Board_V0_4            3
#define AK_Board_V0_5_1          4
#define OpenExo_Board_V0_6_Maxon 5

#define BOARD_VERSION AK_Board_V0_5_1   // ← 改成你板子上印的版本
```

**必须与 PCB 实物一致**，否则 `Board.h` 中选中的引脚映射全错（电机使能脚、CAN 脚、FSR 脚、扭矩传感器脚全部错位），现象通常是电机不动或传感器读数乱跳。

**② 调试开关** —— `ExoCode/src/Config.h:14` 与 `ExoCode.cpp:10-14`

```c
#define SIMPLE_DEBUG   // Config.h:14，打开后往串口打印启动状态
// ExoCode.cpp 顶部可按需打开：
//#define MAKE_PLOTS     // 串口绘图
//#define MAIN_DEBUG     // 详细调试打印（日志量大）
//#define HEADLESS       // 无 App 模式（自动标定 + 自动设控制器）
```

> ⚠️ **`HEADLESS` 模式当前编译不过**：`ExoCode.cpp:205` 与 `ExoCode.cpp:257` 各有一个孤立的 `=`（位于 `#ifdef HEADLESS` 块内）。不定义 `HEADLESS` 时无影响，一旦启用会报语法错误，启用前请先删掉这两行。

### 2.5 SD 卡准备

1. 把仓库 `SDCard/` 目录**全部内容**拷到 micro SD 卡**根目录**（打开卡应直接看到 `config.ini`）。
2. 编辑 `config.ini` 的 `[Exo]` 段：
   - `name = bilateralHip` / `bilateralAnkle` / … （选择预置机型）
   - `sides = left / right / bilateral`
   - `hip = AK60v1.1` 等（**0 = 不使用该关节**）
   - `hipGearRatio`、`hipDefaultController`、`hipUseTorqueSensor`、`flip*Dir`、`*RoM`、`*TorqueOffset`
3. 编辑 `SDCard/<关节>Controllers/*.csv` 里的控制器参数（格式见 §5.5）。

> 📌 **SD 卡读取失败会直接卡死**：`ParseIni.cpp:75/98/119` 在 `SD.begin()` 失败、文件打开失败、校验失败时都是 `while(1)` 死循环，**没有默认配置兜底**。上电卡在 `setup()` 不动，八成是 SD 卡没插好 / 格式不是 FAT32 / 根目录没有 `config.ini`。

### 2.6 烧录步骤（两块板都要烧）

```
【同一份 ExoCode.ino，烧两次】

① 用 micro-USB 连接 Teensy 4.1
② Tools → Board  → "Teensy 4.1"
③ Tools → Port   → 选带 Teensy 板名的那个 COM 口
④ 确认 Config.h 的 BOARD_VERSION 正确
⑤ 点击 IDE 左上角的「→」Upload        ← 先烧 Teensy（编译快，能先暴露语法错误）

⑥ 换线连接 Arduino Nano 33 BLE
⑦ Tools → Board  → "Arduino Nano 33 BLE"
⑧ Tools → Port   → 选带 Nano 板名的 COM 口
⑨ 点击「→」Upload                      ← Nano 编译时间明显更长，属正常
```

**修改任何 `src/*.h|*.cpp` 后，两块板都要重新烧录**（两半代码共用同一套源文件）。

### 2.7 烧录后自检

| 检查点 | 正常表现 | 异常表现与原因 |
|---|---|---|
| Teensy 串口 (115200) | 打印 `In SIMPLE_DEBUG mode...`、`Programmed PCB version: 4`、`Teensy Boot time added: xxx` | 无输出 → 板型/端口选错 |
| Teensy 状态 RGB 灯 | 见 §8.2 状态灯表 | 红色闪烁 = 有错误；橙色呼吸 = 电机上电等待 |
| Nano 通信板 RGB 灯 | **绿色** = 配置握手成功（`ExoCode.cpp:776`） | **黄色** = 8 s 内没拿到配置（`ExoCode.cpp:771`）→ 见 §7.3 |
| Nano 串口 | `Nano Boot time added:`、`Frame Size: xxx` | 见 §4.1 握手时序 |

### 2.8 单元自检固件（`ExoCode/systemCheck/`）

调试单个外设时，不要烧整套固件，直接烧这些独立小工程：

| 目录 | 验证内容 |
|---|---|
| `systemCheck/Motor/` | CAN 电机通信与转动 |
| `systemCheck/MotorEnable/` | 电机使能脚 |
| `systemCheck/MotorValidation/` | 电机方向/量程标定（附 MATLAB 脚本） |
| `systemCheck/TorqueSensor/` | 扭矩传感器读数 |
| `systemCheck/Fsr/` | 足底压力 |
| `systemCheck/UART/` | 两板 UART 链路 |
| `systemCheck/SPI/` | SPI 链路 |
| `systemCheck/StatusLed/`、`SyncLed/`、`ThighIMU/` | 灯 / IMU |

---

## 3. 项目结构图

### 3.1 仓库目录树

```
OpenExo/
├── ExoCode/                     ★ 固件工程（Arduino IDE 打开这里）
│   ├── ExoCode.cpp              ★ 唯一入口，双 MCU 分支
│   ├── systemCheck/             外设级自检小工程（8 个）
│   └── src/                     全部源码（约 90 对 .h/.cpp）
│       ├── Config.h             板型/频率/超时/换算常量
│       ├── Board.h              各 PCB 版本的引脚映射
│       ├── ParseIni.{h,cpp}     SD 卡 config.ini 解析 + 全部枚举
│       ├── ExoData/SideData/JointData/MotorData/ControllerData   ← 数据结构（镜像 Exo*）
│       ├── Exo/Side/Joint/Motor/Controller/FSR/TorqueSensor      ← 行为结构
│       ├── UARTHandler / uart_commands / UART_msg_t              ← 双板 UART 协议
│       ├── ComsMCU / ExoBLE / BleParser / ble_commands / GattDb  ← Nano + BLE 协议
│       ├── RealTimeI2C / GetBulkChar / SendBulkChar / ListCtrlParams
│       ├── ParamsFromSD        SD 卡控制器参数 CSV 读取
│       ├── StatusDefs / StatusLed / SyncLed / ComsLed
│       ├── ErrorManager / ErrorReporter / error_*                 ← 错误体系
│       └── 其它：CAN.h / I2CHandler.h / Battery / AnkleIMU / ThIMU / ...
├── SDCard/                      ★ 拷到 SD 卡根目录
│   ├── config.ini               整机配置
│   ├── hipControllers/*.csv     控制器参数文件
│   ├── kneeControllers/  ankleControllers/  elbowControllers/
│   └── arm1Controllers/  arm2Controllers/
├── Documentation/               ★ 英文文档（本文所在目录）
│   ├── BUILD_AND_FLASH.md  README.md  Debugging.md  StyleGuide.md
│   ├── Structure/               ExoStructure / ExoDataStructure / Namespaces
│   ├── Controllers/             各控制器算法说明
│   └── AddingNew/               ★ 11 篇二次开发指南
├── Libraries/                   需手动拷入 Arduino libraries 的库
├── Python_GUI/  Andriod_App/  IOS_App/     上位机
├── Doxyfile  html/  latex/      Doxygen 输出
└── .readthedocs.yaml  Documentation/ReadTheDocs/    在线文档源
```

### 3.2 运行时类层次（行为结构 `Exo`）

来自 `Documentation/Structure/ExoStructure.md`，与代码一致：

```
Exo                                    Exo.h / Exo.cpp
├── run()                              每 2 ms 一拍，编排下面所有成员
├── *data : ExoData                    指向全局数据对象
├── SyncLed  : sync_led                动作捕捉同步闪光
├── StatusLed: status_led              RGB 状态灯
└── Side     : left_side, right_side   Side.h / Side.cpp
    ├── run_side()  → check_calibration → _check_thresholds → read_data → update_motor_cmds
    ├── FSR : _heel_fsr, _toe_fsr      标定/细化/读取/触地判定
    └── Joint: _hip _knee _ankle _elbow _arm_1 _arm_2     Joint.h / Joint.cpp
        ├── run_joint() → set_controller → calc_motor_cmd → 错误检查 → 使能 → transaction
        ├── _motor        : _Motor*      抽象指针，运行时指向具体电机
        ├── _torque_sensor: TorqueSensor
        └── _controller   : _Controller* 抽象指针，运行时指向具体控制器
```

### 3.3 数据结构层次（`ExoData`，与上面**一一镜像**）

来自 `Documentation/Structure/ExoDataStructure.md`：

```
ExoData                                   ExoData.h/.cpp
├── status : uint16_t                     状态 + 错误位（§8.2）
├── estop / sync_led_state / config[71]
├── SideData : left_side, right_side      SideData.h/.cpp
│   ├── percent_gait / percent_stance / percent_swing
│   ├── heel_fsr / toe_fsr / ground_strike / toe_stance / is_used
│   └── JointData : hip knee ankle elbow arm_1 arm_2   JointData.h/.cpp
│       ├── torque_reading / torque_offset_reading / position / velocity
│       ├── MotorData    : motor          MotorData.h/.cpp
│       │   └── is_on / enabled / do_zero / gearing / flip_direction
│       │       p / p_des / v / v_des / i / t_ff / kp / kd / kt / motor_type
│       └── ControllerData: controller    ControllerData.h/.cpp
│           └── controller(id) / joint / setpoint / ff_setpoint
│               parameters[22]            ★ 控制器参数数组
```

> **核心设计**：`Exo*` 是「怎么算」，`ExoData*` 是「算什么」。**所有跨模块通信都通过 `ExoData` 传递**，模块之间不互相调用 —— 这是二次开发时最重要的解耦约定。
>
> 访问工具：`ExoData::get_joint_with(id)`（`ExoData.cpp:99-146`）、`for_each_joint(fn)`（`ExoData.h:65-95`）。

### 3.4 关键 namespace（替代全局变量）

见 `Documentation/Structure/Namespaces.md`：

| namespace | 所在文件 | 作用 |
|---|---|---|
| `config_defs` | `ParseIni.h:33-342` | 71 个 config 数组下标常量（`0..70`，最大在 `:341`） |
| `ini_config` | `ParseIni.h:20-25` | `number_of_keys = 71`（`:25`） |
| `config_map` | `ParseIni.h:398-583` | ini 文本 → uint8 映射表（如 hip 控制器表 `:488-498`） |
| `controller_defs` | `ControllerData.h:23-244` | **每个控制器的参数下标 + `num_parameter`**；`max_parameters = spv2::num_parameter = 22`（`:244`） |
| `config_defs::*_controllers` | `ParseIni.h:152-227` | 控制器 ID 枚举（**从 1 开始，`disabled=1`**），尾部有 `Count` |
| `status_defs::messages` | `StatusDefs.h:25-101` | 状态码与错误/警告位编码 |
| `UART_command_names` | `uart_commands.h:22-53` | UART 命令 ID（约定 `update = get + 1`） |
| `ble_names`（字符）/ `ble::commands`（个数表） | `ble_commands.h:39-66` / `:74-100` | BLE 命令字符与参数个数 |
| `controller_parameter_filenames` | `ParamsFromSD.h:43-106` | 关节+控制器 → CSV 路径（4 个数组：hip/knee/ankle/elbow…） |

---

## 4. 系统数据流程

### 4.1 上电启动握手（**必须按顺序理解**）

两个阶段，串行发生，任一失败都会体现在 LED 上。

```
                 ┌───────────────────── Teensy ─────────────────────┐
 阶段A (115200)  │ setup()                                          │
 控制器参数 bulk  │  1. ini_parser()          读 SD config.ini        │ ExoCode.cpp:66
                 │  2. ctrl_param_array_gen() 拼参数表               │ :70
                 │  3. send_bulk_char()       等 Nano 的 'R'，最长 9 s│ :72 → SendBulkChar.cpp:16
                 │     └─ 收到 'R' 后整帧发出，帧尾 ",??"            │ SendBulkChar.cpp:55
                 └───────────────────────┬───────────────────────────┘
                                         │ 115200，"f,..." 报文
                 ┌───────────────────────▼────── Nano ───────────────┐
                 │ setup()                                           │
                 │  1. readSingleMessageBlocking()                   │ ExoCode.cpp:740
                 │     └─ 每 20 ms 发 'R'，10 s 超时；               │ GetBulkChar.cpp:50
                 │        状态机收帧到 ",??" 结束                     │ GetBulkChar.cpp:78-147
                 │        超时/溢出 → rxBuffer[0] = '\0'             │ GetBulkChar.cpp:122-164
                 └───────────────────────┬───────────────────────────┘
                                         │
 阶段B (256000)  ┌───────────────────────▼────── Nano ───────────────┐
 config 握手      │  2. UART_command_utils::get_config(handler,      │ ExoCode.cpp:758
                 │             config_to_send, 8000 ms)             │ uart_commands.h:780
                 │     └─ 发 get_config(0x05) → delay(500) →        │ uart_commands.h:755
                 │        poll(200 ms)，期待 update_config(0x06)     │ uart_commands.h:767
                 │     └─ 校验 len==71 且不含 0                      │ uart_commands.h:797/803
                 │     └─ 成功 → LED 绿；失败 → LED 黄              │ ExoCode.cpp:771/776
                 └───────────────────────┬───────────────────────────┘
                                         │ get_config(0x05)
                 ┌───────────────────────▼───── Teensy ──────────────┐
                 │ loop() first_run 分支：                           │ ExoCode.cpp:135
                 │  wait_for_get_config(handler, &exo_data, 8000 ms) │ uart_commands.h:827
                 │   └─ poll(100 ms) 等 0x05 → 回 update_config      │ uart_commands.h:213
                 │      len = ini_config::number_of_keys (71)        │ uart_commands.h:218
                 └───────────────────────────────────────────────────┘
```

**握手之后**，Teensy 进入首圈初始化（`ExoCode.cpp:130-479`）：

1. 对每个 `is_used` 关节：`motor.is_on = true`，`kp = kd = 0`（防上电抽动）
2. `set_status(motor_start_up)` + 10 ms 电机唤醒延时（`ExoCode.cpp:390-411`；注释说「原先 60000 ms，启动有问题可改回」）
3. 无 App 模式（`HEADLESS`）下自动：设参数 → 先跑 `zero_torque` → 触发扭矩静态标定 → 10 s 后触发 FSR 动态标定 → 标定完成再切默认控制器（`ExoCode.cpp:418-656`）
4. 之后每圈只做 `exo.run()`（`ExoCode.cpp:660`）

### 4.2 Teensy 主循环（500 Hz）

```
loop()                                          ExoCode.cpp:101
 └─ exo.run()                                   Exo.cpp:51
     ├─ delta_t += tick()                       Exo.cpp:54-60
     ├─ if (delta_t < 1800µs) return false      Exo.cpp:66-68  ← 500Hz × (1-10% 容差)
     ├─ sync_led.handler()                      Exo.cpp:76
     ├─ estop 检查（默认被注释禁用）              Exo.cpp:80-87
     ├─ left_side.run_side()                    Exo.cpp:90
     ├─ right_side.run_side()                   Exo.cpp:91
     ├─ status_led.update(status)               Exo.cpp:94
     ├─ UART poll(1000µs) + handle_msg()        Exo.cpp:102-103  ← 处理来自 Nano 的命令
     ├─ 每 9000µs 且状态 ∈ {trial_on, fsr_calibration,
     │    fsr_refinement, error} → 组实时数据包   Exo.cpp:106-119
     └─ delta_t = 0; return true                Exo.cpp:122-123
```

**`Side::run_side()` 固定四步（顺序不可改，先读后算避免读写竞争）** —— `Side.cpp:72-101`：

```
1. check_calibration()   扭矩/FSR 标定入口        Side.cpp:81
2. _check_thresholds()   下发最新 FSR 触地阈值      Side.cpp:88
3. read_data()           读全部传感器 + 算步态相位   Side.cpp:91 → :103-172
4. update_motor_cmds()   算控制量并下发             Side.cpp:99 → :559-585
```

**`Joint::run_joint()`（各关节同构，以 hip 为例 `Joint.cpp:642-690`）**：

```
1. set_controller(_joint_data->controller.controller)   Joint.cpp:649   ← 每圈都选一次指针
2. setpoint = _controller->calc_motor_cmd()             Joint.cpp:652   ← ★ 算法入口
3. 仅当 trial_on / fsr_calibration / fsr_refinement：
     _error_manager.run(_joint_data)                    Joint.cpp:655-659
     出错 → _motor->set_error() + ErrorReporter::report  Joint.cpp:660-668
4. _motor->on_off() + _motor->enable()                  Joint.cpp:674-679
5. _motor->transaction(setpoint / gearing)              Joint.cpp:682   ← ★ 力矩先除以减速比
```

> ⚠️ **UART 命令在 `run_side()` 之后才被处理**（`Exo.cpp:102` 在 `:90-91` 之后），所以 App 下发的命令**最快在下一个 2 ms 周期生效**。

### 4.3 Nano 主循环（5 个函数，顺序固定）

`ExoCode.cpp:786-837`，静态对象只构造一次：

```cpp
static ExoData* exo_data = new ExoData(config_info::config_to_send);   // :800
static ComsMCU*  mcu     = new ComsMCU(exo_data, config_info::...);    // :810

mcu->handle_ble();     // ExoCode.cpp:820 → ComsMCU.cpp:62   收 BLE 命令入队，每圈最多处理 1 条
mcu->local_sample();   // :821 → ComsMCU.cpp:89          life_pulse 心跳翻灯(:109) + _maybe_system_reset(:110)
mcu->update_UART();    // :822 → ComsMCU.cpp:117             1ms 节拍收发 UART，5ms 超时
mcu->update_gui();     // :823 → ComsMCU.cpp:154             I2C 取实时数据 → 打包 BLE notify
mcu->handle_errors();  // :824 → ComsMCU.cpp:258             error_code 变化 → BLE ErrorChar
```

### 4.4 下行数据流：App → 电机

```
App 写 RXChar (6E400002)
 └─ BLEWritten → ble_rx::on_rx_recieved                  ExoBLE.cpp:392
     └─ BleParser::handle_raw_data 解析                    BleParser.cpp:14
         └─ 凑齐 expecting 个 double 后 ble_queue::push     BleParser.cpp:62-81 / ExoBLE.cpp:428
             └─ ComsMCU::handle_ble 每圈 pop 1 条            ComsMCU.cpp:76
                 └─ _process_complete_gui_command            ComsMCU.cpp:277
                     └─ ble_handlers::<cmd>                  ble_commands.h:153+
                         ├─ 改 Nano 侧 ExoData（enabled/status/mark…）
                         └─ uart_handler->UART_msg(update_*) → SLIP @256000 → Serial1
 ─────────────────────────────────────────────────────────────────────────────────
 Teensy Serial8 收
 └─ Exo::run() → poll(1000µs) → UART_command_utils::handle_msg   Exo.cpp:102-103
     └─ UART_command_handlers::update_*                    uart_commands.h:201+
         └─ 写 exo_data（status / motor / controller / FSR 阈值）
             └─ 下一周期 Side::run_side() → Joint → Controller → Motor → CAN
```

**以 `start`（BLE 字符 `'E'`）为例的完整序列**（`ble_commands.h:153-196`）：

| 步 | 动作 | 位置 |
|---|---|---|
| 1 | Nano 侧 `data->set_status(trial_on)`、`motor.enabled = 1` | `ble_commands.h:170/163` |
| 2 | 发 `update_status`(0x04)，`data[0]=trial_on` | `ble_commands.h:175-179` |
| 3 | 发 `update_motor_enable_disable`(0x0E)，`data[0]=1` | `ble_commands.h:184-188` |
| 4 | 发 `update_cal_fsr`(0x0A)，`len=0` | `ble_commands.h:193-195` |
| 5 | Teensy 收到 `update_status` 且为 `trial_on` → `set_default_parameters()`（从 SD 重载参数） | `uart_commands.h:201-211` |

`stop`（`'G'`）反向：`trial_off` + `enabled=0` + 两条 UART，最后 `data->mark = 10`（`ble_commands.h:197-235`）。

### 4.5 上行数据流：传感器 → App

```
Teensy 采样（Side / Joint）
 └─ Exo::run() 每 9000µs 且状态正确                          Exo.cpp:106-110
     └─ UART_command_handlers::get_real_time_data()           uart_commands.h:377
         ├─ 按 config[exo_name_idx] 选 11 个字段               uart_commands.h:405-546
         ├─ data[10] = 电池，data[9] = millis()/1000
         └─ #if REAL_TIME_I2C → real_time_i2c::msg()          uart_commands.h:548
              └─ 定点 short×11 + 2B 头 = 24B，I2C 写 0x02       RealTimeI2C.cpp:40-67
 ─────────────────────────────────────────────────────────────────────────────────
 Nano I2C 从机 0x02 的 on_receive ISR（长度必须 == 24）          RealTimeI2C.cpp:73-84
 └─ ComsMCU::update_gui → real_time_i2c::poll(rt_floats)       ComsMCU.cpp:165
     └─ 组 BleMessage{'?', expecting=11}                        ComsMCU.cpp:179-198
         └─ ExoBLE::send_message → package_raw_data → TXChar.writeValue → Notify
             └─ 文本格式："S ? 11 c <v0> n <v1> n ... n <v10>"     BleParser.cpp:93-146
                 （值 = itoa(值×100)，见 BleParser.cpp:112）
```

**11 个实时字段（以 `bilateral_ankle` 为例，`uart_commands.h:407-424`）**：

```
0 L.ankle 期望力矩    1 L.ankle 滤波后实测力矩
2 R.ankle 期望力矩    3 R.ankle 滤波后实测力矩
4 L.toe FSR           5 L.toe 是否支撑相
6 R.toe FSR           7 R.toe 是否支撑相
8 常量 8              9 运行秒数 (millis/1000)
10 电池信息
```

### 4.6 参数修改回传（带应答 ACK）

```
App 发 BLE 'f'，携带 4 个 double：
    data[0] = joint_id
    data[1] = controller_id
    data[2] = parameter_index
    data[3] = value
    |
    v
Nano: ble_handlers::update_param()                         ble_commands.h:430-471
    |
    +-- 消息格式检查：必须完整，并且 expecting == 4
    +-- joint_id / controller_id / parameter_index 必须是整数
    +-- validate_forwardable_request()                       ParamUpdateValidation.h:194-211
    |       检查 joint 类型/左右侧、参数索引是否小于最大容量、value 是否有限
    |
    +-- 预检失败
    |       不发送 UART
    |       立即生成 BLE 'a'：accepted=0，reason=拒绝原因
    |       ComsMCU.cpp:319-325, 342-357
    |
    +-- 预检通过
            生成 UART update_controller_param (0x14)：
            UART joint_id = request.joint_id
            data[0] = controller_id
            data[1] = parameter_index
            data[2] = value
            uart_commands.h:609-628
            |
            v
Teensy: UART_command_handlers::update_controller_param()
    |
    +-- UART 帧格式错误
    |       立即回 UART 0x1B：accepted=0，reason=malformed
    |
    +-- 权威校验 validate_request()                         ParamUpdateValidation.h:120-191
    |       1. joint_id 格式正确，且该关节已启用
    |       2. controller_id 与该关节类型匹配
    |       3. parameter_index 在该控制器的参数数量内
    |       4. value 在参数允许范围内
    |       5. 标记为整数的参数必须是整数
    |
    +-- 权威校验失败
    |       不修改 parameters[]
    |       回 UART 0x1B：accepted=0，reason=具体拒绝原因
    |
    +-- 权威校验通过
            如果 controller_id 发生变化：切换控制器并加载该控制器默认参数
            然后执行：parameters[parameter_index] = value
            回 UART 0x1B：accepted=1，reason=accepted
            uart_commands.h:587-628
            |
            v
Nano: 收到 UART 0x1B                             ComsMCU.cpp:135
    └─ 解析 controller_id / parameter_index / accepted / reason
       组装 BLE 'a'（5 个数据）：
       data[0] = joint_id       // 来自 UART 帧头
       data[1] = controller_id
       data[2] = parameter_index
       data[3] = accepted       // 1 成功，0 失败
       data[4] = reason
       ComsMCU.cpp:342-390
            |
            v
         BLE Notify -> App
```

**为什么要分两层校验**：Nano 是 BLE 网关，主要检查消息能否安全转发；Teensy 才拥有从 SD 卡加载的实际关节和控制器配置，因此由 Teensy 决定参数是否真的可以写入。Nano 的预检通过不代表修改成功，只有收到 Teensy 的 `accepted=1` 才表示 `parameters[]` 已经修改。

**成功时的关键副作用**：如果请求中的 `controller_id` 与当前控制器不同，Teensy 会先切换控制器并重新加载该控制器的默认参数，然后再覆盖指定的 `parameters[parameter_index]`。因此切换控制器时，其他参数会恢复默认值，不能只把它理解成“修改一个数组元素”。

拒绝原因枚举见 `ParamUpdateValidation.h:18-27`：`accepted=0 / malformed=1 / joint_mismatch=2 / controller_mismatch=3 / invalid_index=4 / out_of_bounds=5 / not_integer=6`。Nano 预检主要可能产生 `malformed`、`joint_mismatch`、`invalid_index`；`controller_mismatch`、`out_of_bounds` 和 `not_integer` 由 Teensy 的权威校验判定。


### 4.7 错误上报链

```
Joint::run_joint
 └─ correct_status? = {trial_on, fsr_calibration, fsr_refinement}   Joint.cpp:655-658
     └─ _error_manager.run(_joint_data)                             Joint.cpp:659
         └─ 遍历 error_codes，error->check(_data) 成功 → handle()    ErrorManager.h:34-50
             ├─ _motor->set_error()
             └─ ErrorReporter::report(code, joint_id)                Joint.cpp:666
                 └─ UART update_error_code(0x16)                     ErrorReporter.h:48
                     └─ Nano: exo_data->error_code = data[0]         uart_commands.h:682
                         └─ handle_errors(): 变化沿 → BLE ErrorChar   ComsMCU.cpp:266-269
                             └─ Notify "code:joint_id" → App 弹窗      ExoBLE.cpp:344-366
```

> `send_error` 在未连接 BLE 时直接 return（`ExoBLE.cpp:346-349`），且只在错误码**变化**时才发（`ComsMCU.cpp:264-269`），重复同一错误不会重复上报。
> 错误码落地：`uart_commands.h:682-690` 写 `exo_data->error_code` + `error_joint_id`。

### 4.8 BLE 连接与握手（App 侧最容易卡住的一步）

```
Nano 上电 / 断开
 └─ ExoBLE::begin() 结尾 advertising_onoff(true)              ExoBLE.cpp:199
     └─ BLE.advertise()                                        :210

App 连接
 └─ handle_updates() 检测到状态变化                             ExoBLE.cpp:283-296
     ├─ _connected = status；_tx_subscribed = false
     ├─ _handshake_sent_this_connection = false
     ├─ _handshake_payload_pending = true
     └─ advertising_onoff(status == 0)  → 已连接就【停止广播】    :298

App 订阅 TXChar (6E400003)
 └─ BLESubscribed → _on_tx_subscribed → _tx_subscribed = true   ExoBLE.cpp:195 / :368-380

握手条件全部满足：_connected && _tx_subscribed && 未发过
                  && rxBuffer_bulkStr[0] != '\0'                ExoBLE.cpp:302-306
 └─ send_handshake_payload(TXChar)                              ExoBLE.cpp:20-69
     ├─ 先写 "READY"，delay(20 ms)                              :22-24
     └─ 再把 rxBuffer_bulkStr（Teensy 下发的控制器参数 bulk 串）
         去 \r、\n→| 规整后，按 19 字节/块 + 20 ms 间隔分块写出    :18, :60-69
```

**三个必须知道的点**
1. `rxBuffer_bulkStr` 来自 **阶段 A 的 bulk 参数传输**（`GetBulkChar.cpp:14`，`MAX_MESSAGE_SIZE = 25000`，`GetBulkChar.h:9`）。**如果阶段 A 失败（`rxBuffer_bulkStr[0]=='\0'`），握手永远不会触发**，App 看到的现象就是「连上了但一直没数据」。
2. 广播在已连接时是**关闭**的（`ExoBLE.cpp:298`），App 若保留旧连接状态就再也扫不到设备。
3. 握手是 `19 字节 + delay(20ms)`，块数 = 载荷/19，载荷越大握手越慢（25000 字节满载约 1316 块 ≈ 26 s）。


---

## 5. 系统算法

### 5.1 控制器抽象基类 `_Controller`

`Controller.h:60` 起，构造函数 `Controller.cpp:15-164`：

1. 保存 `_id` / `_data`，申请两个 `Time_Helper` tick 上下文（PID 用 + 模拟步态用，`Controller.cpp:20-24`）
2. `utils::get_is_left(_id)` 判左右（`Controller.cpp:27`）
3. **按关节类型把指针绑到 `ExoData` 上**：switch 覆盖 hip/knee/ankle/elbow/arm_1/arm_2 × 左右（`Controller.cpp:37-131`）
4. 绑 `_side_data`（`Controller.cpp:138-145`）
5. 初始化 MFAC 参数（`Controller.cpp:151-163`）

**关键成员**：

| 成员 | 位置 | 说明 |
|---|---|---|
| `_pid_error_sum` | `Controller.h:78` | 积分累加 |
| `_prev_input` / `_prev_de_dt` / `_prev_pid_time` | `Controller.h:79-81` | 微分用 |
| `_pid(cmd, meas, P, I, D)` | `Controller.h:95` / `Controller.cpp:207` | 统一闭环实现 |
| `_get_percent_gait(sim)` | `Controller.h:102` / `Controller.cpp:274` | 步态相位获取 |
| `_pjmc_generic(...)` | `Controller.h:112` / `Controller.cpp:287` | 通用线性插值前馈 |
| `_cf_mfac(ref, meas)` | `Controller.h:125` / `Controller.cpp:178` | MFAC（紧致形式无模型自适应），**全仓库无调用点** |

#### `_pid()` 完整逻辑（`Controller.cpp:207-270`）

```cpp
// ① 扭矩传感器未标定 → 直接返回前馈，退化为开环
if (_joint_data->torque_offset_reading == 0) {
    Serial.print("\nTorque sensor not calibrated. Closed-loop torque control disabled.");
    return cmd;                                       // Controller.cpp:210-213
}
// ② 步长：期望 1/500 s = 2000 µs，容差 10%
const float expected_us = (1.0f / LOOP_FREQ_HZ) * 1000000.0f;        // :214
const float dt_us  = _t_helper->tick(_t_helper_context);             // :215
const bool  time_good = (dt_us > 0) && (dt_us <= expected_us * 1.1); // :216
// ③ 误差与积分（仅 i_gain≠0 且 time_good 时累加；否则清零）
float error_val = cmd - measurement;                                 // :220
if (i_gain != 0 && time_good) _pid_error_sum += error_val * dt_s;    // :223-229
// ④ 非活动状态或用户暂停 → 清积分
if (_data->user_paused || !active_trial) _pid_error_sum = 0;         // :236-243
// ⑤ 微分作用在【测量值】上，不是误差：
//    _prev_input 保存的就是上一拍的 measurement（:260），所以
//    de_dt = -(measurement - _prev_input)/dt = -d(meas)/dt
//    而真·误差微分 d(error)/dt = d(cmd)/dt - d(meas)/dt，代码少了 d(cmd)/dt 这一项
de_dt = -(measurement - _prev_input) / dt_s;                         // :251
// ⑥ 返回 P+I+D，不含前馈 —— 调用方自己写  cmd = cmd_ff + _pid(...)
return p_gain*error_val + i_gain*_pid_error_sum + d_gain*de_dt;      // :263-268
```

> **三个必须记住的坑**
> 1. **`torque_offset_reading == 0` 时 PID 自动失效** → 扭矩传感器没标定就开 PID，力矩会「开环乱冲」。
> 2. **积分只在 `i_gain ≠ 0` 时累积**，设 `I=0` 等于把历史积分清掉。
> 3. **D 项是 derivative-on-measurement，不是教科书的 `d(error)/dt`**。本函数 `error = cmd - measurement`（`:220`），真·误差微分应为 `d(cmd)/dt - d(meas)/dt`，而代码只算 `-d(meas)/dt`，恰好差一个 `d(cmd)/dt` 项。三种情况对比：
>
>    | 场景 | 真·d(error)/dt | 本实现的 de_dt |
>    |---|---|---|
>    | `cmd` 不变，`meas` 在动 | `-d(meas)/dt` | 相同（此时就是误差的微分） |
>    | `cmd` 跳变、`meas` 还没动 | 巨大（微分踢） | `0` ← 不踢，这正是目的 |
>    | `cmd` 与 `meas` 同步变、误差恒定 | `0` | `-d(meas)/dt` ≠ 0 |
>
>    本项目 `cmd` 每拍都随前馈（FSR / 步态相位）变化，所以 D 项实际等效于对测量值的**纯阻尼** `-Kd·d(meas)/dt`，调参时不要套教科书公式。

#### `_get_percent_gait()` 的命名陷阱（`Controller.cpp:274-283`）

```cpp
float _Controller::_get_percent_gait(bool simulate)
{
    if (!simulate)
        return _side_data->percent_stance;   // ← 实机分支：返回的不是 percent_gait！
    // 仿真分支：自造一个周期 1 秒、0→100 循环的锯齿相位
    _sim_elapsed_us += _t_helper->tick(_sim_gait_context);
    return fmodf(_sim_elapsed_us, 1000000.0f) / 1000000.0f * 100.0f;
}
```

**函数叫 percent_gait，返回的却不是 `percent_gait`。** `SideData` 里有两个长得很像、语义却完全不同的字段：

| 字段 | 从哪一刻算起 | 除以哪段时长 | 含义 |
|---|---|---|---|
| `percent_gait` | 足跟触地 `_ground_strike_timestamp` | 整个步态周期 `expected_step_duration` | 完整步态相位 0~100% |
| `percent_stance` | 脚趾触地 `_toe_strike_timestamp` | **仅支撑相** `expected_stance_duration` | 支撑相进度，脚一离地（`toe_stance==0`）立即归 0 |

两者**零点不同、分母不同**——同一条样条曲线用错字段，整条曲线会整体错位。注意看各调用方：

- ZhangCollins（`:741`）、FranksCollinsHip（`:985`）经由本函数拿到的**实际是 percent_stance**，但它们的参数全叫 `start_percent_gait`、`trough_percent_gait`……别被参数名骗了；
- 真正做了二选一的是 Spline（`:843`）：`use_percent_gait ? percent_gait : percent_stance`（默认 0 = 老的 percent_stance）。

**返回值边界**（来龙去脉都有代码可查）：

- **`-1` 从哪来**：`Side::_calc_percent_stance()` 先初始化 `-1`，只有 `expected_stance_duration > 0`（支撑相时长已估计出来）才计算，否则原样返回 `-1`（`Side.cpp:336-349`）；`SideData` 初始值同样是 `-1`（`SideData.cpp:21`）。`_get_percent_gait(false)` 原样透传（`:277`）。
- **`-1` → 0 力矩**（消费端两条路径）：
  - ZhangCollins：`_spline_generation` 的范围检查 `if (percent_gait < x[0] || percent_gait > x[2]) u = 0;`（`:794-797`），`-1` 落在节点 `x[0] = peak_time - rise_time` 之外 → 前馈为 0；
  - FranksCollinsHip：`-1` 永远满足不了 `percent_gait >= start_percent_gait`（`:989`），`last_start_time` 保持 `-1` → 一直 `return 0;`（`:1008-1011`）。
- **`0~100` 为正常相位**：`min(percent_stance, 100)` 封顶（`Side.cpp:342`），脚离地（`toe_stance==0`）时强制归 0（`:345-348`）。

> **仿真分支小坑**：`_sim_elapsed_us` 持续累加微秒，`float` 约 16.7 秒后精度开始丢失，长时间运行相位会漂。建议取模后写回：`_sim_elapsed_us = fmodf(_sim_elapsed_us, 1000000.0f);`

#### `_pjmc_generic()`（`Controller.cpp:287-299`）

```cpp
if (fsr_threshold == 1) return 0;            // ① 阈值=1 会除零，约定当作"关闭"返回 0
slope          = (setpoint_positive - setpoint_negative) / (1 - fsr_threshold);
prescribed_val = setpoint_positive - slope * (current_fsr - fsr_threshold);
return prescribed_val;                       // ④ 函数内部不限幅
```

**一句话**：把脚底压力 `current_fsr` 映射成力矩指令的**一条直线**，它固定穿过两点：

- 压力 = `fsr_threshold` → 输出 `setpoint_positive`
- 压力 = 满量程 `1.0` → 输出 `setpoint_negative`
- 区间**之外**（压力更低或更高）继续按同一条直线外推，函数内部不会自动刹车。

**代入真实调用**（SPV2 `:2747` / PJMC_PLUS `:2955`，传入 `setpoint_positive = dorsi_setpoint` 背屈、`setpoint_negative = -plantar_setpoint` 跖屈）：

| 脚底压力 | 函数原始输出 | 调用方处理之后 |
|---|---|---|
| `< 阈值` | 外推，比背屈设定还大 | 被 `min(dorsi_setpoint, cmd)` 压回 → 恒为背屈设定 |
| `阈值 ~ 1.0` | 背屈 → 跖屈线性过渡 | 透传 |
| `> 1.0` | 继续向跖屈方向外推（数值更负） | SPV2 靠 `constrain(-45, 3)` 兜底（`:2751`）；PJMC_PLUS **没有这层兜底**，仅靠输入 `constrain(fsr, 0, 1.5)` 挡住 |

**"不限幅"的含义**：这个函数只负责算形状，安全完全靠调用方自己限幅。**二次开发新增调用点时必须补上 `min(...)` / `constrain(...)`，裸调会输出任意大的力矩。** 阈值来自参数 `timing_threshold / 100`，物理含义是"脚底压到多实，才开始从背屈设定转向跖屈"。

### 5.2 14 个控制器速查

| # | 控制器 | 关节 | 构造 / `calc_motor_cmd()` | 算法要点 |
|---|---|---|---|---|
| 1 | **ZeroTorque** | 全部 | `Controller.cpp:303` / `:313` | `cmd_ff=0`；`use_pid` 时 `0 + _pid(0, torque, P,I,D)`（零力矩阻尼） |
| 2 | **ConstantTorque** | 全部 | `:1142` / `:1157` | `cmd_ff = ±amplitude`；设定值切换期用 α=1 旁路滤波加速跟随（`:1186-1216`） |
| 3 | **Step** | 全部 | `:1730` / `:1754` | 阶跃波形 `amplitude/duration/repetitions/spacing`；暂停时 `reset_integral()`（`:1779`） |
| 4 | **Chirp** | 全部 | `Controller.cpp:1617` / `:1630` | 扫频 `A·sin(2πft)+offset`，f 在 `[start,end]` 线性爬升；**仅左侧关节执行**，右侧恒 0（`:1632/1718`） |
| 5 | **ProportionalJointMoment (PJMC)** | 踝 | `:561` / `:575` | 支撑相 `cmd = scaled_fsr · stance_max`，摆动相常数 `swing_max`；带 `kf` 自适应前馈（夹在 `[0.75,1.25]`，`:637-641`）与可选增益调度 `GS_Flag`（`:671-683`） |
| 6 | **PJMC_PLUS** | 踝 | `:2939` / `:2947` | 前馈用 `_pjmc_generic`，力矩 `ewma(0.5)`，未标定则开环（`:2971-2974`） |
| 7 | **SPV2** | 踝 | `:2239` / `:2657` | 变刚度悬架 + 舵机（pin 26/27）；**仅右侧执行**（`:2661`）；`_pjmc_generic` 前馈 + 限幅 `[-45, 3]`（`:2751`）；PID 增益按 `cmd_ff` 分档缩放（`:2780-2789`） |
| 8 | **TREC** | 踝 | `:340` / `:465` | 四段合成：① Generic PJMC ② 悬架弹簧-阻尼 `max(k·Δ − b·v, 0)` ③ 摆动期 sigmoid 抑制 ④ Propulsive 推进；`cmd_ff = −(support+generic+propulsive)`，闭环 **I 恒为 0**，硬限幅 `±35 Nm`（`:541`） |
| 9 | **ZhangCollins** | 踝 | `:725` / `:737` | 三节点样条力矩曲线（`peak_time/rise_time/fall_time/peak_torque`） |
| 10 | **Spline** | 踝/髋/臂 | `:824` / `:832` | 5 点自然三次样条，硬限幅 `±15 Nm`（`:865`）；**唯一没有文档的控制器** |
| 11 | **FranksCollinsHip** | 髋 | `:968` / `:980` | 伸展 + 屈曲两条样条合成；**相位重映射**避免足跟着地瞬间力矩跳变（`:989-1014`）；闭环 I 恒 0 |
| 12 | **ProportionalHipMoment (PHMC)** | 髋 | `:1904` / `:1945` | 三状态机（晚摆/支撑/早摆，`:1952-2151`）+ FSR 比例因子 `fs = heel_fsr − 0.25·toe_fsr`；**纯开环**（`:2227-2234`） |
| 13 | **ElbowMinMax** | 肘 | `:1246` / `:1287` | 手套 FSR 三态判定（屈/伸/无力矩）+ 弹簧型三次力矩剖面；手动/自动标定（`:1301-1388`） |
| 14 | **CalibrManager** | 全部 | `:1524` / `:1534` | 自检用，恒输出 3.5 Nm（Maxon 100）；**无参数文件**，切换会报 file_not_found |

**统一约定**：前馈写 `_controller_data->ff_setpoint`，最终命令写 `setpoint/filtered_setpoint`，绘图用 `desired_torque`；力矩读数普遍先 `utils::ewma()` 低通（`Utilities.cpp:312`）；闭环统一为 `cmd = cmd_ff + _pid(...)`。

#### 使用场景与运动效果（逐个核对过代码）

| # | 控制器 | 主要使用场景 | 外骨骼怎么动 |
|---|---|---|---|
| 1 | **ZeroTorque** | 上电默认、待机、试验间隙、一切安全兜底 | 关节**零力矩自由摆动**（透明模式）；开 `use_pid` 时主动把力矩压回 0，D 项相当于阻尼器，压住关节晃动 |
| 2 | **ConstantTorque** | 力矩标定、传感器/电机链路验证、开环特性测试 | 持续输出恒定力矩（`direction` 选屈/伸方向），把关节**匀速推向一侧**；FSR 标定期自动归 0（`:1163`）；设定值切换瞬间旁路滤波（α=1）加快跟随 |
| 3 | **Step** | 阶跃响应测试（测上升时间、超调、滞后） | 按 `幅值→0→间隔→…` 重复，关节被**反复"猛地施力—松开"**；暂停或非试验状态立即归零并清积分（`:1768-1780`） |
| 4 | **Chirp** | 频率响应辨识（测被控对象 Bode 图） | 左侧关节输出频率从 `start` 线性爬到 `end` 的正弦力矩，关节做**幅度不变、越来越快的往复摆**；**仅左侧执行，右侧恒 0**（`:1632/1718`，单侧扫频保安全） |
| 5 | **PJMC** | 踝关节步行助力/阻力的主力实验控制器 | 支撑相（脚踩地）力矩**随脚底压力成比例**增大到 `stance_max`，摆动相恒定 `swing_max`——**蹬地越用力助推越大**；`is_assistance` 切换助力/阻力；`kf` 每步按"上步实测/设定峰值比"自适应微调（夹 [0.75,1.25]） |
| 6 | **PJMC_PLUS** | 简化版比例踝助力（去掉摆动相分支） | 脚底压力越过阈值后，力矩**从背屈设定线性过渡到跖屈设定**——触地期托住、蹬地期推进；力矩读数 `ewma(0.5)` 闭环跟踪，未标定则退化开环 |
| 7 | **SPV2** | 变刚度踝"悬架"研究（结构上还带舵机调刚度，pin 26/27） | 像汽车悬架：脚底压上后按**弹簧-阻尼规律托住踝角度**，叠加比例前馈；输出增大时 PID 增益分档缩放；**仅右侧执行**（`:2661`） |
| 8 | **TREC** | 研究型踝助力（三成分合成的最新方案） | 支撑期"**弹簧悬架**"托踝 + 比例推力 + **推进项**（正速度反馈，蹬得越快推得越猛）三者叠加；摆动期用 sigmoid 把弹簧/推进力掐掉不干扰抬脚；闭环 ±35 Nm 限幅 |
| 9 | **ZhangCollins** | 复现文献 Zhang-Collins 踝力矩曲线 | 按步态相位沿三节点样条输出**先背屈、后跖屈**的力矩曲线，与步态节律同步的助力；相位未就绪（-1）时输出 0 |
| 10 | **Spline** | 最通用：任意形状的相位-力矩曲线试验（踝/髋/臂） | 5 个可调节点画出**任意形状**的"相位→力矩"曲线（±15 Nm 内），关节按你画的曲线摆；也是唯一没有文档的控制器 |
| 11 | **FranksCollinsHip** | 髋关节步态助力（复现 Franks-Collins 髋力矩文献） | 支撑期**伸髋**（把身体往前推）、摆动期**屈髋**（提腿向前摆），两条样条拼成与步态同步的髋力矩；细节见下方髋关节专题 |
| 12 | **PHMC** | 髋助力的简易方案（**不需要**步态估计） | 脚跟着地→随压力给**伸髋**力矩，蹬离→**屈髋**提腿，大小与足底压力成比例；三状态机自判相位；细节见髋关节专题 |
| 13 | **ElbowMinMax** | 上肢肘外骨骼，数据手套控制 | 手套**屈传感触发→屈肘方向力矩**、掌侧触发→伸肘方向、都无力→0（三态判定，`:1416-1451`）；可选弹簧剖面让力矩**随肘角度越大越硬**（三次多项式，`:1473`）；带 10 s 手动/预置自动标定 |
| 14 | **CalibrManager** | 出厂/现场自检，核对力矩读数 | 试验状态下恒输出 **3.5 Nm**（Maxon 为 100）小力矩让关节持续受力，串口打印角度/力矩/命令三元组供核对；非试验或暂停时归 0 |

> **怎么选**：安全待机 → `ZeroTorque`；测系统特性 → `Step`（时域）/ `Chirp`（频域）；踝部步行助力 → `PJMC` 系 / `TREC` / `SPV2` / `ZhangCollins`；髋部步行助力 → `FranksCollinsHip` / `PHMC`；上肢 → `ElbowMinMax`；自检 → `CalibrManager`。

#### 髋关节控制器专题（下肢外骨骼）

上表 14 个控制器是全部关节混在一起的，**髋关节实际只能选 9 种**（enum `hip_controllers`，`ParseIni.h:152`，键名见 `:488-498`）：

- **算法类：`franks_collins_hip`、`phmc`**，`spline`（通用，也可用于髋）
- 通用/测试类：`zero_torque`、`constant_torque`、`step`、`chirp`、`calibr_manager`、`disabled`

**控制器怎么被运行**（500 Hz 主循环）：

```
Exo::run()（每 2 ms）
 └─ HipJoint::run_joint()                          Joint.cpp:642
      ① setpoint = _controller->calc_motor_cmd()       :652   ← 算力矩
      ② _motor->on_off() + _enable()                   :674-679
      ③ _motor->transaction(setpoint / gearing)        :682   ← 下发给电机
```

9 个控制器全部**预构造为 `HipJoint` 成员对象**，`set_controller(id)` 只切换 `_controller` 指针（`:705-739`），App 换控制器即时生效，无初始化开销。

##### FranksCollinsHip：步态相位样条前馈 + 可选 PD（`Controller.cpp:980-1099`）

原理：按步态相位查**两条三节点样条**——伸展（负力矩，支撑期）+ 屈曲（正力矩，摆动期）——拼成完整步态力矩曲线。

```
calc_motor_cmd()
 │
 ├─ percent_gait = _get_percent_gait(sim?)                 :985
 │    （实机 = percent_stance，即 §5.1 的命名陷阱）
 ├─ 相位上升沿越过 start_percent_gait？─是→ last_start_time = now   :989
 ├─ last_start_time == -1 ─────────────→ return 0          :1008
 │    （必须先观察到一个完整步态周期，之前不出力）
 ├─ shifted_percent_gait = (now-last_start_time)/expected_duration×100  :1014
 │    （时间零点平移到 start 点，消除足跟着地瞬间的力矩跳变）
 ├─ 扭矩 = 样条(伸展节点, shifted_gait, 峰值 = -ext_peak)    :1075
 │        + 样条(屈曲节点, percent_gait, 峰值 = +flex_peak)
 │    每条样条：相位落在 [node1,node3] 之外 → 输出 0         :1113
 │    节点由参数 peak/rise/fall/mid_time 算出                :1030-1060
 ├─ ff_setpoint = torque_cmd                                :1081
 ├─ use_pid? ─是→ cmd = ff + _pid(ff, ewma(torque,α=1), P, I=0, D)  :1088
 │                  （I 恒传 0，实际是 PD；α=1 等于不滤波）
 │          └否→ cmd = ff（纯开环）
 └─ return cmd
```

##### PHMC：FSR 三状态机 + 比例输出，纯开环（`Controller.cpp:1945-2235`）

原理：**不依赖步态估计**，纯靠 toe/heel 两个 FSR 自判三个状态；输出 = 状态相关比例 × 伸/屈设定值。

```
calc_motor_cmd()
 │
 ├─ switch(state) 三状态机（所有状态切换需连续 3 拍确认，防抖）  :1952-2151
 │
 │   ┌─ 状态1 晚摆 ──────────────────────────────────────────┐
 │   │ setpoint 线性爬向 0.6×extension_setpoint         :1964 │
 │   │ toe_fsr>0.03 或 heel_stance>0.03 连续3拍 ──► 状态2      │
 │   ├─ 状态2 支撑 ──────────────────────────────────────────┤
 │   │ fs = heel_fsr − 0.25×toe_fsr                   :2157 │
 │   │ 早支撑(fs↑): ratio = 0.6 + 0.4·fs               :2196 │
 │   │ 晚支撑(fs<0 且 fs↓): ratio = 2·fs                :2171 │
 │   │ 离地过渡: ratio = 三次插值式 f(t)                  :2188 │
 │   │ fs≤0 → setpoint = ratio×flexion_setpoint        :2210 │
 │   │ fs>0 → setpoint = ratio×extension_setpoint      :2214 │
 │   │ toe≤0.03 且 heel≤0.3 连续3拍 ────────► 状态3            │
 │   ├─ 状态3 早摆 ──────────────────────────────────────────┤
 │   │ t = 本周期过渡进度 / 上周期时长（自适应标度）        :2094 │
 │   │ setpoint = (4·fs_min·0.5 − 0.5·f(t)) × flexion   :2107 │
 │   │ 双足离地且过半摆动 连续3拍 ─────────► 状态1              │
 │   │ 突然触地 ───────────────────────────► 状态2             │
 │   └────────────────────────────────────────────────────┘
 │   安全钳位：|setpoint| > 20 → 清 0                   :1973 / :2110
 │
 ├─ ff_setpoint = setpoint；state/fs 存给上位机绘图       :2219-2225
 └─ cmd = setpoint   ← 不调 _pid，纯开环                  :2228
```

**两者对比**：

| | FranksCollinsHip | PHMC |
|---|---|---|
| 相位从哪来 | 依赖步态估计 `percent_stance` + 时域平移 | FSR 状态机自判，**不需要**步态估计 |
| 力矩形状 | 参数化样条（峰值/时刻可调） | FSR 比例 × 伸/屈设定值 |
| 闭环 | 可选 PD（I 恒 0） | 无，纯开环 |
| 硬依赖 | `expected_step_duration` 正确 | toe/heel 两个 FSR 正确 |

### 5.3 FSR 标定与触地判定

**两阶段标定**：

| 阶段 | 函数 | 窗口/步数 | 位置 |
|---|---|---|---|
| ① 粗标定 min/max | `FSR::calibrate(bool)` | **5000 ms** 内刷新 max/min | `FSR.cpp:38-85`，窗口常量 `FSR.h:103` |
| ② 细化（按步） | `FSR::refine_calibration(bool)` | schmitt 检测步沿，**最多 7 步**，阈值比例 0.33/0.66 | `FSR.cpp:87-149`，常量 `FSR.h:110-112` |

触发入口：`Side::check_calibration()`（`Side.cpp:174-233`）→ 置状态 `fsr_calibration` / `fsr_refinement`。

**触地判定（Schmitt 迟滞）**：

```cpp
// Utilities.cpp:33-45
utils::schmitt_trigger(value, is_high, lower, upper)
//  当前为高 → 必须 > lower 才保持高
//  当前为低 → 必须 > upper 才变高
```

- 阈值常量：`FSR_UPPER_THRESHOLD = 0.25`、`FSR_LOWER_THRESHOLD = 0.15`（`Config.h:56-58`）
- 运行期可通过 BLE `update_FSR_thesholds` 改（`ble_commands.h:419` → `Side.cpp:235`）
- ⚠️ **`_calc_ground_contact()` 只在细化完成后才输出真值**（`FSR.cpp:200-213`），没做细化就永远是 `false` —— 这是「步态相位不工作」最常见的原因。

### 5.4 步态相位计算（`Side.cpp`）

```
read_data()  Side.cpp:103-172
 ├─ heel/toe FSR 读取                             :106-107
 ├─ _check_ground_strike()                        :110 → :241-279
 │    仅当此前 heel 与 toe 均未触地（摆动相）时，
 │    任一 FSR 出现上升沿 → ground_strike=true，记 millis() 时间戳
 ├─ ground_strike → _update_expected_duration()   :113-116 → :370
 ├─ _check_toe_off() / _check_toe_on()            :119-120 → :281-313
 │    toe_stance 下降沿 = 趋向摆动，上升沿 = 支撑开始
 │    → 更新期望支撑时长 :430 / 期望摆动时长 :491
 └─ 三个相位（未建立期望时长时返回 -1）：
      percent_gait   = 100·(millis − ground_strike_ts) / expected_step_duration    :315-331
      percent_stance = 100·(millis − toe_strike_ts)    / expected_stance_duration  :333-350
      percent_swing  = 100·(millis − toe_off_ts)       / expected_swing_duration   :352-368
```

- 期望时长 = 最近 **3 步**滑动平均（`_num_steps_avg = 3`，`Side.h:181`）
- 所有相位都饱和到 100%
- 控制器实际消费的是 `_get_percent_gait()` → `percent_stance`（见 §5.1 陷阱）

### 5.5 控制器参数：从 SD 卡 CSV 到 `calc_motor_cmd()`

**完整链路**：

```
SDCard/<joint>Controllers/<name>.csv
  → set_controller_params(joint_id, controller_id, set_num, exo_data)   ParamsFromSD.cpp:42
      文件名来自 controller_parameter_filenames::<joint>[controller_id]  ParamsFromSD.h:43
  → exo_data-><side>.<joint>.controller.parameters[0..21]                ParamsFromSD.cpp:192/225
  → _Controller 构造时通过 _controller_data 指针绑定                      Controller.cpp:37-131
  → calc_motor_cmd() 里 _controller_data->parameters[controller_defs::x::y_idx]
```

**CSV 格式（纯位置解析，列名不参与逻辑！）**：

| 行 | 内容 | 是否解析 |
|---|---|---|
| 第 1 行 | 首格 = **表头行数**（全部为 `5`） | 读首格 `ParamsFromSD.cpp:103` |
| 第 2 行 | 首格 = **本组参数个数** | 读首格 `ParamsFromSD.cpp:117` |
| 第 3-4 行 | 人读注释 | 跳过 |
| 第 5 行 | 列名标签 | **跳过，纯注释** |
| 第 6 行起 | 参数数据，每行 1 组；**第 1 组为默认值** | 填入 `parameters[]` `ParamsFromSD.cpp:161-231` |

> ⚠️ **两个必看坑**
> 1. 解析会**恒填满 22 个槽位**，若 CSV 第 2 行声明的个数 < `num_parameter`，**尾部参数会被静默写 0**（`ParamsFromSD.cpp:171-195`）。
> 2. 因为列名不解析，**列名写错不报错但会误导改参数的人**。权威永远是 `ControllerData.h` 的 idx。已知：`zhangCollins.csv` 第 6/7 列标签与代码 idx 5/6 互换（代码 `sim_gait=5, use_pid=6`，`ControllerData.h:59-60`）→ 按表头开 PID 实际开的是「模拟步态」。

### 5.6 电机层

**类层次**（`Motor.h`）：

```
_Motor (Motor.h:38)              抽象基类：read_data/send_data/transaction/on_off/enable/zero
├── NullMotor     (Motor.h:119)  不使用的关节
├── MaxonMotor    (Motor.h:137)  非 CAN（PWM+电流），构造 `Motor.cpp:685` / transaction `:695`
└── _CANMotor     (Motor.h:176)  CAN 通用
    ├── AK60      (_I_MAX=22.0, _V_MAX=41.87)   Motor.cpp:543
    ├── AK60v1_1  (_I_MAX=13.5, _V_MAX=23.04)   Motor.cpp:563
    ├── AK80      (_I_MAX=24.0, _V_MAX=25.65)   Motor.cpp:583
    ├── AK70      (_I_MAX=23.2, _V_MAX=15.5)    Motor.cpp:603
    ├── AK60v3    (_I_MAX=10.3, _V_MAX=48.0)    Motor.cpp:623   扩展帧/新格式
    ├── AK45_36   (_I_MAX=6.5,  _V_MAX=5.44)    Motor.cpp:645
    └── AK45_10   (_I_MAX=6.5,  _V_MAX=18.85)   Motor.cpp:665
```

**`_CANMotor::transaction(torque)` 三步**（`Motor.cpp:143-149`）：

```
send_data(torque)  →  read_data()  →  check_response()
```

`send_data()` 的字段映射（`Motor.cpp:214-317`）：

```cpp
t_ff    = torque;
current = torque / get_Kt();                        // :224-225  力矩 → 电流
// 方向由 flip_direction 决定正负                          :222
// 饱和裁剪：p ∈ ±_P_MAX, v ∈ ±_V_MAX, kp ∈ [0,500], kd ∈ [0,5], i ∈ ±_I_MAX   :227-231
// 量化：p 16bit，v/kp/kd/i 各 12bit                       :233-237  (_float_to_uint :509)

// 旧 AK 标准帧帧布局（:257-269）：
//   buf[0..1]=p, buf[2..3]=v, buf[3..4]=kp, buf[5..6]=kd, buf[6..7]=i
// AK60v3 扩展帧帧布局（:244-256）：
//   flags.extended=1, id=(8<<8)|motor_id, 顺序 kp/kd/p/v/i

if (enabled) can->send(msg);                         // :277-282
else if (_prev_motor_enabled) 发一帧全零（防止电机保持最后指令）  :283-315
```

**使能/失能**（`Motor.cpp:394-454`）：发使能帧 `buf[0..6]=0xFF`、`buf[7]=0xFC`（使能）/ `0xFD`（失能），发后 `delayMicroseconds(500)` 再 `read_data()`，以 `timeout_count==0` 判定成功。归零帧 `buf[7]=0xFE`（`Motor.cpp:456`）。

**失能自动恢复**：`check_response()`（`Motor.cpp:319-349`）维护 25 点电流滑窗，方差过低且当前 disabled 时自动 `enable(true)`。

### 5.7 标定流程时序（`HEADLESS` 模式为例）

```
上电
 │
 ├─ setup(): ini_parser 读 SD → 拼 bulk → 发给 Nano          ExoCode.cpp:66-72
 ├─ loop() 首圈:
 │   ├─ wait_for_get_config（等 Nano 索要配置）               ExoCode.cpp:135
 │   ├─ 各 is_used 关节: is_on=true, kp=kd=0                 ExoCode.cpp:168-382
 │   ├─ set_status(motor_start_up) + 10 ms 延时               ExoCode.cpp:390-411
 │   └─ HEADLESS: 设参数 → 先跑 zero_torque
 │                 calibrate_torque_sensor=true, enabled=true  ExoCode.cpp:418-469
 │
 ├─ 【静态标定】TorqueSensor::calibrate()
 │   1000 ms 窗口内采样取平均（TorqueSensor.h:70）
 │   换算常量 AI_CNT_TO_V = 3.3/4096, TRQ_V_TO_NM = 53.70（Config.h:77-78）
 │   期间状态 = torque_calibration（黄灯）
 │   完成 → set_status(test)                                  ExoCode.cpp:522-531
 │
 ├─ 等待 10 s（pause_after_static_calibration_ms）             ExoCode.cpp:485
 │   ← 给受试者时间开始行走
 │
 ├─ 【动态标定】do_calibration_toe/heel_fsr = true             ExoCode.cpp:540-554
 │   ① calibrate()        5000 ms 粗标定
 │   ② refine_calibration() 最多 7 步细化
 │   期间状态 = fsr_calibration → fsr_refinement（品红灯）
 │
 └─ 四个 FSR 标定标志全清 → 把各关节 controller 设为 config 默认值
     set_controller(...)                                      ExoCode.cpp:560-656
     dynamic_calibration_done = true → 稳态，只跑 exo.run()
```

> **App 模式**下同样的流程由 UART/BLE 命令触发：
> `update_cal_trq_sensor` → `ExoData::start_pretrial_cal()`（`uart_commands.h:326`）；
> `update_cal_fsr`（`uart_commands.h:335`）、`update_refine_fsr`（`:349`）、`update_motor_enable_disable`（`:361`）。
> BLE 字符：`'H'` 标扭矩、`'L'` 标 FSR、`'E'` 开始、`'G'` 停止。

---

## 6. 二次开发必掌握的关键代码与流程

> 本章是「上手必读」清单：改任何东西之前，先在这里找到对应入口。

### 6.1 修改一个控制器参数（App 实时改，不重启）

**完整调用链**（唯一权威路径，4 层，每层都有校验）：

```
Python GUI  slider 拖动
 └─ 服务层 → QtExoDeviceManager 发 'f'
      4 个 double: data[0]=joint_id, [1]=controller_id, [2]=param_index, [3]=value
      ⚠ joint_id 是位掩码（left=0x40 | hip=0x01 → left_hip = 65，见 ParseIni.h:122-148）
        controller_id 从 1 开始（disabled = 1，见 ParseIni.h:154）
 ────────────────────────────────────────────────────────────────
 Nano  ble_commands.h:430  ble_handlers::update_param
      预检：消息完整 / 路由字段是整数 / joint 存在 / index 不越界
        （validate_forwardable_request，ParamUpdateValidation.h:194）
      通过 → ble_commands.h:482-490 发 UART update_controller_param(0x14)
 ────────────────────────────────────────────────────────────────
 Teensy uart_commands.h:609  update_controller_param
      权威校验 validate_request（uart_commands.h:629 → ParamUpdateValidation.h:120-191）
        joint 已启用 → controller 匹配 → idx < num_parameter → 值在 bounds 内 → 整数性
      通过 → parameters[idx] = value；否则保持原值
      回发 update_controller_param_ack(0x1B)（uart_commands.h:587 生成，含 accepted+reason）
 ────────────────────────────────────────────────────────────────
 Nano  ComsMCU.cpp:359 收 ack → :342 组 BLE 'a'(joint,ctrl,idx,accepted,reason)
       → :137 notify → GUI 更新滑块/提示
```

**四个参数在 `ble_commands.h:432-462` 的顺序**：
`data[0]=joint, data[1]=controller, data[2]=param_idx, data[3]=value`

> ⚠️ **跨模块守恒**：控制器 `controller` 用的是 **controller_id**（0=disabled、1=zero_torque…，`ParseIni.h:152-227`），而参数索引用 `controller_defs::<name>::<param>_idx`。两者不可混用。

### 6.2 新增一个控制器（11 步清单）

官方 11 篇 `Documentation/AddingNew/` 的可执行摘要：

| # | 步骤 | 文件 / 位置 | 备注 |
|---|---|---|---|
| 1 | 定义参数个数与下标 | `ControllerData.h` 末尾**新增** namespace：`num_parameter` + 各 `*_idx` | **禁止改已有枚举的数值**（与 SD CSV、App 参数位一一对齐）。若 `num_parameter > 22`，必须同时改 `ControllerData.h:244` 的 `max_parameters` |
| 2 | 参数边界表 | `ControllerData.cpp` 加 ① `const ParameterBoundConfig xxx_bounds[...]`（`:66-268`）② `bounds_for_xxx()` 包装（`:270-338`）③ 注册进 `get_parameter_length_for()` 的 switch（`:452-583`）④ 注册进 `get_parameter_bounds_for()` 的 switch（`:585-722`） | **漏加 → App 改参数一律被拒 `out_of_bounds` 或个数查不到** |
| 3 | 声明控制器类 | `Controller.h`（类声明区 `:136-514`，新增类放在一起） | 继承 `class _Controller`（`:36`） |
| 4 | 实现构造 + `calc_motor_cmd()` | `Controller.cpp`（全部 14 个控制器都在这一个文件里，**不要新建 .cpp**） | 必须写 `setpoint`/`ff_setpoint`/`desired_torque`，并处理 `_pid_error_sum` 复位 |
| 5 | 注册控制器 ID | `ParseIni.h` `config_defs::<joint>_controllers` 段（**追加**，不插入） | 同步 `config_map` 的 ini 文本映射 |
| 6 | 参数文件名 | `ParamsFromSD.h` `controller_parameter_filenames` 的 4 个数组各加 1 项 | 数组下标 = controller_id，**必须与步骤 5 的枚举顺序完全一致** |
| 7 | 写 CSV 参数文件 | `SDCard/<joint>Controllers/<新名>.csv` | 格式见 §5.5；第 2 行个数**必须 = 步骤 1 的 `num_parameter`** |
| 8 | 声明控制器成员 | `Joint.h` 对应关节类（如 `Joint.h:160` 的 `Spline _spline;`） | 6 个关节类各自独立，用到哪些就加哪些 |
| 9 | 注册到关节 | `Joint.cpp` ① 构造函数初始化列表（如 `Joint.cpp:747-754`）② `<Joint>::set_controller` 加 `case`（hip `Joint.cpp:705-739`、knee `:921`、ankle `:1158`、elbow `:1394`、arm_1 `:1525`、arm_2 `:1643`） | **只有这一处 switch**，不存在 `Controller::set_controller`。漏加 → `default` 分支打印 `Unkown Controller!` 并回落到 `_zero_torque`（`Joint.cpp:735-738`） |
| 10 | （可选）状态/错误码 | `StatusDefs.h`、`error_codes.h` | 新控制器若要专属状态 |
| 11 | 更新文档 | `Documentation/Controllers/`、`AddingNew/` | |

> **参数初始化不用额外做**：启动时 `ExoCode.cpp:66` → `set_controller_params()`（`ParamsFromSD.cpp:42`）从 CSV 载入；`ExoData::set_default_parameters()`（`ExoData.cpp:164`）在收到 `update_status=trial_on` 时重载（`uart_commands.h:201-211`）。
>
> 建议先用 **`ZeroTorque`（构造 `Controller.cpp:303` / `calc_motor_cmd` `:313`）当模板**——14 个控制器里最短、`setpoint`/`ff_setpoint` 三个字段写得最规范。


### 6.3 新增一个 UART 命令

```
1. uart_commands.h 顶部 static const 加 command_id        uart_commands.h:22-53
2. 加 ID 后必须同步两处 switch：
   ├─ UART_command_utils::handle_msg 分发                 uart_commands.h:864 起
   └─ UART_command_handlers::<名字>() 实现                 uart_commands.h:201 起
3. 数据布局用 UART_msg_t：data 是 float[128]              UART_msg_t.h:4,12
   索引用 UART_command_enums 里的 enum（不要裸写数字）      uart_commands.h:59-80
4. Nano 侧：_process_complete_gui_command 加 case          ComsMCU.cpp:284 起
   在对应 ble handler 里构造 msg 并 uart_handler->UART_msg(tx_msg)
                                                          参考 ble_commands.h:482-490
```

**⚠️ 帧长与调试陷阱**
- `UART_msg_t.data` 是 **`float[UART_MSG_T_MAX_DATA_LEN=128]`**（`UART_msg_t.h:4,12`），不是字节数组；`len` 是元素个数。单条命令 payload ≤ 128 个 float。
- 但 **UART 接收缓冲只有 `MAX_RX_LEN = 64` 字节**（`UARTHandler.h:30`），超长帧会被截断 —— config 握手的 71 元素帧就在这条边界上（见 §7.3）。
- `handle_msg` 里有**无条件裸 `Serial.print("\nmsg.command:")`**（`uart_commands.h:862-863`），每条消息都会占串口时间，**会拖慢 500 Hz 节拍**，调试完请注释掉。


### 6.4 新增一条 BLE 特征（Char）

```
1. GattDb.h         定义 BLEService / BLECharacteristic 成员       GattDb.h:25-37
2. ExoBLE::begin()  addCharacteristic + addService + 事件绑定       ExoBLE.cpp:163-198
3. ExoBLE.cpp BLEWritten → ble_rx::on_rx_recieved 分发               ExoBLE.cpp:392
4. BleParser::handle_raw_data  按 char 查表设 expecting 收满为止      BleParser.cpp:14
   期望个数表 = ble::commands[]                                    ble_commands.h:74-100
   查询函数   = get_length_for_command()  找不到返回 -1              ble_commands.h:115-129
5. ble_commands.h 加 handler + namespace ble_handlers
6. ComsMCU::_process_complete_gui_command 路由到该 handler            ComsMCU.cpp:277
```

**现有 GATT 数据库（`GattDb.h:25-37`）**：

| 类型 | UUID | 用途 |
|---|---|---|
| Service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` | Nordic UART Service（主数据通道） |
| └ RXChar | `6E400002-...` | App → 固件（`BLEWritten` 事件，`ExoBLE.cpp:191`） |
| └ TXChar | `6E400003-...` | 固件 → App（`BLENotify`，订阅事件 `:195`） |
| Service | `e0271458-8c6a-11ed-...` | 设备信息 |
| └ PCB / Firmware / Device Char | `e0271459/1460/1461-...` | 只读，`ExoBLE.cpp:167-169` 写入 |
| Service | `33b65d42-611c-11ed-...` | 错误上报 |
| └ ErrorChar | `33b65d43-...` | `BLENotify`，`ExoBLE.cpp:365` |

连接参数：`BLE.setConnectionInterval(6, 6)`（`ExoBLE.cpp:198`，6×1.25 ms）；广播仅声明 `UARTService`（`:173`）。


### 6.5 新增一个关节 / 一个电机型号

| 目标 | 需要改的位置 |
|---|---|
| 新关节 | `JointData.h` 加数据成员 → `ExoData.h` 加 `SideData` 成员 → `Side.h/.cpp` 加 `_Joint` 与读写 → `ExoData::for_each_joint()` 加 1 行（`ExoData.h:65-95`，两个重载）+ `ExoData::get_joint_with` 加 case（`ExoData.cpp:99-146`）→ `Exo.cpp` 调用 → `Board.h` 加引脚 → `ParseIni.h` 加 config 下标 → `uart_commands.h` 实时数据段（`uart_commands.h:405-546`）→ `ble_commands.h` joint 范围校验 |
| 新电机型号 | ① 继承 `_CANMotor`（`Motor.h:176`）或 `_Motor`（`Motor.h:38`）② `Motor.cpp` 加构造（`_I_MAX/_V_MAX/_P_MAX/_V_MAX`）③ `Motor.h` 声明 ④ `config_defs::motor` 枚举（`ParseIni.h`）+ `config_map` 加 ini 文本 ⑤ **每个关节构造函数里的 `motor_type` switch 各加一个 `case`**：hip `Joint.cpp:567-624`、knee `:790`、ankle `:1006`、elbow `:1254`、arm_1 `:1454`、arm_2（同构） ⑥ `Board.h` 确认 CAN/使能引脚 |

> ⚠️ **电机选择分散在 6 个关节构造函数里**（`Joint.cpp`），没有统一的 `motor_type → Motor*` 映射表。改了 `config_defs::motor` 枚举却漏加某个关节的 `case`，该关节会走 `default` → `new NullMotor(...)`（`Joint.cpp:618-623`），现象是**这一个关节没反应、其它关节正常**。
> 开关只在 `if (_joint_data->is_used)` 内执行（`Joint.cpp:560`），且 switch 读的是 `left_side`（`:567`，依赖对称性假设，见 `:559` 注释）。

### 6.6 定时器 / 节拍：不要用 `delay()`

| 用途 | 正确做法 | 位置 |
|---|---|---|
| 控制周期 | `if (delta_t < 1800µs) return false` | `Exo.cpp:66` |
| 子周期节拍 | `tick()` 返回微秒差，`dt > 9000µs` 才执行 | `Exo.cpp:106` |
| 拍间隔测量 | `Time_Helper::tick(ctx)` | `Controller.cpp:215` |
| 只要短暂停顿 | `delayMicroseconds()`（CAN 使能后 500µs） | `Motor.cpp:407` |

❌ **禁止在 `Side::run_side()` / `Joint::run_joint()` 里用 `delay()` 或 `millis()` 阻塞** —— 会直接破坏 500 Hz 节拍，现象是 LED 状态乱跳 + 控制抖动。

### 6.7 头文件与宏保护约定

每个 `src/*.cpp` **必须以板卡宏开头**，否则两个固件都会链接失败：

```cpp
#include <Arduino.h>
#if defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)
   ... Teensy 专属 ...
#elif defined(ARDUINO_ARDUINO_NANO33BLE) || defined(ARDUINO_NANO_RP2040_CONNECT)
   ... Nano 专属 ...
#endif
```

参考 `Exo.cpp:16`、`ExoBLE.cpp:1`、`ComsMCU.cpp:14`、`RealTimeI2C.cpp:1`。**板卡无关的代码（`Exo`/`Side`/`Joint`/`Controller`/`Motor`/`ParamsFromSD`）不要加宏**，否则另一侧会缺符号。

### 6.8 日志怎么打开

```cpp
// ExoCode/src/Config.h:41-45
namespace logging
{
    const LogLevel level = LogLevel::Release;   // ← 改成 LogLevel::Debug 才能看到输出
    const int baud_rate = 115200;
}
```

**判定规则**（`Logger.h:18-23`）：`logger::print(msg, level = LogLevel::Debug)`，**只有 `msg_level <= logging::level` 才真正 `Serial.print`**。

| `logging::level`（`Config.h:43`） | 实际效果 |
|---|---|
| `LogLevel::Release`（0，**默认**） | 只放行 `level ≤ 0` 的消息 → **等于静默**（没有调用点用 Release 级） |
| `LogLevel::Error`（1） | 只打印 `Error` |
| `LogLevel::Warn`（2） | 打印 `Error` + `Warn` |
| `LogLevel::Debug`（3） | 打印 `Error` + `Warn` + `Debug` → **这才是"打开日志"** |
| `LogLevel::Disable`（4） | ⚠️ 名不副实：`4 <= 4` 成立，**反而是全开** |

- 枚举定义：`LogLevels.h:4-11` → `Release=0, Error=1, Warn=2, Debug=3, Disable=4`
- 绝大多数调用点用默认 `LogLevel::Debug`，所以**改 `Config.h:43` 为 `LogLevel::Debug` 即可看到它们**
- 快速路：直接 `Serial.print(...)`（`Controller.cpp:211` 就是这么干的），不受此开关影响
- `SIMPLE_DEBUG`（`Config.h:14`）与 `MAIN_DEBUG`（`ExoCode.cpp:13`）是**另一套编译期 `#ifdef` 开关**，与 `logging::level` 无关，两者互不影响
- `logging::baud_rate = 115200`（`Config.h:44`）即串口监视器波特率

---

## 7. 调试、排错与已知问题

### 7.1 现象 → 原因速查

| 现象 | 最可能原因 | 定位方法 |
|---|---|---|
| 上电完全无反应 | 板型选错 / 线是充电线 | 串口 115200 看 `In SIMPLE_DEBUG mode...` |
| 卡在 `setup()` 不动 | **SD 卡读取失败死循环** | 拔 SD 卡看是否跳过；检查 FAT32、根目录有 `config.ini`（`ParseIni.cpp:75/98/119`） |
| Teensy 亮红灯 | 有错误 | 串口 `Simple Debug Mode: Error`，看 §8.2 错误位 |
| Teensy 橙色呼吸 | 电机未上电 / 未使能 | 检查外接电源、`motor.is_on`、`enabled` |
| **Nano 常亮黄灯** | config 握手失败（8 s 超时） | 见 §7.3 |
| 电机不动 | `BOARD_VERSION` 与 PCB 不符 / `motor_type=0` / 未标定扭矩开 PID | `Board.h` 引脚、`config.ini` 的 `hip = AK60v1.1`、看串口扭矩告警 |
| 力矩「开环乱冲」 | 扭矩传感器未标定 → PID 被短路 | `torque_offset_reading==0` 时 `_pid()` 直接返回前馈（`Controller.cpp:210-213`） |
| 步态相位恒 0 / -1 | FSR 没走完细化 → `ground_contact` 恒 false | 触发 `update_refine_fsr`，走 7 步（`FSR.cpp:200-213`） |
| 参数改了不生效 | CSV 第 2 行个数 < `num_parameter` → 尾部被写 0 | 核对 `ControllerData.h` 的 `num_parameter` 与 CSV 第 2 行 |
| 改了 App 参数没变化 | 列名与代码 idx 对不上（如 `zhangCollins.csv`） | 以 `ControllerData.h` 为准，别信 CSV 表头 |
| BLE 连不上 | 广播只在**未连接**状态开启（`advertising_onoff(current_status == 0)`）；App 侧留着旧连接会看不到广播 | `ExoBLE.cpp:298`；先在 App 断开再重连，或复位板子 |
| BLE 连上但无数据 | ① 未完成 TX 订阅 + 握手（须 `rxBuffer_bulkStr[0] != '\0'` 才发 `"READY"`）② Teensy 不在下发实时数据的 4 种状态 | `ExoBLE.cpp:302-312`；`Exo.cpp:106-110` |
| 修改后另一个 MCU 行为变了 | 改了 `src/` 下板卡无关文件 | **两块板都要重烧** |
| `HEADLESS` 编译报错 | `ExoCode.cpp:205/:257` 孤立的 `=` | 删掉这两行 |

### 7.2 调试工具

| 工具 | 用途 |
|---|---|
| `Documentation/Debugging.md` | 官方调试流程 |
| `ExoCode/systemCheck/*` | 单外设自检（电机/FSR/扭矩/UART/SPI/灯/IMU） |
| Teensy Serial Monitor 115200 | 启动日志、`_pid` 未标定告警 |
| Python GUI 内置绘图 | `MAKE_PLOTS` + 运行日志（`ExoData` 直接绘图） |
| `logging::level = Debug` | 打开 `logger::print`（`Config.h:43`） |
| Doxygen（`Doxyfile`） | `html/index.html` 看类关系 |
| `MATLAB/gen_*_CSV.m` 等脚本 | 批量生成/分析 CSV 参数与数据 |

### 7.3 重点：Nano 黄灯（config 握手失败）

**静态分析的可疑点（未上机验证，按优先级排查）**：

```
预期: Nano 收到 71 个 uint8 → msg.len = 71 → 校验通过 → 绿灯
实际: UART_handler::MAX_RX_LEN = 64（UARTHandler.h:30）
      144 字节的完整 config 帧 > 64 字节接收缓冲
      → 若单帧收不齐，msg.len ≠ 71 → 黄灯（uart_commands.h:797/803）
```

**排查顺序**：
1. 先看 Teensy 串口有没有等到 `get_config`（`uart_commands.h:827`）——说明 Teensy 侧没进等待
2. 若 Teensy 也卡住 → 两板波特率不一致，确认都是 `Config.h`/`UARTHandler.h` 的 256000
3. 若 Teensy 正常回包但 Nano 超时 → 缓冲区/帧切分问题，见 §8.3 已知问题

### 7.4 已知问题清单（静态分析发现，未上机验证）

| # | 位置 | 问题 | 影响 |
|---|---|---|---|
| 1 | `ExoCode.cpp:205`、`:257` | `HEADLESS` 块内孤立 `=` | 启用 `HEADLESS` 直接编译失败 |
| 2 | `UARTHandler.h:30` vs config 握手 | `MAX_RX_LEN=64` < 144 字节 config 帧 | 可能是 Nano 黄灯根因 |
| 3 | `RealTimeI2C.cpp:29`、`ComsMCU.cpp:162`、`RealTimeI2C.h:15` | `new T(n)` 被当数组分配（实为单对象） | 越界写，后续随机故障 |
| 4 | `ParseIni.cpp:75/98/119` | SD 失败 `while(1)` 无兜底 | 上电死机，无默认配置 |
| 5 | `uart_commands.h:862-863` | `handle_msg` 每条消息裸 `Serial.print("\nmsg.command:")` | 打断 500 Hz 节拍（约每条 +百 µs） |
| 6 | `Controller.cpp:274` | `_get_percent_gait()` 返回 `percent_stance` | 语义误导 |
| 7 | `ParamsFromSD.cpp:171-195` | 参数个数不足时静默补 0 | 参数被清零无告警 |
| 8 | `zhangCollins.csv` 第 6/7 列 | 表头与 `ControllerData.h:59-60` 互换 | 按表头开 PID 实际开了模拟步态 |
| 9 | `Controller.cpp:1632/1718`（Chirp）、`:2661`（SPV2） | 仅单侧执行 | 双侧对称测试时另一侧不动 |
| 10 | `Controller.cpp:178` `_cf_mfac` | 全仓库无调用点 | MFAC 未接入 |

### 7.5 编译期两个必须记住的常量

```cpp
ini_config::number_of_keys = 71   // ParseIni.h:25 —— config 数组长度
LOOP_FREQ_HZ  = 500               // Config.h:31  —— 控制频率
LOOP_TIME_TOLERANCE = 0.1         // Config.h:32  —— 10% 容差，Exo.cpp:66 用 <1800µs 判断
```

> 改 `number_of_keys` 需**同步**这些地方，漏一处即握手失败：
> 1. `ParseIni.h:25`（定义）
> 2. `uart_commands.h:218`（Teensy 回包 `tx_msg.len`）
> 3. `uart_commands.h:797`（Nano 收到后 `msg.len != number_of_keys` 则重试，8 s 后黄灯）
> 4. `SDCard/config.ini` 实际键数（`ini_parser` 按该常量逐键解析，多一个少一个都会整体错位）
> 5. 上位机（Python GUI / App）按同一长度解包
>
> 数组声明本身（`ExoCode.cpp:47/700`、`ExoData.cpp:22`）都用该常量，会自动跟随，无需手改。

---

## 8. 附录：速查表

### 8.1 UART 命令表（枚举 `uart_commands.h:22-53`，分发 `:864-961`，处理函数 `:142-750`）

约定：**`get_x = 请求/触发（Nano→Teensy），`update_x` = 应答/结果（Teensy→Nano）**；除特别标注外，`update_x` 由 `handle_msg` 分发。

| ID | 名称 | 方向 | 处理函数 | 说明 |
|---|---|---|---|---|
| 0x00 | `empty_msg` | — | `:866` | 空轮询，直接 break |
| 0x01 | `get_controller_params` | N→T | `:142` | 索取控制器参数 bulk |
| 0x02 | `update_controller_params` | T→N | `:169` | bulk 数据 |
| 0x03 | `get_status` | N→T | `:188` | 索取状态 |
| 0x04 | `update_status` | N→T | **`:201`** | 下发状态；若为 `trial_on` 则 `set_default_parameters()`（`:205-209`） |
| 0x05 | `get_config` | N→T | `:213` | Teensy 收到后回 0x06；Nano 侧发起在 `:780`，Teensy 等待在 `:827` |
| 0x06 | `update_config` | T→N | `:270` | `len = number_of_keys (71)`（`:218`） |
| 0x07 / 0x08 | `get/update_cal_trq_sensor` | N→T | `:323` / `:326` | 触发扭矩静态标定 |
| 0x09 / 0x0A | `get/update_cal_fsr` | N→T | `:332` / `:335` | 触发 FSR 粗标定 |
| 0x0B / 0x0C | `get/update_refine_fsr` | N→T | `:346` / `:349` | 触发 FSR 细化（7 步） |
| 0x0D / 0x0E | `get/update_motor_enable_disable` | N→T | `:358` / `:361` | 电机使能开关 |
| 0x0F / 0x10 | `get/update_motor_zero` | N→T | `:370` / `:373` | 电机归零 |
| **0x11** | `get_real_time_data` | **T→N** | `:377`（带 config 重载）/ `:563` | **Teensy 主动发**，由 `Exo.cpp:110-118` 按 `BLE_times::_real_time_msg_delay = 9000 µs` 触发（`Config.h:84`）；可选 I2C 封装 `:548` |
| 0x12 | `update_real_time_data` | T→N | `:569` | |
| 0x13 | `get_controller_param` | — | **无 case** | 枚举存在但未在 `handle_msg` 注册，会落到 `default` 打印 `Unknown Message!`（`:957-959`） |
| 0x14 | `update_controller_param` | N→T | `:609` | 单参数写入 + 校验 |
| 0x15 / 0x16 | `get/update_error_code` | T→N | `:692` / `:682` | 错误码上报（`ErrorReporter` 发 0x16） |
| 0x17 / 0x18 | `get/update_FSR_thesholds` | N→T | `:708` / `:721` | 运行期改 FSR 迟滞阈值 |
| 0x19 | `get_system_reset` | N→T | `:733` | 复位请求 |
| 0x1A | `update_system_reset` | T→N | **无 case**（枚举在 `:51`） | 同样落 `default` |
| 0x1B | `update_controller_param_ack` | T→N | `:675` | 参数写入应答（`accepted`+`reason`），由 `send_controller_param_ack` `:587` 生成 |

> **方向**：N→T = Nano→Teensy（下行），T→N = Teensy→Nano（上行）。
> **常用超时常量**（`Config.h:97-102`）：`UPDATE_PERIOD=1000µs`、`CONT_MCU_TIMEOUT=1000µs`（Teensy 轮询）、`COMS_MCU_TIMEOUT=5000µs`、`CONFIG_TIMEOUT=8000ms`。


### 8.2 状态灯 / 状态码

**Teensy RGB 状态灯**（颜色表 `StatusLed.h:131-143`，图案表 `:148-166`，映射 `_message_colors` `:256-265`）：

| 状态 `status_defs::messages` | RGB {R,G,B} | 视觉效果 |
|---|---|---|
| `off` | {0,0,0} | 灭（常亮） |
| `trial_off` | {0,0,255} | 蓝（常亮） |
| `trial_on` | {0,255,0} | 绿（呼吸 500 ms） |
| `test` | {0,255,0} | 绿（彩虹 4000 ms） |
| `torque_calibration` | {255,255,0} | 黄（常亮） |
| `fsr_calibration` | {255,0,255} | 品红（常亮） |
| `fsr_refinement` | {255,0,255} | 品红（呼吸 250 ms） |
| `motor_start_up` | {255,68,0} | 橙（呼吸 4000 ms） |
| `error` | {255,0,0} | 红（闪烁 250 ms） |
| `warning` | {255,68,0} | 橙（闪烁 250 ms） |

图案类型：`solid=0 / blink=1 / pulse=2 / rainbow=3`（`StatusLed.h:150-153`）；PWM 反相逻辑见 `StatusLed.cpp:127-133`。

**Nano 通信板灯**（`ComsLed`，`ComsLed.cpp`）：
- 上电默认 {0,0,0}（`ComsLed.cpp:13-19`）
- 心跳：`local_sample()` 每圈调 `life_pulse()`，每 **100 次**翻转一次绿/蓝脚（`ComsLed.h:90`、`ComsLed.cpp:45-56`）→ 正常运行时应看到闪烁
- **绿灯 = config 握手成功**（`ExoCode.cpp:776`）；**黄灯 = 8 s 超时**（`ExoCode.cpp:771`）

**状态码 `status_defs::messages`（`StatusDefs.h:25-101`）**

```
正常态：off=0  trial_off=1  trial_on=2  test=3  motor_start_up=7
标定态：torque_calibration=4  fsr_calibration=5  fsr_refinement=6
错误态：error = 1 << (error_bit-1)，error_bit = 4 → error = 8
        具体错误 = (编号 1..35) << 4 | error        StatusDefs.h:42-80
          1-4   各侧 heel/toe FSR
          5-12  各侧关节扭矩传感器
          13-20 各侧关节电机
          21-28 各侧关节控制器
          29-35 占位
警告态：warning_bit = 11，warning = 1<<10，warning_exo_run_time 等  StatusDefs.h:82-99
```

> ⚠️ 这些值是 `uint16_t` 位域，**不要用连续整数比较**，永远引用 `status_defs::messages::*`。
> BLE 错误上报格式 `"<code>:<joint_id>"`（`ExoBLE.cpp:344-366`），由 `ComsMCU::handle_errors` 在变化沿发出（`ComsMCU.cpp:258-269`）。


### 8.3 BLE 命令字符表（字符 `ble_commands.h:39-66`，参数个数 `:74-100`）

**下行（App → 固件，`BleParser` 按个数收满后派发）**

| Char | 名称 | 参数个数 | 作用 |
|---|---|---|---|
| `'E'` | start | 0 | 开始试验（`ble_commands.h:153`） |
| `'G'` | stop | 0 | 停止（`:197`） |
| `'H'` | cal_trq | 0 | 触发扭矩标定 |
| `'L'` | cal_fsr | 0 | 触发 FSR 标定 |
| `'c'` | assist | 0 | 助力模式 |
| `'S'` | resist | 0 | 阻力模式（**不是实时数据**） |
| `'x'` / `'w'` | motors_on / motors_off | 0 | 电机使能开关 |
| `'N'` | mark | 0 | 打标记 |
| `'F'` | new_trq | 4 | 下发新扭矩标定值 |
| `'R'` | new_fsr | 2 | 下发新 FSR 阈值 |
| `'f'` | update_param | 4 | **改控制器参数**（`:430`） |
| `'Z'` | reset_system | 0 | 复位 |

**上行（固件 → App，`ComsMCU::update_gui` / `send_*`）**

| Char | 名称 | 参数个数 | 作用 |
|---|---|---|---|
| `'?'` | send_real_time_data | 11 | 实时数据帧（`ComsMCU.cpp:179`） |
| `'~'` | send_batt | 1 | 电量 |
| `'H'` | send_trq_cal | 2 | 扭矩标定完成 |
| `'n'` | send_cal_done / cal_fsr_finished | 0 | 标定完成通知 |
| `'w'` | send_error_count | 1 | 错误计数 |
| `'s'` | send_step_count | 2 | 步数 |
| `'a'` | param_update_ack | 5 | 参数应答（`ComsMCU.cpp:342`） |

> ⚠️ **同一字符双向复用**：`'H'`、`'w'`、`'n'` 在上下行中含义不同，靠方向区分，改协议时不要复用新字符。
> 参数个数权威表：`ble_commands.h:74-100`，查询函数 `get_length_for_command()`（`ble_commands.h:115-129`，找不到返回 `-1`）。


### 8.4 关键文件索引

| 我想… | 打开 |
|---|---|
| 理解双 MCU 分支 | `ExoCode.cpp:8 / :675 / :839` |
| 改板型引脚 | `src/Board.h` + `src/Config.h:24` |
| 改控制频率/超时 | `src/Config.h:31-32` |
| 改 UART 协议 | `src/UARTHandler.h` + `src/uart_commands.h` |
| 改 BLE 协议 | `src/ExoBLE.cpp` + `src/BleParser.cpp` + `src/ble_commands.h` |
| 改控制器算法 | `src/Controller.cpp`（14 个类） |
| 改参数含义 | `src/ControllerData.h`（idx） + CSV |
| 改参数解析 | `src/ParamsFromSD.cpp` |
| 改步态相位 | `src/Side.cpp:241-368` |
| 改电机指令 | `src/Motor.cpp:143-349` |
| 改实时数据字段 | `src/uart_commands.h:405-546` + `ComsMCU.cpp:154` |
| 新增控制器 | §6.2 十一步 |
| 调日志 | `src/Config.h:43` |

### 8.5 常用命令

```powershell
# 仓库状态
git status; git log --oneline -10

# 文档站本地预览（sphinx）
pip install sphinx sphinx-rtd-theme
sphinx-build -b html Documentation/ReadTheDocs _build/html

# Doxygen 生成类图
doxygen Doxyfile
start html/index.html
```

---

> **文档维护说明**：本文由源码静态阅读整理，`文件:行号` 以当前仓库为准；§7.4 的已知问题为静态分析结论，**上机验证前请先复核**。发现偏差请在 `Documentation/` 下记录并更新本文件。





