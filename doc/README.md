# OpenExo 文档入口

最近更新：2026-11-19。当前主线：**仅电机反馈 → 相位/DOFC理论对照 → 零输出影子实验**。

最新实测：[11月19日500 Hz反馈通信与Pause分析](control/2026-11-19_500Hz反馈通信实验与Pause断链分析.md)。接电机后异步I2C未拖慢控制，实测约555 Hz；优先修复Pause/Play写应答与超时处理，待笔记本复测。G未锁相、GD因K=0理论力矩为0；此前算法实测见[11月13日报告](control/2026-11-13_双髋编码器影子实验分析.md)。

## 先读这三份

1. **[控制器图解、代码审阅与下一轮实验](control/ENCODER_CONTROL_REVIEW_CN.md)**：先理解公式与图，再按逻辑审24个源码文件。
2. **[主任务表](control/仅电机反馈的髋部外骨骼步态估计与助力控制可行性报告.md)**：唯一任务勾选入口；区分代码、软件测试、实机验收。
3. **[11月6日实现与日志说明](control/2026-11-06_编码器步态影子控制器与P分段日志说明.md)**：参数、P/Pr/ep、G/GD字段和已做的软件验证。

当前设备运行状态以实际烧录、SD配置及新日志确认。11月13日仓库SD源已选`encoderShadow`；电脑文件不等于实物卡内容，部署仍需复制并重启读取。

11月11日补充：[DOFC时延与真实步态图解](control/DOFC_DELAY_AND_GAIT_CN.md)，用公开人体实测数据说明力矩、速度、供能与G/GD；修正“参数修改不影响G”的过度概括。

## 按问题查找

| 你要做什么 | 去哪里 |
|---|---|
| 审新控制器、理解相位、安排零输出实验 | [control/](control/README.md) |
| 理解整机结构、构建、旧FSR控制器 | [guides/](guides/README.md) |
| 查电源、PCB、FSR选型、Nano腰部IMU备选路线 | [hardware/](hardware/README.md) |
| 找10月测试结论、故障修复和早期方案依据 | [achieve/](achieve/README.md) |
| 查原上游英文说明 | [Documentation/](Documentation/README.md) |

## 文件约定

- `control/`：当前控制主线；新增实验结果先回写主任务表，不重复维护另一份勾选表。
- `guides/`：操作与架构参考。旧说明中的控制器/参数不能覆盖当前研究模式的实验要求。
- `hardware/`：硬件专题；腰部IMU融合属于备选扩展，不是仅电机反馈估计器的输入。
- `achieve/`：历史阶段报告和方案记录。归档不表示其中所有远期任务已完成。
- `assets/`：跨专题共用图片、生成脚本及小型公开数据选段；图中分别注明合成输入、公开实测与理论回放，并保留来源与许可。
- `achieve/evidence/`：固定原始证据，保持原样。普通日志仍放被忽略的`doc/log/`和根目录`logs/`。

本次只整理文档、修复链接、补充图解与审阅材料。固件、实物SD、原始证据和原暂存区均未改动。

文件移动只在工作区执行，Git可能同时显示旧路径删除、新路径新增；不是丢失文档。提交时将移动后的文档与链接修复一起核对，本次未自动暂存或提交。

## Windows 命令行

### GUI 使用的 Python 环境

当前电脑检测到的 GUI Python 是：

```powershell
C:\Python315\python.exe
```

不要直接使用不确定的 `pip`；始终使用同一个解释器执行 `python -m pip`，这样可以确保依赖安装到启动 GUI 的环境中。

```powershell
cd C:\Users\Administrator\Desktop\openexo

$python = 'C:\Python315\python.exe'

# 确认实际使用的解释器和版本
& $python -c "import sys; print(sys.executable); print(sys.version)"

# 安装或更新 GUI 依赖
& $python -m pip install -r .\Python_GUI\GUI_requirements.txt

# 验证 GUI 依赖
& $python -c "import PySide6, pyqtgraph, bleak; print('GUI dependencies OK')"

# 启动 GUI
& $python .\Python_GUI\GUI.py
```

如果看到 `PySide6 is required`，说明依赖还没有安装到 `C:\Python315\python.exe`。重新执行上面的安装命令，不要改用其他 Python 的 `pip`。

### PlatformIO 和串口列表

PlatformIO 当前使用的可执行文件是：

```powershell
C:\Users\Administrator\.platformio\penv\Scripts\platformio.exe
```

在任意 PowerShell 窗口中执行：

```powershell
$pio = 'C:\Users\Administrator\.platformio\penv\Scripts\platformio.exe'

# 查看当前串口
& $pio device list
```
```powershell
$pio = 'C:\Users\86135\.platformio\penv\Scripts\platformio.exe'

# 查看当前串口
& $pio device list
```
也可以使用 Windows 自带命令查看串口：

```powershell
Get-CimInstance Win32_SerialPort |
    Select-Object DeviceID, Name, Description, Manufacturer
```

### Teensy 串口日志

请先根据 `device list` 的结果确认端口。下面示例使用 `COM8`：

```powershell
$pio = 'C:\Users\Administrator\.platformio\penv\Scripts\platformio.exe'

& $pio device monitor `
    --port COM8 `
    --baud 115200 `
    --filter time `
    --filter log2file
```
```powershell
$pio = 'C:\Users\86135\.platformio\penv\Scripts\platformio.exe'

& $pio device monitor `
    --port COM5 `
    --baud 115200 `
    --filter time `
    --filter log2file
```
### Nano 串口日志

请在另一个 PowerShell 窗口中执行。下面示例使用 `COM7`：

```powershell
$pio = 'C:\Users\Administrator\.platformio\penv\Scripts\platformio.exe'

& $pio device monitor `
    --port COM7 `
    --baud 115200 `
    --filter time `
    --filter log2file
```
```powershell
$pio = 'C:\Users\86135\.platformio\penv\Scripts\platformio.exe'

& $pio device monitor `
    --port COM9 `
    --baud 115200 `
    --filter time `
    --filter log2file
```

退出串口监视器使用 `Ctrl+C`。同一个 COM 口不能同时被多个串口监视器、Arduino 串口监视器或其他程序占用。
