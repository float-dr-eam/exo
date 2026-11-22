# OpenExo Qt GUI

2026-10-25 起，GUI 与固件、SD 文件在同一仓库开发。当前目录 `Python_GUI/` 是唯一默认修改位置，不再修改旧的外部副本。

## 启动

在仓库根目录执行，使用安装 GUI 依赖的同一个 Python：

```powershell
python -m pip install -r .\Python_GUI\GUI_requirements.txt
python .\Python_GUI\GUI.py
```

本机已验证的解释器为 `C:\Users\86135\AppData\Local\Programs\Python\Python310\python.exe`。如果默认 `python` 属于其他环境，改用该完整路径执行上述命令。安装命令供准备环境使用，本次迁移检查没有升级依赖。

图片和保存目录按 Python 文件位置定位，不要求从 `Python_GUI/` 内启动。日志、CSV、上次设备和界面设置保存在 `Python_GUI/Saved_Data/`，整个目录作为运行产物忽略；需要保留的实验原始证据另按项目约定归档。

## 配套版本与验证

2026-11-19暂停恢复修复：`motorOff/motorOn`与其他UART串流命令一致使用无需ATT写应答的方式；写入/清理超时不再等待底层取消无限延长。发送完成不代表电机执行确认，故障时仍关闭失效会话，不自动重试Motor ON。15项传输回归及已有串流/电机反馈GUI回归通过，笔记本蓝牙实测待完成。证据、波形与复测步骤见[11月19日报告](../doc/control/2026-11-19_500Hz反馈通信实验与Pause断链分析.md)。

GUI 必须与当前 Nano 的 HS2 握手协议配套使用。只连上 BLE 不等于元数据校验通过，也不等于有新鲜电机反馈。

在仓库根目录执行：

```powershell
python -B .\test\gui_transport\check_gui_transport.py
python -B .\test\runtime_diagnostics\check_gui_stream.py
```

测试默认导入本仓库的 `Python_GUI/`，不搜索桌面上的其他 OpenExo 副本。串流回放默认使用仓库已归档的 `doc/achieve/evidence/2026-10-22/trial_20261022_221751.csv`，不依赖个人的 `Saved_Data` 历史记录。`GUI_STAGE_ROOT` 和 `OPENEXO_GUI_REPLAY_CSV` 仅用于显式指定对照源码或另一份回放数据。

两份脚本不连接设备、不发送真实电机命令；其中超时、静默和断连日志是模拟用例的一部分，以测试退出码及最终 PASS/OK 判断结果。

## 配置和实验

- SD 文件源在仓库 `SDCard/`，需把里面的文件及子目录复制到实物卡根目录，重启读取。
- 当前迁入配置为双髋 AK70v3、默认 Step、无外置力矩传感器、仅翻转左髋方向；Step 仍是两秒输出、五次重复。
- 当前 `zeroTorque.csv` 开启 PID，不能仅凭控制器名称认定是纯零前馈；无传感器检查时应按实验文档准备 PID 关闭的配置。
- 具体操作见[双髋角度速度验收与 FSR 助力测试流程](../doc/guides/双髋角度速度验收与FSR助力测试流程.md)。
