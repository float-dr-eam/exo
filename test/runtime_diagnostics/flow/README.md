# FLOW 与 CrashReport 原生回归

测试直接包含实际 `RuntimeDiagnostics.h`，使用本目录 `mocks/Arduino.h` 替代 Arduino 的 `Print`、USB 串口和 `CrashReport`。不连接开发板，不执行电机命令。

在项目根目录的 PowerShell 中运行，需要 PATH 中存在 `g++`。编译产物写入 `.pio`：

```powershell
New-Item -ItemType Directory -Force -Path .pio | Out-Null

g++ -std=c++14 -Wall -Wextra -Werror -DARDUINO_TEENSY41 -Itest/runtime_diagnostics/flow/mocks test/runtime_diagnostics/flow/test_main.cpp -o .pio/test_flow.exe
& .\.pio\test_flow.exe

g++ -std=c++14 -Wall -Wextra -Werror -DARDUINO_TEENSY41 -DRUNTIME_DIAGNOSTICS=0 -Itest/runtime_diagnostics/flow/mocks test/runtime_diagnostics/flow/test_main.cpp -o .pio/test_flow_disabled.exe
& .\.pio\test_flow_disabled.exe

g++ -std=c++14 -Wall -Wextra -Werror -Itest/runtime_diagnostics/flow/mocks test/runtime_diagnostics/flow/test_main.cpp -o .pio/test_flow_other.exe
& .\.pio\test_flow_other.exe
```

三个程序应输出 `PASS`。每条编译命令的 `$LASTEXITCODE` 应为 0；编译失败时先处理错误，避免执行上次编译的旧程序。

覆盖行为：

- 旧 CrashReport 被消费后，文本仍保留在固定 1536 B 缓存中，重复捕获不会覆盖。
- USB 未连接或可写空间为 0 时不发送；每次最多发送 64 B，并服从较小的实际可写空间。
- 超长报告保留截断标记。
- 电机启用后的首个完整控制循环输出 FLOW；保持启用不重复输出，暂停后重新启用会再次触发。
- breadcrumb 编码中的阶段、关节 ID 和毫秒时间正确；USB 关闭仍记录 breadcrumb。
- 关闭诊断和非 Teensy41 平台下，新增接口为空操作。

这是软件行为测试，不验证真实 USB 驱动、缓存刷写时序或故障现场保存。Teensy/Nano 的真实接口兼容性仍应由双板 PlatformIO 编译检查。
