# CAN 路由与真实固件中断绑定回归

2026-11-15新增异步I2C测试（命令均从仓库根目录执行）：

```powershell
g++ -std=c++11 -O2 -Wall -Wextra -Werror -Wno-unused-variable -DARDUINO_TEENSY41 -Itest/runtime_diagnostics/mocks test/runtime_diagnostics/test_i2c_async.cpp -o .pio/test_i2c_async.exe
& .pio/test_i2c_async.exe
# 同一测试另加 -DBOARD_VERSION=3，验证V0.3的Master1端口映射。
```

测试包含实际RealTimeI2C.cpp：固定缓冲寿命、12.54 ms后台传输时前台不等待、忙时丢包、NACK/短写、超时退避/恢复新数据、时钟回绕及控制计时窗口。驱动由桩替换，不模拟真实FIFO中断/总线电气。
`test_i2c.cpp`分别用 `-DARDUINO_TEENSY41` 与 `-DARDUINO_ARDUINO_NANO33BLE`、同样的include路径编译，覆盖旧同步回退和Nano接收路径。
`-Wno-unused-variable`用于现有RealTimeI2C.h中本用例未使用的静态遥测字段。

固件默认Teensy 4.1启用 `REAL_TIME_I2C_ASYNC=1`；构建时定义为0可回退对照。详见[通信方案与实机步骤](../../doc/control/2026-11-15_I2C异步上传与控制器优化计划.md)。

主机队列替身只能验证路由，不能模拟 FlexCAN 库头文件中的文件私有 `_CAN1`。两类检查都需要保留。

在项目根目录执行 CAN 主机回归；**必须包含生产 `CAN.cpp`**：

```powershell
g++ -std=c++11 -Wall -Wextra -Werror -DARDUINO_TEENSY41 -Itest/runtime_diagnostics/mocks -include test/runtime_diagnostics/mocks/CanTestLogger.h test/runtime_diagnostics/test_can.cpp test/runtime_diagnostics/test_can_second.cpp src/src/CAN.cpp -o .pio/test_can.exe
& .\.pio\test_can.exe
```

完成实际 Teensy 构建后，再检查真正链接的 ELF：

```powershell
platformio run -e teensy41
python test/runtime_diagnostics/check_can_isr_linkage.py .pio/build/teensy41/firmware.elf
```

脚本默认从用户目录的 PlatformIO Teensy 工具链查找 `arm-none-eabi-nm.exe`；其他安装位置可用 `--nm` 指定。此项目只使用一条 CAN1，总线状态与 CAN1 ISR 应各保留一份。任一计数不为 1 则退出码为 1。

2026-10-18 实际检查结果：

| 构建 | `_CAN1` 地址 | CAN1 ISR 地址 | 结果 |
|---|---|---|---|
| 修复前，已保存在 `.pio/can_isr_before_fix.elf` | `0x2000bc18`、`0x2000bc14` | `0x0000f878` | FAIL |
| 将实现移入唯一 `CAN.cpp` 后 | `0x2000e52c` | `0x000064a0` | PASS |

另经反汇编确认：旧构造器写 `0x2000bc18`，旧 ISR 读 `0x2000bc14`；新构造器和新 ISR 都引用 `0x2000e52c`。地址会随重新构建改变，数量与归属不应改变。以上检查验证编译和链接行为，不能代替实机 CAN 电气、时序及电机运行验收。

其他回归：`test_i2c.cpp` 覆盖实时 I2C 初始化、边界、恢复和 Nano 邮箱临界区；[flow/README.md](flow/README.md) 描述诊断缓存与启用沿测试。
