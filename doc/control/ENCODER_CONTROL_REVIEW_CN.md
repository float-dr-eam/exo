# 仅电机反馈：控制器图解、24文件速审与下一轮实验

## 2026-12-19 · 按一轮反馈审阅新版 GC

从 [Engine::update_phases()](../../src/src/EncoderResearch.h#L46) 进入 [AnglePhase::update()](../../src/src/EncoderAnglePhase.h#L113)。左右各自从髋角找峰谷，下降和上升占比由已走完的圈学习。谷底只暂调本圈速度，正峰才更新历史周期和计数。[第 7 节给出逐函数审阅顺序与验证结果](2026-12-17_双髋频谱与角度主导GC相位回放研究.md#L441)。

**串口先看版本。** `[GC65]/[GC33]` 带 `v=3` 时，`ok/ph/cy/mem` 属于新版 GC，`sym/scy` 是对称基线，`old/ocy` 是旧 GC。下文第 0 节是旧版记录。三组相位都不决定 DOFC 力矩。

## 2026-11-28 · 从主循环审阅独立 DOFC 髋策略（ID 11）

仓库 SD 源现在默认选择 `dofc`。**双髋均选 ID 11 时，Start 后手动摆动机构可以触发真实力矩命令。** 要重做零输出实验，把实物 SD 的 `hipDefaultController` 设为 `encoderShadow`（ID 10）并重启。65 和 33 分别是左右髋的电机地址，两种策略都使用这对地址。下文第 0–6 节记录 ID 10 的设计和实验。

| 每个控制周期 | 代码入口 | 做什么 |
|---|---|---|
| ① 开始一轮 | `Exo::run()` → `++control_pass` → `_update_encoder_research()` | 左右关节共用本轮编号。观察器独立读取编码器并更新 G/GC。两髋选 ID 10 时，`Engine::update()` 还更新影子 GD；选 ID 11 时，`Engine::update_phases()` 只更新相位。 |
| ② 算命令 | `Side::run_side()` → `update_motor_cmds()` → `HipJoint::run_joint()` → `Dofc::calc_motor_cmd()` | `set_controller()` 选中 ID 11。先到的髋分发 CAN 反馈，用 `ExoData::hip_feedback()` 取两侧关节角、速度和位置段，检查配对、参数及许可，由 `BilateralDofc::update()` 更新一次模型。本轮另一髋直接取已算出的本侧力矩。 |
| ③ 发命令 | `_CANMotor::send_data()` → 当前控制器的 `filter_motor_command()` → MIT 打包 | DOFC 再查两侧反馈、位置段、使能、试验和链路，只放行本侧本轮的前馈力矩。影子策略返回五个零。普通控制器默认透传，仍受电机层通用的暂停和故障保护。 |
| ④ 看结果 | `Exo::_log_encoder_research()` | 两髋运行后在 Teensy 主循环统一打印 G、GC 和 GD。控制器内不打印，左右两次调用共用一组诊断。 |

[主循环](../../src/src/Exo.cpp) · [髋关节调度](../../src/src/Joint.cpp) · [DOFC 控制器](../../src/src/Controller.cpp) · [配对、延迟线与力矩公式](../../src/src/EncoderDofc.h) · [CAN 发送](../../src/src/Motor.cpp)

**为什么两次调用只能算一对力矩？** 假设这一轮左髋先进入，算出左 +0.20、右 −0.20 N·m；左髋发命令后 CAN 又分发了一帧正常右髋反馈。右髋仍取 −0.20，新样本留给下一轮计算。如果新反馈报告故障或位置换段，发送前复核会拦住尚未发出的力矩。已经发出的左髋帧无法撤回，两髋分别发送。

**这次移走了什么？** 原来主循环调用 `Engine::prepare()` 为 ID 11 保存快照，髋控制器稍后取用。这个入口和研究引擎的实输出转发函数已删除。实输出的历史、当轮结果和故障锁存归两个 `Dofc` 实例共享的 `powered_dofc`。ID 10 有自己的延迟线，切换到 ID 11 后需要重新预热。Pause 和结束试验分别经 `ExoData::set_user_paused()` 和 `set_status(trial_off)` 清实输出状态。[研究更新](../../src/src/EncoderResearch.h) · [试验状态](../../src/src/ExoData.cpp)

**蓝牙为什么影响 Teensy？** GUI 的 Pause/End 要经过“GUI → BLE → Nano → UART → Teensy”。目前 ID 11 用于 GUI 监督下的试验。Nano 在连接状态变化时上报，连接期间约每 100 ms 重报；Teensy 收到断开，或最近一次已连接报告超过 350 ms，就撤销输出许可。已锁止时，重连本身不能恢复输出。编码器和力矩公式在 Teensy 本地运行。G 仍可记录原始运动，ID 11 下 GC 的有效性沿用试验许可。BLE 仍在线时，这个状态不能识别 GUI 界面卡死。[Nano 上报](../../src/src/ComsMCU.cpp) · [超时定义](../../src/src/ExoData.h) · [Teensy 许可与锁止](../../src/src/ExoData.cpp)

**独立参数。** `hipControllers/dofc.csv` 默认行是 `0.5,100,50,0.5`，依次为增益 K、延迟 ms、低通时间常数 ms、每髋关节命令限幅 N·m。以活动门控全开为例，延迟后的双髋正弦差为 0.4 时，K=0.5 给出 0.20 N·m；正弦差为 1.4 时，计算值 0.70 N·m，限幅后最多 0.50 N·m。算法还限制力矩变化率。GUI 可在静止时分别更新两髋，四项参数一致后重新预热；固件允许 K 在 0–10、`LimitNm` 在 0–1 之间设置。这是软件参数范围，实物可用范围有待测定。[SD 参数](../../SDCard/hipControllers/dofc.csv)

**第一次上固定无人台架。**

1. 核验独立断能，记录夹具力臂和测力计零点。将本版分别烧录 Teensy（`teensy41`）和 Nano（`nano33ble`），将 `SDCard/config.ini` 和 `SDCard/hipControllers/dofc.csv` 按相同目录结构复制到卡根目录，装卡重启。旧 Nano 缺少 ID 11 所需的 BLE 链路状态上报。
2. 打开两板串口，连接 GUI，中立静止 Start。先确认 `[GD] out=1 cfg=1 link=1 lock=0`，静止 `cmdL=cmdR=0`。固定台架上带动双髋交替，比较 `L/R`（关节候选）、`cmdL/R`（关节命令）、`[MC65/33] cmd`（CAN 打包方向的电机命令）和测力计。前两组使用关节坐标，MC 还包含电机配置的方向，实际关节力矩用垂直分力乘力臂核对。
3. 在出现明显候选力矩时停住，测撤力时间。再验证 Pause、单侧反馈过期、断开 BLE 和独立断能，分别记录软件命令归零与外部测力回到基线的时刻。已进入有效输出后若触发锁存，通信恢复仍应为零；排除原因后，经 Pause/Play 或结束并重新开始试验、重新预热再检查。Nano 上报的是 BLE 连接状态，GUI 卡死但 BLE 仍连接须单独判断。

**11 月 28 日软件验证。** 主机回归覆盖左右先后取值、同轮插入新反馈、轮次号回绕、切出再选、失联、位置换段和影子零命令。另用只包含 `EncoderDofc.h` 的程序，从空历史回放 11 月 25 日 20:55:03–13 的 199 对编码器记录。新版 ID 11 的左髋力矩与改前结果逐点相同（七位小数），右髋逐点相反。177 对非零，每髋绝对峰值 0.3171584 N·m。这是约 20 Hz 日志的计算值。实际输出方向、峰值和撤力时间待台架测量。[回归](../../test/encoder_gait/test_research.cpp) · [11 月 25 日实验结果](2026-11-25_双髋零输出行走与串口恢复报告.md)

## 0. 影子控制器第二版与联合测试

两台电机接入时，控制循环已实测约555 Hz，I2C上传约46 Hz。此次升级已通过软件回归和两板编译，等待实机零输出验证。11月19日的GUI Pause/Play修复在同一次实验中检查。[通信与断流证据](2026-11-19_500Hz反馈通信实验与Pause断链分析.md)

| 路径 | 新逻辑 | 日志 |
|---|---|---|
| G 原始运动相位 | 低速且位移很小持续200 ms后取消有效性。周期、中心和幅度按上次周期保留约550–900 ms。恢复要求至少0.018 rad新位移、速度与位移同向，并通过峰间周期校验。高端平台只在确认离开后补记一次 | `[G65]/[G33]` 的 `ph/ok/hz/st`，`[GC65]/[GC33]` 的 `mem` |
| DOFC理论力矩 | 速度和同向位移共同进入活动状态，运行中降低门槛。近期有足够行程和换向时允许缓降，通常从最后运动证据起100 ms内退出，满足换向条件时最多200 ms。延迟历史单独保留650 ms | `[GD]` 的 `gate`、`active`、`warm`、`ok`、`mem`、`L/R` |
| 控制用相位 | 可信峰锚定相位。小幅回退保持进度，大回退或不合理跳变暂停，待可信峰重新锚定。完成一次完整相位推进并经过新可信峰后，累计周期事件 `cy` 加一。平台恢复及重新锚定不计事件 | `[GC65]/[GC33]` 的 `ph/ok/cy`，同步对照原始G |

G的 `ok=0` 时，`ph` 可能仍显示便于审查的原始角，控制相位由 `GC ok` 单独判定。G左右独立。GD需要两侧新鲜反馈和一致参数。某侧反馈故障、失效或换位置段时，清除该侧相位和双侧DOFC历史。GUI Pause或系统故障撤销控制相位和DOFC有效性。DOFC渐退只会降低当前理论力矩幅值，并在截止时刻归零。

DOFC仍保留128个历史点，存档样本至少隔5 ms，满缓冲最少覆盖635 ms。最新配对另参与插值，因此零延迟仍取当前值。500 Hz配对下约每6 ms保留一次历史点，500 ms延迟已用连续数据和时间戳回绕测试。DelayMs范围为0–500 ms。

影子模式仍使用 `encoderShadow`（ID10）。`G` 和 `GC` 的相位及 `GD` 的理论力矩用于研究记录。软件目标力矩和MIT命令的五个通道继续由影子策略和CAN边界清零。

### 0.1 同一组输入的旧版与新版回放

| 指标 | 旧版 | 新版 |
|---|---:|---:|
| 500 Hz合成运动，高端停400 ms后G左侧恢复 | 6.04 s | 96 ms |
| 同段GD恢复有效 | 114 ms | 68 ms |
| 同段最终真停，G左侧撤销有效性 | 336 ms | 196 ms |
| 同段最终真停，GD撤销有效性 | 86 ms | 166 ms |
| 同段最终真停，GD左侧尾随峰值与绝对力矩积分 | 0.377 N·m / 0.0313 N·m·s | 0.354 N·m / 0.0325 N·m·s |
| 11月19日USB抽样回放，GD有效变无效次数 / 历史变冷次数 | 24 / 24 | 24 / 11 |
| 11月13日第二轮USB抽样回放，GD有效变无效次数 / 历史变冷次数 | 50 / 50 | 39 / 14 |

合成输入的GD切断次数是2→3，历史变冷次数是2→1。11月19日右G有效抽样0→33，左侧仍为0。11月13日第二轮G有效抽样左96→51、右34→0。新版在这些零散动作里更早撤销有效性，并要求新峰确认后再恢复。两份日志只有约20 Hz的USB抽样，缺少动作真值。回放统一用K=0.5、Delay=100 ms、Filter=50 ms、外部传动比1；11月19日实物K=0。合成时间和回放抽样数用来比较逻辑，下一轮需要实测短停恢复和连续步态的有效占比。

### 0.2 一次零输出测试怎么做

| 步骤 | 操作 | 记录与判据 |
|---|---|---|
| 1 | 同步本轮代码，烧录新版Teensy。同步并重启新版GUI。可一起烧录上轮带 `[NACL]` 诊断的Nano | 保存版本和实际SD配置。两髋确认均为 `encoderShadow`，两侧K=0，电机仍周期回报500 Hz。若实物卡已是这套参数可直接用；若不同，从仓库 `SDCard/` 拷贝所需文件到卡根目录后重启 |
| 2 | 开两板串口和GUI记录。Start后静置10秒，Pause约5秒、Play约5秒，重复10轮 | 两侧 `en` 跟随0/1，CSV持续，Nano `NBLE ok` 继续增长。若停流则保存 `NACL` 和GUI事件日志，软件使能作为命令到达证据。已报告的控制间隔继续观察 `[LOOP]` |
| 3 | 用视频和GUI Mark记录边界。先左后右分别平滑往返12个周期，约2秒一周期 | 对照同侧角度、G有效占比及GC周期计数。另一侧静止时不应跟着锁相 |
| 4 | 两侧K都改为0.5，等 `GD cfg=1`。保持两侧影子模式，双侧交替运动，分别做平滑换向、端点停0.3–0.5秒后继续、真正静止5秒 | 短停时看 `G ok=0` 与 `GC mem=1`，新运动和峰确认后再看恢复。GD分别记录切断、变冷、恢复延迟和尾随力矩。真停后G清记忆，GD退出且最终变冷。软件目标 `MC cmd` 及GUI Desired Torque保持0 |
| 5 | 有稳定往返后，可在静止段将两侧DelayMs同时设为500，再重复连续动作，最后恢复100 | `cfg=1` 后观察持续运动下 `warm=1`。保存两板串口、CSV、视频、用过的参数及版本 |

如果出现位置参考换段、反馈失效或试验暂停，核对 `GC ok`、`GD ok` 和候选力矩及时撤销。20 Hz串口只适合按约50 ms分辨率核对这些边界。

2026-11-15通信更新：[I2C异步上传与控制器优化计划](2026-11-15_I2C异步上传与控制器优化计划.md)。本轮先解除上传同步等待，增加上传/控制间隔的独立计时；G、DOFC和影子零输出策略未改。先按该文完成通信A/B零输出验证，再接下面的步态实验；算法保持独立模块，未来由Controller.cpp正式策略调用，保留ID10作为研究入口。

2026-11-13实测补充：[双髋编码器影子实验分析](2026-11-13_双髋编码器影子实验分析.md)。已看到真实G/GD运行，但端点短停会清周期历史、切断DOFC理论力矩；尚未完成稳定双侧步态或真实助力验收。下一轮安排以新报告第7节为准。

**本轮已有：运动相位估计、DOFC理论力矩、独立零输出入口。尚未完成：相位助力曲线、真实助力许可、人体在环优化、实机步态验证。**

## 1. 先分清三件事

| 模块 | 回答的问题 | 当前结果 |
|---|---|---|
| 相位估计器 | 一次完整往返进行到了哪里？ | 相位、同侧周期频率、质量指标；不证明正在走路 |
| DOFC | 根据双髋运动，延迟反馈能产生怎样的力矩候选？ | 独立理论曲线；不需要前一模块的相位 |
| encoderShadow，髋控制策略编号10 | 怎样在线观察算法而不执行新助力？ | 控制器返回零，CAN打包前再覆盖全部MIT通道为零；电机地址仍为65/33 |

![当前模块与零输出路径](../assets/encoder_shadow_flow.png)

只有选中ID10的髋受到这条零命令约束。另一侧若仍是Step，仍有自己的输出。软件零命令也不等于独立硬件撤力。

清零的是命令目标、增益和前馈力矩；反馈P/V仍可变化。`kp=kd=0`时，`p_des=0`不会构成“锁在0角度”的位置控制。

算法运行在Teensy，Nano负责原通信路径，PC负责观察。G/GD目前只在Teensy USB串口中，约20Hz抽样；**GUI尚无相位曲线和对应普通CSV列**。ExoData增加字段不等于这些字段已自动上传。

### 1.1 现在完成的是什么：两条研究算法＋一个影子执行入口

**还没有完成两套可用的无FSR主动助力控制器。** 当前完成的是把真实编码器反馈接入两条在线研究算法，并让它们在零命令约束下接受实机检验。

| 当前对象 | 输入 | 输出 | 是否用于驱动电机 |
|---|---|---|---|
| `EncoderGaitEstimator` | 单侧角度、角速度及样本有效性 | 相位、频率、幅度、中心、置信度、四态 | 否；相位到助力力矩的曲线尚未实现 |
| `encoder_dofc::Baseline` | 两侧角度/速度、增益/延迟/滤波参数 | 左右候选力矩 | 否；保存并打印，未接入执行命令 |
| `encoder_research::Engine` | 上述输入＋两侧策略选择＋理论计算许可 | 整理后的左右相位结果与DOFC结果 | 否；是协调器，不是第三种助力算法 |
| `EncoderShadow` | 被HipJoint选为当前执行策略 | 实际请求力矩为0，位置/速度目标与增益也清零 | 是；执行的是零命令约束 |

因此“两个控制器输出的力矩只是打印出来”需改为：**相位分支根本没有力矩输出；DOFC分支有候选力矩，保存到内存后抽样打印，当前不施加到机构。**

“影子”表示算法伴随真实数据运行，但其候选结果暂不接管执行器。你说它“没有助力效果”是对的；它目前的实验价值是检查真机反馈下的捕获、停止、换段、变速和候选力矩时序。漂亮曲线只能说明这层研究进展，不能宣布已完成主动助力。

运动来自人工带动：台架上用手带动允许反驱的髋连杆；通过穿戴前置验收后，也可由人主动摆腿带动机构。**按Start并不会让ID10主动迈腿；把DOFC增益改成非零也不会改变这一点。** 零命令不等于零摩擦、零阻力或断电。

### 1.2 电机65/33与控制策略10是两种编号

| 编号 | 定义/用途 | 本次对应关系 |
|---|---|---|
| `65`（0x41） | `ParseIni.h::joint_id::left_hip`；左髋电机地址 | 数据进入 `left_side.hip.motor`，日志M65/G65 |
| `33`（0x21） | `ParseIni.h::joint_id::right_hip`；右髋电机地址 | 数据进入 `right_side.hip.motor`，日志M33/G33 |
| `10` | `ParseIni.h::hip_controllers::encoder_shadow`；髋控制策略枚举 | 指定HipJoint执行 `EncoderShadow`，不是新电机地址 |

实际配置是 **`(左髋地址65，策略10)`＋`(右髋地址33，策略10)`**。不要把电机CAN地址改成10。`hipDefaultController=encoderShadow`在启动时将两髋的策略设为10；不改变65/33。

配置读取链：`ExoCode.cpp::setup()` → `ParseIni.cpp::ini_parser()`读SD的`config.ini`；建立`ExoData`后，`Exo`构造函数调用 `ExoData::set_default_parameters()` → `ParamsFromSD.cpp::set_controller_params()`，为两个关节分别读取`hipControllers/encoderShadow.csv`的第0组参数。两侧各有一份参数数组，但启动时读的是同一个参数文件/同一组。

### 1.3 EncoderResearch负责把算法接入整机

把它理解为“一个有记忆的调用协调器”。`Exo.h`持有一个`encoder_research::Engine`；Engine内部持有 **两个相位估计器（左右各一）和一个双侧DOFC实例**，各自的滤波/周期/延迟历史跨控制轮保留。

`Engine::update()`每轮主要做五件事：

1. 看左右髋是否选中策略10；未选中的一侧不向研究算法提供有效输入。
2. 把左输入交给`_left.update()`，右输入交给`_right.update()`，结果分别存入`result.left/right`。
3. 检查DOFC是否满足：两髋都选中、两侧三参数有效且相同、整机允许理论计算。不满足则清理DOFC并输出无效/零。
4. 满足条件后调用一次`_dofc.update(left, right, now)`，保存`result.dofc`。**传入的是两侧编码器输入，不是两个相位估计器的输出。**
5. 模式/参数变化时重置相应历史。当前改DOFC参数也会重置对应侧相位估计器，因此需要重新捕获。

`result`实际引用 `ExoData::encoder_research`。Engine不读取SD、不接收CAN、不打印、不驱动电机；这些职责分别在配置加载、Motor/CAN、Exo日志和执行链中。它的作用是避免两侧各算一遍双侧DOFC，也避免不同轮的数据/参数变化被随意混用。左右快照仍只是软件固定快照，不是硬件同步采样。

### 1.4 运行时数据流：先计算研究结果，再发送独立零命令

![电机反馈、研究算法与零命令的数据调用链](../assets/encoder_runtime_dataflow.png)

[打开可缩放SVG](../assets/encoder_runtime_dataflow.svg)。图中除入口`src/ExoCode.cpp`外，固件文件均在`src/src/`。

| 顺序 | 文件/最主要函数 | 数据去向 |
|---|---|---|
| 1 | `ExoCode.cpp::loop()` → `Exo.cpp::Exo::run()` | 到控制周期时，先调用`_update_encoder_research()` |
| 2 | `Exo::_update_encoder_research()` → `CAN.cpp::CAN::poll()` | 排出收到的CAN帧，按65/33交给对应电机对象 |
| 3 | `Motor.cpp::_CANMotor::_receive_feedback()` | 解包P/V/I，更新反馈seq/接收时间；`MotorPosition.h::PositionReference::update()`更新参考段ep/pv/Pr；保存到左右`hip.motor` |
| 4 | `Exo.cpp::encoder_input()` | 检查参考段、新鲜度及时间匹配；构造`q=Pr/gearing`、`qdot=V/gearing`与seq/ep/rx_us/valid。这里不是旧FSR相位输入 |
| 5 | `EncoderResearch.h::Engine::update()` | 并列调用两个单侧`EncoderGaitEstimator::update()`和一个双侧`Baseline::update()`；存入`ExoData::encoder_research` |
| 6 | `Side.cpp::run_side()` → `update_motor_cmds()` → `Joint.cpp::HipJoint::run_joint()` | 对每侧选择策略10；调用`Controller.cpp::EncoderShadow::calc_motor_cmd()`，令`controller.setpoint=0` |
| 7 | `Motor.cpp::_CANMotor::transaction()` → `send_data()` → `MotorCommand.h::command_for_output()` | 打包前再次把MIT五个命令通道清零；按发送门控发往原地址65/33。`read_data()`还会轮询新反馈供后续轮使用 |
| 8 | `Exo.cpp::_log_encoder_research()` | 约每50 ms读最新研究结果，向Teensy USB串口输出G65/G33/GD |

所以M行有时会比同轮G行的seq更新：第7步可能又收到反馈，而研究结果是在第5步固定的输入上算出的。对照时优先匹配seq/rx_us，不要仅把上下相邻两行当同一采样。

**FSR到底在哪里跳过？** `SideData.h::encoder_research_mode()`只在“本侧仅髋启用＋髋策略10”时成立，`uses_fsr()`返回false；`Side.cpp::read_data()`跳过`_read_fsr()`，`check_calibration()`清理FSR校准状态。旧GUI仍可能发送FSR校准命令，BLE/UART处理也会按此模式过滤。`hipUseTorqueSensor=0`控制的是力矩传感器，不能把它当成FSR开关。

### 对应论文先读哪里

| 文献 | 先读 | 与当前实现的关系 |
|---|---|---|
| [Xu等，2023，Frontiers](https://www.frontiersin.org/journals/bioengineering-and-biotechnology/articles/10.3389/fbioe.2023.1006326/full)，DOI 10.3389/fbioe.2023.1006326 | §2.1输入、§2.3相位、§2.4曲线 | 借鉴角度＋角速度的几何相位思路。论文输入是大腿IMU，优化另用sEMG；我们是电机反馈基线，没有逐式复现其平移缩放或HIL优化 |
| [Lim等，2019，DOFC原论文全文](https://www.researchgate.net/publication/333158963_Delayed_Output_Feedback_Control_for_Gait_Assistance_With_a_Robotic_Hip_Exoskeleton)，[DOI](https://doi.org/10.1109/TRO.2019.2913318) | §II式(1)(2)、图2；再看简化摆腿模型的假设 | 借鉴双髋正弦差＋延迟反馈。我们的默认参数、门控、限幅是研究实现，不是论文效果的复现证明 |

相平面基线没有实现PLL或自适应振荡器AO。论文的控制效果不能直接移植到本机构。

## 2. 相位：用角度定位，用速度区分来回方向

对近似周期运动，先用自己的符号写成：

$$
q(t)\approx b+A\cos\phi(t),\qquad
\dot q(t)\approx-2\pi f A\sin\phi(t).
$$

`q`是关节轴角，`b`是周期中心，`A`是半峰峰幅度，`f`是同侧完整周期频率。它们不要求启动时恰好站在周期中心。

$$
x=\frac{q-b}{A},\quad y=\frac{-\dot q}{2\pi fA},\quad
\phi=\operatorname{atan2}(y,x)\pmod {2\pi},\quad
\text{phase percent}=100\frac{\phi}{2\pi}.
$$

代码在atan2前省去两轴共同的正比例`1/A`，角度不变；幅度另外用于有效性判断。

![相位的时间曲线与相平面](../assets/encoder_phase_plane.png)

**25%和75%时角度都在中心，速度符号相反。**只看角度就会把去程和回程混淆。100%回到0%是正常周期环绕，与原始P突然换参考是两种事件。

### 代码怎样得到b、A、f

按[EncoderGaitEstimator.h](../../src/src/EncoderGaitEstimator.h)的`update()`和`observe_peak()`读：

1. 拒绝无效、过期、倒退或重复改时间的样本；重复seq不推进滤波。
2. `ep`变化或反馈缺口清历史；先进入捕获，不延用旧相位。
3. 因果低通角度与速度。当前每个新样本使用：

   $$q_{f,k}=q_{f,k-1}+\frac{\Delta t}{\tau_p+\Delta t}(q_k-q_{f,k-1}),\quad\tau_p=40\text{ ms}.$$

4. 用过滤速度“正→负”的过零识别正向角度极大点。相邻极大点间隔是`T`，候选频率为`1/T`；稳定后按周期平均新旧频率。
5. 一个完整周期内取`b=(qmax+qmin)/2`、`A=(qmax-qmin)/2`。至少两个有效周期后才令`ok=1`。
6. 幅度、周期稳定性和连续有效周期数共同组成`cf`。它是启发式质量分数，不是行走概率。

当前初值：最低幅度0.08rad≈4.6°，频率0.25–2.5Hz。极小幅度、站立噪声不应输出有效相位。`hz=1`表示一侧每秒完整往返一次；规则双侧交替时约为120步/分钟，不是60步/分钟。

**审查重点：**相位0是配置正方向角度极大点，不自动等于足跟触地。滤波会滞后；1Hz、40ms一阶低通的连续近似滞后约14°，即约4%周期。不能把这个滤波延迟误当成已测到的触地误差。中心与周期来自历史，变速和起步也需要重新评估。

## 3. DOFC：用延迟改变力矩和运动的时序

用统一关节方向表示论文的核心关系，再按本项目左右符号约定写成：

$$
s(t)=\sin q_{R,f}(t)-\sin q_{L,f}(t),\qquad
u(t)=K\,s(t-d),\qquad
\tau^{theory}_L=u,\ \tau^{theory}_R=-u.
$$

先滤波角度，再取正弦差，再从历史缓冲查`d`秒前的值。没有“先用相位选力矩曲线”这一步。

![延迟对理论力矩时序的影响](../assets/encoder_dofc_delay.png)

当前[EncoderDofc.h](../../src/src/EncoderDofc.h)按每侧新样本的真实dt使用：

$$q_{f,k}=q_{f,k-1}+(1-e^{-\Delta t/\tau_D})(q_k-q_{f,k-1}).$$

延迟按时间戳查找并线性插值，不按主循环次数计数。128槽放不下所需历史就保持无效，不偷偷缩短延迟。

对近正弦主频，一阶低通＋固定时间延迟的相移近似为：

$$\Delta\phi\approx 2\pi f d+\arctan(2\pi f\tau_D).$$

例如`f=1Hz、d=100ms、τD=50ms`，额外延迟约36°，低通再增加约17°；合计约53°。所以“延迟100ms”不是总延迟，换步频后相移也会变。

| 当前参数 | 实际作用 |
|---|---|
| `DofcGain=0` | 默认理论曲线也是0；不表示算法没运行 |
| `DelayMs=100` | 研究初值，只进入DOFC公式；当前修改参数还会重置G使其重新捕获，并非本机最优值 |
| `FilterMs=50` | 只调DOFC低通公式；不是相位估计器固定40ms滤波的GUI入口；参数修改仍会重置G |
| 两侧参数不同 | `GD cfg=0`，取消耦合理论输出 |
| 无活动持续100ms、过期、换段等 | 清缓存并取消理论输出；不等待旧延迟尾巴自然放完 |

G可在输出禁用时继续根据新反馈估相位；GD理论计算还要求试验活动、双侧使能且未暂停。因此“G有相位但GD为0”应先查增益、试验状态、双侧参数、活动门控和预热。双侧快照也不等于硬件同步采样：当前仅限制两侧反馈偏差不超过40ms，尚未严格重采样对齐。

关于时延为何产生助力、G/GD的区别及真实人体角度/力矩对照，见[DOFC时延与真实步态图解](DOFC_DELAY_AND_GAIT_CN.md)。此图解明确区分参数对计算公式的作用与当前Engine的重置副作用。

用理论功率检查时序：`Ptheory=τL·qdotL+τR·qdotR`。正值表示该时刻向机构加机械能，负值表示吸收机械能；它不直接证明代谢或舒适性收益。

**需要你重点审查的边界：**DOFC目前使用本段`Pr`。若启动/换段发生在任意姿态，软件零点并不等于机械中立位，`sin(q-C)`一般不等于`sin(q)`；理论波形可能改变。真实助力前须确定中立位或明确采用周期中心修正方案，并用同一数据对照。分段保护本身没有解决这个物理参考问题。

## 4. 截图24个文件怎样快速审

先在VS Code“源代码管理”点击`M`看差异；`U`表示新文件，打开整文件审。当前三个核心头文件仍是U，普通`git diff`不会展示它们。

### 先用约15分钟审这6处

| 顺序 | 打开位置 | 只回答一个问题 |
|---|---|---|
| 1 | [MotorCommand.h](../../src/src/MotorCommand.h) `command_for_output()` L50；[Motor.cpp](../../src/src/Motor.cpp) `send_data()` L281 | ID10是否在打包前把p/v/kp/kd/torque全部清零？旧控制器是否仍走原请求？ |
| 2 | [Controller.cpp](../../src/src/Controller.cpp) `EncoderShadow::calc_motor_cmd()` L389 | 是否清目标/增益/积分、返回0，且没有调用力矩PID？ |
| 3 | [Exo.cpp](../../src/src/Exo.cpp) `encoder_input()` L243、`_update_encoder_research()` L271 | 输入是否来自有效参考与真实新反馈？双侧是否先固定快照再统一更新？ |
| 4 | [EncoderResearch.h](../../src/src/EncoderResearch.h) `Engine::update()` | 左右是否独立？模式/参数变化是否清历史？理论量是否独立于实际命令？ |
| 5 | [EncoderGaitEstimator.h](../../src/src/EncoderGaitEstimator.h) `update()` L74、`observe_peak()` L240 | 相位公式、周期确认、低幅度/停止/换段是否符合上节解释？ |
| 6 | [EncoderDofc.h](../../src/src/EncoderDofc.h) `update()` L72、`ingest()` L178、`delayed_value()` L209 | 是按真实时间滤波/延迟吗？停止与失效是否清缓存？ |

行号是本次快照，后续按函数名定位。**最先批准的是“零命令路径与输入边界”，随后才是曲线好不好看。**

### 其余文件按组核对，不必逐行平均用力

| 组 | 文件 | 快速核对点 |
|---|---|---|
| 核心算法3份 | EncoderGaitEstimator.h、EncoderDofc.h、EncoderResearch.h | 上表第4–6步 |
| 输入/记录1份 | Exo.cpp | 上表第3步及G/GD记录 |
| 输出约束3份 | Controller.cpp、Motor.cpp、MotorCommand.h | 上表第1–2步；理论量未写入desired_torque |
| FSR隔离5份 | SideData.h、Side.cpp、Side.h、ble_commands.h、uart_commands.h | 仅髋ID10侧绕过FSR；混合关节侧保留FSR；切回时清旧状态 |
| 注册7份 | ParseIni.h、ParamsFromSD.h、ControllerData.cpp/.h、Controller.h、Joint.cpp/.h | ID10、名称encoderShadow、CSV路径、3参数及范围均一致 |
| 声明/数据3份 | Exo.h、ExoData.cpp/.h | 独立研究结果与对象，不覆盖旧percent_gait；重新配置清研究结果 |
| 既有文件2份 | MotorFeedback.h、MotorPosition.h | 当前工作区差异主要是用户注释和排版；不要把它们误算成本轮重新修改了位置换算 |

三个核心头目前未跟踪，而配套测试和CSV已有暂存内容。提交前用`git status --short`同时核对暂存区、工作区和新文件，避免只提交测试而漏核心头。本次整理没有替你暂存或提交。

可先运行[五项 C++ 回归](../../test/encoder_gait/README.md)，分别审原始相位、新 GC、DOFC、协调与零输出、生产数据配置。合成正弦通过不证明坐姿摆腿能被识别为非行走。

## 5. 下一轮实验：按操作顺序执行的零输出台架流程

**本轮目标：让机构在人工带动时产生真实反馈，验证两条算法在线工作。不是让电机自动摆腿。** 不需要为这个实验改算法头文件、解除零命令覆盖或开启HEADLESS。

下面的修改/烧录/开机是给操作者执行的步骤；本次文档更新没有实际改SD配置、烧录或启用设备。工作区`SDCard/config.ini`仍默认`step`，不能直接拿当前原配置当影子模式运行。

### 步骤1：固定硬件，明确怎么让它动

**你做什么：** 先不穿戴，固定腰部/机架，使左右髋连杆可在已验证的活动范围内独立摆动。烧录、插拔SD和检查接线时先关闭电机动力电源，按既有接线方式保留板卡USB供电。核对实机确为当前配置对应的电机与传动、CAN地址左65/右33。

**为什么：** 本轮要测算法对外部运动的反应；稍后由手动连杆运动带动编码器，电机本身不会发出步行轨迹。只有确认机构允许反驱时才手动带动；如果明显卡死、强烈对抗或自行运动，先独立断能并排查，不用增益、Step或硬推来“让它动起来”。

独立断能手段要按既有前置验收准备好。当前`Exo.cpp::run()`仍有`data->estop=0`，不能声称固件已经启用了物理急停输入；GUI Pause/END TRIAL也不等于切断电源。本轮不修改该硬件安全实现。

### 步骤2：在仓库准备配置和参数

**你做什么：** 编辑 [SDCard/config.ini](../../SDCard/config.ini)，在原`[Exo]`段中把这一项从`step`改为：

```ini
hipDefaultController = encoderShadow
```

同时核对下列既有项；它们描述本轮双髋、无其他关节的硬件范围：

```ini
name = Hip
sides = bilateral
hip = AK70v3
knee = 0
ankle = 0
elbow = 0
arm_1 = 0
arm_2 = 0
hipGearRatio = 1
hipUseTorqueSensor = 0
```

`AK70v3`和传动比1只适用于与当前项目配置相符的实机；若实际电机/传动不同，先核实型号与比例。保留已经验过的方向配置（当前`hipFlipMotorDir=left`），不要同时改方向来凑曲线。

打开 [SDCard/hipControllers/encoderShadow.csv](../../SDCard/hipControllers/encoderShadow.csv)，第一轮保持完整内容：

```csv
5,"header Size; encoder research only"
3,"parameter number; theoretical DOFC only"
,Encoder phase and DOFC shadow; actual motor command is zero
,Parameter order:
DofcGain,DelayMs,FilterMs
0,100,50
```

**为什么：** INI选中策略10，CSV提供其三参数；两髋启动时各读同一组`0,100,50`。第一轮gain=0允许先核对模式与反馈，GD力矩此时也应为0。前五行是解析用的头部，不要删成只有一行数字。

### 步骤3：复制到实物SD，保持根目录结构

**你做什么：** 在动力断开的状态下取出Teensy所用SD卡，先备份卡上原配置到本次实验记录目录。把仓库 **`SDCard/里面的内容`** 复制到卡根目录，允许更新对应配置/控制器文件，保留其他无关文件。至少核对：

```text
SD卡根目录/
  config.ini                         ← hipDefaultController=encoderShadow
  hipControllers/
    encoderShadow.csv                ← 第六行0,100,50
    zeroTorque.csv、step.csv等原有文件
  其他原有控制器目录/文件
```

不要变成`卡根目录/SDCard/config.ini`。本项目启动还会枚举控制器元数据，建议同步整个SD源内容，不能只放新增CSV而遗漏原有控制器文件。复制后**从卡上重新打开**INI和CSV核对，安全弹出，插回Teensy；随后重启两板读取。

**为什么：** 固件不会读取电脑仓库里的文件，也不会自动同步SD；只烧录不会更新卡上的策略或参数。

### 步骤4：构建并分别烧录Teensy与Nano

**你做什么：** 检查 [src/src/Config.h](../../src/src/Config.h)：`BOARD_VERSION`匹配实物（当前`AK_Board_V0_5_1`）；保持`RUNTIME_DIAGNOSTICS=1`、`MOTOR_KINEMATICS_LOG=1`、`MOTOR_KINEMATICS_INTERVAL_MS=50`。本轮这些开关已打开，无须再改。

在仓库根目录PowerShell运行构建；以下`$pioExe`对应本电脑现有PlatformIO环境：

```powershell
$pioExe = Join-Path $env:USERPROFILE '.platformio/penv/Scripts/platformio.exe'
& $pioExe run -e teensy41
& $pioExe run -e nano33ble
& $pioExe device list
```

两次构建都成功再上传。通过分别连接USB/设备管理器确定两个串口，**不要沿用旧电脑COM号**。关闭占用目标端口的串口监视器，动力电源保持关闭；分别执行下面命令，COM7/COM8只是示例，必须替换：

```powershell
& $pioExe run -e teensy41 -t upload --upload-port COM7
& $pioExe run -e nano33ble -t upload --upload-port COM8
```

也可在VS Code的PlatformIO项目任务中，分别选择`teensy41 → Upload`、`nano33ble → Upload`。按工具提示进入下载模式；若Nano进入bootloader后端口改变，重新识别端口。上传成功后让两板使用新固件一起重启。烧录时不手动带动机构。

**为什么：** Teensy执行算法和CAN，Nano处理BLE/控制元数据/命令转发。两板要识别同一套策略编号及无FSR请求规则。只更新Teensy可能造成上位机看到的元数据与实际固件不一致。

### 步骤5：打开两板串口并保存原始日志

**你做什么：** 上传后再次`device list`确认运行态端口。两个终端分别打开115200串口；以下仍使用示例COM号：

```powershell
# 终端1：Teensy，主要研究日志
& $pioExe device monitor --port COM7 --baud 115200 --filter time --filter log2file
```

```powershell
# 终端2：Nano，连接/命令/板间通信日志；新终端需重新定义变量
$pioExe = Join-Path $env:USERPROFILE '.platformio/penv/Scripts/platformio.exe'
& $pioExe device monitor --port COM8 --baud 115200 --filter time --filter log2file
```

确认`logs/`中实际生成了本次文件。串口监视器不能同时争用同一COM端口；GUI通过BLE连接Nano，可与USB串口监视并行。必要时在动力仍关闭的情况下重启，采到完整启动输出。

**先看什么：** 能进入正常控制循环后，应出现`[T]`以及选中研究策略的`[G65]`和`[G33]`。此时电机未上动力，M/G无效可以是正常现象；**出现两条G说明Teensy两侧研究选择成立，不能据此判定反馈可用。** 若只有M而始终没有G，先查固件、日志开关和SD策略；若启动还在等待板间配置，则继续下一步完成Nano/GUI握手。

### 步骤6：GUI连接，核对模式，再启动试验

**你做什么：** 从本仓库启动GUI：

```powershell
& .pio/gui_venv/Scripts/python.exe Python_GUI/GUI.py
```

依次使用`1. Start Scan` → 选择本机Nano → `2. Connect`，等待控制器元数据握手完成。界面可能因名称长度显示`encoderSh`；下拉框中的可选名称或上次保存选项不等于实时策略，继续以SD配置、两侧G日志和`GD cfg=1`核对。不要Apply之前保存的Step参数。

若当前GUI启动入口要求`3. Calibrate Torque`，保持机构静止，点击后等待约3秒解锁Start。对于`hipUseTorqueSensor=0`的两髋，固件不会执行该关节真实力矩传感器校准；**这也不是编码器站立零点标定**。不需要踩FSR、不需要执行足底压力校准。

确认两侧均选择影子模式后，按既有电源流程接通电机动力，仍保持机构受控静止，点击`4. Start Trial`。它发送BLE启动命令，Nano转发试验状态和电机使能到Teensy。旧GUI附带的FSR请求会在纯髋影子模式被过滤。

**看什么/为什么：** Start使理论计算许可成立，正常运行可看到两侧M的`en=1`、系统`st=2`（trial_on）、`GD cfg=1`。静止时`active/warm/ok=0`及L/R为0可以正常；需要运动才积累DOFC历史。G里的`st`是另一套枚举：0无效、1静止、2捕获、3周期，不能与M的系统st混淆。

有稳定反馈后要求M65/M33的seq持续增加、age未过期、`valid=1`、通常`pv=1`，静止P/V合理。任一侧输入无效，先排查电源/CAN/协议/时间戳，不靠继续摆动或调增益“救活”算法。

### 步骤7：gain=0，先用手动动作验证相位与分段

**你做什么：** 摄像记录机构与动作时刻；按下表顺序操作。在已验证活动范围内，选明显大于噪声的摆幅，例如总往返角度20–30°，不触碰限位；先以一侧每1–2秒完整往返一次的平稳节奏采样。一次“完整往返”是从一端到另一端再回到原端。

| 顺序 | 实际操作 | 应观察的数据与意义 |
|---|---|---|
| A | 中立姿态保持10秒 | M两侧新鲜、ep稳定；G逐渐为`st=1, ok=0`；GD为零。验证静止不会凭空形成周期 |
| B | 只用手带动左髋8–10个完整往返，右髋不动 | M65的Pr/V随运动变化；G65从捕获到可能`st=3, ok=1`，G33保持静止；检查电机地址与左右映射 |
| C | 换成只动右髋，左髋不动 | 反过来验证M33/G33，不能左右接反。两个G都不应靠另一个关节的周期历史“代答” |
| D | 双侧交替往返，每侧至少10个完整周期 | 两侧相位各自环绕；hz应接近视频数出的周期频率，不要求左右相差恰好π。DOFC此时可能`active/warm/ok=1`，但gain=0仍令L/R为0 |
| E | 停在中立和分腿姿态，各保持5秒；再启动人工动作 | G静止判定包含滤波和保持时间；GD取消活动并清延迟历史；恢复需重新捕获/预热。记录实际尾随时间 |

**本阶段机构不主动走动、GD力矩为零是预期结果，不是实验失败。** 真正要看的是P/Pr/V输入是否可靠、相位是否对应手动周期，以及停止/换段是否正确清历史。若手动等速仍反复ep变化或G失效，先解释反馈问题。

### 步骤8：只改CSV增益，让DOFC候选力矩可见

**你做什么：** 完成第一轮后END TRIAL，按既有流程关闭动力再操作SD。在仓库`SDCard/hipControllers/encoderShadow.csv`只把最后一行改成：

```csv
0.5,100,50
```

复制此CSV到卡根的`hipControllers/encoderShadow.csv`覆盖对应文件，确认INI仍为encoderShadow，安全弹出并重启两板。**只改SD参数不必重新烧录。** 不改三个头文件、不改`calc_motor_cmd()`或`command_for_output()`。重复串口、GUI连接/Start和步骤7的动作，另开一组日志。

**为什么：** 两侧启动仍读同一组参数，避免在线先改一侧造成暂时不一致；K=0.5仅用于观察理论波形。当前`Engine`修改参数会重置相位，重启也会重置，因此每轮都留足捕获时间。

**看什么：** 持续运动且双侧输入有效、许可成立、历史足够时，GD应能出现非零L/R，二者相反；静止或Pause时GD取消。单侧运动也可能使双侧GD出现候选力矩，因为它用的是两髋角度差，不要求两侧G均ok。双侧同相同幅时差值很小，GD接近0也可能正常。

与此同时两侧实际软件命令仍为0；`[MC65]/[MC33] cmd`应为0附近的日志显示，`out=0`是约束标识。**I/est不要求严格为0**：它们是反馈量，不能当成GD；软件打印也不能证明实物绝对零力矩。你仍需手动带动，不能期待0.5让电机主动摆腿。

### 步骤9：检查启停边界，结束并归档

**你做什么：** 在K=0.5的影子模式下先保持机构静止，点`Pause`，观察M的`en=0`与GD取消；再点界面切换后的`Play`恢复，确认重新许可后再人工摆动，观察新参考段及算法重新建立历史。若禁用后驱动器不再反馈，G无效是合理结果；不要要求暂停时G一定保持有效。最后`END TRIAL`，按既有独立断能流程关动力，再退出串口。

**保存：** 本轮Teensy/Nano完整USB日志、实际从卡上读回的INI与CSV、代码版本/工作区差异、视频及动作时间表。日志按`K0`、`K0p5`和重启场次分开。GUI自动CSV保存在`Python_GUI/Saved_Data/`，目前没有G/GD，不能代替USB研究日志。

台架通过后才安排穿戴的主动摆腿/正常行走采集，并以机械耦合、允许反驱和独立撤力验收为前置。坐姿摆腿等负样本可能仍被G识别为周期，这本身不构成行走识别通过。缺帧和2π跳变继续先做离线注入，不用带电拔线制造故障。

### 遇到问题时先查这一项

| 现象 | 优先检查 |
|---|---|
| 没有G65/G33 | 两板新固件、Teensy串口、控制循环是否已启动、日志开关、卡根INI是否真为encoderShadow |
| 只有一侧G | 两侧是否都启用并选策略10；是否被GUI旧设置改变 |
| M的valid/pv长期为0 | 驱动反馈/协议/采样新鲜度/参考段稳定性；不是先调相位参数 |
| GD cfg=0 | 两侧策略与三参数是否有效且完全相同 |
| GD长期为0 | 先查gain；再查trial/en/Pause/error、输入有效性、活动与warm；零值本身不能定位问题 |
| G长期捕获、不进入周期 | 摆幅/频率、实际seq间隔、ep变化、周期规则性；不要直接删除保护条件 |
| GUI曲线没有相位/GD | 当前尚未实现对应GUI/BLE/CSV通道，去Teensy USB日志查看 |
| 电机没有主动摆腿 | 这是ID10的预期行为；本轮由人工带动，不切Step来代替此验证 |

本轮通过的含义是“真机数据下影子算法链路可用”，不是“已验证助力有效”。实际输出仍需另做角度参考、本地许可/故障锁存、候选策略到执行命令的接入及受控力矩实验。

### 用图判断你应该期待什么

![当前代码的换段、停止与零命令合成回放](../assets/encoder_shadow_replay.png)

此例为0.4rad、1Hz正弦、50Hz新样本；左侧7s发生原始坐标+2π，12s停动。读取当前生产头得到：

| 软件指标 | 本例数值 | 能说明什么 |
|---|---:|---|
| 首次/左侧换段后捕获 | 各约2.30s | 换段后重新学习；不是启动即有可靠相位 |
| 停动后相位进入静止 | 约0.48s | 包含速度滤波下降及250ms保持；250ms不是总延迟 |
| 停动后DOFC取消 | 约0.08s | 门控距最后活动样本100ms；与20ms采样格及停止时刻有关 |
| 默认增益理论力矩、影子软件命令 | 全程0 | 前者来自gain=0，后者通过生产发送选择函数验证；都不是实物力矩测量 |

这里换段恰发生在合成中立点，Pr因此能与合成真角重合；不能据图推断任意姿态换段后的DOFC波形一致。右侧相位在左侧换段时仍独立保持；DOFC双侧历史则清理。

### 保存什么，下一步怎样决定

保存同一场次的两板串口、SD配置/三参数、代码版本、动作标注和参考视频。至少保留M、PE、G、GD及T/I2C摘要。关机重启另分场次；ep/seq不是跨重启的全局编号。

- 先核对有效反馈/段号，再统计捕获时间、停动尾随、错误有效相位和参考极值偏差。相位误差用环绕差，不能把99%与1%算成98%误差。
- `G us`包含研究更新及前台CAN派发，但不包含全控制轮；仍须按[时序专题](2026-11-06_控制周期瓶颈与电机接口选型分析.md)核验I2C阻塞与整轮耗时。
- USB约20Hz是抽样，不能据此精确证明每帧CAN或亚50ms事件。完整研究记录入口仍归C03b。
- 通过本轮后先做真实数据因果回放、起停/负样本和本地许可，选定相位曲线或DOFC的一条实际输出策略，再进入受控助力。B07急停/过期/故障锁存仍是实际输出前置。

**不要用一张漂亮相位曲线跳过这三项：DOFC角度参考、停步尾随、非行走误许可。**

## 6. 复现本说明的图

在仓库根目录执行；只运行主机数学代码，不连接设备：

```powershell
& .pio/gui_venv/Scripts/python.exe -m pip install matplotlib
g++ -std=c++11 -O2 -Wall -Wextra -Werror doc/assets/generate_encoder_review.cpp -o .pio/generate_encoder_review.exe
& .pio/generate_encoder_review.exe .pio/encoder_review_replay.csv .pio/encoder_review_delay.csv
$env:MPLCONFIGDIR = Join-Path (Get-Location) '.pio/matplotlib_cache'
& .pio/gui_venv/Scripts/python.exe -B doc/assets/plot_encoder_review.py
```

绘图环境在原GUI测试环境另装Matplotlib；原始合成CSV/指标在忽略目录`.pio/`，可共享PNG/SVG和生成源码在`doc/assets/`。2026-11-10已执行生成、核对指标并逐图检查布局。11月6日双板与GUI软件验证记录见[实现报告](2026-11-06_编码器步态影子控制器与P分段日志说明.md)，不将历史结果标成新的实机验收。

[返回文档总入口](../README.md) · [当前主任务表](仅电机反馈的髋部外骨骼步态估计与助力控制可行性报告.md)
