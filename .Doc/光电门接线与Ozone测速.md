# 双光电门接线与 Ozone 测速

本次集成来源：`/Users/chen/Downloads/CBoard_DualGate_Project_macOS_20261022/dart_speed_c_board`。测速核心 `dart_speed.c/.h` 保留提供版本；用本工程的 TIM2、FreeRTOS 默认任务和 EXTI15_10 接入。原包的独立 main、时钟、LED、蜂鸣器、启动自检不移入当前应用。

## 接线和默认参数

按项目内《RoboMaster开发板C型用户手册》印刷第 12～13、18 页确认 J16 位置和 MCU 引脚：

| 用途 | J16 信号位置 | MCU 引脚 |
| --- | --- | --- |
| 第一道光电门 OUT | C2 | PE11 |
| 第二道光电门 OUT | C3 | PE13 |
| 现有发射舵机 | C1 | PE9 |

C2/C3 是插座位置，不能接成芯片 PC2/PC3。插座朝向按手册第 13 页的板卡图确认；同组 A 排为 GND，B 排为 5V。

两道接收器均设为 **D 模式：通光=1，遮挡=0**。GPIO 内部上拉至 3.3V，适用于 NPN 开集电极或兼容 3.3V 的输出。传感器按实物额定电压供电，电源负极与 C 板 GND 共地；12/24V 输出不能直接送入 GPIO。若传感器仍通过 XT30 供电，可保留供电线，每道 OUT 分别接上表信号脚并保证共地。USB 单独供电不向 PWM 插座的 VCC_5V_M 网络供电。

默认两道光束间距 **300 mm**，延续提供代码。请测量两道实际光束平面沿飞镖运动方向的距离，在 `modules/photo_gate/dart_config.h` 修改 `DART_GATE_DISTANCE_MM` 后重新编译；也可在 Ozone 临时改 `g_dart_gate_distance_mm`，复位后恢复默认值。第一道开始遮挡时快照间距，当前这发中途修改只影响下一发。

```text
C2 开始遮挡 → t1 → C3 开始遮挡 → t2
速度(m/s) = 两道光束间距(mm) × 1000 / (t2 - t1，单位 μs)
例如：300 mm / 10000 μs = 30 m/s = 108 km/h
```

飞镖长度不参与公式；旧版的 `g_dart_length_mm`、`g_dart_block_time_us`、`g_dart_clear_level`、`g_dart_rearm_request` 等单门变量已移除。

## 在 Ozone 中操作

1. 打开工程根目录 `photo_gate.jdebug`。它加载本工程 `build/basic_framework.elf`，自动添加 23 项测速 Watch，刷新率为 5 Hz，并保留已有 PID 导出函数。
2. 下载新固件、复位并运行；若停在 main，再按 F5。上电等待 550 ms，随后两道同时通光稳定至少 2 ms，进入 `g_dart_state=2`、`g_dart_ready=1`。
3. 依次沿 C2 → C3 遮挡，两个开始遮挡的时间差必须在 500～500000 μs 范围内。飞镖可以在到达第二道前已完全离开第一道。测量过程保持 CPU running，不暂停或单步。
4. 只在 `g_dart_measurement_count` 增加、`g_dart_result_valid=1`、`g_dart_last_error=0` 时认定出现一笔新的有效结果。

| 优先观察变量 | 含义 |
| --- | --- |
| `g_dart_speed_mps` | 最近有效速度，m/s |
| `g_dart_flight_time_us` | 最近有效的两道开始遮挡时间差，μs |
| `g_dart_measurement_count` | 有效结果累计次数 |
| `g_dart_result_valid` | 当前结果有效标志；新一发开始或拒绝时清零 |
| `g_dart_last_error` | 最近错误，见下表 |
| `g_dart_gate1_level` / `g_dart_gate2_level` | 实时电平：通光 1、遮挡 0 |
| `g_dart_ready` | 1=当前已准备好接收新一发；等待第二道期间为 0 |
| `g_dart_state` | 0=启动，1=等待双门畅通，2=就绪，3=等待第二道 |
| `g_dart_gate_distance_mm` | 下一发使用的光束间距，mm |
| `g_dart_result_distance_mm` | 最近有效结果实际使用的间距，mm |
| `g_dart_gate1_edge_count` / `g_dart_gate2_edge_count` | 两路边沿累计数，包含启动期 |
| `g_dart_gate1_trigger_count` / `g_dart_gate2_trigger_count` | 两路下降沿累计数 |
| `g_dart_timer_us` | 任务/中断采样的 TIM2 微秒计数，32 位循环 |

速度保留上一笔有效数值，失败时不会覆盖成新速度；因此必须结合次数和有效标记。收到一次完整结果后，后台在默认任务计算速度，双门恢复通光至少 2 ms 后自动准备下一发。超时或顺序异常同样在双门畅通后自动恢复，无需旧版的手动重新校准变量。

| `g_dart_last_error` | 含义 |
| --- | --- |
| 0 | 无错误 |
| 1 | 第一道后超过 500000 μs 未得到有效第二道 |
| 2 | 第二道先触发，检查方向或接线 |
| 3 | 时间差小于 500 μs |
| 4 | 等待第二道期间第一道再次触发 |
| 5 | 同一中断采样发现两路 EXTI 标志，无法判断先后顺序 |
| 6 | 光束间距无效或计算产生无效值 |

`g_dart_rejected_count` 累计拒绝次数；`g_dart_timeout_count`、`g_dart_order_error_count`、`g_dart_retrigger_count`、`g_dart_ambiguous_count` 分别累计对应错误。成功不会清零历史错误次数。

若 Watch 一直为 0，先确认程序正在运行，`g_dart_timer_us` 是否递增，以及每条表达式的 Refresh Rate 是否大于 0。再检查通光时两个 level 是否均为 1、遮挡各自门时对应 edge/trigger count 是否增加。一直处于 state=1 时优先检查 D 模式、电平、供电和共地。

## 集成位置与验证

| 文件 | 用途 |
| --- | --- |
| `modules/photo_gate/dart_speed.c/.h` | 提供的双门状态机、结果和诊断变量 |
| `modules/photo_gate/dart_config.h` | 默认光束间距、时间窗口、启动等待 |
| `modules/photo_gate/dart_speed_board.c/.h` | TIM2 1 MHz、双 GPIO、中断采样、任务/中断串行化 |
| `application/robot.c` | `RobotInit()` 调用 `DartSpeedBoard_Init()` |
| `Src/freertos.c` | 默认任务每轮调用 `DartSpeedBoard_Process()`，随后 `osDelay(1)` |
| `Src/stm32f4xx_it.c` | EXTI15_10 进入板级适配器，一次采样两路标志 |
| `Src/tim.c` | PE11/PE13 不再配置为 TIM1 PWM，保留 PE9 舵机 |
| `basic_framework.ioc` | PE11/PE13 同步改为双边沿 EXTI 输入及上拉 |
| `photo_gate.jdebug` | 当前 ELF 路径、Watch 自动添加与刷新 |

两道门独占本工程当前的 EXTI15_10 入口，采用合并采样以保留“同时中断则拒绝”的语义；不定义第二份 HAL_GPIO_EXTI_Callback，其余 BSP GPIO 分发保持现有实现。若以后新增 EXTI10～15 的其他设备，需要扩展此共享入口。

执行 `python3 tests/photo_gate/run.py`：提供的 22 项核心测试及新增板级适配测试均通过，使用 AddressSanitizer/UndefinedBehaviorSanitizer。覆盖正常速度、短镖、超时、错序、重复触发、同时标志、计时器回绕、连续测量、间距快照、无效间距，以及双 GPIO、TIM2、启动毫秒回绕和中断屏蔽恢复。

当前工程 Debug 编译通过，产出 `build/basic_framework.elf/.hex/.bin`，已核对 Watch 对应变量在 ELF 中存在。构建器仍报告链接段 RWX 警告，本次未调整链接脚本。以上属于主机测试和构建结果；本次没有下载到 C 板或验证实际接线、SWD 在线读取、高速飞镖测速精度。提供包内的实测记录不作为本次集成的实测证明。

修改前代码备份：`build/validation/photo_gate_dual/before-integration.tar.gz`。
