# 飞镖控制收尾复审记录

日期：2026-10-21。工作区：`/Users/chen/VScode/RM2027-darts-main`。本次按交接范围完成源码复核、发现问题的定向修正、正式说明更新和双模式 ARM 验证，没有扩展装填/连发/外部通信，没有删除模块，没有烧录或运行实机。

## 1. 复核结果及修正

重新阅读命令、执行、自动状态机、yaw、DJI 驱动、PID、遥控/USART/消息中心/守护进程和实际 RTOS 启动链。复核重点为发射判据与真实输出的交界、反馈重连、旧指令恢复、取消/重启和共享数据的访问边界。没有将这次源码复核描述为真实 RTOS 抢占穷举或机械安全认证。

| 问题 | 可重现的触发方式 | 最终修正 |
| --- | --- | --- |
| 重连后短暂恢复旧参考 | 执行指令仍在 20 ms 内，但 CAN 已跨越反馈超时并重连；在下一次 Launch 检查零位前调用驱动 | 指令绑定 `command_feedback_epoch`。1/2/3 与 yaw 使用 `DJIMotorSetRefForEpoch()`，传入建立机械参考时的 epoch；提交时短临界区校验，驱动计算前后复核在线、指令年龄及 epoch |
| 自动判定和舵机输出之间的失效窗口 | 状态机已判定本周期可以释放；三台电机目标下发后、PWM 更新前，发射轴或 yaw 反馈失效/重连 | 位置指令返回执行结果；最终短临界区再次核对三台电机反馈与零位 epoch、真实 yaw 反馈参考、遥控在线和命令时效，再更新 PWM。失败即停四轴、关闭 PWM、将自动流程置为反馈未准备故障，旧周期不重试 |

主要实现位于：

- [dji_motor.c](/Users/chen/VScode/RM2027-darts-main/modules/motor/DJImotor/dji_motor.c:345) / `.h`：参考值与反馈周期的绑定、拒绝过期或跨周期目标。
- [dart_launch.c](/Users/chen/VScode/RM2027-darts-main/application/dart/dart_launch.c:323)：自动输出的最终检查。
- [dart_yaw.c](/Users/chen/VScode/RM2027-darts-main/application/dart/dart_yaw.c:121) / `.h`：查询真实 yaw 参考有效性、使用对应 epoch 提交目标。
- [集成回归](/Users/chen/VScode/RM2027-darts-main/tests/dart_position/test.c:245)：增加执行任务尚未运行、PID 计算中重连、发射轴/yaw 在释放前重连的故障注入。

故障注入不是只检查实现字段：修改前的真实驱动在“旧参考不得继续输出”断言处失败；保留旧 Launch、使用已修正驱动时，在“释放前重连应故障且关闭 PWM”断言处失败。当前完整实现的两种编译模式均通过。

## 2. 已核对的行为与保护边界

- 模式默认仍为 `DART_REMOTE_CONTROL_MODE=1`。四个摇杆映射、52°准备/33°释放和现有拨杆门控保持。
- 模式 0 仍为 PREPARE → LOAD（1/2）→ AIM（3/yaw）→ RELEASE → DONE 的单发流程，配置按周期快照；中/下取消，上档新周期才重试。当前启动拨杆方式仍属于实现约定，未新增用户确认记录。
- 时间计算使用无符号毫秒差；状态机测试包含回绕。目标/反馈有限值、阶段超时、连续稳定、单次周期与禁止运动中变更周期均已有覆盖。
- 遥控数据快照、消息队列复制/索引及本次参考提交/最终 PWM 检查使用保存并恢复 PRIMASK 的短临界区。四电机的所有反馈和目标不是一个全局原子事务；诊断结构也不是给外部实时消费者的原子快照。
- 当前 1/2 联动停机由 Launch 每周期判定；驱动看门狗逐实例工作。指令在各轴控制步骤之间仍可能跨调度周期更新，不能声称四轴严格同时执行或硬件级成组联锁。
- `DartYawReferenceReady()` 在最终 PWM 临界区检查真实驱动反馈和参考 epoch，避免只相信本周期较早写入的 `dart_yaw.online` 诊断值。
- HX711/光电门仍只供观察。`RobotInit()` 和默认任务继续采集它们，主控制不读取结果；旧张力适配与阈值仍保留待批准清理。
- 官方 C 板手册印刷第 13、18 页与当前 `main.c`、`tim.c`、`robot_def.h` 已核对：PE9/TIM1_CH1、J16 对应信号/电源排布，以及 `MX_TIM1_Init()` 在 `RobotInit()` 之前调用。IMU/磁力计存在，但实际启动链没有 INS 解算。

## 3. 本次验证

证据目录：[2026-10-21-final](/Users/chen/VScode/RM2027-darts-main/.Doc/dart_review_evidence/2026-10-21-final)。旧目录 `2026-10-21` 保持为前一轮证据，未覆盖旧基线归档。

| 验证 | 本次结果 | 日志 |
| --- | --- | --- |
| `python3 tests/control_io/run.py` | 通过，真实遥控/USART/daemon/消息中心，队列深度 1/3，ASan/UBSan | `control-io.log` |
| `python3 tests/dart_auto/run.py` | 通过，顺序、稳定时间、触发/取消、故障、参数快照、时间回绕，ASan/UBSan | `auto.log` |
| `python3 tests/dart_yaw/run.py` | 四组通过，正常/反装 × 角度/行程限位，ASan/UBSan | `yaw.log` |
| `python3 tests/dart_position/run.py` | 模式 0/1 通过，真实 cmd/launch/auto/yaw/DJI/PID，含本次重连窗口回归，ASan/UBSan | `integration.log` |
| 修正前驱动复现 | 预期失败：`sent[0] == 0` 断言，确认旧参考恢复路径确实存在 | `reconnect-before-fix.log` |
| 旧 Launch 与修正后驱动组合 | 预期失败：释放前重连没有故障/关闭 PWM，隔离证明执行层问题 | `release-before-fix.log` |
| ARM 模式 0 | 通过，实际临时修改源头宏为 0；没有使用无效的 CMake 缓存变量 | `arm-mode0.log`、`robot_def.mode0.h` |
| ARM 模式 1 与最终同步构建 | 通过，源头宏已恢复 1，`build` 留存模式 1 | `arm-mode1.log`、`arm-final.log` |

模式 0 产物在证据目录内保留为 `basic_framework.mode0.elf/.hex/.bin`，最终默认产物为 `build/basic_framework.elf/.hex/.bin`。对最终 ELF 已重新确认 `.debug_info`、`.debug_line` 以及 `dart_launch_state`、`dart_yaw`、`dart_auto`、`dart_auto_config` 调试符号。

| 模式 | RAM | FLASH | ELF SHA-256 |
| --- | --- | --- | --- |
| 0 | 78,840 / 131,072 B | 74,768 / 1,048,576 B | `0607888060a5723d9c171ff12248edef7946f49da944be353ad01b4384a374a4` |
| 1（最终默认） | 78,832 / 131,072 B | 74,920 / 1,048,576 B | `567cf3a195954151b2e87a9dd904589f33a3b4e837c2e1fe4d4bd889ee69fe5d` |

最终模式 1 ELF 为 1,259,028 字节。源码/测试/说明及构建产物哈希记录在同目录 `source-and-build-sha256.json`；其中修改前的 `*.before.*` 仅是本次少量关键文件的备份，不是完整工程备份。

保留原有 ARM 链接 RWX LOAD 警告和 macOS packed CAN 结构指针对齐警告，没有宣称已消除。主机集成的机械反馈由假反馈推动、舵机为桩；通信故障注入和 IRQ 恢复钩子不等于真实 FreeRTOS/中断时序测量。

## 4. 文档交付与下一步

正式说明已重写：[dart.md](/Users/chen/VScode/RM2027-darts-main/application/dart/dart.md)。`dart_cmd.h` 已明确内部回原位 API 不由当前拨杆流程调用；清理清单的文件链接行号已移除，避免继续引用过期位置。原交接文件顶部补充了本次完成状态，历史记录继续保留。

实机工作仍未执行：人工对正/零位、四轴方向与反馈符号、600 mm 几何及相对滑动条件、±3°/±35 mm 行程、减速比、实际速度与负载、电流/PID/前馈、舵机动作时间和到位、任务栈高水位与实际最坏执行时序。执行任务卡住时电机驱动的 20 ms 看门狗不构成舵机独立硬件保护；底层 CAN 发送成功、物理电调响应也不由主机测试证明。

下一发如何装填和复位、是否接入外部目标通信仍未定义，保持当前单发范围。未经批准不清理任何候选模块或外设初始化。
