# Ozone 电机全局观察

`photo_gate.jdebug` 默认打开 `build/basic_framework.elf`。若烧录独立预设产物，Ozone 也要加载该目录的 ELF。查看 `firmware_control_mode`（0 手动、1 遥控自动、2 蓝牙自动）、`firmware_pid_capture`、`firmware_build_version` 和 UTC 构建时间 `firmware_build_time`。版本末尾 `-dirty` 表示构建时有已跟踪文件的改动。源码压缩包显示 `source-archive`。

## 异常后先看这几项

| Watch | 读法 |
| --- | --- |
| `dart_fault_snapshot` | `valid=1` 时保存首个事件。`reason` 为停机或通信事件，`fault` 为自动状态机故障码。`sample.stage` 是事件所在阶段 |
| `dart_return` | 回程首次到达、超前量、制动饱和时间、反馈最长间隔和首次停机原因 |
| `g_dji_can_tx[1]` | CAN1 的 0x200 组。`success_count` 为 HAL 成功入队次数，`fail_count` 为失败次数，`consecutive_fail` 为连续失败次数。实际执行需结合电调反馈和机械表现判断 |
| `dart_stack_free_bytes` | 每秒更新各任务自启动以来的最小剩余栈字节数，先看 `samples` 是否递增 |
| `dart_trace.frozen` | 为 1 时可展开 `dart_trace.samples`，查看事件前后的双机参考速度、反馈速度、速度积分、电流指令、反馈电流和反馈时间 |

`dart_fault_snapshot.reason` 的 1～9 分别为取消、控制源离线、蓝牙急停、命令超时、反馈失效、自动故障、输出失败、CAN 入队失败、任务间断。一次 CAN 入队失败也会触发记录，记录本身只用于观察。

环形记录共 64 点。每次电机任务完成 CAN 提交尝试后采样一次，触发后再保留 16 点。以 `i = dart_fault_snapshot.trace_index` 为事件点，前一拍是 `dart_trace.samples[(i + 63) % 64]`。停机当拍可能已清零，优先对比前一拍。`dart_trace.count` 是有效点数，写满后 `next` 指向最早的点。时间用 `time_ms` 差值计算。

先保存数据。禁能后在 Ozone 写 `dart_fault_snapshot.clear_request = 1` 清除记录并恢复采样。自动故障锁定另按[人工恢复流程](../application/dart/dart.md#自动中断与人工恢复)处理。断电重启会丢失记录。

## 实时反馈

全局 `volatile` 变量 `g_dji_motor_debug` 在每次电机控制循环完成 CAN 提交尝试后更新。
它只复制诊断数据，不参与 PID、前馈、使能或联锁。

当前项目按注册顺序 `[0]` 为 1 号、`[1]` 为 2 号；先核对各项
`can_bus=1`、`motor_id=1/2`。未注册项保持为零。

在 Watched Data 添加 `g_dji_motor_debug` 展开，或逐行添加：

```c
g_dji_motor_debug[0].speed_ref_dps
g_dji_motor_debug[0].speed_dps
g_dji_motor_debug[0].speed_pid_output
g_dji_motor_debug[0].speed_integral
g_dji_motor_debug[0].last_feedback_ms
g_dji_motor_debug[0].current_ff_raw
g_dji_motor_debug[0].current_command_raw
g_dji_motor_debug[0].current_feedback_raw
g_dji_motor_debug[0].feedback_ready
g_dji_motor_debug[0].control_ready
g_dji_motor_debug[0].feedback_sequence
g_dji_motor_debug[0].update_count
```

2 号把 `[0]` 改为 `[1]`。每条观察项右键设置 `Refresh Rate -> 5 Hz`，程序保持运行。

- `speed_ref_dps` / `speed_dps`：目标/实际转子速度，单位度/秒，未换算输出轴；2 号反装时符号与 1 号可能相反。
- `speed_pid_output`：速度环输出，尚未加电流前馈。
- `current_ff_raw`：电流前馈。
- `current_command_raw`：限幅及失效校验后，CAN 缓冲区中最终打包的有符号指令；不能据此证明 CAN 发送成功或电机实际执行。
- `current_feedback_raw`：电调反馈的原始电流数值，不直接标作安培，也不代表电池输入电流。
- `feedback_ready=0`：当前反馈无效，反馈数值可能保留上次值；`feedback_received` 仅表示曾收到反馈。
- `control_ready=0`：当前不满足使能/反馈/指令条件，目标速度和 PID 输出观察值置零；最终指令请以 `current_command_raw` 为准。
- `feedback_sequence` 持续增加表示有新反馈；`update_count` 持续增加表示驱动在刷新观察副本。

各字段逐项复制，实时观察不是原子快照，不能用来推断微秒级时序。
全局副本写入值会被下一次驱动刷新覆盖。1～3 号调参修改 `application/config/dart_motor_config.h`，4 号修改 `application/config/dart_yaw_config.h`，随后重新编译烧录。
无需手填 RAM 地址，重新编译后通过同名符号读取。

## 长波形采集

日常固件只保留故障记录。需要 8000 点长波形时，选 `pid_capture` 手动预设，或在默认工程 `robot_def.h` 中设 `DART_PID_CAPTURE_ENABLE=1` 后重建。核对 `firmware_pid_capture=1`，写 `g_pid_capture_request=1` 开始，写 `2` 提前冻结。默认采集 CAN1 的 1 号电机。确认 `g_pid_capture.state=2`，先正常停机并确保机构无储能，再暂停 CPU，在 Ozone Console 执行 `Script.Exec("ExportPIDCapture");`。导出沿用 `photo_gate.jdebug` 中的本机 MATLAB 目录，换电脑需修改两个文件的路径。

## 1、2 号 M3508 输出轴扭矩估算

重新打开 `photo_gate.jdebug`，`Watched Data 1` 顶部会显示 1 号和 2 号的估算值及各自的 `feedback_ready`，刷新频率为 5 Hz。已有与板上固件匹配且包含 `g_dji_motor_debug` 的 ELF 即可使用。

```c
g_dji_motor_debug[0].current_feedback_raw * (20.0 / 16384.0) * 0.3
g_dji_motor_debug[1].current_feedback_raw * (20.0 / 16384.0) * 0.3
```

单位为 N·m。估算将 C620 手册给出的指令电流比例 `20 A / 16384` 用于反馈，再乘 M3508 手册中的减速电机转矩常数 `0.3 N·m/A`。反馈比例和实际轴端扭矩均未经台架校准。数值保留各电调反馈的正负号，比较两路大小时看绝对值。对应的 `feedback_ready` 为 1 时才读该路数值。
