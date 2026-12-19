# Ozone 电机全局观察

重新编译、烧录 `build/basic_framework.elf`，Ozone 也加载同一份 ELF。
新增全局 `volatile` 变量 `g_dji_motor_debug`，驱动每次控制循环结束、调用 CAN 发送前更新。
它只复制诊断数据，不参与 PID、前馈、使能或联锁。

当前项目按注册顺序 `[0]` 为 1 号、`[1]` 为 2 号；先核对各项
`can_bus=1`、`motor_id=1/2`。未注册项保持为零。

在 Watched Data 添加 `g_dji_motor_debug` 展开，或逐行添加：

```c
g_dji_motor_debug[0].speed_ref_dps
g_dji_motor_debug[0].speed_dps
g_dji_motor_debug[0].speed_pid_output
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
全局副本写入值会被下一次驱动刷新覆盖；调参仍修改 `application/robot_def.h` 后重新编译烧录。
无需手填 RAM 地址，重新编译后通过同名符号读取。

## 1、2 号 M3508 输出轴扭矩估算

重新打开 `photo_gate.jdebug`，`Watched Data 1` 顶部会显示 1 号和 2 号的估算值及各自的 `feedback_ready`，刷新频率为 5 Hz。已有与板上固件匹配且包含 `g_dji_motor_debug` 的 ELF 即可使用。

```c
g_dji_motor_debug[0].current_feedback_raw * (20.0 / 16384.0) * 0.3
g_dji_motor_debug[1].current_feedback_raw * (20.0 / 16384.0) * 0.3
```

单位为 N·m。估算将 C620 手册给出的指令电流比例 `20 A / 16384` 用于反馈，再乘 M3508 手册中的减速电机转矩常数 `0.3 N·m/A`。反馈比例和实际轴端扭矩均未经台架校准。数值保留各电调反馈的正负号，比较两路大小时看绝对值。对应的 `feedback_ready` 为 1 时才读该路数值。
