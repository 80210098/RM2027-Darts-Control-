# 飞镖控制应用使用说明

本文对应当前源码：三台发射 M3508、4 号丝杆 yaw、双端点舵机，以及遥控器手动、遥控器自动、蓝牙自动三种编译配置。HX711 拉力计和光电门只用于 Ozone 观察，不参与发射条件、自动阶段判断或停机联锁。

供镖平台两舵机使用J16 C6/C7，扣紧/释放舵机3使用J16 C4。平台下降时舵机3同时扣紧，上升途中保持扣紧，上升等待结束后才释放；平台上升目标现为170°/10°以预留机械余量，当前无实际角度到位检测。手动拨轮正向上升、负向下降、回中保持；释放完成后保持，新鲜命令下的任务调度间隔不会使舵机3反复扣紧。`dart_feed_state` 提供下发角度/脉宽及变化、启停计数。参数集中在 `application/config/dart_servo_config.h` 的 `DART_FEED_*` 区域，详见 [供镖平台与扣紧舵机](../../.Doc/供镖平台双舵机.md)。

遥控器手动模式中 1/2 号使用速度环，3 号丝杆步进使用角度环 + 速度环；自动位置模式和 4 号 yaw 也使用角度环 + 速度环。主控不运行电流 PID；速度环输出 C620 原始电流指令，由电调内部电流环执行。

## 硬件与模型

- 飞镖舵机使用 PE9 = TIM1_CH1，对应 RoboMaster C 板 J16 的 C1 信号脚；同组 B1 为 5 V、A1 为 GND。实际接线和板卡朝向以 `.Doc/RoboMaster开发板C型用户手册.pdf` 印刷第 13 页为准。
- 1、2、3 号为发射机构 M3508，4 号为 yaw M3508。电机反馈是减速箱前转子编码器，角度单位是转子度。
- yaw 暂按 3508 减速箱输出轴直连导程 2 mm/圈丝杆，转轴到横向导轨的垂直距离 `450 mm`，模型为 `x = L × tan(theta)`。这些机构尺寸、方向、行程和连接是否允许相对滑动，都必须在装配后实测确认。
- yaw 的相对零位不是绝对机械零位。首次有效使能前先人工对正；反馈掉线后多圈位置不可恢复，必须停机、重新对正，再在 Ozone 写入 `dart_yaw.zero_request = 1`。
- C 板固定在底盘时，板载 BMI088/IST8310 只能测底盘运动，`StartINSTASK` 初始化成功后执行 INS 解算；它不能直接测出镖架相对底盘的 yaw。当前 yaw 角来自 4 号电机编码器和机构模型。

## 编译期模式开关

默认构建修改 [robot_def.h](../robot_def.h) 顶部的 `#define DART_CONTROL_MODE 0`，保存后重新编译、烧录并重启。默认值为 `0`。使用[独立构建预设](../../README.md#构建)时由预设指定模式。

| 值 | 控制模式 | 1、2 号电机速度环 | 操作区别 |
| --- | --- | --- | --- |
| `0` | 遥控器手动 | 手动 PID | 下档回中后，中档、上档使能，下档停机 |
| `1` | 遥控器自动 | 自动 PID | 右开关先中档或下档再拨上档启动，回程后等待手动释放，释放后进入下一轮。中档或下档取消 |
| `2` | 蓝牙自动 | 自动 PID | 由蓝牙端控制，单次流程完成后回到待机。详见[蓝牙遥控接入与排查](../../.Doc/蓝牙遥控接入与排查.md) |

## 模式 0：遥控器手动

上电、重连或右开关回下档后，保持右开关下档，双摇杆四轴和拨轮同时回中。保持回中再拨到中档或上档。若切换时有偏转，回到下档重新操作。初始扳机目标为扣住 55°，左开关下档时 PWM 关闭。

- 右摇杆上下 `rocker_r1` 给 1、2 号同一个带符号速度目标，两台各自闭环；实际瞬时转速不保证相同。
- 左摇杆左右 `rocker_l_` 每拨一次让 3 号丝杆移动一个设定步长；当前每步 **10 mm**，相反方向拨动减去一步。
- 右开关中档时，右摇杆左右 `rocker_r_` 控制 yaw 角速度，摇杆回中后保持当前目标角。上档时 yaw 使用 USB 视觉目标。
- 左三档上档后，左摇杆纵向先回中，再拨出死区选择舵机端点；向上选择 `DART_SERVO_FIRE_ANGLE_DEG`（释放），向下选择 `DART_SERVO_READY_ANGLE_DEG`（扣住）。左三档中档保持当前端点并保持 PWM；下档关闭舵机 PWM。

右开关下档、遥控掉线、指令超过 `DART_COMMAND_TIMEOUT_MS`，都会让电机输出归零并关闭舵机 PWM。摇杆回中时 1、2 号仍运行零速闭环；3 号继续走完当前步进目标并保持位置。

摇杆倍率和死区在 `application/config/dart_comm_config.h`。1、2 号满杆给定为 ±4620 转子°/s。电机方向、速度环 PID 和电流上限在 `application/config/dart_motor_config.h`。

### 四号 yaw 手动控制与调参

当前配置为 CAN1、C620 ID 4、M3508，使用 `DART_MOTOR_4_REVERSE` 设置装配方向。手动模式 `DART_CONTROL_MODE=0` 下，先人工对正镖架、将右摇杆回中，再把右开关拨到中档。右摇杆左右连续调 yaw，回中保持目标角，下档停止电流输出。yaw 单独检查自己的反馈与零位。

4 号在手动模式也使用角度环 + 速度环。`DART_MOTOR_4_SPEED_KP/KI/KD`、`DART_MOTOR_4_SPEED_INTEGRAL_LIMIT`、`DART_MOTOR_4_SPEED_MAX_OUT` 控制速度跟随和电流限幅；`DART_MOTOR_4_ANGLE_KP/KI/KD`、`DART_MOTOR_4_ANGLE_INTEGRAL_LIMIT`、`DART_MOTOR_4_ANGLE_DEADBAND_DEG`、`DART_MOTOR_4_ANGLE_MAX_SPEED_DPS` 控制转子位置跟随和转速上限。先调速度环，再调角度环；I/D 默认关闭，启用 I 时要给对应积分限幅设置正值。默认参数是初值，尚未在负载上调定。

转速主要改 `application/config/dart_yaw_config.h` 中的 `DART_MOTOR_4_ANGLE_MAX_SPEED_DPS`（转子度/秒）；当前 `27000` 按暂定机构模型换算，零位附近约为 `0.99°/s`。手动摇杆的规划上限由 `DART_YAW_MAX_RATE_DPS` 控制（镖架度/秒），实际限速取这两个上限换算后的较小值。提高速度时应先小幅增加转子速度上限，并确认 `DART_MOTOR_4_SPEED_MAX_OUT` 和速度 PID 能带动负载；单独提高 yaw 规划上限不会突破转子速度上限。机构尺寸、方向和软限位仍需按实际装配确认。

Ozone 可将以下表达式设为 5 Hz：`dart_yaw.online`、`dart_yaw.zero_valid`、`dart_yaw.fault`、`dart_yaw.target_angle_deg`、`dart_yaw.estimated_angle_deg`、`g_dji_motor_debug[3].current_command_raw`。默认注册顺序下调参实例为 `yaw_motor->motor_controller.speed_PID` 和 `yaw_motor->motor_controller.angle_PID`；电流指令与编码器估计角不能单独证明机构实际运动。

如 yaw 反馈曾掉线，右拨杆先置下档，恢复在线并等电机静止，人工对正后写 `dart_yaw.zero_request=1`，确认 `zero_valid=1`、`fault=0`，再拨中档进行手动调节。

### 三号丝杆每拨移动一段距离

在 `application/config/dart_motor_config.h` 修改步长。

```c
#define DART_MOTOR_3_STEP_MM 10.0f // 每次滑块位移，mm，必须是正数
```

已按用户确认的 **3508 原装减速箱、输出轴直连、丝杆导程 2 mm/圈** 换算。减速比为 `3591/187`；每 1 mm 位移对应约 `3456.58` 转子度。机械参数分别是 `DART_MOTOR_3_SCREW_LEAD_MM`、`DART_MOTOR_3_MOTOR_REDUCTION_RATIO`。改完重新编译、下载、复位。

右拨杆中档或上档使能后，左摇杆先回中；每向左或向右拨一次移动一步，持续拨住不会连续走。必须回中才能触发下一步，未采样到回中就直接反向拨动不会追加一步。触发阈值默认为 ±200，回中范围为 ±50，分别由 `DART_MOTOR_3_STEP_TRIGGER` 和 `DART_MOTOR_3_STEP_CENTER` 配置；两个阈值之间保持当前触发状态，避免小幅抖动重复计步。

新目标最多领先实际位置 `DART_MOTOR_3_MAX_LEAD_MM`（默认一步，另留角度死区）。超过提前量或行程时拒绝整步，回中后才能重新尝试。松开摇杆不会取消移动，到位后保持位置。步进转子速度上限复用 `DART_MOTOR_3_MOVE_SPEED_DPS`（当前 7200 转子度/秒，理论换算约 2.08 mm/s），同时受 `DART_MOTOR_3_ANGLE_MAX_SPEED_DPS` 限制。按该上限匀速走 10 mm 约需 4.80 秒；临近目标时角度环会减速，实际速度与到位时间还受负载和速度环跟随能力影响，需实测。方向由 `DART_MOTOR_3_REVERSE` 和实际装配共同决定。

右拨杆下档、遥控掉线、指令过期或 3 号反馈/参考失效时停止输出并取消步进目标。重新使能时从实际位置建立新目标，摇杆必须先回中；不会补走停机前剩余距离。反馈重连仍需要按原流程停机、人工恢复参考并写 `dart_launch_state.zero_request=1`，不能靠重新拨杆解除失效参考。

首次有效使能或人工重标时的位置是相对零位。`DART_MOTOR_3_MIN_TRAVEL_MM` 和 `DART_MOTOR_3_MAX_TRAVEL_MM` 暂设为 −10、+10 mm，独立于步长。实测后填写扣除机械余量的两侧行程。

Ozone 中观察（`photo_gate.jdebug` 已自动添加，5 Hz）：

| 表达式 | 含义 |
| --- | --- |
| `dart_launch_state.motor_3_target_mm` | 手动步进目标，相对零位，mm |
| `dart_launch_state.motor_3_position_mm` | 编码器换算的位移，相对零位，mm；不测量间隙/滑移 |
| `dart_launch_state.motor_3_limit_active` / `motor_3_blocked_steps` | 最近一步被行程或提前量拦截的标志 / 累计次数 |
| `dart_launch_state.motor_3_step_count` | 本次启动接受的步进次数，两个方向都加 1 |
| `dart_launch_state.motor_3_step_active` | 1=手动位置目标有效；0 时目标字段仅保留上次显示值 |
| `dart_launch_state.motor_3_step_armed` | 1=已回中，允许下一次拨出触发 |
| `dart_launch_state.zero_valid_mask` | 第 2 位（数值 4）表示 3 号零位有效 |
| `dart_launch_state.reference_lost_mask` | 第 2 位（数值 4）表示 3 号参考丢失 |

反馈位移仅在有效反馈/参考下更新；结合有效位判断是否为当前值。将到位后的位移与 `g_dart_speed_mps`、`g_dart_measurement_count` 对照，可手动记录位置—射速标定表。

1、2 号角度相关电流前馈由 `DART_MOTOR_1_ANGLE_CURRENT_FF_K` 与 `DART_MOTOR_2_ANGLE_CURRENT_FF_K` 控制，单位是 C620 原始电流指令/转子度。两台当前 K 均为 0。逻辑前馈为 `K × 实际相对转子角度`，再补偿反装方向。若 K=0.05，-36000° 对应逻辑 -1800，反装的 1 号原始前馈为 +1800。前馈与速度 PID 相加后受各台 `SPEED_MAX_OUT` 和 ±16384 协议范围限制。这些值尚未完成实机标定。

## 模式 1：自动回程与手动释放循环

先人工将1、2号机构放在最上方，再启动自动模式。程序记录此次启动的编码器位置作为初值，不寻找机械顶端；连续循环始终使用同一个初值，不把每轮回程误差累加到下一轮。下档和重新启动沿保留已记录的 1、2 号原点。重启前须恢复顶部。首次上电和参考丢失后由人工确认机械位置。

1. **PREPARE**：扳机先输出手动模式的释放端点 `DART_SERVO_FIRE_ANGLE_DEG`。保留供镖平台下降、供镖舵机3扣紧的流程；电机和yaw保持启动位置。等待准备时间、下降时间以及连续稳定条件。
2. **FEED_UP**：平台上升避让，供镖舵机3保持扣紧；等待上升时间及连续稳定条件后才释放供镖舵机3。平台没有到位反馈，采用开环等待。
3. **LOAD**：1号原始 `measure.total_angle` 到“初值 + 52125°”，2号到“初值 - 52125°”，扳机仍释放。目标用各台 `NORMAL/REVERSE` 宏换算为逻辑位置。当前1号反装、2号正装，因此两台逻辑目标都比各自初值减少52125°。
4. **COCK**：两台位置误差和速度持续符合到位条件后，扳机扣回 `DART_SERVO_READY_ANGLE_DEG`，等待 `DART_AUTO_COCK_MS`。此等待不是扳机实际位置检测。
5. **RETURN_HOME**：1、2号按回程轨迹回到此次启动记录的初值。扳机保持扣住；回程连续稳定到位后才进入下一步。
6. **WAIT_RELEASE**：保持初始位置和扣住角度，等待手动释放。左三档置上档，左摇杆纵向回中，再向上拨出死区。准备/下行/回程期间的释放操作会被丢弃；提前拨住不能在到位后自动发射。左三档中/下档不接受释放操作；自动状态机仍保持扳机扣住。此阶段不限人工等待时间，持续校验反馈、位置和速度。
7. **RELEASE**：识别到新的手动释放操作后，输出与手动模式相同的释放端点，保持 `DART_AUTO_RELEASE_MS`（默认300 ms）；计数加一，自动开始下一轮PREPARE。右开关保持上档即可，不用重新启动。下一轮同样要有新的手动释放操作；一直按住不会连发。

3号电机和yaw在整个流程中保持此次启动的位置。扳机没有实际位置传感器，程序识别的是遥控操作，不能确认机械上已完成释放。光电门和拉力计继续仅用于观察。

模式 1、2 共用下列回程控制。默认连续稳定时间 100 ms，各电机误差 ≤5 转子°、速度 ≤30 转子°/s，yaw 误差 ≤0.03°、角速度 ≤0.03°/s。COCK 扣回等待至少 500 ms。若仅 1、2 号速度短时超出静止阈值，继续闭环保持位置，速度恢复后重新累计 100 ms 稳定时间。持续超速达到 100 ms、扣回等待达到 1500 ms 仍未完成、位置超差或其他轴失稳均触发故障 5。WAIT_RELEASE 和 RELEASE 仍逐拍检查所有到位条件。人工等待无超时，其余阶段总超时 120000 ms。失联、急停、反馈失效、平台 PWM 启动失败、配置非法或主动取消均停止输出。有故障锁定时按下方人工恢复步骤操作。

自动循环参数见 `application/config/dart_auto_config.h`。`DART_AUTO_MOTOR_1_TRAVEL_DEG` / `DART_AUTO_MOTOR_2_TRAVEL_DEG` 分别是原始 `total_angle` 增量；自动模式不再使用旧的 `DART_MOTOR_12_TARGET_ANGLE_DEG`、3号目标和yaw目标。

1、2号采用共享时间进度的梯形轨迹，角度外环P修正轨迹误差，轨迹速度前馈与修正相加后交给速度内环PI。下行、回程默认各规划5000 ms：加速600 ms、匀速3700 ms、减速600 ms，最后留100 ms连续到位确认。52125转子°对应匀速约12122转子°/s。5秒是规划目标；负载、速度环响应和制动能力会影响实际时间，未达到最终位置和低速判据不会提前扣扳机或进入手动释放阶段。

`DART_AUTO_MOVE_MS` 和 `DART_AUTO_RETURN_MS` 设置两个方向的单程时间，`DART_AUTO_RAMP_MS` 设置单侧加减速时间。下行上限 `DART_AUTO_MOTOR_12_MAX_SPEED_DPS` 和回程上限 `DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS` 均为 15000 转子°/s。位置修正上限为 3000 转子°/s，前馈与修正之和受总上限约束。配置若无法满足行程、时间、峰值速度和模型加速度要求，会拒绝启动。

两台电机的角度、前馈和限幅成对更新。实测位置超前时速度前馈线性衰减，超前达到 `DART_AUTO_FF_FADE_LEAD_DEG`（默认 50 转子°）时降至零。扣回保持及回程中，实际顺向速度达到或超过当拍速度环给定时，清除顺推积分和顺推电流前馈，保留抗弹簧的反向积分。回程速度环独立使用 `DART_MOTOR_1_RETURN_SPEED_*` 和 `DART_MOTOR_2_RETURN_SPEED_*`，两台初值均为 Kp=8、Ki=2、Kd=0、积分限幅 6000。最终电流指令上限仍由各台 `SPEED_MAX_OUT` 限制为 14000。

自动模式下，1、2 号相邻 CAN 反馈恰好相隔半圈，或两帧中较大的转速乘以帧间隔（加 1 ms 计时裕量）达到半圈时，程序作废旧多圈参考并联停双机。此时即使 CAN 已恢复，仍需先禁能、人工复位机构并确认三台电机静止，再用 `dart_launch_state.zero_request = 1` 重建参考。

接近终点时按实际编码器剩余距离降低速度上限，制动模型参数为 `DART_AUTO_BRAKE_DECEL_DPS2`（默认 22000 转子°/s²，尚未实测）。位置参考始终限制在初值与目标之间。实际越界超过 60 转子°、任一活动阶段执行中断超过 20 ms，或单程到 6000 ms 仍未稳定，都会锁存故障、同时撤销两台驱动。`dart_auto.fault` 对应值依次为 7、11、10。跟踪误差和双机进度差仅供观察，旧故障编号 8、9 保留。

当前仅有电机编码器，无机构限位和独立滑台位置传感器。60°是软件越界报错阈值，不是已验证的机械安全余量；故障停机输出零电流，不能保证主动刹停，惯性或外力仍可能使机构移动。应先低负载核对完整行程是否留有机械余量，再带载确认减速能力、同步偏差及单程实测时间；仅凭轨迹测试不能保证不脱轨。

Ozone中观察：

| 表达式 | 含义 |
| --- | --- |
| `dart_auto.state` / `dart_auto.fault` | 当前阶段、故障原因 |
| `dart_auto.completed_cycles` | 此次启动已完成手动释放并等待结束的轮数 |
| `dart_auto.home_angle_deg[0]` / `[1]` | 锁定的初始逻辑位置 |
| `dart_auto.load_target_deg[0]` / `[1]` | 下行逻辑目标 |
| `dart_auto.release_started` | 本轮是否接受了手动释放操作 |
| `dart_auto.last_move_ms` / `dart_auto.last_return_ms` | 最近一次下行/回程从开始到稳定确认结束的实际时间；本次启动未完成时为0 |
| `dart_return.first_arrival_ms` | 两台分别首次进入终点容差或跨过终点的回程用时，0 表示尚未记录 |
| `dart_return.peak_speed_dps` / `dart_return.peak_speed_at_ms` | 回程采样到的最大绝对转子速度及其距回程开始的时间 |
| `dart_return.max_lead_deg` / `dart_return.brake_saturation_ms` | 最大超前转子角度、与实际转速反向且达到限幅的电流指令累计毫秒数，仅统计软件指令 |
| `dart_return.max_feedback_gap_ms` / `dart_return.ambiguous_encoder_mask` | 回程 CAN 最大帧间隔、编码器半圈歧义标志（1 为 1 号，2 为 2 号，3 为两台） |
| `dart_return.cock_unsteady_samples` | 扣回等待期间仅 1、2 号速度超出静止阈值的采样次数 |
| `dart_return.stop_stage` / `dart_return.stop_stage_ms` / `dart_return.stop_fault` | 首次停机所处阶段、阶段内时间和当时的自动故障号。4 为扣回，5 为回程 |
| `dart_return.stop_reason` | 0 无中断，1 取消，2 控制源离线，3 蓝牙急停，4 指令过期，5 反馈失效，6 自动故障，7 输出失败 |
| `dart_auto.trajectory_speed_dps[0]` / `[1]` | 逻辑轨迹速度前馈，未含位置修正 |
| `dart_auto.tracking_error_deg[0]` / `[1]` | 轨迹参考与实际逻辑角度之差，仅观察、不触发停机 |
| `dart_auto.sync_error_deg` | 两台归一化进度差折算的转子度，仅观察、不触发停机 |
| `g_dji_motor_debug[0].speed_ref_dps` / `[1].speed_ref_dps` | 实际速度PID目标，含前馈与位置修正，按原始电机方向 |
| `dart_auto.active_config` | 本轮私有配置快照的只读副本 |
| `dart_auto_config.motor_travel_deg[0]` / `[1]` | 下轮使用的原始反馈增量 |

`dart_return` 数组下标 0、1 分别对应 1、2 号。记录保留到下轮进入 PREPARE 或重启。测试后先保存该结构和 `dart_auto.last_return_ms`。`dart_auto_config` 每轮开始时快照，修改在下一轮生效。为避免逐字段写入被跨轮采样，应先取消运行、暂停 MCU，再完整修改配置，恢复后重新启动。上板效果尚需实测。

## 自动中断与人工恢复

模式 1、2 在 `LOAD` 到 `RELEASE` 之间取消、断联或急停会锁定故障 12，包括 `WAIT_RELEASE`。扳机或供镖 PWM 启动失败会锁定故障 13。其他自动故障保留原故障号。`PREPARE`、`FEED_UP` 正常取消后可重新发起，无需重标有效原点。

1. 先保存 `dart_fault_snapshot`、`dart_trace` 和 `dart_return`。排除故障并卸除储能。故障时电机零电流、舵机 PWM 关闭，弹簧仍能拉动机构。
2. 人工恢复 1、2 号顶部和 3 号丝杆基准。控制源保持在线，右开关下档，蓝牙端用 `0` 请求下档。确认 1/2/3 反馈新鲜且静止。若原参考还有效，锁定时 1、2 号与原零位的差须分别在 5 转子° 内。
3. Ozone 写 `dart_launch_state.zero_request = 1`。程序一次性处理请求，条件不满足时需重新确认并重写。确认 `zero_valid_mask=7`、`reference_lost_mask=0`、`dart_auto.recovery_required=0`、`dart_auto.fault=0`。若 yaw 也丢失参考，另行对正，写 `dart_yaw.zero_request=1` 并检查 `dart_yaw.zero_valid=1`、`dart_yaw.fault=0`。
4. 确认待机后再发新的启动沿。旧启动号已消耗。断电后相对零位和锁定记录会丢失，每次冷启动都需要核对机械位置。

## 参数与限位

常改参数分布在 `application/config/`，见[参数索引](../../README.md#调参入口)。

- `DART_AUTO_MOTOR_1_TRAVEL_DEG` / `DART_AUTO_MOTOR_2_TRAVEL_DEG`：自动下行时原始total_angle增量。
- `DART_MOTOR_*_TARGET_ANGLE_DEG`：保留的位置控制接口默认参数。
- `DART_YAW_PIVOT_DISTANCE_MM`、`DART_YAW_SCREW_LEAD_MM`、`DART_YAW_MOTOR_REDUCTION_RATIO`：yaw 机构模型。
- `DART_YAW_MIN_ANGLE_DEG` / `DART_YAW_MAX_ANGLE_DEG`、`DART_YAW_MIN_TRAVEL_MM` / `DART_YAW_MAX_TRAVEL_MM`：软件限位初值。
- `DART_YAW_MAX_RATE_DPS`、`DART_YAW_MAX_ACCEL_DPSS`：yaw 规划限制。规划上限为 3°/s，转子速度和机构几何进一步限制实际参考速度。
- `DART_FEED_*`：平台两舵机独立上下角度、供镖舵机3扣紧/释放角、各自行程/脉宽及自动升降等待。
- `DART_AUTO_*`：自动行程、准备、扣回等待、稳定、释放等待和阶段超时。
- `DART_SERVO_READY_ANGLE_DEG`、`DART_SERVO_FIRE_ANGLE_DEG`：舵机准备/释放端点，数值以当前头文件为准。

软件限位不能代替机械硬限位；首次上板应在低负载下确认方向、反馈符号、行程和电流上限。4 号 yaw 的 PID 和限流也是初始值，不能把主机假反馈测试通过当作带负载可直接发射的证明。

## 内部回原位接口

`DartCmdReturnHome(cmd)` 构造 1/2/3 回到记录零位、yaw 目标为 0°且舵机关闭的内部命令，调用方仍需通过 `DART_LAUNCH_CMD_TOPIC` 发布并持续刷新时间戳。两个遥控器模式均未调用此接口。右开关中档在模式 `0` 下使能手动控制，在模式 `1` 下取消自动流程。没有有效参考时它不能替代机械回零，也不能解除掉线参考失效锁存。1/2/3 仍使用独立的 `DART_MOTOR_*_RETURN_SPEED_DPS` 上限。

## Ozone 观察与重新标零

- `dart_launch_state`：1、2、3 号逻辑相对转子角、速度、命令年龄、零位有效位和参考丢失位。手动复位机构后，控制源在线、下档命令有效且三台静止时写 `zero_request = 1`。
- `dart_yaw`：估算 yaw 角/角速度、丝杆位移、目标、规划参考、状态、故障、反馈 epoch 和零位。掉线后先人工对正，再在禁能且静止时写 `zero_request = 1`。
- `dart_auto` / `dart_auto_config`：自动阶段、故障、本周期快照和下一周期配置；1、2、3 角度是转子度，yaw 是镖架度。
- `hx711`：原始计数、标定状态和 `force_N`；未完成标定时不能把它当作可信牛顿值。
- `g_dart_speed_mps`、`g_dart_measurement_count`、`g_dart_result_valid`：光电门测速结果，仅用于观察。

1/2 号在执行任务和电机驱动层均成对校验。双机快照在同一控制周期内使用。任意一侧反馈失效、参考跨重连或计算失败时，发送前将同一 CAN 帧内两路指令同时清零。

反馈必须为完整 8 字节 CAN 帧且编码器处于 0..8191；电机反馈和命令时效均为 20 ms。DBUS 和蓝牙分别以 100 ms、300 ms 为离线阈值，同时检查守护计数和接收时刻。命令层切换使能或下档状态会撤销先前命令。驱动把指令与建立参考时的反馈 epoch 绑定，在计算前后复核，拒绝重连后的旧参考。自动 PWM 输出前再次核对反馈周期、遥控在线与命令年龄。

驱动层在 CAN 反馈失效或控制指令超时后发送零电流；检测到停机后清 PID 历史。它不能替代舵机的独立硬件看门狗；如果执行任务本身卡住，不应声称舵机 PWM 仍有独立停机保证。

## 构建与验证

[仓库构建说明](../../README.md#构建)列出默认工程和独立预设。主机回归执行 `python3 -B tests/run.py`。单独验证双机和执行层可运行 `python3 -B tests/dart_position/run.py`，其中包含生产 PID 的独立回程测试、默认步长和 0.25、2 mm 步长变体。

主机使用模拟反馈、串口和 PWM。需在台架上分别验证真实电机负载、机构行程、回程制动、任务时序与舵机到位情况。故障数据的查看及导出见 [Ozone 电机调试](../../.Doc/Ozone电机调试.md)。

## 暂不清理的模块

`.Doc/dart_unused_modules_review.md` 只是一份候选清理清单。旧 `dart_tension.c/.h` 和阈值宏仍保留但不在发射执行路径中；HX711 与光电门驱动必须继续保留。未经确认不要删除旧业务、IMU、外设初始化或共享驱动。

