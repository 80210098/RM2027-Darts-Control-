# 飞镖控制应用使用说明

本文对应当前源码：三台发射 M3508、4 号丝杆 yaw、双端点舵机，以及编译期遥控/自动两种模式。HX711 拉力计和光电门只用于 Ozone 观察，不参与发射条件、自动阶段判断或停机联锁。

遥控模式中 1/2 号使用速度环，3 号丝杆步进使用角度环 + 速度环；自动位置模式和 4 号 yaw 也使用角度环 + 速度环。主控不运行电流 PID；速度环输出 C620 原始电流指令，由电调内部电流环执行。

## 硬件与模型

- 飞镖舵机使用 PE9 = TIM1_CH1，对应 RoboMaster C 板 J16 的 C1 信号脚；同组 B1 为 5 V、A1 为 GND。实际接线和板卡朝向以 `.Doc/RoboMaster开发板C型用户手册.pdf` 印刷第 13 页为准。
- 1、2、3 号为发射机构 M3508，4 号为 yaw M3508。电机反馈是减速箱前转子编码器，角度单位是转子度。
- yaw 暂按 3508 减速箱输出轴直连导程 2 mm/圈丝杆，转轴到横向导轨的垂直距离 `600 mm`，模型为 `x = L × tan(theta)`。这些机构尺寸、方向、行程和连接是否允许相对滑动，都必须在装配后实测确认。
- yaw 的相对零位不是绝对机械零位。首次有效使能前先人工对正；反馈掉线后多圈位置不可恢复，必须停机、重新对正，再在 Ozone 写入 `dart_yaw.zero_request = 1`。
- C 板固定在底盘时，板载 BMI088/IST8310 只能测底盘运动，当前没有启动 INS 解算；它不能直接测出镖架相对底盘的 yaw。当前 yaw 角来自 4 号电机编码器和机构模型。

## 编译期模式开关

修改 `application/robot_def.h` 的 `DART_REMOTE_CONTROL_MODE` 后重新构建。默认值为 `1`；该宏不是 CMake 缓存变量。

| 值 | 行为 | 启动方式 |
| --- | --- | --- |
| `1` | 1/2 号遥控速度、3 号定距离步进 | 右三档拨到上档使能；中档或下档停机 |
| `0` | 自动单发状态机 | 右三档先置于中档/下档，再拨到上档启动一发；持续上档不会重复；中档/下档取消当前周期 |

目前自动启动方式是实现约定，用户尚未单独确认这个拨杆操作；使用时应按上述约定操作。自动流程由状态机控制舵机，不使用左三档开关作为发射确认。

模式切换后必须重新编译、下载并重启。上电或遥控失联时，模式 0 必须先看到一次中档/下档，不能直接用持续上档触发新一发。

## 模式 1：遥控

右三档上档且遥控在线时：

- 右摇杆上下 `rocker_r1` 给 1、2 号同一个带符号速度目标，两台各自闭环；实际瞬时转速不保证相同。
- 左摇杆左右 `rocker_l_` 每拨一次让 3 号丝杆移动一个设定步长；当前每步 **10 mm**，相反方向拨动减去一步。
- 右摇杆左右 `rocker_r_` 控制 yaw 角速度，当前软件方向相对原始通道取反；摇杆回中后保持当前目标角。
- 左三档上档允许左摇杆上下选择舵机端点；向上选择 `DART_SERVO_HIGH_ANGLE_DEG` 准备/扣住，向下选择 `DART_SERVO_LOW_ANGLE_DEG` 释放。左三档中档保持当前端点并保持 PWM；下档关闭舵机 PWM。

右三档中档/下档、遥控掉线、指令超过 `DART_COMMAND_TIMEOUT_MS`，都会让电机输出归零并关闭舵机 PWM。摇杆回中时 1、2 号仍运行零速闭环；3 号继续走完当前步进目标并保持位置。

摇杆到速度的比例、死区、各电机反向宏和 PID/电流上限均在 `application/robot_def.h`，以当前源码为准。

### 四号 yaw 手动控制与调参

当前配置为 CAN1、C620 ID 4、M3508，使用 `DART_MOTOR_4_REVERSE` 设置装配方向。手动模式 `DART_REMOTE_CONTROL_MODE=1` 下，先人工对正镖架、将右摇杆回中，再把右三档拨到上档；右摇杆左右连续调 yaw，回中保持目标角，中/下档停止电流输出。yaw 单独检查自己的反馈与零位。

4 号在手动模式也使用角度环 + 速度环。`DART_MOTOR_4_SPEED_KP/KI/KD`、`DART_MOTOR_4_SPEED_INTEGRAL_LIMIT`、`DART_MOTOR_4_SPEED_MAX_OUT` 控制速度跟随和电流限幅；`DART_MOTOR_4_ANGLE_KP/KI/KD`、`DART_MOTOR_4_ANGLE_INTEGRAL_LIMIT`、`DART_MOTOR_4_ANGLE_DEADBAND_DEG`、`DART_MOTOR_4_ANGLE_MAX_SPEED_DPS` 控制转子位置跟随和转速上限。先调速度环，再调角度环；I/D 默认关闭，启用 I 时要给对应积分限幅设置正值。默认参数是初值，尚未在负载上调定。

转速主要改 `application/robot_def.h` 中的 `DART_MOTOR_4_ANGLE_MAX_SPEED_DPS`（转子度/秒）；当前 `1800` 按暂定机构模型换算，yaw 约为 `0.05°/s`。手动摇杆的规划上限由 `DART_YAW_MAX_RATE_DPS` 控制（镖架度/秒），实际限速取这两个上限换算后的较小值。提高速度时应先小幅增加转子速度上限，并确认 `DART_MOTOR_4_SPEED_MAX_OUT` 和速度 PID 能带动负载；单独提高 yaw 规划上限不会突破转子速度上限。机构尺寸、方向和软限位仍需按实际装配确认。

Ozone 可将以下表达式设为 5 Hz：`dart_yaw.online`、`dart_yaw.zero_valid`、`dart_yaw.fault`、`dart_yaw.target_angle_deg`、`dart_yaw.estimated_angle_deg`、`g_dji_motor_debug[3].current_command_raw`。默认注册顺序下调参实例为 `yaw_motor->motor_controller.speed_PID` 和 `yaw_motor->motor_controller.angle_PID`；电流指令与编码器估计角不能单独证明机构实际运动。

如 yaw 反馈曾掉线，右拨杆先置中/下档，恢复在线并等电机静止，人工对正后写 `dart_yaw.zero_request=1`，确认 `zero_valid=1`、`fault=0`，再拨上档。

### 三号丝杆每拨移动一段距离

在 `application/robot_def.h` 修改：

```c
#define DART_MOTOR_3_STEP_MM 10.0f // 每次滑块位移，mm，必须是正数
```

已按用户确认的 **3508 原装减速箱、输出轴直连、丝杆导程 2 mm/圈** 换算。减速比为 `3591/187`；每 1 mm 位移对应约 `3456.58` 转子度。机械参数分别是 `DART_MOTOR_3_SCREW_LEAD_MM`、`DART_MOTOR_3_MOTOR_REDUCTION_RATIO`。改完重新编译、下载、复位。

操作：右拨杆上档使能后，左摇杆先回中；每向左或向右拨一次移动一步，持续拨住不会连续走。必须回中才能触发下一步，未采样到回中就直接反向拨动不会追加一步。触发阈值默认为 ±200，回中范围为 ±50，分别由 `DART_MOTOR_3_STEP_TRIGGER` 和 `DART_MOTOR_3_STEP_CENTER` 配置；两个阈值之间保持当前触发状态，避免小幅抖动重复计步。

每次有效拨动累加到目标位置；上一段尚未走完时再次回中拨动，也会累加一个步长。松开摇杆不会取消移动，到位后保持位置。步进转子速度上限复用 `DART_MOTOR_3_MOVE_SPEED_DPS`（当前 7200 转子度/秒，理论换算约 2.08 mm/s），同时受 `DART_MOTOR_3_ANGLE_MAX_SPEED_DPS` 限制。按该上限匀速走 10 mm 约需 4.80 秒；临近目标时角度环会减速，实际速度与到位时间还受负载和速度环跟随能力影响，需实测。方向由 `DART_MOTOR_3_REVERSE` 和实际装配共同决定。

右拨杆中/下档、遥控掉线、指令过期或 3 号反馈/参考失效时停止输出并取消步进目标。重新使能时从实际位置建立新目标，摇杆必须先回中；不会补走停机前剩余距离。反馈重连仍需要按原流程停机、人工恢复参考并写 `dart_launch_state.zero_request=1`，不能靠重新拨杆解除失效参考。

首次有效使能时的位置是相对零位，不能替代机械回零。未设置 3 号丝杆的总行程软件限位：实际允许行程尚未提供，测试时应按机构行程选择步长和方向。

Ozone 中观察（`photo_gate.jdebug` 已自动添加，5 Hz）：

| 表达式 | 含义 |
| --- | --- |
| `dart_launch_state.motor_3_target_mm` | 手动步进目标，相对零位，mm |
| `dart_launch_state.motor_3_position_mm` | 编码器换算的位移，相对零位，mm；不测量间隙/滑移 |
| `dart_launch_state.motor_3_step_count` | 本次启动接受的步进次数，两个方向都加 1 |
| `dart_launch_state.motor_3_step_active` | 1=手动位置目标有效；0 时目标字段仅保留上次显示值 |
| `dart_launch_state.motor_3_step_armed` | 1=已回中，允许下一次拨出触发 |
| `dart_launch_state.zero_valid_mask` | 第 2 位（数值 4）表示 3 号零位有效 |
| `dart_launch_state.reference_lost_mask` | 第 2 位（数值 4）表示 3 号参考丢失 |

反馈位移仅在有效反馈/参考下更新；结合有效位判断是否为当前值。将到位后的位移与 `g_dart_speed_mps`、`g_dart_measurement_count` 对照，可手动记录位置—射速标定表。

1、2 号角度相关电流前馈由 `DART_MOTOR_1_ANGLE_CURRENT_FF_K` 与 `DART_MOTOR_2_ANGLE_CURRENT_FF_K` 控制，单位是 C620 原始电流指令/转子度；具体 K 以头文件当前值为准，设为零可关闭对应前馈。逻辑前馈为 `K × 实际相对转子角度`，再补偿反装方向；例如 -36000° 对应逻辑 -1800，反装的 2 号原始前馈为 +1800。前馈与速度 PID 相加后受各台 `SPEED_MAX_OUT` 和 ±16384 协议范围限制。这些值尚未完成实机标定。

## 模式 0：自动单发

每个周期只允许一次发射，执行顺序固定为：

1. **PREPARE**：舵机输出 `DART_SERVO_HIGH_ANGLE_DEG`，三台电机和 yaw 保持本周期开始时的位置，等待准备时间。
2. **LOAD**：只把 1、2 号移到 `dart_auto_config.motor_target_deg[0..1]`；3 号和 yaw 保持起始目标。
3. **AIM**：3 号移到 `motor_target_deg[2]`，同时 yaw 移到 `yaw_target_deg`。
4. **RELEASE**：1、2、3 和 yaw 位置误差、速度均满足稳定判据后，再保持准备角一段时间；然后舵机切到 `DART_SERVO_LOW_ANGLE_DEG` 并保持释放时间，进入 DONE。
5. **DONE/FAULT**：DONE 保持最终电机位置和释放角，仍检查反馈在线/有限值；RELEASE 期间丢失到位或低速条件会故障。活动阶段超时、反馈无效或配置非法也会关闭输出，必须先取消再用新的周期号重试。DONE 不持续执行 RELEASE 的位置误差判据。

自动目标通过本板的 `volatile DartAutoConfig dart_auto_config` 提供，可在 Ozone 修改。应先取消周期、暂停 MCU，再完整修改配置，恢复后重新启动；逐字段在线写入并不保证整组参数同时更新。配置在新周期开始时快照，中途修改不改变本发快照。当前默认目标仍是 1、2 号 `-36000°`、3 号 `360°`、yaw `0°`，这些是相对转子/镖架参考的示例初值，未完成机构标定。当前只实现单发顺序，没有自动装填、四连发或每发后的机械复位，也没有外部上位机/第二块 C 板 yaw 命令协议。

默认准备时间为 250 ms，连续稳定时间为 100 ms，RELEASE 在进入后还需再稳定 100 ms 才输出释放端点角，释放保持 300 ms。每个活动阶段分别有 120000 ms 超时。默认到位判据为各电机误差 ≤5 转子°、速度 ≤30 转子°/s，yaw 误差 ≤0.03°、角速度 ≤0.03°/s；需同时持续满足。

3 号微调是相对零位的绝对目标，每次仍到 360°，不会逐发追加 360°。下一发装填/复位需另行定义。

## 参数与限位

常改参数集中在 `application/robot_def.h`：

- `DART_MOTOR_*_TARGET_ANGLE_DEG`：1、2、3 号转子目标角。
- `DART_YAW_PIVOT_DISTANCE_MM`、`DART_YAW_SCREW_LEAD_MM`、`DART_YAW_MOTOR_REDUCTION_RATIO`：yaw 机构模型。
- `DART_YAW_MIN_ANGLE_DEG` / `DART_YAW_MAX_ANGLE_DEG`、`DART_YAW_MIN_TRAVEL_MM` / `DART_YAW_MAX_TRAVEL_MM`：软件限位初值。
- `DART_YAW_MAX_RATE_DPS`、`DART_YAW_MAX_ACCEL_DPSS`：yaw 规划限制。当前转子速度上限使可达 yaw 速度约为 `0.05°/s`，3°动作可能需要约一分钟。
- `DART_AUTO_*`：准备、稳定、释放和阶段超时。
- `DART_SERVO_READY_ANGLE_DEG`、`DART_SERVO_FIRE_ANGLE_DEG`：舵机准备/释放端点，数值以当前头文件为准。

软件限位不能代替机械硬限位；首次上板应在低负载下确认方向、反馈符号、行程和电流上限。4 号 yaw 的 PID 和限流也是初始值，不能把主机假反馈测试通过当作带负载可直接发射的证明。

## 内部回原位接口

`DartCmdReturnHome(cmd)` 构造 1/2/3 回到记录零位、yaw 目标为 0°且舵机关闭的内部命令，调用方仍需通过 `DART_LAUNCH_CMD_TOPIC` 发布并持续刷新时间戳。当前两种拨杆流程均不调用它，中档只停机/取消。没有有效参考时它不能替代机械回零，也不能解除掉线参考失效锁存。1/2/3 仍使用独立的 `DART_MOTOR_*_RETURN_SPEED_DPS` 上限。

## Ozone 观察与重新标零

- `dart_launch_state`：1、2、3 号逻辑相对转子角、速度、命令年龄、零位有效位和参考丢失位。手动复位机构后，遥控在线、命令有效、总使能关闭且三台静止时写 `zero_request = 1`。
- `dart_yaw`：估算 yaw 角/角速度、丝杆位移、目标、规划参考、状态、故障、反馈 epoch 和零位。掉线后先人工对正，再在禁能且静止时写 `zero_request = 1`。
- `dart_auto` / `dart_auto_config`：自动阶段、故障、本周期快照和下一周期配置；1、2、3 角度是转子度，yaw 是镖架度。
- `hx711`：原始计数、标定状态和 `force_N`；未完成标定时不能把它当作可信牛顿值。
- `g_dart_speed_mps`、`g_dart_measurement_count`、`g_dart_result_valid`：光电门测速结果，仅用于观察。

1/2 号在执行任务检查到任一反馈/参考失效时一起停止；驱动看门狗按实例独立工作，不能把它描述为硬件级成组联锁。

反馈必须为完整 8 字节 CAN 帧且编码器处于 0..8191；电机反馈和命令时效均为 20 ms。遥控离线计数为 100 个 1 ms 守护周期，不是独立硬件计时器。驱动把指令与建立参考时的反馈 epoch 绑定，在计算前后复核，拒绝重连后的旧参考。自动 PWM 输出前再次核对反馈周期、遥控在线与命令年龄。

驱动层在 CAN 反馈失效或控制指令超时后发送零电流；检测到停机后清 PID 历史。它不能替代舵机的独立硬件看门狗；如果执行任务本身卡住，不应声称舵机 PWM 仍有独立停机保证。

## 构建与验证

ARM 构建命令：

```sh
"/Users/chen/Library/Application Support/stm32cube/bundles/cmake/4.3.1+st.1/CMake.app/Contents/bin/cmake" --build build -j 4
```

主机回归：

```sh
python3 tests/control_io/run.py
python3 tests/dart_auto/run.py
python3 tests/dart_yaw/run.py
python3 tests/dart_position/run.py
```

这些测试覆盖 3 号丝杆单步/持续拨住/回中再触发、0.25/1/2 mm 步长、目标累加/到位保持/取消、反馈重连/重标零，以及通信、状态机、几何换算、两种编译模式、指令/反馈超时、1/2 联动停机、重连重标和传感器独立性；假反馈和桩化舵机不模拟丝杆间隙、弹性、卡滞、真实 RTOS 抢占或真实 PWM 到位。当前没有烧录、实机运行、PID/行程/速度标定或实际发射验证。

## 暂不清理的模块

`.Doc/dart_unused_modules_review.md` 只是一份候选清理清单。旧 `dart_tension.c/.h` 和阈值宏仍保留但不在发射执行路径中；HX711 与光电门驱动必须继续保留。未经确认不要删除旧业务、IMU、外设初始化或共享驱动。

