# 飞镖工程遗留模块审阅与待确认清理清单

审阅日期：2026-10-20。范围为当前工作区源码、CMake 编译清单、初始化入口、FreeRTOS 任务及审阅开始时已有 ELF 的符号。这里只整理候选项，没有删除模块或关闭现有外设。

本轮用户补充了明确边界：模式 0 改为“1/2 号到位 → 3 号微调与 yaw 同时调整 → 舵机释放”的自动顺序，模式 1 为遥控。HX711 拉力和光电门只供 Ozone 观察，不作为自动流程输入和联锁；保留采集与调试变量，主控制解除原张力停机依赖。下文涉及旧张力联锁时，指审阅开始时的实现。

2026-10-21 收尾时已移除易过期的文件链接行号，定位请用列出的函数名或宏名。下文 ELF 状态仍指初次审阅快照；收尾验证和新增修正见 [最终复审记录](/Users/chen/VScode/RM2027-darts-main/.Doc/dart_final_review_2026-10-21.md)。清理仍未获授权。

## 1. 如何判定“没用到”

需要分别检查三个层面，不能只搜索文件名：

1. **参与编译**：`CMakeLists.txt:76` 递归收集 `Drivers/Src/Middlewares/bsp/modules/application` 内的 `.c`。`CMakeLists.txt:86` 起排除了旧云台、装弹、视觉、裁判系统和功率计的源文件，但仍递归加入了这些目录的头文件搜索路径。
2. **进入最终固件**：编译使用 `-ffunction-sections/-fdata-sections`，链接使用 `--gc-sections`（`CMakeLists.txt:34`、`:38`）。未引用函数通常会被裁掉；文件参与编译不等于其功能占用运行资源。反过来，删除头文件仍可能使其他源文件编译失败。
3. **实际运行**：只有经过初始化、任务调用、中断回调或注册回调的路径才产生业务行为。`MX_SPI1_Init()` 或 `MX_TIM10_Init()` 存在并被调用，也不等于 `INS_Init()/INS_Task()` 已运行。

现有 `build/compile_commands.json` 与 CMake 排除规则一致：五类排除目录均无源文件编译记录；IMU、BMI088、DM 电机源文件仍参与编译。已有 ELF 中可以找到 `DJIMotorControl`、`DMMotorControl`、`PIDCalculate`、`HX711Init`、`DartSpeed_Init`、`MX_USB_DEVICE_Init`，未找到 `INS_Init`、`INS_Task`、`BMI088Init`、`DMMotorInit`、`SuperCapInit`、`EncoderInit`、`TFMiniRegister`、`VisionInit` 等入口。

## 2. 当前真正运行的主链路

| 入口 | 实际用途 | 依据 |
|---|---|---|
| `main()` → `RobotInit()` | 初始化板级基础、拉力测量、光电门、遥控命令、飞镖执行机构 | [robot.c](/Users/chen/VScode/RM2027-darts-main/application/robot.c) |
| `BSPInit()` | DWT 时间基准、SEGGER RTT 日志 | [bsp_init.h](/Users/chen/VScode/RM2027-darts-main/bsp/bsp_init.h) |
| `_RobotCMDTask()` → `DartCmdTask()` | 遥控输入转换为飞镖命令 | [robot_task.h](/Users/chen/VScode/RM2027-darts-main/application/robot_task.h) |
| `_ShootTask()` → `DartLaunchTask()` | 电机和舵机执行；本轮根据用户要求解除旧张力联锁，接入自动顺序 | [robot_task.h](/Users/chen/VScode/RM2027-darts-main/application/robot_task.h) |
| `motorControlTask()` → `MotorControlTask()` | DJI 电机闭环及 CAN 指令发送；同时遗留一个无实例的 DM 轮询 | [motor_task.c](/Users/chen/VScode/RM2027-darts-main/modules/motor/motor_task.c) |
| `_DaemonTask()` | 遥控和电机通信离线检测 | [robot_task.h](/Users/chen/VScode/RM2027-darts-main/application/robot_task.h) |
| `StartDefaultTask()` | USB 设备初始化，以及 `DartSpeed_Process()`、`HX711Poll()` | [freertos.c](/Users/chen/VScode/RM2027-darts-main/Src/freertos.c) |
| `HAL_TIM_PeriodElapsedCallback()` | TIM14 提供 HAL 毫秒时基 | [main.c](/Users/chen/VScode/RM2027-darts-main/Src/main.c) |

`MX_FREERTOS_Init()` 实际只创建 default、CMD、motorControl、Shoot、Daemon 五个线程（`Src/freertos.c:131`）。文件中仍然存在的 weak 云台、底盘、UI、INS 函数不是已创建的线程。

## 3. 可提议清理的旧业务及重复实现

以下均需用户同意后再清理。

| 项目 | 原本控制什么 | 当前状态 | 清理时的依赖与建议 |
|---|---|---|---|
| [application/gimbal](/Users/chen/VScode/RM2027-darts-main/application/gimbal/gimbal.c) | 通用机器人直驱 yaw/pitch 云台，支持电机反馈或 IMU 反馈 | CMake 排除，`GimbalInit/GimbalTask` 未调用 | 与新增丝杆 yaw 不是同一控制方案，可移除旧业务；处理 `referee_UI` 对 `gimbal.h` 的引用 |
| [application/load](/Users/chen/VScode/RM2027-darts-main/application/load/load.c) | 预留装弹电机、限位开关和弹丸检测 | CMake 排除，两个函数目前只有注释 | 本身可能与未来飞镖自动装填有关；现阶段为空壳，可删除或保留为规划，不应描述为已有自动装填功能 |
| [application/dart/dart_tension.c](/Users/chen/VScode/RM2027-darts-main/application/dart/dart_tension.c) 与 `.h` | 把拉力值转换成 3 号电机停止条件的旧保护适配 | 原发射程序调用；本轮按用户要求解除主控制依赖，文件保留待确认 | 可在确认后清理旧适配层及无人引用的阈值宏；必须保留 `modules/hx711` 采样与 Ozone 变量，不能连同传感器驱动删除 |
| [robot_def.h 中旧业务类型和参数](/Users/chen/VScode/RM2027-darts-main/application/robot_def.h) | 轮距、轴距、轮半径、底盘跟随/小陀螺、直驱云台对齐值、摩擦轮/拨弹轮、超电、板间通信和视觉数据包 | 飞镖主控制不用其中大部分定义；旧模块仍引用类型 | 建议分离飞镖配置与旧机器人配置后再删除。`GIMBAL_BOARD` 当前还决定 DJI CAN 发送分支，不能只因名称“云台”就直接删掉 |
| [modules/motor/motor_task.c 的 PM01 段](/Users/chen/VScode/RM2027-darts-main/modules/motor/motor_task.c) | 通过 CAN2 配置超级电容电源模块的开关、功率、电压、电流，并轮询状态 | `pm01_*`、`getSuper_cap()` 未调用；已有 ELF 中无相应函数 | 与 `modules/super_cap` 的另一套实现重复；可清理这些函数及专属全局参数，保留 `MotorControlTask()` |
| [modules/super_cap](/Users/chen/VScode/RM2027-darts-main/modules/super_cap/super_cap.c) | PM01 超级电容管理及反馈 | 未调用 `SuperCapInit/SuperCapTask` | 与当前飞镖驱动无直接业务联系；`bsp_can.c` 仍包含其头文件，清理需联动处理引用 |
| [modules/motor/DMmotor](/Users/chen/VScode/RM2027-darts-main/modules/motor/DMmotor/DMmotor.c) | 达妙电机位置/速度/力矩控制 | 每轮调用 `DMMotorControl()`，但无 `DMMotorInit()`；实例数 `idm=0`，循环为空 | 可同时移除轮询、include 和此驱动；不能只删除驱动文件，否则控制任务链接失败 |
| `modules/motor/DRmotor`、`HTmotor`、`LKmotor`、`YSmotor` | 大然、海泰、凌控、宇树等非 DJI 电机 | 未注册电机实例，控制入口未由当前主链调用 | 若机构只用 M3508，可清理；`motor_task.c` 中相应 include 与注释调用一并处理 |
| [modules/motor/servo_motor](/Users/chen/VScode/RM2027-darts-main/modules/motor/servo_motor/servo_motor.c) | 通用 PWM 舵机注册和角度控制 | 未调用 `ServoInit/ServeoMotorControl` | 当前发射舵机使用 `application/dart/dart_servo.c`，可删除旧重复驱动，保留实际发射舵机实现 |
| `modules/motor/step_motor`、`modules/standard_cmd`、`modules/unicomm` | 步进电机、标准命令、统一通信的预留框架 | 对应 `.c` 文件为 0 字节，不能认为功能已经实现 | 可清理空壳及无效头文件引用 |
| [modules/RS485](/Users/chen/VScode/RM2027-darts-main/modules/RS485/rs485.c) | 预留串行主机通信封装 | 源码只有 include 和整段注释，没有运行实现 | 可清理占位文件，不影响当前串口遥控 |
| [modules/tool](/Users/chen/VScode/RM2027-darts-main/modules/tool/tool.c) | 简单斜坡发生器 `ramp_init/ramp_calc` | 未发现调用 | 可清理；其头文件还引用了裁判系统头文件 |
| `Src/freertos.c` 的未创建任务模板 | 旧云台、底盘、UI、INS 任务，以及未使用的 supercap 任务句柄/属性 | 没有对应 `osThreadNew()`；weak 函数只是模板 | 可整理无用模板和 CubeMX 配置；保留当前任务定义，避免重新生成时把旧模板带回 |

## 4. 未启用的可选功能：先决定是否还要用

这类代码不能简单等同于“与飞镖无关”。有的对未来比赛或调试有用，但当前没有接入。

| 项目 | 用途 | 当前状态与建议 |
|---|---|---|
| [modules/referee](/Users/chen/VScode/RM2027-darts-main/modules/referee/rm_referee.c) | 裁判系统比赛状态、机器人数据、飞镖相关数据和客户端 UI | CMake 排除；旧源码引用不存在的 `robot_cmd.h/robot_test.h`。未来比赛接入可能仍需要，应将协议层与旧 UI 分开整理后决定。`externcmd`、`tool` 仍依赖其头文件 |
| [modules/master_machine](/Users/chen/VScode/RM2027-darts-main/modules/master_machine/master_process.c) | UART/USB 上位机、视觉目标通信和协议打包 | CMake 排除，未初始化；可能用于未来视觉瞄准。`ins_task.c` 仍包含其头文件，删目录前需解除依赖 |
| [modules/externcmd](/Users/chen/VScode/RM2027-darts-main/modules/externcmd/externcmd.c) | 外部控制命令的串口接收、CRC 校验与离线检测 | 未调用 `ExternCmdRegister`；和 DBUS 遥控模块不同。若不接外部命令，可连同其裁判协议依赖清理 |
| [modules/can_comm](/Users/chen/VScode/RM2027-darts-main/modules/can_comm/can_comm.c) | 板间 CAN 长报文分包/重组、CRC 和离线检测 | 未调用 `CANCommInit`；单块 C 板飞镖控制暂不需要。不能误删底层 `bsp/can` |
| [modules/imu](/Users/chen/VScode/RM2027-darts-main/modules/imu/ins_task.c)、`modules/BMI088`、`modules/ist8310` | IMU 采样、姿态解算、温控；独立磁力计驱动 | IMU/磁力计初始化及姿态周期函数均未在当前启动链调用。保留与否取决于未来底盘姿态补偿需求；不是当前丝杆 yaw 的角度反馈 |
| [modules/encoder](/Users/chen/VScode/RM2027-darts-main/modules/encoder/encoder.c) | 外置 CAN 编码器（MT6825/me02 等）角度采样 | 未初始化；将来后端 yaw 转轴直接测角可复用设计思路，接入前需审查当前解析格式 |
| [modules/TFminiPlus](/Users/chen/VScode/RM2027-darts-main/modules/TFminiPlus/tfminiplus.c) | I²C 激光测距传感器 | 未调用 `TFMiniRegister/GetDistance`；以后若测目标距离可再接入 |
| [modules/watttmeter](/Users/chen/VScode/RM2027-darts-main/modules/watttmeter/wattmeter.c) | CAN 外置功率计 | CMake 排除、未注册；与 HX711 拉力测量不是同一模块 |
| `modules/oled`、`modules/led`、`modules/buzzer` | OLED 显示、RGB 指示灯、蜂鸣器音符/提示音 | 未发现业务注册入口；蜂鸣器底层 TIM4 已在 `main()` 启动，因此清理时还需检查底层启动项，不能只删模块 |
| [modules/vofa](/Users/chen/VScode/RM2027-darts-main/modules/vofa/vofa.c) | UART 输出 JustFloat 调试波形 | 未调用，当前可选；若用 Ozone/RTT 即可调试，可清理 |
| `modules/algorithm/power_calc.c`、`RLS.c` | 底盘轮电机功率估计/限功率、递推最小二乘参数辨识 | 当前 `GIMBAL_BOARD` 构建不执行功率分支；`power_calc` 仍被 DJI 头文件包含，不能直接删文件 |
| `modules/algorithm/QuaternionEKF.c`、`kalman_filter.c`、`AHRS_middleware.c`、`AHRS.lib` | 姿态滤波与数学辅助 | 姿态主链未启动；若决定不保留 IMU，可进一步整理依赖。不得因此删除整个 `algorithm`，PID 是正在运行的依赖 |

### C 板放在底盘时，IMU 能测什么

源码上：`GimbalInit()` 内有 `INS_Init()` 调用，但旧云台源文件已排除；`INS_Task()` 没有当前任务调用。仅打开 SPI 初始化不会产生有效姿态数据。

机械上：刚性固定在底盘的 IMU 测的是底盘自身的转动。镖架相对底盘被丝杆左右调节、而底盘静止时，板上 IMU 不能直接测出这部分相对 yaw。相对 yaw 应来自丝杆/电机位置的几何换算或后端转轴角度编码器；如果未来要保持世界坐标方向，才把底盘航向与相对 yaw 结合。当前没有为了丝杆 yaw 强行启动旧 IMU 模块。

## 5. 运行中的底层初始化冗余，后续单独确认

[main.c](/Users/chen/VScode/RM2027-darts-main/Src/main.c) 仍初始化 ADC、CAN2、SPI1、TIM4/5/8/10、USART1/6、I²C2/3、RNG、RTC、CRC、DAC、TIM6 等多项外设。这里有的只是被初始化，有的已有共享中断或服务依赖，不能批量按“看起来没用”删除。

- `HAL_TIM_Base_Start_IT(&htim6)`（`main.c:130`）实际启动 TIM6；当前配置约 1 kHz，回调只处理 TIM14，TIM6 没有业务处理，可提议关闭这一周期中断并清理配套配置。
- `HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3)` 与 `HAL_TIM_Base_Start_IT(&htim4)`（`main.c:128`）是蜂鸣器相关遗留启动项；当前没有蜂鸣器播放模块注册，可与蜂鸣器模块一并审阅。
- `MX_USB_DEVICE_Init()` 实际运行，但上层 `USBInit()` 没有注册业务协议。USB 枚举本身与视觉/上位机业务是否启用是两个问题，保留或关闭需单独决定。
- HAL 的 TIM14 时基、FreeRTOS 时基、DWT 计时、当前光电门 TIM2、舵机定时器、遥控串口、DJI CAN、HX711 GPIO 必须保留。GPIO 和中断是共用分发，不能直接删掉整个外设文件。

这部分修改会影响引脚、时钟和 CubeMX 重新生成结果，应在清理获同意后同时核对 `.ioc`、`main.c`、MSP、中断文件及硬件手册。

## 6. 当前不可作为“无关内容”删除的公共部分

| 文件/目录 | 必须保留的原因 |
|---|---|
| `application/dart` 的有效部分、`application/robot.c`、`robot_task.h` | 飞镖命令、执行、自动顺序、舵机及新增 yaw 控制的实际入口；旧 `dart_tension` 适配另列候选 |
| `modules/remote`、`modules/message_center`、`modules/daemon` | 遥控接收、命令传递、离线保护 |
| `modules/motor/DJImotor`、`motor_def.h`、`motor_task.c` 的有效部分 | M3508 反馈、PID 调度、CAN 发送 |
| `modules/algorithm/controller.c/.h` 及实际被引用的数学工具 | 电机位置/速度 PID；不能整目录清空 |
| `modules/hx711` | 拉力测量、标定状态和 Ozone 诊断变量；用户明确保留观察用途，不参与主控制 |
| `modules/photo_gate` | 飞镖出射测速，已在初始化和周期任务接入；用户明确保留 Ozone 观察用途，不参与主控制 |
| `bsp/can`、`usart`、`gpio`、`dwt`、`log` 等被调用部分 | 电机/遥控/光电门/HX711 的底层服务、中断分发和时间基准 |
| `Drivers`、`Middlewares` 内实际依赖的 HAL/CMSIS/FreeRTOS/SEGGER | 芯片驱动、调度、数学和日志；可按构建精简，但不能因为不是“飞镖算法”而删除 |
| `tests/control_io`、`tests/dart_auto`、`tests/dart_yaw`、`tests/dart_position`、`tests/hx711`、`tests/photo_gate` | 回归验证，不编译进 MCU 正式固件；保留可防止后续改动破坏通信、控制顺序、角度或测速 |
| `.Doc` 硬件手册、`AGENTS.md`、`.ioc`、链接脚本、启动汇编、调试配置 | 硬件依据、项目约束、生成配置及烧录调试基础资料 |

## 7. 建议的批准范围

建议先确认清理第 3 节的旧业务、重复驱动和空壳，配套解除 include、类型和控制入口依赖；第 4 节的裁判系统、视觉、IMU、外置编码器等按未来需求逐项决定；第 5 节外设启动另行核对后调整。

得到确认后，分批修改并重新运行遥控/定角度两种构建的回归、HX711/光电门测试和 ARM 固件链接，最终保留可用 Ozone 打开的 Debug ELF。当前清单不是删除授权，也没有把“能通过编译”当作上板功能验证。
