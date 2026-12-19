# RM2027 飞镖镖架电控

本仓库保存 RoboMaster 飞镖机器人的镖架下位机固件，目标 MCU 为 STM32F407（RoboMaster 开发板 C 型）。固件负责发射机构电机、丝杆 yaw、舵机和遥控输入；HX711 拉力计与光电门数据用于调试观察，不作为发射联锁条件。

## 当前功能

- 3 台 M3508 发射机构电机控制，以及 4 号 M3508 丝杆 yaw 控制。
- 扳机双端点控制、供镖平台双舵机和独立扣紧舵机。
- 遥控器手动、遥控器自动循环和蓝牙自动单发三种编译模式。
- HX711 拉力计和光电门测速数据采集，供 Ozone 观察。
- 面向控制通信、自动发射状态机、yaw 和位置换算的主机测试。

## 开机与切换模式

默认工程修改 [robot_def.h](application/robot_def.h) 顶部的 `DART_CONTROL_MODE`，重新编译、烧录、重启。首次使能以当前位置建立相对参考。上电前先卸除储能、把 1/2 号机构放在顶部、确认 3 号丝杆零位并对正 yaw。

| 值 | 操作 | CMake 预设 | 独立固件 |
| --- | --- | --- | --- |
| 0 | 遥控器手动，右开关下档、两摇杆和拨轮回中，再切中档或上档 | `manual` | `build/manual/dart_manual.elf` |
| 1 | 遥控器自动，右开关中或下档再上档。每轮回程到位后，左开关上档、左摇杆纵向回中再上拨释放 | `remote_auto` | `build/remote_auto/dart_remote_auto.elf` |
| 2 | 蓝牙自动，等待下档回报后按 `1`，进入 `WAIT_RELEASE` 后按 `2`，单次结束回待机 | `bluetooth_auto` | `build/bluetooth_auto/dart_bluetooth_auto.elf` |

手动模式首次使能扳机默认扣住 55°。自动中断出现 `dart_auto.recovery_required=1` 时，先按[故障恢复流程](application/dart/dart.md#自动中断与人工恢复)处理。蓝牙 `0` 只请求下档和解除软件急停。断电会丢失相对位置和故障记录。

## 调参入口

| 参数 | 文件 |
| --- | --- |
| 1/2 手动、自动、回程速度环，3 号步长及行程 | [dart_motor_config.h](application/config/dart_motor_config.h) |
| 自动行程、单程时间、速度上限、到位判据 | [dart_auto_config.h](application/config/dart_auto_config.h) |
| 扳机、供镖三舵机的各自角度、脉宽与等待时间 | [dart_servo_config.h](application/config/dart_servo_config.h) |
| 4 号丝杆几何、限位、PID | [dart_yaw_config.h](application/config/dart_yaw_config.h) |
| 遥控倍率、蓝牙串口、视觉和指令超时 | [dart_comm_config.h](application/config/dart_comm_config.h) |

**3 号行程暂设为相对零位 ±10 mm，每步 10 mm。** 装配后需按实测行程扣除机械余量，再填写 `DART_MOTOR_3_MIN_TRAVEL_MM` 和 `DART_MOTOR_3_MAX_TRAVEL_MM`。改步长时两侧边界独立生效。

详见[控制说明](application/dart/dart.md)、[蓝牙联调](.Doc/蓝牙遥控接入与排查.md)和 [Ozone 故障记录](.Doc/Ozone电机调试.md)。

## 代码入口

- `Src/main.c`：MCU 启动与 RTOS 初始化。
- `application/robot.c`：机器人外设和飞镖应用初始化。
- `application/robot_task.h`：飞镖命令、发射控制、电机控制和守护任务。
- `application/dart/`：飞镖命令、发射控制、yaw、舵机、拉力计和应用说明。
- `modules/`、`bsp/`：通用算法/设备模块与板级外设抽象。

## 构建

普通构建使用 CMake 3.16 或以上、Ninja 或 Make，`PATH` 中需有 `arm-none-eabi-gcc` 及配套工具。链接脚本使用 GNU ld 的 `READONLY`，本机验证工具链为 GNU Arm 14.3。工程链接 `modules/algorithm/AHRS.lib` 和 CMSIS-DSP。

在仓库根目录执行：

```sh
cmake -S . -B build -G Ninja
cmake --build build -j 4
```

`photo_gate.jdebug` 默认打开 `build/basic_framework.elf`。CMake 3.21 及以上可直接选预设。`default` 跟随头文件并清空模式和采集覆盖值，表中的三个预设各自指定模式并关闭长波形采集。切换预设后 Ozone 也要打开对应的 ELF。

```sh
cmake --preset bluetooth_auto
cmake --build --preset bluetooth_auto
```

把两条命令中的 `bluetooth_auto` 同时换为其他预设名即可。`pid_capture` 在 `build/pid_capture/` 生成带 8000 点采集的手动固件。默认工程也可在头文件设置 `DART_PID_CAPTURE_ENABLE=1`。每个目录生成同名 ELF、BIN、HEX、MAP。用 `firmware_control_mode`、`firmware_pid_capture`、`firmware_build_version` 和 `firmware_build_time` 核对构建信息。

## 主机测试

在仓库根目录运行全部 9 组测试。需要 Python 3、C/C++ 编译器和地址、未定义行为检查运行库。网页回归在本机 `127.0.0.1` 使用临时端口和模拟串口。

```sh
python3 -B tests/run.py
```

主机测试不能验证真实电机负载、机构行程、传感器标定、RTOS 实时行为或实际发射效果。当前代码和测试结果不代表固件已经烧录或通过实机验证；上板前请先核对接线、机械方向、限位与电流参数，并在低风险条件下逐项检查。

## 硬件资料

本项目使用 RoboMaster 开发板 C 型。接口、供电和引脚对应关系请查阅[开发板 C 型用户手册](.Doc/RoboMaster开发板C型用户手册.pdf)，手册页码索引和已核对的硬件关系见 [`AGENTS.md`](AGENTS.md)。不要仅根据定时器通道号推断实体插座。

## 开发协作

建议每项功能在独立分支开发，通过 Pull Request 合并。开始修改前先同步远程更新，提交前检查 `git status` 和变更内容；不要提交访问令牌、密码或本机私有配置。
