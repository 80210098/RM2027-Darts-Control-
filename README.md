# RM2027 飞镖镖架电控

本仓库保存 RoboMaster 飞镖机器人的镖架下位机固件，目标 MCU 为 STM32F407（RoboMaster 开发板 C 型）。固件负责发射机构电机、丝杆 yaw、舵机和遥控输入；HX711 拉力计与光电门数据用于调试观察，不作为发射联锁条件。

## 当前功能

- 3 台 M3508 发射机构电机控制，以及 4 号 M3508 丝杆 yaw 控制。
- 双端点舵机控制。
- 编译期选择遥控模式或自动单发模式。
- HX711 拉力计和光电门测速数据采集，供 Ozone 观察。
- 面向控制通信、自动发射状态机、yaw 和位置换算的主机测试。

控制细节、遥控器操作、参数含义、Ozone 变量和验证边界见[飞镖控制应用说明](application/dart/dart.md)。当前默认模式和所有运行参数以源码为准，集中配置在 [`application/robot_def.h`](application/robot_def.h)。

## 代码入口

- `Src/main.c`：MCU 启动与 RTOS 初始化。
- `application/robot.c`：机器人外设和飞镖应用初始化。
- `application/robot_task.h`：飞镖命令、发射控制、电机控制和守护任务。
- `application/dart/`：飞镖命令、发射控制、yaw、舵机、拉力计和应用说明。
- `modules/`、`bsp/`：通用算法/设备模块与板级外设抽象。

## 构建

需要 CMake 3.16 或更新版本、Ninja 或 Make，以及可从 `PATH` 调用的 `arm-none-eabi-gcc` 工具链。仓库的 CMake 配置还会链接 `modules/algorithm/AHRS.lib` 和 ARM CMSIS-DSP 库；若本机缺少这些依赖，需要先按项目现有开发环境配置好库文件与搜索路径。

在仓库根目录执行：

```sh
cmake -S . -B build -G Ninja
cmake --build build -j 4
```

构建产物输出到 `build/`。工程也包含 EIDE、STM32CubeIDE/STM32CubeMX 相关配置；不同开发环境的工具链和依赖路径需按本机配置调整。

## 主机测试

以下脚本使用本机 C 编译器运行桩化主机测试，不需要连接开发板：

```sh
python3 tests/control_io/run.py
python3 tests/dart_auto/run.py
python3 tests/dart_yaw/run.py
python3 tests/dart_position/run.py
python3 tests/photo_gate/run.py
```

主机测试不能验证真实电机负载、机构行程、传感器标定、RTOS 实时行为或实际发射效果。当前代码和测试结果不代表固件已经烧录或通过实机验证；上板前请先核对接线、机械方向、限位与电流参数，并在低风险条件下逐项检查。

## 硬件资料

本项目使用 RoboMaster 开发板 C 型。接口、供电和引脚对应关系请查阅[开发板 C 型用户手册](.Doc/RoboMaster开发板C型用户手册.pdf)，手册页码索引和已核对的硬件关系见 [`AGENTS.md`](AGENTS.md)。不要仅根据定时器通道号推断实体插座。

## 开发协作

建议每项功能在独立分支开发，通过 Pull Request 合并。开始修改前先同步远程更新，提交前检查 `git status` 和变更内容；不要提交访问令牌、密码或本机私有配置。
