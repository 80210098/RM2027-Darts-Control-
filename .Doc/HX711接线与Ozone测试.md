# HX711 拉力传感器测试

当前固件使用 HX711 A 通道、128 倍增益，兼容模块硬件选择的 10/80 SPS。
芯片上电稳定最多需约 400 ms（10 SPS）；软件不等待数据，1 ms 轮询一次。
新增功能只负责观察读数；没有将未经标定的 ADC 数值接入 3 号电机停机阈值。
`DartTensionRead()` 仍是原有返回 0 的占位实现，当前不能依赖它提供拉力停机保护。
测试时关闭遥控器，或断开电机/舵机动力，避免操作摇杆使机构运动。

## 接线

依据项目内《RoboMaster开发板C型用户手册》印刷第 10、17 页（PDF 第 12、19 页）。
使用 **U17：8 针可配置 I/O 牛角座**，不是三针 PWM 插座。

| C 板 U17 | HX711 模块 | 用途 |
| --- | --- | --- |
| 4 脚，3.3V | VCC | 模块供电 |
| 2 脚，GND | GND | 共地 |
| 3 脚，PB13，原 SPI2_CLK | SCK / CLK | 时钟输出 |
| 7 脚，PB14，原 SPI2_MISO | DT / DOUT / DAT | 数据输入 |

其他引脚无需接 HX711。1 脚不是电源；不要从 XT30 直接给模块供电。
按板卡和模块丝印认脚，不按杜邦线颜色推断。接线前断电。
U17 4 脚默认 3.3V；手册允许通过更换 R209/R210 改为 5V，若板卡被改装过，先测量确认。
此接法要求模块支持 3.3V 供电；如果实物只有 5V 供电说明，或另有 VDD/VCC 两路电源，先核对模块原理图。

以下是手册中的接口正视图，按图中缺口和编号认针脚，不能直接套用到线束背面：

![U17 引脚编号，摘自官方手册](HX711_IO引脚图.png)

| 四线桥式传感器标识 | 常见线色（以传感器标签为准） | HX711 |
| --- | --- | --- |
| Exc+ / E+ | 红 | E+ |
| Exc- / E- | 黑 | E- |
| Sig+ / S+ | 绿 | A+ |
| Sig- / S- | 白 | A- |

B+、B- 留空。E+/E- 是传感器激励电源，A+/A- 是毫伏级差分输入。
HX711 到 C 板一共四根线，不需要串口。保持线短，传感器信号线尽量成对走线并远离电机动力线。

## Ozone 观察

1. 打开/更新 Ozone 工程的程序文件为本工程 `build/basic_framework.elf`。
   使用 STM32F407IG 对应器件、SWD 和你的调试器连接设置，下载新固件，然后 Run。
   只有 ELF 带源码和变量调试信息；不要只加载 BIN。
2. 在 **Watched Data** 中添加 `hx711` 并展开。
   也可以单独添加下面的表达式，右键 **Refresh Rate → 5 Hz**，连续运行时观察。
3. 约 1 秒内应看到 `online=1`、`status=1`、`sample_count` 持续增加。
   用手轻拉传感器，`raw` 和 `filtered_raw` 应改变；正负方向取决于安装和接线。
   不要为了改成正数先对原始值取绝对值。

| 表达式 | 含义 |
| --- | --- |
| `hx711.raw` | 最新 24 位有符号 ADC 值，十进制显示便于判断 |
| `hx711.filtered_raw` | 最近最多 16 个正常样本的滑动平均 |
| `hx711.sample_count` | 完整采样次数，包含满量程帧 |
| `hx711.online` | 最近收到过完整数据；不能证明传感器本体接线正确 |
| `hx711.data_valid` | 最近数据未超时、未饱和、无帧错误 |
| `hx711.status` | 0 等待，1 正常，2 超时，3 满量程，4 帧错误 |
| `hx711.age_ms` | 距最近完整采样的毫秒数；首次采样前从复位开始计时 |
| `hx711.net_counts` | 滤波读数减零点，仍是 ADC 计数 |
| `hx711.force_N` | 标定后的拉力，单位 N；无效时为 NaN |
| `hx711.mass_kg` | 拉力除以 9.80665，等效悬挂质量 kg |
| `hx711.force_valid` | 只有它为 1 时才能使用换算值 |

16 点平均在 10 SPS 下约需 1.6 秒完全反映新负载，80 SPS 下约 0.2 秒。
Ozone 的 5 Hz 刷新频率不等于传感器采样率。
超时时 raw/filtered_raw 保留历史值，必须同时看 data_valid/status，不能把静止数值当成新测量。

## 去皮与标定

默认不自动去皮，也不预设虚假的力值比例。首次上电 `force_N=NaN` 是正常的。

1. 传感器按实际测力方向安装好，卸载并保持稳定。在 Ozone 修改 `hx711.tare_request=1`。
   软件立即把请求清零，`tare_busy=1`，收集随后 16 个有效样本。
   等到 `tare_busy=0`、`zero_valid=1`，`zero_offset` 就是零点。
   断线、满量程或帧错误会丢弃已经收集的去皮样本，恢复后重新收集。
2. 施加已知拉力，保持稳定至少 2 秒（10 SPS），读取 `hx711.net_counts`。
   例如沿测力方向悬挂已知质量 1 kg 的砝码，对应约 9.80665 N。
3. 计算 `counts_per_N = net_counts / 已知拉力(N)`，把结果填入 `hx711.counts_per_N`。
   例如 net_counts=50000、砝码=1 kg，则填写约 5098.58。
   如果 net_counts 为负数，标定系数也必须为负数。
4. `force_valid=1` 后，观察 `force_N` 与 `mass_kg`，用第二个已知负载验证比例。
   卸载后应接近零；明显漂移时重新去皮。

Ozone 中修改的是 RAM，重新下载/复位会丢失。
标定完成后可将 `modules/hx711/hx711.h` 中以下默认值改为实测值并重新编译：

```c
#define HX711_ZERO_OFFSET_DEFAULT /* 实测 zero_offset，整数 */
#define HX711_ZERO_VALID_DEFAULT 1u
#define HX711_COUNTS_PER_N_DEFAULT /* 实测 counts_per_N，带 f 后缀 */
```

也可每次开机重新去皮。安装预紧力或负载变化后，之前的零点可能不再适用。
如果 Ozone 要求暂停才能修改变量，修改后再将 `hx711.reset_request` 设为 1 并 Run，
等待重新采样；复位 HX711 会保留零点/比例，但取消正在进行的去皮，之后再发去皮请求。
不要在 `ClockBit()` 中断点/单步：CPU 暂停可能使 SCK 高电平超过 60 µs，导致 HX711 掉电并丢失时序。

## 故障判断

- `sample_count=0`、1 秒后 `status=2`：检查供电、GND、DT 与 SCK 是否接反，以及程序是否 Run。
- `status=4`、`frame_errors` 增加：25 个时钟后 DT 没有回高，检查 DT 对地短路、接线及模块。
- `status=3`，raw 恒为 8388607 或 -8388608：ADC 满量程，检查 A+/A-、E+/E-、桥路连接和机械过载。
- `online=1` 但读数乱跳：不能据此证明传感器连接正确，检查桥路接线、焊点、激励电压及电机干扰。
- `force_N=NaN`：先看 `data_valid`，再确认 `zero_valid=1`、去皮已结束且 `counts_per_N` 非零。
- 暂停/单步后异常：`hx711.reset_request=1`，Run，等待约 0.4 秒以上，重新观察。

## 程序位置和验证

- `modules/hx711/hx711.c/.h`：GPIO 时序、补码解析、16 点平均、故障状态、去皮和换算。
- `application/robot.c`：BSP/DWT 初始化后调用 `HX711Init()`。
- `Src/freertos.c`：原 defaultTask 在 USB 初始化后每个 OS tick 调用 `HX711Poll()`。
- `Src/main.c`：移除 SPI2 启动调用，PB13/PB14 由 HX711 配置为普通 GPIO。
  SPI1、I2C2 及其他现有业务不需要为此次接线改动。
- `basic_framework.ioc` 仍是原有外设配置快照。不要直接重新生成覆盖本次改动；
  如需用 CubeMX 生成，应先禁用 SPI2 并将 PB13/PB14 配成上述 GPIO，保留初始化和任务调用。

已完成 ARM Debug 固件构建，并确认 ELF 包含 hx711 及实际初始化/轮询调用。
主机模拟测试覆盖 25 个时钟、GPIO 配置、中断状态恢复、24 位正负数、滤波、去皮、
正负标定系数、无效标定、超时、饱和、DT 卡低、恢复与时基回绕：

```sh
clang -std=c17 -Wall -Wextra -Werror -fsanitize=address,undefined \
  -Itests/hx711/stubs -Imodules/hx711 \
  tests/hx711/test_hx711.c modules/hx711/hx711.c -o /tmp/test_hx711
/tmp/test_hx711
```

这些验证不能替代实际接线后的采样和砝码标定。本次未下载到开发板，也未做实物测力验证。
