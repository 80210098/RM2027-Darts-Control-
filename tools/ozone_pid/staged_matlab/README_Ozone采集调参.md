# Ozone → MATLAB：同步速度给定采集（v3，2026-10-22）

本说明取代之前单文件地址/尺寸说明。1、2 号仅共用摇杆，各自带独立负载；默认只辨识 CAN1 ID1。
控制对象仍为「实际电流指令 u → 转速 y」，新增 r 是速度 PID 实际使用的给定，用于参考信号辅助的闭环辨识。
保持原有普通 PID、前馈、遥控、限幅；不自动驱动或注入激励。

## 当前结论

MATLAB 自动调参流程可行，不等于已取得实机增益。此前约 99.23% 是虚构对象的模拟结果。
最近 8000 点实测文件导入通过（1 ms、最大偏差约 0.80%），但原候选模型验证拟合度约 -54.58%，不能据此部署增益。
扩展模型和分方向诊断也未通过原 70% 门槛；不能仅凭导入成功认定辨识成功。
闭环数据中电流和反馈噪声相关是可能因素，尚未证明它是唯一原因。新增外部速度给定作为工具变量，仍可能辨识失败。

## 1. 打开新项目并下载

在 Ozone 打开 /Users/chen/VScode/RM2027-darts-main/photo_gate.jdebug，下载该项目加载的
/Users/chen/VScode/RM2027-darts-main/build/basic_framework.elf，然后运行。
已经打开的旧项目需要重新打开，才能载入新 ExportPIDCapture 函数；仅打开 ELF 不会更新项目脚本。

在 Watched Data 添加：

```text
g_pid_capture_request
g_pid_capture.version
g_pid_capture.state
g_pid_capture.count
g_pid_capture.capacity
```

开始一次采集后应为 version=3、capacity=8000。
state：0 未采集，1 记录中，2 已冻结。request 是命令，处理后自动回到 0。

## 2. 记录约 8 秒

按原方式使能电机，在 CPU 运行时双击 g_pid_capture_request 的 Value，输入 1 并回车。
然后用摇杆在允许速度、行程内切换几个速度档位。可以先以每档约 0.5 秒为操作节奏，
前 70% 和后 30% 都保留至少数次变化；最后约 2.4 秒也继续变化。时间窗口不代表机构允许连续运行 8 秒。
count=8000 后自动冻结；写 request=2 可提前冻结。冻结不会停电机。采集中不要暂停、复位或单步。
重新写 1 会覆盖板上记录，需先导出并导入备份。

## 3. 一条命令导出两个文件

先等 state=2，再按正常控制方式停机，最后暂停 CPU。
Ozone 的 Console 输入：

```text
Script.Exec("ExportPIDCapture");
```

看到 PID_EXPORT_OK 才表示两次保存均返回成功。文件自动保存到正式 MATLAB 目录：

```text
/Users/chen/Documents/Codex/2026-10-19/pid-matlab/outputs/m3508_pid/ozone_motor.bin
/Users/chen/Documents/Codex/2026-10-19/pid-matlab/outputs/m3508_pid/ozone_reference.bin
```

不需要手填内存地址。命令不会自行停机或暂停 CPU。
如提示函数不存在，重新打开上述 photo_gate.jdebug；如提示版本错误，确认下载新 ELF 并重新采集。
如有一份保存失败，应将两份重新导出。两份文件必须来自同一轮，导入器检查采集 ID、总线、ID、点数和冻结状态。

手工 Save 仅作备用，必须保存原始二进制。当前 ELF：主缓冲 &g_pid_capture=0x10000000，sizeof=0xFA50；
参考缓冲 &g_pid_capture_reference=0x200091B0，sizeof=0x7D40。
后续重编译应以 ELF 表达式实际值为准；不要再用 v2 的 FA40 或初版的 A040。

## 4. MATLAB 导入并自动备份

```matlab
addpath('/Users/chen/Documents/Codex/2026-10-19/pid-matlab/outputs/m3508_pid');
clear import_ozone_m3508 ozone_capture_to_csv m3508_auto_tune m3508_reference_iv
info = import_ozone_m3508()
```

成功输出应有 formatVersion=3、referenceSource、capturedSpeedGains，以及训练/验证段参考变化次数。
无需手动备份；capture_backups 下自动保存本轮原始双文件、旧 CSV/元信息和新 CSV。
检查失败保留原活动 CSV。下一次覆盖 bin 前先完成本次导入。

CSV 为 time,u,y,r：实际 MCU 相对秒时间；最终限幅后发送帧中的有符号 CAN 电流计数（包含前馈）；
本次速度 PID 实际使用的 float32 转子 °/s；方向处理后的速度 PID 给定（同单位）。
r 仅用于辅助辨识，不能把 r→y 的速度闭环模型当成 u→y 的电机对象来整定同一速度环。
HAL 入队成功不证明物理 CAN 执行。反馈、状态、时间和动态变化检查均保留。

## 5. 辨识与候选调参

run_ozone_m3508_pid.m 是真实入口，无模拟回退。先填文件顶部的 NaN：实际控制周期、允许电流/速度、仿真速度/位置阶跃。
当前实测周期约 0.001 s；其余值由机构允许范围确定，不能直接套演示限幅或把固件 MaxOut 当成允许安全电流。
位置和速度须同轴、单位一致。入口按采集标志选择当前固件的梯形积分；固件已乘实际 dt，同单位 Ki 不应重复乘或除 Ts。
填好后运行：

```matlab
run('/Users/chen/Documents/Codex/2026-10-19/pid-matlab/outputs/m3508_pid/run_ozone_m3508_pid.m')
```

含 r 时额外用仅含延迟外部给定的工具变量进行两阶段估计，辨识的始终是 u→y；前提是给定与扰动不相关且激励充分。
原 tfest 候选保留，按验证段仿真拟合选择。低于原门槛、负静态增益或不稳定仍拒绝输出新参数。
结果位于 measured_results，检查 result.source 和 result.isDemo；这两项只能证明文件输入，不能证明文件不是合成来源。
模型通过后先验证速度 PI 的小幅实机响应，再接位置 P。当前未向固件写入任何新增益。

## 软件验证与待实测边界

主机 ASan/UBSan 检查采集源码，MATLAB 检查 v1/v2 兼容、v3 双文件配对、错误拒绝和备份；
闭环合成数据检查参考辅助辨识和整定集成。软件测试不能替代新固件下载、Ozone 导出或实机模型验证。
原始时间精度 1 µs；v2/v3 容差为 2% 加 1 µs，v1 仍为 2%；原 CSV 时间保留，不插值。
本次新增采集和导出函数尚未在真实板上运行，下一轮双文件是硬件验证依据。
