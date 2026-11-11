# 飞镖基础通信回归

运行：`python3 tests/control_io/run.py`。

测试编译真实 `remote_control.c`、`bsp_usart.c`、`daemon.c` 和 `message_center.c`，仅以桩替换 HAL、日志与 CMSIS 中断操作。分别采用队列深度 1 和 3，并启用 AddressSanitizer / UndefinedBehaviorSanitizer。

- DBUS：首次有效报文前离线；18 字节长度、五通道范围、三档开关校验；短帧不发布；非法帧不喂狗；超时离线与重新接收。
- 快照：有效帧内容、离线清零、空指针及原中断状态恢复。
- 消息队列：多订阅者、FIFO、满队列丢弃最旧消息、读取时模拟更高优先级发布者抢占，确认复制不会撕裂且新消息不丢失。
- USART：无参回调兼容、实际长度可读、整块接收区清理、异常长度不越界、发送就绪判断。

这些是主机回归，不代替开发板上的 DBUS 波形、真实 DMA 中断时序和 RTOS 调度测试。应用应使用 `RemoteControlGetSnapshot()`，每周期获取一次快照；保留的原始遥控指针接口仅供旧模块兼容。
