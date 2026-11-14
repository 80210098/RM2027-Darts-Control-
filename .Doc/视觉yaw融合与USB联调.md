# 视觉 yaw 融合与 USB 联调

2026-11-14。相机安装在镖架上并随 yaw 转动。当前实现为“停稳取图、单次角度修正、再次观察”，视觉只接管 yaw，不接管发射。默认保留原来的手动控制。

## 操作方式

仅在 `application/robot_def.h` 中 `DART_REMOTE_CONTROL_MODE=1` 时使用视觉 yaw。默认值仍为 1，原 `=0` 自动单发流程不使用视觉。

| 操作 | 结果 |
| --- | --- |
| 上电、右三档非上档、遥控失联 | yaw 模式复位为手动；禁能时原有停机逻辑生效 |
| 右三档上档，右摇杆左右 | 按原逻辑手动控制 yaw；回中后保持目标 |
| 使能后，侧拨轮先回中（±100），再拨正端（≥400） | 选择视觉 yaw，拨轮可松回中位 |
| 侧拨轮先回中，再拨负端（≤−400） | 回到手动 yaw |
| 视觉时右摇杆横向越过原死区 | 当周期回手动并执行摇杆指令；持续拨住正端不会立刻重进视觉 |
| 重进视觉 | 右摇杆回中，拨轮重新回中再拨正端 |

“正端”指 Ozone 中 `remote_snapshot.rc.dial` 为正的一侧，实体方向请看实际通道值。上电或重新使能时直接把拨轮保持在正端不会进入视觉，必须先采到中位。

左右三档开关原功能保留；1/2 号速度、3 号步进、发射舵机仍由原遥控流程控制。视觉数据不触发舵机释放，也不会覆盖原自动单发配置。

## 小电脑运行

用 USB 数据线连接小电脑 USB 主机与 C 板 micro USB。机构保持正常供电。手册印刷第 8 页说明 USB 仅供给 MCU 和部分板载外设，不供 PWM 的 VCC_5V_M 网络。

在 GUIDED-DART 仓库内：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/stereo_range --vision-port=/dev/ttyACM0
```

也可设置 `stereo_config.yaml`：

```yaml
vision_serial_port: "/dev/serial/by-id/实际设备标识"
vision_yaw_sign: 1.0
vision_aim_yaw_deg: 0.0
```

串口路径默认留空，纯视觉运行行为保留。小电脑需要设备读写权限。设备路径以小电脑枚举结果为准，不要同时让串口助手和视觉程序占用端口。离线图片回放明确禁止启用控制端口。

第一次先确认发射轴已人工对正并建立原有相对零位，再联调视觉方向。C 板已有的 yaw 零位/反馈失效处理不变，不会由视觉自动重新校零。

## 不用相机的通信与方向验证

在小电脑上可以单独构建 USB 工具，不需要 OpenCV 或 MVS：

```bash
cmake -S . -B build-link -DBUILD_CAMERA_APPS=OFF
cmake --build build-link -j4
./build-link/vision_yaw_probe --port /dev/ttyACM0
```

默认仅显示 C 板模式、反馈角度、许可编号和故障码。停止监视程序后，可显式发送一次小偏差：

```bash
./build-link/vision_yaw_probe --port /dev/ttyACM0 --error-deg 0.1
```

该命令只提交一次 +0.1° 观测；固件默认增益 0.7，所以目标增加 +0.07°，不是连续以该偏差修正。工具限制输入 ±0.25°。仅在遥控使能、选择视觉、零位/反馈正常且停稳后发送。Ctrl+C 结束后，通信过期时 C 板停止继续修正并保持当前角度；右三档禁能仍按原逻辑停机。

## 角度与安装标定

程序以左相机绿色圆心为输入，通过 `cv::undistortPoints` 得到射线 `(x,y,1)`：

```text
bearing_deg = atan2(x, 1) × 180 / π
yaw_error_deg = vision_yaw_sign × (bearing_deg − vision_aim_yaw_deg)
```

`vision_yaw_sign` 只能取 +1 或 −1，必须在真实机构上用小角度确认方向。`vision_aim_yaw_deg` 为目标位于发射方向时，相对左相机光轴的水平角。第一版只提供固定水平安装偏置，不补偿近距离相机/发射轴位置视差、相机滚转俯仰和弹道偏差。

yaw 使用单目方向，不使用尚未标定外参的双目距离，原双目测距、显示和 CSV 功能继续运行。目标丢失或左侧有多个合格绿色轮廓时回传无效观测，不生成角度修正。阈值和目标识别仍需现场验证。

## 停稳许可与失效处理

1. C 板在线、遥控使能、选择视觉、yaw 反馈与零位正常时，等待角度误差不超过 0.03°、速度不超过 0.02°/s，连续 200 ms。
2. C 板分配 `ticket`，保存许可时的 yaw 角度、HAL tick 和电机反馈 epoch，周期回传许可。
3. 小电脑仅在收到新许可后触发相机。完成当前帧检测后，回传同一 session、ticket 和 tick。不能把许可到达前已拍摄的图片用于修正。
4. C 板要求许可未过期，期间未明显移动、反馈 epoch 未变，且报文序号更新。每个许可最多消费一次。误差经增益 0.7、单次 ±0.25° 限幅后加到许可时的 yaw 角度；小于 0.02° 死区不动。
5. 到达新目标并再次停稳后才分配下一次许可。超过软件行程的目标会被拒绝；原 yaw 轨迹和限位继续生效。

通信心跳约 100 ms，500 ms 未收到合法当前会话数据则断开会话并取消待修正；小电脑重连需 HELLO 建立新会话。许可时限同样为 500 ms，且由 C 板自己的 tick 计算，不直接相减小电脑和 C 板时钟。采集/处理时间超过时限的结果不执行，必要时先减少曝光/处理延迟并实测，再调整时限。

USB 接收中断只拷贝到有界环形缓冲，执行任务解析和应用目标；溢出使会话失效，必须重新握手。USB 发包缓冲在端点忙时不重写。CRC 错误、乱序、重复、旧许可、旧会话及非法角度均不能生成修正。

## 协议 v1

两个仓库的 `dart_vision_protocol.h` 必须逐字一致。固定 40 字节，所有多字节字段小端，不能直接发送 C/C++ 结构体。

| 偏移 | 字节 | 含义 |
| --- | --- | --- |
| 0 | 2 | 帧头 A5 5A |
| 2 | 1 | 版本 1 |
| 3 | 1 | 类型：HELLO=1，心跳=2，观测=3，状态=0x81 |
| 4 | 2 | 固定长度 40 |
| 6 | 2 | flags |
| 8 | 4 | session：小电脑新连接随机非零标识 |
| 12 | 4 | sequence：每个方向递增，允许 uint32 回绕 |
| 16 | 4 | ticket：C 板停稳许可，0 表示无许可 |
| 20 | 4 | tick：许可分配时的 C 板 HAL tick，观测原样回传 |
| 24 | 4 | int32：观测为 yaw 误差，状态为反馈 yaw，单位 0.001° |
| 28 | 4 | int32：观测为采集处理耗时 ms，状态为 yaw 速度，单位 0.001°/s |
| 32 | 2 | 状态为 DartYawError；发送观测时为 0 |
| 34 | 4 | 保留，必须为 0 |
| 38 | 2 | CRC-16/CCITT-FALSE，覆盖前 38 字节，初值 FFFF，多项式 1021 |

观测 flags：bit0=目标有效，必须恰好为 1 才能修正。状态 flags：bit0=链路在线、bit1=遥控使能、bit2=选择视觉、bit3=允许取图、bit4=yaw 参考有效、bit5=最近一次偏差在死区内。bit5 只表示观测死区状态，不是自动发射许可。

## Ozone 与验证

查看 `dart_vision`：`selected`、`link_online`、`capture_ready`、`session`、`ticket`、`received`、`accepted`、`rejected`、`overflow`、`rx_age_ms`、`target_deg`、`error_deg`。查看 `dart_yaw` 的反馈角度、参考角度、零位和故障。电控1ms内部指令时限仍为20ms，与视觉500ms时限独立。

主机测试：

```bash
python3 tests/dart_vision/run.py
python3 tests/dart_position/run.py
python3 tests/dart_vision/run_link.py --vision-root /path/to/GUIDED-DART
python3 tests/control_io/run.py
```

包括实际 C 协议控制核心、实际命令/执行/yaw/电机 PID，以及通过伪终端运行的实际 C++ 客户端。测试覆盖分包、重同步、CRC、会话、重复/旧观测、停稳/反馈变化、超时、缓冲溢出、手动接管、拨轮模式、遥控失联及 MCU 重启后握手。

本机可编译 STM32 固件和无相机依赖的 C++ 通信工具。完整相机应用仍须在装有 OpenCV 4 与海康 MVS 的小电脑上构建。主机测试和固件编译不能证明真实 USB、相机图像、机械方向或实际对准精度；尚未记录刷机和实机联调。
