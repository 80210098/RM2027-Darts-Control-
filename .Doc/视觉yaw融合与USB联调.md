# 编码器 yaw 上行与目标 yaw 下行

当前协议替换旧四元数上行及 40 字节协议，两端须同步更新。USB CDC 通信，无会话、序号、心跳、状态位、取图许可或长度字段。两个方向采用不同包头，接收按固定长度并校验 CRC，支持拆包、粘包和错误后重新同步。所有 float 为 IEEE754 float32、小端序，CRC16 也以小端存储。不要直接发送结构体内存。

## 上行：C 板 → 上位机，8 字节

| 偏移 | 字节数 | 数据 |
| --- | --- | --- |
| 0 | 2 | 包头 A5 5A |
| 2 | 4 | yaw_deg，编码器估算的当前镖架 yaw，float32，单位度 |
| 6 | 2 | CRC16，覆盖字节 0～5 |

取自 `dart_yaw.estimated_angle_deg`，由 yaw 电机编码器累计角度，经减速比、丝杆导程及机构几何换算。与下行目标使用相同机械零点及方向，不是转子角或世界航向，也不是控制目标值。正常约 20 ms 一帧；手动、视觉模式均可上报，不要求遥控使能。未建立零位、反馈不就绪/故障或快照超过 100 ms 时不发送，不以零值冒充有效数据。USB 忙时不会覆盖发送缓冲。

当前闭环角度环及速度环均来自电机编码器；USB 视觉链路不再依赖 IMU。INS 任务仍保留为独立框架功能。

## 下行：上位机 → C 板，8 字节

| 偏移 | 字节数 | 数据 |
| --- | --- | --- |
| 0 | 2 | 包头 5A A5 |
| 2 | 4 | yaw_deg，float32，单位度 |
| 6 | 2 | CRC16，覆盖字节 0～5 |

yaw 是相对电控已建立机械零点的**绝对目标角度**，不是相对误差、不是转子角度。例如 `+1.5` 表示目标为机械零点正向 1.5°；重复发送同一目标不会累加。

C 板仅在遥控使能、选择视觉模式且反馈和零位正常时执行。范围按当前 yaw 有效行程校验，默认角度为 ±6°；非法数值或越界目标被拒绝并取消旧视觉目标。500 ms 未收到有效角度则停止继续追踪旧目标，改为保持当前反馈角度。建议按 20～50 Hz 刷新有效目标；目标丢失时停止发送即可，协议没有额外无效标志。接收缓冲溢出、退出/进入视觉模式、反馈 epoch 变化会清除缓存目标，进入后需新数据。原轨迹、速度和行程限制继续生效。

因为协议没有时间戳/序号，不提供在线重复/乱序识别，也不能证明报文的拍摄时间；上位机应及时处理、不要重放或堆积旧目标。本地超时不等于图像时间同步。

## CRC

CRC-16/CCITT-FALSE：poly=0x1021，init=0xFFFF，refin=false，refout=false，xorout=0x0000。覆盖包头和全部有效载荷。低字节先发。ASCII `123456789` 的校验值为 `0x29B1`。

Python 打包示例：

```python
import struct

def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def yaw_packet(yaw_deg):
    body = b'\x5A\xA5' + struct.pack('<f', yaw_deg)
    return body + struct.pack('<H', crc16(body))

# 上行通过 A5 5A 包头和 CRC 筛选完整的8字节帧后：
# current_yaw_deg = struct.unpack('<f', frame[2:6])[0]
```

## 手动模式保留

遥控器手动（`DART_CONTROL_MODE=0`）时，右三档开关决定 yaw 控制源。

| 右开关档位 | yaw 控制源 | 其他机构 |
| --- | --- | --- |
| 上档 | USB 上位机的绝对目标 yaw | 1/2/3 号电机、舵机仍按原遥控操作 |
| 中档 | 右摇杆横向控制 yaw 角速度，回中保持 | 1/2/3 号电机、舵机仍按原遥控操作 |
| 下档、非法档位或遥控失联 | 停机 | 停机 |

取消侧拨轮切换和摇杆抢占；上档时横向推动右摇杆不会覆盖上位机目标。进入上档清除旧缓存，须收到新有效报文才追踪目标。没有有效目标时保持当前反馈角度，超过 500 ms 未更新同样取消旧目标。手动固件上电或重连后先保持右开关下档、两摇杆与拨轮回中，再切到中档或上档。遥控器自动和蓝牙自动（`DART_CONTROL_MODE=1` 或 `2`）均由自动流程控制 yaw。

## 上位机构建与安装角度

在 GUIDED-DART 小电脑仓库：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
./build/stereo_range --vision-port=/dev/ttyACM0
```

默认 `vision_serial_port` 留空保留纯视觉。完整程序需要 OpenCV 4 与海康 MVS。串口使用 USB 数据线，机构保持原供电；端口和权限按真实设备确认。回放图片禁止启用控制。

视觉示例以左侧唯一绿色目标和拍摄前的最新编码器 yaw 计算：

```text
yaw_target = current_encoder_yaw_deg + vision_yaw_sign * (undistorted_bearing - vision_aim_yaw_deg)
```

上行已对齐电控机械零位及方向，删除 `vision_imu_yaw_zero_deg` 和 `vision_imu_yaw_sign` 换算。`vision_yaw_sign` 核对画面偏右对应电控修正方向（±1）。`vision_aim_yaw_deg` 是发射方向相对相机光轴的固定水平角偏置。

相机随镖架同转即可，C 板不要求同转。首次使能前人工将镖架对正，再由电控建立零位；电机失联后须停机重新校零。编码器加几何模型不能直接测量机械间隙、打滑、结构变形或底盘世界航向。相机平移/近距视差、滚转俯仰安装误差和弹道补偿不包含在固定水平角偏置内。

客户端拒绝超过 150 ms 未更新的编码器 yaw，主程序丢弃采集处理超过 150 ms 的帧；无目标/多目标时不发角度。此为本地延迟限制，没有硬件同步保证。上行不反馈控制模式、行程或故障，须在 C 板 Ozone 查看 `dart_vision`、`dart_yaw`。

只构建通信工具（不需要相机 SDK）：

```bash
cmake -S . -B build-link -DBUILD_CAMERA_APPS=OFF
cmake --build build-link -j4
./build-link/vision_yaw_probe --port /dev/ttyACM0
# 显式只发送一次绝对目标 +0.1°，不是偏差：
./build-link/vision_yaw_probe --port /dev/ttyACM0 --yaw-deg 0.1
```

单次工具仅用于小角度检查，500 ms 后仍受电控超时策略约束；持续运动应持续刷新绝对目标。

## 测试

```bash
python3 tests/dart_vision/run.py
python3 tests/dart_position/run.py
python3 tests/dart_vision/run_link.py --vision-root /path/to/GUIDED-DART
```

测试包含实际协议字节序/CRC/分包、绝对目标重复不累加、模式切换缓存清理、超时、非法值/越界、编码器反馈快照有效性，以及真实 C++ 客户端经 PTY 连接真实 C 控制核心。编译和主机测试不代表已验证真实编码器几何精度、USB、相机或机械方向；仍需刷机和实机标定。
