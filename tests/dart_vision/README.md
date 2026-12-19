# 简化协议回归

- `python3 tests/dart_vision/run.py`：真实协议与控制核心、USB 接收回调/发送模块、编码器反馈快照，ASan/UBSan。验证双向8字节yaw、float32字节序、CRC、拆包/粘包、重同步、绝对目标幂等、模式切换清缓存、超时、非法数值、越界、缓冲溢出、反馈有效性/过期、测量值与目标值分离（同时保留独立IMU快照回归）。
- `python3 tests/dart_position/run.py`：真实命令/执行/yaw/DJI/PID整合回归，保留手动控制，覆盖右开关上档上位机/中档遥控/下档停机、上档不被摇杆或拨轮覆盖、入模式后新目标、目标超时及遥控失联。
- `python3 tests/dart_vision/run_link.py --vision-root /path/to/GUIDED-DART`：真实 C++ 客户端经PTY连接真实C控制核心，不依赖相机或OpenCV。启动时校验两仓库共享协议头一致。

主机测试不验证编码器几何精度、USB中断时序或机械动作；完整STM32构建另行执行。
