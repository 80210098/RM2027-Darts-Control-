# 视觉 yaw 回归

`python3 tests/dart_vision/run.py`：真实 C 协议/控制核心，ASan/UBSan，覆盖 CRC、字节流重同步、拆包/粘包、会话与序号、单次许可、超时、失效反馈、行程拒绝、无效目标及队列溢出。

`python3 tests/dart_vision/run_link.py --vision-root /path/to/GUIDED-DART`：真实 C++ 客户端通过 PTY 连接真实 C 控制核心，覆盖握手、分包、重复提交抑制、手动模式、MCU 重启和无效观测。不需要 OpenCV/MVS；依赖 POSIX PTY 与 C/C++ 编译器。启动时校验两仓库的协议头完全一致。

`python3 tests/dart_position/run.py`：现有整合回归已加入视觉控制，覆盖拨轮回中解锁、视觉单次修正、右摇杆接管、拨轮回手动、重新使能及失联复位，并继续测试两种固件模式与 3 号步长变体。

这些测试不操作真实设备，也不代表真实机械对准精度。
