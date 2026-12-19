#pragma once

/* 蓝牙串口参数：默认使用 C 板 4-pin UART 口（J30 / 外壳丝印 UART2 / 芯片 USART1）。
 * JDY-31 出厂常见默认波特率为 9600；若已用 AT+BAUD 改成 115200 等其他值，请同步修改此处。
 */
#ifndef DART_BT_UART_HANDLE
#define DART_BT_UART_HANDLE huart1
#endif
#ifndef DART_BT_BAUDRATE
#define DART_BT_BAUDRATE 9600u
#endif
#define DART_BT_OFFLINE_TIMEOUT_MS 300u // 有效帧接收时间和守护计数双重检查
#define DART_BT_STATUS_PERIOD_MS   100u // C 板回传状态帧周期（ms），供 Mac 验证链路

// 遥控速度 = 摇杆值 × 系数；单位：转子度/秒。摇杆满量程为 ±660。
#define DART_REMOTE_SPEED_SCALE 7.0f             // 1、2 号满杆 ±4620 度/秒
#define DART_MOTOR_REMOTE_FULL_SCALE 660
#define DART_MOTOR_REMOTE_DEADBAND 10
#define DART_COMMAND_TIMEOUT_MS 20u // 控制指令过期后零电流停机；HAL 毫秒时基

/* USB 视觉 yaw：右三档上档响应上位机，中档响应遥控器，下档/失联停机。
 * 上档不受摇杆/拨轮抢占，切到上档后等待新的有效目标。 */
#define DART_VISION_LINK_TIMEOUT_MS 500u
#define DART_VISION_STATUS_PERIOD_MS 20u
