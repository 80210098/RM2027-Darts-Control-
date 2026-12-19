#pragma once

/* ==================== 4 号丝杆 yaw：常改参数 ====================
 * 条件模型：后端转轴 + 前端横向导轨，连接允许相对滑动，x=L*tan(yaw)。
 * L 是转轴到导轨直线的垂直距离。450 mm 暂估，装配后必须测量。
 * 丝杆直径 10 mm 不参与换算；导程 2 mm/圈；3508 减速箱输出直连。
 * 反馈位于减速箱前：原装减速比 3591/187；更换减速箱时改实际值。
 * 首次使能将当前位置作为相对零，必须先人工对正；不是自动机械回零。
 */
#define DART_YAW_PIVOT_DISTANCE_MM 450.0f // <<< 测量后改这里，单位 mm
#define DART_YAW_SCREW_LEAD_MM 2.0f
#define DART_YAW_MOTOR_REDUCTION_RATIO (3591.0f / 187.0f)
#define DART_YAW_EXTERNAL_RATIO 1.0f
#define DART_MOTOR_4_REVERSE MOTOR_DIRECTION_NORMAL
// 以下行程是待实机核实的初值，不能代替物理限位开关。
#define DART_YAW_MIN_ANGLE_DEG (-6.0f)
#define DART_YAW_MAX_ANGLE_DEG 6.0f
#define DART_YAW_MIN_TRAVEL_MM (-70.0f)
#define DART_YAW_MAX_TRAVEL_MM 70.0f
#define DART_YAW_MAX_RATE_DPS 3.0f       // 镖架 deg/s，还受下面转子速度限制
#define DART_YAW_MAX_ACCEL_DPSS 2.0f    // 镖架 deg/s^2
#define DART_YAW_MAX_LEAD_DEG 0.1f      // 规划位置最多领先实际角度
#define DART_YAW_MAX_UPDATE_DT_S 0.05f
#define DART_YAW_ZERO_MAX_MOTOR_SPEED_DPS 30.0f

/* 4 号 M3508：手动/自动 yaw 共用角度环 + 速度环。
 * 角度环输入为相对转子度，输出为转子度/秒；速度环输出 C620 原始电流指令。
 * 先调速度环，再调角度环。角度环 Ki=1，积分限幅为 0，默认无积分输出。
 * 启用 KI 时同时设置对应 INTEGRAL_LIMIT；角度环积分限幅单位为转子度/秒，
 * 速度环积分限幅单位为 C620 原始电流指令。改完重新编译、下载并重启。
 */
#define DART_MOTOR_4_ANGLE_KP 6.0f
#define DART_MOTOR_4_ANGLE_KI 1.0f
#define DART_MOTOR_4_ANGLE_KD 0.0f
#define DART_MOTOR_4_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_4_ANGLE_DEADBAND_DEG 0.0f // 转子角度死区；不是镖架 yaw 角度
#define DART_MOTOR_4_ANGLE_MAX_SPEED_DPS 27000.0f // 转子速度上限；上限按机构几何实时换算

#define DART_MOTOR_4_SPEED_KP 3.0f
#define DART_MOTOR_4_SPEED_KI 0.0f
#define DART_MOTOR_4_SPEED_KD 0.0f
#define DART_MOTOR_4_SPEED_INTEGRAL_LIMIT 1000.0f
#define DART_MOTOR_4_SPEED_MAX_OUT 10000.0f // C620 指令单位；待负载调参
