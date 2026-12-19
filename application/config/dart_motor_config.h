#pragma once

/* ==================== 3 号丝杆手动步进：常改这里 ====================
 * 左摇杆左右：每次从中位拨出移动一个 STEP_MM，持续拨住不连走。
 * 必须回中后才能再次触发，直接从一侧拨到另一侧不会触发第二步。
 * 原装 3508 减速箱输出轴直连丝杆，导程 2 mm/圈。
 * 每步转子角度 = STEP_MM / SCREW_LEAD_MM * MOTOR_REDUCTION_RATIO * 360。
 * 首次使能建立相对零位；禁能取消未完成目标，重新使能从当前位置开始。
 */
#define DART_MOTOR_3_STEP_MM 10.0f              // <<< 每拨一次的滑块位移，单位 mm，填正数
#define DART_MOTOR_3_SCREW_LEAD_MM 2.0f
#define DART_MOTOR_3_MOTOR_REDUCTION_RATIO (3591.0f / 187.0f)
#define DART_MOTOR_3_STEP_TRIGGER 200         // 摇杆越过 +/-200 触发一步
#define DART_MOTOR_3_STEP_CENTER 50           // 回到 +/-50 内才允许下一步
// 步进速度上限复用下面的 DART_MOTOR_3_MOVE_SPEED_DPS，单位转子度/秒。

// 暂用零点两侧各 10 mm 的调试范围，独立于步长。实测后填入扣除机械余量的行程。
#define DART_MOTOR_3_MIN_TRAVEL_MM (-10.0f)
#define DART_MOTOR_3_MAX_TRAVEL_MM 10.0f
#define DART_MOTOR_3_MAX_LEAD_MM DART_MOTOR_3_STEP_MM // 只允许领先实际位置一步

/* ============== 1、2 号线性电流前馈：在这里改 K ==============
 * 逻辑前馈 = K × 相对首次有效使能零点的实际转子角度（有正负）。
 * K 单位：C620 原始电流指令 / 转子度；不是安培 / 度。
 * 例如 K=0.05f，角度=-36000 度时，逻辑前馈=-1800。
 * 程序自动补偿各电机 NORMAL/REVERSE；两台 K 可单独修改。
 * K=0 关闭该台前馈。到位保持、回程和遥控模式也参与补偿。
 * PID+前馈的最终输出仍受各台 SPEED_MAX_OUT 限制。
 */
#define DART_MOTOR_1_ANGLE_CURRENT_FF_K 0.0f   // <<< 1 号前馈 K
#define DART_MOTOR_2_ANGLE_CURRENT_FF_K 0.0f   // <<< 2 号前馈 K
/* ========================================================== */

/* ==================== 1、2 号电机常改参数 ====================
 * 转动幅度：改下面 TARGET_ANGLE_DEG 的数字，单位是转子度。
 * 360.0f = 转子 1 圈；3600.0f = 转子 10 圈；输出轴角度还需除以减速比。
 * 零点是本次启动后首次有效使能的位置；目标为负数时两台一起反向。
 * 单台方向：将对应电机的 NORMAL / REVERSE 互换。
 * 改完需要重新编译、下载并重启。
 */
#define DART_MOTOR_12_TARGET_ANGLE_DEG -36000.0f             // 1、2 号共同目标角度
#define DART_MOTOR_1_REVERSE MOTOR_DIRECTION_REVERSE    // 1 号方向
#define DART_MOTOR_2_REVERSE MOTOR_DIRECTION_NORMAL    // 2 号方向
/* ========================================================== */

/* 飞镖发射机构配置。 */
#define DART_CAN_HANDLE hcan1
#define DART_MOTOR_1_CAN_ID 1u
#define DART_MOTOR_2_CAN_ID 2u
#define DART_MOTOR_3_CAN_ID 3u
#define DART_MOTOR_4_CAN_ID 4u

#define DART_MOTOR_3_REVERSE MOTOR_DIRECTION_NORMAL

// 相对首次有效使能位置的转子目标角度，支持多圈和负方向。
// 示例初值：转子转一圈；不是减速箱输出轴转一圈。
#define DART_MOTOR_3_TARGET_ANGLE_DEG 360.0f
// 正数，单位为转子度/秒；1800 度/秒 = 转子 300 rpm。
// 这是运行速度上限，临近目标时角度环自动减速。
#define DART_MOTOR_12_MOVE_SPEED_DPS 1800.0f
#define DART_MOTOR_3_MOVE_SPEED_DPS 7200.0f // <<< 3 号步进速度上限；约 2.08 mm/s（理论换算）
// 回到已记录零点时的独立速度上限，单位为转子度/秒。
#define DART_MOTOR_12_RETURN_SPEED_DPS 1800.0f
#define DART_MOTOR_3_RETURN_SPEED_DPS 1800.0f
#define DART_TENSION_STOP_THRESHOLD 1.0f

// 1、2 号电机速度环。编译时按控制模式选择，两个电机可以分别调参。
// MAX_OUT 同时限制速度环输出和最终 C620 电流指令。
#if DART_REMOTE_CONTROL_MODE
// 模式 0（遥控器手动）：摇杆给定速度，回中后仍运行速度环。
#define DART_MOTOR_1_SPEED_KP 4.0f
#define DART_MOTOR_1_SPEED_KI 1.0f
#define DART_MOTOR_1_SPEED_KD 0.0f
#define DART_MOTOR_1_SPEED_INTEGRAL_LIMIT 3000.0f
#define DART_MOTOR_1_SPEED_MAX_OUT 14000.0f

#define DART_MOTOR_2_SPEED_KP 4.0f
#define DART_MOTOR_2_SPEED_KI 1.0f
#define DART_MOTOR_2_SPEED_KD 0.0f
#define DART_MOTOR_2_SPEED_INTEGRAL_LIMIT 3000.0f
#define DART_MOTOR_2_SPEED_MAX_OUT 14000.0f
#else
// 模式 1、2（遥控器自动、蓝牙自动）：角度环修正和轨迹速度前馈共同给定速度。
#define DART_MOTOR_1_SPEED_KP 8.0f
#define DART_MOTOR_1_SPEED_KI 2.0f
#define DART_MOTOR_1_SPEED_KD 0.0f
#define DART_MOTOR_1_SPEED_INTEGRAL_LIMIT 6000.0f
#define DART_MOTOR_1_SPEED_MAX_OUT 14000.0f

#define DART_MOTOR_2_SPEED_KP 8.0f
#define DART_MOTOR_2_SPEED_KI 2.0f
#define DART_MOTOR_2_SPEED_KD 0.0f
#define DART_MOTOR_2_SPEED_INTEGRAL_LIMIT 6000.0f
#define DART_MOTOR_2_SPEED_MAX_OUT 14000.0f
#endif

// 仅用于自动回程，初值沿用自动速度环。最终电流还受各台 SPEED_MAX_OUT 限制。
#define DART_MOTOR_1_RETURN_SPEED_KP 8.0f
#define DART_MOTOR_1_RETURN_SPEED_KI 2.0f
#define DART_MOTOR_1_RETURN_SPEED_KD 0.0f
#define DART_MOTOR_1_RETURN_SPEED_INTEGRAL_LIMIT 6000.0f
#define DART_MOTOR_2_RETURN_SPEED_KP 8.0f
#define DART_MOTOR_2_RETURN_SPEED_KI 2.0f
#define DART_MOTOR_2_RETURN_SPEED_KD 0.0f
#define DART_MOTOR_2_RETURN_SPEED_INTEGRAL_LIMIT 6000.0f

// 1、2 号电机角度环，输出为转子速度。
#define DART_MOTOR_1_ANGLE_KP 6.0f
#define DART_MOTOR_1_ANGLE_KI 0.0f
#define DART_MOTOR_1_ANGLE_KD 0.0f
#define DART_MOTOR_1_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_1_ANGLE_DEADBAND_DEG 1.0f
#define DART_MOTOR_1_ANGLE_MAX_SPEED_DPS 4000.0f

#define DART_MOTOR_2_ANGLE_KP 6.0f
#define DART_MOTOR_2_ANGLE_KI 0.0f
#define DART_MOTOR_2_ANGLE_KD 0.0f
#define DART_MOTOR_2_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_2_ANGLE_DEADBAND_DEG 1.0f
#define DART_MOTOR_2_ANGLE_MAX_SPEED_DPS 4000.0f

// 3 号电机：角度环 / 速度环，独立调参。
#define DART_MOTOR_3_ANGLE_KP 6.0f
#define DART_MOTOR_3_ANGLE_KI 1.0f
#define DART_MOTOR_3_ANGLE_KD 0.0f
#define DART_MOTOR_3_ANGLE_INTEGRAL_LIMIT 0.0f
#define DART_MOTOR_3_ANGLE_DEADBAND_DEG 1.0f
#define DART_MOTOR_3_ANGLE_MAX_SPEED_DPS 30000.0f

#define DART_MOTOR_3_SPEED_KP 4.0f
#define DART_MOTOR_3_SPEED_KI 0.0f
#define DART_MOTOR_3_SPEED_KD 0.0f
#define DART_MOTOR_3_SPEED_INTEGRAL_LIMIT 3000.0f
#define DART_MOTOR_3_SPEED_MAX_OUT 12000.0f
