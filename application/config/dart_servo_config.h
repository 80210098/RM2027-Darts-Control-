#pragma once

// 飞镖发射舵机：PE9 / TIM1_CH1，定时器计数 1 MHz，PWM 周期 20 ms。
// DG-995 按 90 度行程控制；脉宽端点为初始值，需根据实际舵机校准。
#define DART_SERVO_TIM_HANDLE htim1
#define DART_SERVO_TIM_CHANNEL TIM_CHANNEL_1
#define DART_SERVO_MAX_ANGLE_DEG 90u
#define DART_SERVO_PULSE_MIN_US 1000u
#define DART_SERVO_PULSE_MAX_US 2000u
// 左拨杆：上档时向上选释放、向下选扣住；中档保持目标角度，下档关闭 PWM。
// 只允许在下面两个角度之间切换；按实机方向：55度扣住，30度释放。
#define DART_SERVO_HIGH_ANGLE_DEG 55u
#define DART_SERVO_LOW_ANGLE_DEG 30u
#define DART_SERVO_READY_ANGLE_DEG DART_SERVO_HIGH_ANGLE_DEG // 55度扣住
#define DART_SERVO_FIRE_ANGLE_DEG DART_SERVO_LOW_ANGLE_DEG   // 30度释放
#define DART_SERVO_INITIAL_ANGLE_DEG DART_SERVO_READY_ANGLE_DEG
#define DART_SERVO_REMOTE_FULL_SCALE 660
#define DART_SERVO_REMOTE_DEADBAND 10

/* ==================== 供镖三舵机：常改这里 ====================
 * 两舵机相向安装：分别填写实际的上、下位置角度，不自动用 180-angle 镜像。
 * 下方角度/行程/脉宽均为待校准初值；先脱开连杆核对方向，再校准平台端点。
 * 舵机1：J16 C6=PI6/TIM8_CH2，B6=5V，A6=GND。
 * 舵机2：J16 C7=PI7/TIM8_CH3，B7=5V，A7=GND。
 * 舵机3：J16 C4=PE14/TIM1_CH4，B4=5V，A4=GND；下降时扣紧，上升等待结束后释放。
 * C2/C3 已给光电门；C1 保留原有发射舵机，与供镖舵机3分别控制。
 * 手动模式：右开关上/中档使能，拨轮正向上升、负向下降、回中保持。
 * 首次使能且拨轮回中时平台上升，舵机3保持扣紧，等待结束才释放并保持。
 * 总禁能/失联时三路停止 PWM，不保证保持力矩；重新使能重新计上升等待。
 */
#define DART_FEED_SERVO_1_DOWN_ANGLE_DEG 0u  // <<< 舵机1：下降供镖位置
#define DART_FEED_SERVO_1_UP_ANGLE_DEG 170u   // <<< 舵机1：上升避让目标，离180°留10°余量（试调值）
#define DART_FEED_SERVO_2_DOWN_ANGLE_DEG 180u  // <<< 舵机2：下降供镖位置
#define DART_FEED_SERVO_2_UP_ANGLE_DEG 10u    // <<< 舵机2：上升避让目标，离0°留10°余量（试调值）
// 当前没有平台实际角度反馈，不能按实测角度范围判断到位。
// 上升目标可分别调到机构可达且能避让的位置；手动/自动共用，不必追求180°/0°。
// 供镖舵机3：下降立即扣紧，上升后按下方时间等待再释放并保持。
#define DART_FEED_SERVO_3_LOCK_ANGLE_DEG 90u    // <<< 平台开始下降时扣紧（待校准）
#define DART_FEED_SERVO_3_RELEASE_ANGLE_DEG 30u  // <<< 平台上升等待结束后释放（待校准）
#define DART_FEED_DOWN_WAIT_MS 800u          // <<< 自动下降后等待（无到位传感器）
#define DART_FEED_UP_WAIT_MS 800u            // <<< 手动/自动上升等待；结束后舵机3释放，不检测实际到顶
#define DART_FEED_DIAL_DEADBAND 100          // 拨轮死区，原始值约 +/-660

// 独立脉宽标定；角度范围应按实际舵机规格修改，不复用发射舵机的90度行程。
#define DART_FEED_SERVO_1_MAX_ANGLE_DEG 180u
#define DART_FEED_SERVO_1_PULSE_MIN_US 1000u
#define DART_FEED_SERVO_1_PULSE_MAX_US 2000u
#define DART_FEED_SERVO_2_MAX_ANGLE_DEG 180u
#define DART_FEED_SERVO_2_PULSE_MIN_US 1000u
#define DART_FEED_SERVO_2_PULSE_MAX_US 2000u
#define DART_FEED_SERVO_3_MAX_ANGLE_DEG 180u
#define DART_FEED_SERVO_3_PULSE_MIN_US 1000u
#define DART_FEED_SERVO_3_PULSE_MAX_US 2000u
#define DART_FEED_SERVO_1_TIM_HANDLE htim8
#define DART_FEED_SERVO_1_TIM_CHANNEL TIM_CHANNEL_2
#define DART_FEED_SERVO_2_TIM_HANDLE htim8
#define DART_FEED_SERVO_2_TIM_CHANNEL TIM_CHANNEL_3
#define DART_FEED_SERVO_3_TIM_HANDLE htim1
#define DART_FEED_SERVO_3_TIM_CHANNEL TIM_CHANNEL_4
