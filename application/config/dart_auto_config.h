#pragma once

/* ==================== 自动循环参数 ====================
 * travel 为原始 measure.total_angle 相对本次启动位置的增量（转子度）。
 * 自动内部按各台 REVERSE 宏换算为逻辑目标；不修改手动模式方向。
 * 默认先人工把机构放在最上方再启动，不执行寻找顶端动作。
 * Ozone 的 dart_auto_config 每轮快照；同一次启动始终使用最初的回程位置。
 */
#define DART_AUTO_MOTOR_1_TRAVEL_DEG 52125.0f
#define DART_AUTO_MOTOR_2_TRAVEL_DEG (-52125.0f)
// 下行和回程各规划5s，含100ms到位确认。
#define DART_AUTO_MOVE_MS 5000u
#define DART_AUTO_RETURN_MS 5000u
#define DART_AUTO_RAMP_MS 600u // 加速和减速各600ms，中段匀速
#define DART_AUTO_MOTOR_12_MAX_SPEED_DPS 15000.0f // 自动下行总速度上限，不改手动速度
#define DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS 15000.0f // 回程独立上限，匀速约12122转子°/s
#define DART_AUTO_FF_FADE_LEAD_DEG 50.0f // 超前达到此转子角度时完全撤去速度前馈
#define DART_AUTO_CORRECTION_MAX_SPEED_DPS 3000.0f // 位置环修正/反向刹车速度上限
#define DART_AUTO_BRAKE_DECEL_DPS2 22000.0f // 末段制动减速度模型，较保守以提前减速着陆
#define DART_AUTO_MAX_TRAVEL_DEG 52125.0f // 原始编码器允许的最大单程，不允许在线扩大
#define DART_AUTO_POSITION_OVERRUN_DEG 60.0f // 越过端点的故障阈值，不是机械安全余量
// 跟踪误差和双机进度差仅供观察，不据此判断碰撞或停机，避免弹簧负载误触发。
#define DART_AUTO_MOTION_GRACE_MS 1000u // 未按时到位只允许短暂收敛，不提高速度追赶
#define DART_AUTO_COCK_MS 500u // 扳机扣回后的开环等待，留足舵机到位扣紧余量
#define DART_AUTO_PREPARE_MS 250u
#define DART_AUTO_RELEASE_MS 300u
#define DART_AUTO_SETTLE_MS 100u
#define DART_AUTO_STAGE_TIMEOUT_MS 120000u
#define DART_AUTO_MOTOR_TOLERANCE_DEG 5.0f
#define DART_AUTO_MOTOR_STOP_SPEED_DPS 30.0f
#define DART_AUTO_YAW_TOLERANCE_DEG 0.03f
#define DART_AUTO_YAW_STOP_SPEED_DPS 0.03f
