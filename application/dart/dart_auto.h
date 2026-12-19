#ifndef DART_AUTO_H
#define DART_AUTO_H

#include <stdint.h>

typedef enum {
    DART_AUTO_IDLE = 0,
    DART_AUTO_PREPARE, // 扳机释放、平台下降供镖；电机保持初始位置
    DART_AUTO_FEED_UP, // 平台上升，舵机3保持扣紧；等待结束后释放并允许1/2拉弦
    DART_AUTO_LOAD,
    DART_AUTO_COCK, // 1/2下行到位，扳机扣回并等待
    DART_AUTO_RETURN_HOME,
    DART_AUTO_WAIT_RELEASE, // 回程到位后，等待新的遥控手动释放操作
    DART_AUTO_RELEASE,
    DART_AUTO_FAULT,
} DartAutoState;

typedef enum {
    DART_AUTO_FAULT_NONE = 0,
    DART_AUTO_FAULT_NOT_READY,
    DART_AUTO_FAULT_INVALID_FEEDBACK,
    DART_AUTO_FAULT_INVALID_CONFIG,
    DART_AUTO_FAULT_TIMEOUT,
    DART_AUTO_FAULT_POSITION_LOST,
    DART_AUTO_FAULT_CYCLE_CHANGED,
    DART_AUTO_FAULT_TRAVEL_LIMIT,
    DART_AUTO_FAULT_TRACKING, // 保留旧故障编号，已停用跟踪误差停机
    DART_AUTO_FAULT_SYNC,     // 保留旧故障编号，已停用双机进度差停机
    DART_AUTO_FAULT_MOTION_TIMEOUT,
    DART_AUTO_FAULT_SCHEDULER_GAP,
    DART_AUTO_FAULT_RECOVERY_REQUIRED,
    DART_AUTO_FAULT_OUTPUT,
} DartAutoFault;

typedef enum {
    DART_STOP_NONE = 0,
    DART_STOP_CANCEL,
    DART_STOP_SOURCE_OFFLINE,
    DART_STOP_ESTOP,
    DART_STOP_COMMAND_EXPIRED,
    DART_STOP_FEEDBACK,
    DART_STOP_AUTO_FAULT,
    DART_STOP_OUTPUT,
    DART_STOP_CAN_TX,
    DART_STOP_TASK_GAP,
} DartStopReason;

// 一轮内锁存，停机、掉线后仍可读，下一轮 PREPARE 清零。
typedef struct {
    DartStopReason stop_reason;
    DartAutoState stop_stage;
    DartAutoFault stop_fault;
    uint32_t stop_stage_ms;
    uint32_t cock_unsteady_samples;
    uint32_t first_arrival_ms[2]; // 首次进入容差或跨过零点，不等稳定确认
    float peak_speed_dps[2];
    uint32_t peak_speed_at_ms[2]; // 相对回程起点
    float max_lead_deg[2];
    uint32_t brake_saturation_ms[2]; // 速度反向的限幅电流指令累计时间
    uint32_t max_feedback_gap_ms[2];
    uint8_t ambiguous_encoder_mask;
} DartReturnDebug;

typedef struct {
    uint32_t manual_release_id; // 遥控释放操作编号，不是机械释放传感器
    float motor_angle_deg[3]; // 三台电机的逻辑相对转子角度
    float motor_speed_dps[3];
    float yaw_angle_deg;     // 几何换算后的镖架相对角度
    float yaw_speed_dps;
    uint8_t ready;           // 所有轴反馈在线、已建立零点且 yaw 配置有效
} DartAutoFeedback;

typedef struct {
    uint8_t enable;          // 0 时下层必须停电机并关闭舵机 PWM
    DartAutoState state;
    float return_direction[2]; // 逻辑回程方向，扣回保持和回程阶段使用
    float motor_target_deg[3];
    float motor_speed_limit_dps[3];
    float yaw_target_deg;
    float motor_speed_ff_dps[2]; // 逻辑转子速度前馈，仅自动1/2使用
    float motor_correction_speed_limit_dps;
    uint16_t servo_angle_deg;
    uint16_t feed_angle_deg[3]; // [0/1]平台，[2]扣紧/释放；enable同时控制全部舵机
} DartAutoOutput;

typedef struct {
    float motor_travel_deg[2]; // 原始total_angle增量；默认 +52125 / -52125
    float motor_speed_limit_dps[3];
    float motor_12_return_speed_dps;
    float correction_max_speed_dps;
    float brake_decel_dps2; // 仅软件制动模型，不能代替已验证机械制动能力
    float position_overrun_deg;
    uint32_t move_ms; // 包含末端settle_ms确认时间
    uint32_t return_ms;
    uint32_t ramp_ms;
    uint32_t motion_grace_ms;
    float motor_tolerance_deg;
    float motor_stop_speed_dps;
    float yaw_tolerance_deg;
    float yaw_stop_speed_dps;
    uint32_t prepare_ms;
    uint32_t cock_ms; // 扳机扣回等待；无舵机位置反馈
    uint16_t feed_down_angle_deg[3]; // [2]下降时扣紧角
    uint16_t feed_up_angle_deg[3];   // [2]上升等待结束后释放角
    uint32_t feed_down_ms; // 开环等待，不代表传感器确认到位
    uint32_t feed_up_ms;
    uint32_t settle_ms;
    uint32_t release_ms;
    uint32_t stage_timeout_ms;
} DartAutoConfig;

typedef struct {
    DartAutoState state;
    DartAutoFault fault;
    uint32_t cycle_id;
    uint32_t elapsed_ms;
    uint32_t stage_elapsed_ms;
    uint32_t stable_elapsed_ms;
    uint8_t progress_percent; // 阶段标记，不代表实际机械行程百分比
    uint8_t release_started;
    uint8_t recovery_required; // 仅在停机、人工复位并确认零位后解除
    uint32_t completed_cycles;
    float home_angle_deg[2]; // 本次启动锁定的逻辑角度；循环中不随回程误差漂移
    float load_target_deg[2];
    float trajectory_angle_deg[2];
    float trajectory_speed_dps[2];
    float tracking_error_deg[2];
    float sync_error_deg;
    uint32_t motion_elapsed_ms;
    uint32_t last_move_ms; // 实际到位确认所用时间，0表示尚未完成
    uint32_t last_return_ms;
    DartAutoConfig active_config; // 本轮锁定配置，只读观察；实际控制使用私有快照
} DartAutoStatus;

// Ozone 可修改 config；下轮 PREPARE 开始时快照生效。status 仅用于观察。
extern volatile DartAutoConfig dart_auto_config;
extern volatile DartAutoStatus dart_auto;
extern volatile DartReturnDebug dart_return;

void DartAutoInit(void);
// 非阻塞；now_ms 使用单调毫秒计时，支持 uint32_t 回绕。
// cycle_id=0 不启动；手动释放后内部循环；故障/停机后同一cycle_id不重启。
void DartAutoUpdate(uint8_t enabled, uint32_t cycle_id,
                    const DartAutoFeedback *feedback, uint32_t now_ms,
                    DartAutoOutput *output);
// 立即终止内部流程并消耗当前 cycle；实际硬件停机仍由调用方负责。
void DartAutoAbort(void);
void DartAutoConfirmHome(void);
void DartAutoFailOutput(uint32_t now_ms, DartAutoOutput *output);
void DartAutoRecordStop(DartStopReason reason, uint32_t now_ms);

#endif
