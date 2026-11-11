#ifndef DART_AUTO_H
#define DART_AUTO_H

#include <stdint.h>

typedef enum {
    DART_AUTO_IDLE = 0,
    DART_AUTO_PREPARE,
    DART_AUTO_LOAD,
    DART_AUTO_AIM,
    DART_AUTO_RELEASE,
    DART_AUTO_DONE,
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
} DartAutoFault;

typedef struct {
    float motor_angle_deg[3]; // 三台电机的逻辑相对转子角度
    float motor_speed_dps[3];
    float yaw_angle_deg;     // 几何换算后的镖架相对角度
    float yaw_speed_dps;
    uint8_t ready;           // 所有轴反馈在线、已建立零点且 yaw 配置有效
} DartAutoFeedback;

typedef struct {
    uint8_t enable;          // 0 时下层必须停电机并关闭舵机 PWM
    float motor_target_deg[3];
    float motor_speed_limit_dps[3];
    float yaw_target_deg;
    uint16_t servo_angle_deg;
} DartAutoOutput;

typedef struct {
    float motor_target_deg[3];
    float motor_speed_limit_dps[3];
    float yaw_target_deg;
    float motor_tolerance_deg;
    float motor_stop_speed_dps;
    float yaw_tolerance_deg;
    float yaw_stop_speed_dps;
    uint32_t prepare_ms;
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
    DartAutoConfig active_config; // 本轮锁定配置，只读观察；实际控制使用私有快照
} DartAutoStatus;

// Ozone 可修改 config；仅下次新 cycle 生效。status 仅用于观察。
extern volatile DartAutoConfig dart_auto_config;
extern volatile DartAutoStatus dart_auto;

void DartAutoInit(void);
// 非阻塞；now_ms 使用单调毫秒计时，支持 uint32_t 回绕。
// cycle_id=0 不启动；完成/故障/停机后，同一 cycle_id 不会再次发射。
void DartAutoUpdate(uint8_t enabled, uint32_t cycle_id,
                    const DartAutoFeedback *feedback, uint32_t now_ms,
                    DartAutoOutput *output);
// 立即终止内部流程并消耗当前 cycle；实际硬件停机仍由调用方负责。
void DartAutoAbort(void);

#endif
