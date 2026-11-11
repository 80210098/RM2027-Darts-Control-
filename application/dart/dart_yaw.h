#ifndef DART_YAW_H
#define DART_YAW_H

#include <stdint.h>

typedef enum {
    DART_YAW_DISABLED = 0,
    DART_YAW_WAIT_FEEDBACK,
    DART_YAW_READY,
    DART_YAW_MOVING,
    DART_YAW_FAULT,
} DartYawState;

typedef enum {
    DART_YAW_ERROR_NONE = 0,
    DART_YAW_ERROR_CONFIG,
    DART_YAW_ERROR_FEEDBACK,
    DART_YAW_ERROR_ZERO_REQUIRED,
    DART_YAW_ERROR_COMMAND,
    DART_YAW_ERROR_TRAVEL,
    DART_YAW_ERROR_TRACKING,
} DartYawError;

/* Ozone 诊断。estimated_angle_deg 是电机编码器和几何模型估算值，非转轴实测值。
 * 手动对正后，在总使能关闭且电机静止时写 zero_request=1，重新建立机械零位。
 */
typedef struct {
    float target_angle_deg;
    float reference_angle_deg;
    float estimated_angle_deg;
    float estimated_rate_dps;
    float screw_position_mm;
    float motor_angle_deg;
    float motor_target_deg;
    float reference_rate_dps;
    float effective_min_angle_deg;
    float effective_max_angle_deg;
    uint32_t feedback_epoch;
    uint8_t zero_valid;
    uint8_t zero_request;
    uint8_t online;
    DartYawState state;
    DartYawError fault;
} DartYawDebug;

extern volatile DartYawDebug dart_yaw;

void DartYawInit(void);
/* remote_mode=1: rate_dps 为镖架角速度，回中后保持目标；否则使用 target_deg。
 * 每个执行周期调用一次，dt_s 为实际间隔。停机时也调用，以更新诊断和处理校零。
 * 首次使能以当前位置为零，必须先人工把镖架对正；通信丢失后必须停机重新校零。
 */
void DartYawUpdate(uint8_t enable, uint8_t remote_mode,
                   float target_deg, float rate_dps, float dt_s);
void DartYawStop(void);
void DartYawRequestZero(void);
// 核对当前真实反馈仍与已建立的零位周期一致；用于释放前最终校验。
uint8_t DartYawReferenceReady(void);

/* 仅适用于后转轴 + 横向导轨、前端允许必要相对滑动的 x=L*tan(theta) 机构。
 * 转子角度为逻辑方向的相对角度，电机反装方向由驱动配置单独补偿。
 * 配置或输入无效时返回 NaN；这些换算函数本身不执行行程限幅。
 */
float DartYawAngleToMotorDeg(float yaw_deg);
float DartYawMotorDegToAngle(float motor_deg);

#endif
