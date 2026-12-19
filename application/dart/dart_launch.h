#ifndef DART_LAUNCH_H
#define DART_LAUNCH_H
#include <stdint.h>

typedef struct {
    float motor_angle_deg[3]; // 1/2/3 相对参考的逻辑转子角度
    float motor_speed_dps[3];
    uint32_t command_age_ms;
    uint8_t command_valid;
    uint8_t zero_valid_mask;
    uint8_t reference_lost_mask;
    uint8_t zero_request; // 人工复位机构后，控制源在线、下档且三电机静止时写 1 重建参考
    float motor_3_position_mm; // 3 号编码器换算的相对零位位移；不包含间隙/滑移测量
    float motor_3_target_mm; // 手动步进累计目标，单位 mm
    uint32_t motor_3_step_count; // 本次启动接受的步进次数，正反均累计
    uint8_t motor_3_step_active; // 手动位置目标有效；禁能/参考无效时为 0
    uint8_t motor_3_step_armed; // 已回中，下一次拨出可以触发一步
    uint32_t motor_3_blocked_steps;
    uint8_t motor_3_limit_active;
    uint8_t output_fault;
} DartLaunchDebug;
extern volatile DartLaunchDebug dart_launch_state;
void DartLaunchInit(void);
void DartLaunchTask(void);
#endif
