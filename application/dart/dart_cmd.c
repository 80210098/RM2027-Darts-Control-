#include "dart_cmd.h"

#include "message_center.h"
#include "remote_control.h"
#include "robot_def.h"
#include <string.h>

static Publisher_t *dart_cmd_pub;
static RC_ctrl_t remote_snapshot;
#if !DART_REMOTE_CONTROL_MODE
static uint8_t auto_armed;
static uint32_t auto_cycle_id;
#endif
static DartLaunch_Ctrl_Cmd_s dart_cmd;
static uint16_t servo_target_deg = DART_SERVO_INITIAL_ANGLE_DEG;
static int8_t servo_stick_direction;
#if DART_REMOTE_CONTROL_MODE
static uint8_t yaw_vision_mode;
static uint8_t yaw_dial_armed;
#endif

#if DART_SERVO_REMOTE_FULL_SCALE <= 0 || DART_SERVO_REMOTE_DEADBAND < 0 || \
    DART_SERVO_REMOTE_DEADBAND >= DART_SERVO_REMOTE_FULL_SCALE || \
    DART_SERVO_LOW_ANGLE_DEG > DART_SERVO_HIGH_ANGLE_DEG || \
    DART_SERVO_HIGH_ANGLE_DEG > DART_SERVO_MAX_ANGLE_DEG
#error "Invalid servo joystick range or deadband"
#endif

#if DART_MOTOR_REMOTE_FULL_SCALE <= 0 || DART_MOTOR_REMOTE_DEADBAND < 0 || \
    DART_MOTOR_REMOTE_DEADBAND >= DART_MOTOR_REMOTE_FULL_SCALE
#error "Invalid motor joystick range or deadband"
#endif

#if DART_REMOTE_CONTROL_MODE
static float DartMotorStickSpeed(int16_t input, float scale)
{
    if (input >= -DART_MOTOR_REMOTE_DEADBAND && input <= DART_MOTOR_REMOTE_DEADBAND)
        return 0.0f;
    if (input > DART_MOTOR_REMOTE_FULL_SCALE)
        input = DART_MOTOR_REMOTE_FULL_SCALE;
    else if (input < -DART_MOTOR_REMOTE_FULL_SCALE)
        input = -DART_MOTOR_REMOTE_FULL_SCALE;
    return (float)input * scale;
}
#endif

#if DART_REMOTE_CONTROL_MODE
static void DartServoApplyStickStep(int16_t input)
{
    int8_t direction = 0;
    if (input > DART_SERVO_REMOTE_DEADBAND)
        direction = 1;
    else if (input < -DART_SERVO_REMOTE_DEADBAND)
        direction = -1;

    // 每次从死区进入一个方向只切换一次；回中后才能触发下一次切换。
    if (direction != 0 && direction != servo_stick_direction)
    {
        if (direction > 0)
            servo_target_deg = DART_SERVO_HIGH_ANGLE_DEG;
        else
            servo_target_deg = DART_SERVO_LOW_ANGLE_DEG;
    }
    servo_stick_direction = direction;
}

#endif

void DartCmdInit(void)
{
#if DART_REMOTE_CONTROL_MODE
    yaw_vision_mode = 0;
    yaw_dial_armed = 0;
#endif
    servo_target_deg = DART_SERVO_INITIAL_ANGLE_DEG;
    servo_stick_direction = 0;
    memset(&dart_cmd, 0, sizeof(dart_cmd));
#if !DART_REMOTE_CONTROL_MODE
    auto_armed = 0;
    auto_cycle_id = 0;
#endif
    RemoteControlInit(&huart3);
    dart_cmd_pub = PubRegister(DART_LAUNCH_CMD_TOPIC, sizeof(DartLaunch_Ctrl_Cmd_s));
}

void DartCmdReturnHome(DartLaunch_Ctrl_Cmd_s *cmd)
{
    cmd->enable = DART_LAUNCH_ENABLED;
    cmd->motion_mode = DART_RETURN_HOME;
    cmd->motor_12_target_angle_deg = 0.0f;
    cmd->motor_3_target_angle_deg = 0.0f;
    cmd->motor_12_speed_limit_dps = DART_MOTOR_12_RETURN_SPEED_DPS;
    cmd->motor_3_speed_limit_dps = DART_MOTOR_3_RETURN_SPEED_DPS;
    cmd->motor_12_speed = 0.0f;
    cmd->motor_3_step_input = 0;
    cmd->servo_enable = 0;
    cmd->yaw_target_deg = 0.0f;
    cmd->yaw_rate_dps = 0.0f;
    cmd->yaw_vision = 0;
    cmd->issued_ms = HAL_GetTick();
}

void DartCmdTask(void)
{
    uint8_t online = RemoteControlGetSnapshot(&remote_snapshot);
    memset(&dart_cmd, 0, sizeof(dart_cmd));
    dart_cmd.issued_ms = HAL_GetTick();
    dart_cmd.servo_angle_deg = servo_target_deg;
#if DART_REMOTE_CONTROL_MODE
    dart_cmd.motion_mode = DART_REMOTE_SPEED;
    if (online && switch_is_up(remote_snapshot.rc.switch_right))
    {
        dart_cmd.enable = DART_LAUNCH_ENABLED;
        dart_cmd.motor_12_speed = DartMotorStickSpeed(remote_snapshot.rc.rocker_r1, DART_REMOTE_SPEED_SCALE);
        dart_cmd.motor_3_step_input = remote_snapshot.rc.rocker_l_;
        dart_cmd.yaw_rate_dps = -DartMotorStickSpeed(remote_snapshot.rc.rocker_r_,
                               DART_YAW_MAX_RATE_DPS / DART_MOTOR_REMOTE_FULL_SCALE);
        int16_t dial = remote_snapshot.rc.dial;
        if (dial >= -DART_VISION_DIAL_CENTER && dial <= DART_VISION_DIAL_CENTER)
            yaw_dial_armed = 1;
        else if (yaw_dial_armed && (dial >= DART_VISION_DIAL_TRIGGER || dial <= -DART_VISION_DIAL_TRIGGER))
        {
            yaw_vision_mode = dial > 0;
            yaw_dial_armed = 0;
        }
        // 摇杆接管优先于同一帧中的拨轮切换，必须回中拨轮后再主动进入视觉。
        if (dart_cmd.yaw_rate_dps != 0.0f)
        {
            yaw_vision_mode = 0;
            yaw_dial_armed = 0;
        }
        dart_cmd.yaw_vision = yaw_vision_mode;
        // 左三档开关上：允许左摇杆上下选两个端点；中：保持；下：关闭 PWM。
        if (switch_is_up(remote_snapshot.rc.switch_left))
        {
            DartServoApplyStickStep(remote_snapshot.rc.rocker_l1);
            dart_cmd.servo_angle_deg = servo_target_deg;
            dart_cmd.servo_enable = 1;
        }
        else if (switch_is_mid(remote_snapshot.rc.switch_left))
        {
            servo_stick_direction = 0;
            dart_cmd.servo_enable = 1;
        }
        else
            servo_stick_direction = 0;
    }
    else
    {
        servo_stick_direction = 0;
        yaw_vision_mode = 0;
        yaw_dial_armed = 0;
    }
#else
    dart_cmd.motion_mode = DART_AUTO_SEQUENCE;
    // 上电或失联后，必须先看到中/下档，再拨上档。周期号跨消息保持，避免丢启动沿。
    if (!online)
        auto_armed = 0;
    else if (switch_is_mid(remote_snapshot.rc.switch_right) ||
             switch_is_down(remote_snapshot.rc.switch_right))
        auto_armed = 1;
    else if (switch_is_up(remote_snapshot.rc.switch_right))
    {
        if (auto_armed)
        {
            if (++auto_cycle_id == 0) ++auto_cycle_id;
            auto_armed = 0;
        }
        dart_cmd.enable = DART_LAUNCH_ENABLED;
    }
    dart_cmd.auto_cycle_id = auto_cycle_id;
#endif
    PubPushMessage(dart_cmd_pub, &dart_cmd);
}
