#include "dart_cmd.h"

#include "message_center.h"
#include "remote_control.h"
#include "robot_def.h"
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
#include "bt_rc.h"
#include "dart_auto.h"
#endif
#include <string.h>

static Publisher_t *dart_cmd_pub;
static RC_ctrl_t remote_snapshot;
#if !DART_REMOTE_CONTROL_MODE
static uint8_t auto_armed;
static uint32_t auto_cycle_id;
static uint32_t auto_release_id;
#endif
static DartLaunch_Ctrl_Cmd_s dart_cmd;
static uint16_t servo_target_deg = DART_SERVO_INITIAL_ANGLE_DEG;
static int8_t servo_stick_direction;
#if DART_REMOTE_CONTROL_MODE
static uint8_t feed_raised = 1;
#endif

#if DART_FEED_DIAL_DEADBAND < 0 || DART_FEED_DIAL_DEADBAND >= DART_MOTOR_REMOTE_FULL_SCALE
#error "Invalid feed dial deadband"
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

static void DartServoApplyStickStep(int16_t input)
{
    int8_t direction = 0;
    if (input > DART_SERVO_REMOTE_DEADBAND)
        direction = 1;
    else if (input < -DART_SERVO_REMOTE_DEADBAND)
        direction = -1;

    // 每次从死区进入一个方向只切换一次；回中后才能触发下一次切换。
    // 正向（向上 / 蓝牙按 2）选释放端点，负向（向下）选扣住端点。
    if (direction != 0 && direction != servo_stick_direction)
    {
        if (direction > 0)
            servo_target_deg = DART_SERVO_FIRE_ANGLE_DEG;
        else
            servo_target_deg = DART_SERVO_READY_ANGLE_DEG;
    }
    servo_stick_direction = direction;
}

void DartCmdInit(void)
{
    servo_target_deg = DART_SERVO_INITIAL_ANGLE_DEG;
    servo_stick_direction = 0;
#if DART_REMOTE_CONTROL_MODE
    feed_raised = 1;
#endif
    memset(&dart_cmd, 0, sizeof(dart_cmd));
#if !DART_REMOTE_CONTROL_MODE
    auto_armed = 0;
    auto_cycle_id = 0;
    auto_release_id = 0;
#endif
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
    BtRcInit(&DART_BT_UART_HANDLE);
#else
    RemoteControlInit(&huart3);
#endif
    dart_cmd_pub = PubRegister(DART_LAUNCH_CMD_TOPIC, sizeof(DartLaunch_Ctrl_Cmd_s));
}

uint8_t DartControlSourceIsOnline(void)
{
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
    return BtRcIsOnline();
#else
    return RemoteControlIsOnline();
#endif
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
    cmd->feed_enable = 0;
    cmd->yaw_target_deg = 0.0f;
    cmd->yaw_rate_dps = 0.0f;
    cmd->yaw_vision = 0;
    cmd->issued_ms = HAL_GetTick();
}

void DartCmdTask(void)
{
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
    BtRcSetAutoStatus((uint8_t)dart_auto.state, (uint8_t)dart_auto.fault,
                      (uint8_t)dart_auto.completed_cycles);
    BtRcPoll(HAL_GetTick());
    uint8_t online = BtRcGetSnapshot(&remote_snapshot);
#else
    uint8_t online = RemoteControlGetSnapshot(&remote_snapshot);
#endif
    memset(&dart_cmd, 0, sizeof(dart_cmd));
    dart_cmd.issued_ms = HAL_GetTick();
    dart_cmd.servo_angle_deg = servo_target_deg;
#if DART_REMOTE_CONTROL_MODE
    dart_cmd.motion_mode = DART_REMOTE_SPEED;
    if (online && (switch_is_up(remote_snapshot.rc.switch_right) ||
                   switch_is_mid(remote_snapshot.rc.switch_right)))
    {
        dart_cmd.enable = DART_LAUNCH_ENABLED;
        dart_cmd.motor_12_speed = DartMotorStickSpeed(remote_snapshot.rc.rocker_r1, DART_REMOTE_SPEED_SCALE);
        dart_cmd.motor_3_step_input = remote_snapshot.rc.rocker_l_;
        if (remote_snapshot.rc.dial > DART_FEED_DIAL_DEADBAND)
            feed_raised = 1;
        else if (remote_snapshot.rc.dial < -DART_FEED_DIAL_DEADBAND)
            feed_raised = 0;
        dart_cmd.feed_enable = 1;
        dart_cmd.feed_raised = feed_raised;
        dart_cmd.feed_angle_deg[0] = feed_raised ? DART_FEED_SERVO_1_UP_ANGLE_DEG :
                                                 DART_FEED_SERVO_1_DOWN_ANGLE_DEG;
        dart_cmd.feed_angle_deg[1] = feed_raised ? DART_FEED_SERVO_2_UP_ANGLE_DEG :
                                                 DART_FEED_SERVO_2_DOWN_ANGLE_DEG;
        dart_cmd.feed_angle_deg[2] = feed_raised ? DART_FEED_SERVO_3_RELEASE_ANGLE_DEG :
                                                 DART_FEED_SERVO_3_LOCK_ANGLE_DEG;
        // 右上档固定使用 USB 上位机目标，右中档固定使用遥控器。
        // 摇杆/侧拨轮不再改变控制源；下档或失联由清零命令禁能。
        dart_cmd.yaw_vision = switch_is_up(remote_snapshot.rc.switch_right);
        if (!dart_cmd.yaw_vision)
            dart_cmd.yaw_rate_dps = -DartMotorStickSpeed(remote_snapshot.rc.rocker_r_,
                                   DART_YAW_MAX_RATE_DPS / DART_MOTOR_REMOTE_FULL_SCALE);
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
    // 与手动模式复用左拨杆/左摇杆的端点切换判定，传递事件编号而非短脉冲。
    // 自动执行层只在回程到位后的等待阶段接收新事件。
    if (dart_cmd.enable && switch_is_up(remote_snapshot.rc.switch_left))
    {
        int8_t previous_direction = servo_stick_direction;
        DartServoApplyStickStep(remote_snapshot.rc.rocker_l1);
        if (servo_stick_direction != 0 && servo_stick_direction != previous_direction &&
            servo_target_deg == DART_SERVO_FIRE_ANGLE_DEG)
            ++auto_release_id;
    }
    else
        servo_stick_direction = 0;
    dart_cmd.auto_cycle_id = auto_cycle_id;
    dart_cmd.auto_release_id = auto_release_id;
#endif
    PubPushMessage(dart_cmd_pub, &dart_cmd);
}
