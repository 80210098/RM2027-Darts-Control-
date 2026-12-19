#include "dart_cmd.h"

#include "message_center.h"
#include "remote_control.h"
#include "robot_def.h"
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
#include "bt_rc.h"
#endif
#include "dart_auto.h"
#include <string.h>
#include <stdlib.h>

static Publisher_t *dart_cmd_pub;
static RC_ctrl_t remote_snapshot;
static uint32_t control_session;
static volatile uint32_t enable_epoch;
static uint8_t stick_centered;
volatile uint32_t dart_last_input_ms;
#if !DART_REMOTE_CONTROL_MODE
static uint8_t auto_armed;
static uint8_t auto_running;
static uint32_t auto_cycle_id;
static uint32_t auto_release_id;
#endif
static DartLaunch_Ctrl_Cmd_s dart_cmd;
#if DART_REMOTE_CONTROL_MODE
static uint16_t servo_target_deg = DART_SERVO_INITIAL_ANGLE_DEG;
static uint8_t manual_armed;
static uint8_t manual_enabled;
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

static uint8_t SticksCentered(void)
{
    return abs(remote_snapshot.rc.rocker_r1) <= DART_MOTOR_REMOTE_DEADBAND &&
           abs(remote_snapshot.rc.rocker_r_) <= DART_MOTOR_REMOTE_DEADBAND &&
           abs(remote_snapshot.rc.rocker_l_) <= DART_MOTOR_3_STEP_CENTER &&
           abs(remote_snapshot.rc.rocker_l1) <= DART_SERVO_REMOTE_DEADBAND &&
           abs(remote_snapshot.rc.dial) <= DART_FEED_DIAL_DEADBAND;
}

static uint8_t ManualEnabled(uint8_t online)
{
    if (!online || switch_is_down(remote_snapshot.rc.switch_right)) {
        manual_enabled = 0;
        manual_armed = online && SticksCentered();
        servo_target_deg = DART_SERVO_INITIAL_ANGLE_DEG;
        return 0;
    }
    if (!switch_is_up(remote_snapshot.rc.switch_right) && !switch_is_mid(remote_snapshot.rc.switch_right)) {
        manual_enabled = manual_armed = 0;
        return 0;
    }
    if (!manual_enabled) {
        manual_enabled = manual_armed && SticksCentered();
        manual_armed = 0;
    }
    return manual_enabled;
}
#endif

// 拨杆切档、掉线、提前拨住均不能代替一次真实的回中。
static int8_t ServoStickEdge(int16_t input)
{
    if (abs(input) <= DART_SERVO_REMOTE_DEADBAND) {
        stick_centered = 1;
        return 0;
    }
    if (!stick_centered) return 0;
    stick_centered = 0;
    return input > 0 ? 1 : -1;
}

void DartCmdInit(void)
{
    control_session = 0;
    enable_epoch = 0;
    stick_centered = 0;
    dart_last_input_ms = 0;
#if DART_REMOTE_CONTROL_MODE
    feed_raised = 1;
    servo_target_deg = DART_SERVO_INITIAL_ANGLE_DEG;
    manual_enabled = manual_armed = 0;
#endif
    memset(&dart_cmd, 0, sizeof(dart_cmd));
#if !DART_REMOTE_CONTROL_MODE
    auto_armed = 0;
    auto_running = 0;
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

uint32_t DartCmdEnableEpoch(void)
{
    return enable_epoch;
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
    cmd->switch_down = 0;
    cmd->enable_epoch = enable_epoch;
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
    Dart_Launch_State_e previous_enable = dart_cmd.enable;
    uint8_t previous_down = dart_cmd.switch_down;
    memset(&dart_cmd, 0, sizeof(dart_cmd));
    dart_cmd.issued_ms = HAL_GetTick();
    if (online) {
        dart_last_input_ms = remote_snapshot.received_ms;
        dart_cmd.switch_down = switch_is_down(remote_snapshot.rc.switch_right);
        if (control_session != remote_snapshot.session_id) {
            control_session = remote_snapshot.session_id;
            stick_centered = 0;
#if DART_REMOTE_CONTROL_MODE
            manual_enabled = manual_armed = 0;
#else
            auto_armed = auto_running = 0;
#endif
        }
    }
#if DART_REMOTE_CONTROL_MODE
    dart_cmd.motion_mode = DART_REMOTE_SPEED;
    if (ManualEnabled(online))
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
        if (switch_is_up(remote_snapshot.rc.switch_left)) {
            int8_t edge = ServoStickEdge(remote_snapshot.rc.rocker_l1);
            if (edge > 0) servo_target_deg = DART_SERVO_FIRE_ANGLE_DEG;
            if (edge < 0) servo_target_deg = DART_SERVO_READY_ANGLE_DEG;
        } else {
            stick_centered = 0;
        }
        dart_cmd.servo_enable = switch_is_up(remote_snapshot.rc.switch_left) ||
                                switch_is_mid(remote_snapshot.rc.switch_left);
        dart_cmd.servo_angle_deg = servo_target_deg;
    } else {
        stick_centered = 0;
    }
#else
    dart_cmd.motion_mode = DART_AUTO_SEQUENCE;
    // 上电或失联后，必须先看到中/下档，再拨上档。周期号跨消息保持，避免丢启动沿。
    if (!online)
        auto_armed = auto_running = 0;
    else if (switch_is_mid(remote_snapshot.rc.switch_right) ||
             switch_is_down(remote_snapshot.rc.switch_right)) {
        auto_armed = 1;
        auto_running = 0;
    }
    else if (switch_is_up(remote_snapshot.rc.switch_right))
    {
        if (auto_armed)
        {
            if (++auto_cycle_id == 0) ++auto_cycle_id;
            auto_armed = 0;
            auto_running = 1;
        }
        if (auto_running) dart_cmd.enable = DART_LAUNCH_ENABLED;
    }
    if (dart_cmd.enable && dart_auto.state == DART_AUTO_WAIT_RELEASE &&
        switch_is_up(remote_snapshot.rc.switch_left)) {
        if (ServoStickEdge(remote_snapshot.rc.rocker_l1) > 0) ++auto_release_id;
    } else {
        stick_centered = 0;
    }
    dart_cmd.auto_cycle_id = auto_cycle_id;
    dart_cmd.auto_release_id = auto_release_id;
#endif
    if (previous_enable != dart_cmd.enable || previous_down != dart_cmd.switch_down)
        ++enable_epoch;
    dart_cmd.enable_epoch = enable_epoch;
    PubPushMessage(dart_cmd_pub, &dart_cmd);
}
