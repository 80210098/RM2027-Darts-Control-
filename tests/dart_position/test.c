#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "robot_def.h"
#include "tim.h"
#include "dji_motor.h"
#include "dart_cmd.h"
#include "dart_launch.h"
#include "dart_diagnostics.h"
#include "dart_auto.h"
#include "dart_yaw.h"
#include "dart_vision.h"
#include "remote_control.h"
#include "message_center.h"

CAN_HandleTypeDef hcan1, hcan2;
int huart3;
static RC_ctrl_t remote[2];
static uint8_t online, pending, servo_on;
TIM_HandleTypeDef htim1;
static uint8_t fail_servo_start, fail_tx;
static int reconnect_at_mailbox = -1;
static unsigned ServoDegrees(void)
{
    const unsigned span = DART_SERVO_PULSE_MAX_US - DART_SERVO_PULSE_MIN_US;
    return ((htim1.pulse - DART_SERVO_PULSE_MIN_US) * DART_SERVO_MAX_ANGLE_DEG + span / 2) / span;
}
static uint8_t feed_on, fail_feed_start;
static uint16_t feed_angle[3];
static uint32_t now_ms;
static CANInstance can[4];
static unsigned can_count;
static int16_t sent[4];
static float raw_angle[4], raw_speed[4];
static DartLaunch_Ctrl_Cmd_s command;
static Publisher_t publisher;
static Subscriber_t subscriber;
static int inject_after_last_command = -1;
static int cancel_before_pwm;
static int inject_during_pid = -1;
static int interrupt_publish, interrupt_pid, publish_next_tick;
static DJIMotorInstance *motor(unsigned i);
static void encoder(unsigned i, unsigned ecd);
static void feedback(void);
uint32_t HAL_GetTick(void) { return now_ms; }
float DWT_GetDeltaT(uint32_t *count)
{
    if (interrupt_pid && count == &motor(0)->motor_controller.speed_PID.DWT_CNT) {
        // 在两台速度环计算之间发布下一拍超前的双机目标。
        interrupt_pid = 0;
        raw_angle[0] -= 200;
        raw_angle[1] += 200;
        ++now_ms;
        feedback();
        command.issued_ms = now_ms;
        pending = 1;
        DartLaunchTask();
    }
    if (inject_during_pid >= 0 &&
        count == &motor(inject_during_pid)->motor_controller.speed_PID.DWT_CNT) {
        unsigned axis = (unsigned)inject_during_pid;
        inject_during_pid = -1;
        motor(axis)->last_feedback_ms = now_ms - DJI_FEEDBACK_TIMEOUT_MS - 1u;
        encoder(axis, 0);
    }
    ++*count; return 0.001f;
}
void TestRestoreIRQ(uint32_t state)
{
    (void)state;
    if (cancel_before_pwm && motor(2)->last_command_ms == now_ms) {
        cancel_before_pwm = 0;
        remote[0].rc.switch_right = 2;
        DartCmdTask();
    }
    if (interrupt_publish && motor(0)->last_command_ms == now_ms) {
        interrupt_publish = 0;
        assert(motor(1)->last_command_ms == now_ms);
        DJIMotorControl();
        assert(motor(0)->motor_controller.speed_PID.Ref < -12000);
        assert(motor(1)->motor_controller.speed_PID.Ref > 12000);
    }
    // Model a feedback ISR after all three motor targets were applied, before PWM.
    if (inject_after_last_command >= 0 && motor(2)->last_command_ms == now_ms) {
        unsigned axis = (unsigned)inject_after_last_command;
        inject_after_last_command = -1;
        motor(axis)->last_feedback_ms = now_ms - DJI_FEEDBACK_TIMEOUT_MS - 1u;
        encoder(axis, 0);
    }
}
RC_ctrl_t *RemoteControlInit(void *uart) { (void)uart; return remote; }
uint8_t RemoteControlIsOnline(void) { return online; }
uint8_t RemoteControlGetSnapshot(RC_ctrl_t *snapshot)
{ *snapshot = online ? remote[0] : (RC_ctrl_t){0}; return online; }
Publisher_t *PubRegister(char *name, uint8_t size)
{ (void)name; assert(size == sizeof(command)); return &publisher; }
Subscriber_t *SubRegister(char *name, uint8_t size)
{ (void)name; assert(size == sizeof(command)); return &subscriber; }
uint8_t PubPushMessage(Publisher_t *pub, void *data)
{ (void)pub; memcpy(&command, data, sizeof(command)); pending = 1; return 1; }
uint8_t SubGetMessage(Subscriber_t *sub, void *data)
{
    (void)sub;
    if (!pending) return 0;
    if (publish_next_tick) {
        // 高优先级 CMD 在执行任务取消息之前跨 tick 发布了新命令。
        publish_next_tick = 0;
        command.issued_ms = ++now_ms;
    }
    memcpy(data, &command, sizeof(command));
    pending = 0;
    return 1;
}
int HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(timer == &htim1 && channel == TIM_CHANNEL_1);
    servo_on = !fail_servo_start;
    return fail_servo_start;
}
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{
    assert(timer == &htim1 && channel == TIM_CHANNEL_1);
    servo_on = 0;
    return HAL_OK;
}
void DartFeedInit(void) { feed_on = 0; }
uint8_t DartFeedUpdate(uint8_t enable, uint16_t angle_1, uint16_t angle_2, uint16_t angle_3)
{
    feed_on = enable && !fail_feed_start && angle_1 <= DART_FEED_SERVO_1_MAX_ANGLE_DEG &&
                                           angle_2 <= DART_FEED_SERVO_2_MAX_ANGLE_DEG &&
                                           angle_3 <= DART_FEED_SERVO_3_MAX_ANGLE_DEG;
    feed_angle[0] = angle_1; feed_angle[1] = angle_2; feed_angle[2] = angle_3;
    return !enable || feed_on;
}
// Deliberately always tripped: measurement must have no influence on the new control path.
uint8_t DartTensionLimitReached(void) { return 1; }
DaemonInstance *DaemonRegister(Daemon_Init_Config_s *config)
{
    DaemonInstance *d = calloc(1, sizeof(*d));
    d->reload_count = config->reload_count; d->temp_count = config->reload_count;
    return d;
}
void DaemonReload(DaemonInstance *d) { d->temp_count = d->reload_count; }
uint8_t DaemonIsOnline(DaemonInstance *d) { return d->temp_count > 0; }
CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    assert(can_count < 4);
    CANInstance *c = &can[can_count++];
    c->id = config->id; c->can_handle = config->can_handle;
    c->rx_id = config->rx_id; c->can_module_callback = config->can_module_callback;
    return c;
}
uint8_t CANTransmitChecked(CANInstance *c, float timeout, void (*check)(CANInstance *))
{
    if (fail_tx) return 0;
    if (reconnect_at_mailbox >= 0) {
        unsigned axis = (unsigned)reconnect_at_mailbox;
        reconnect_at_mailbox = -1;
        motor(axis)->last_feedback_ms = now_ms - DJI_FEEDBACK_TIMEOUT_MS - 1u;
        encoder(axis, 0);
    }
    check(c);
    (void)timeout; assert(c->txconf.StdId == 0x200);
    for (unsigned i = 0; i < 4; ++i)
        sent[i] = (int16_t)(((uint16_t)c->tx_buff[2*i] << 8) | c->tx_buff[2*i+1]);
    return 1;
}
static DJIMotorInstance *motor(unsigned i) { return can[i].id; }
static void encoder(unsigned i, unsigned ecd)
{
    can[i].rx_len = 8;
    can[i].rx_buff[0] = ecd >> 8; can[i].rx_buff[1] = ecd & 255;
    can[i].can_module_callback(&can[i]);
}
static void feedback(void)
{
    for (unsigned i = 0; i < 4; ++i) {
        float a = fmodf(raw_angle[i], 360.0f); if (a < 0) a += 360.0f;
        encoder(i, (unsigned)(a / 360.0f * 8192.0f));
        // Plant stand-in supplies exact multi-turn state; wrap decoding is tested separately.
        motor(i)->measure.total_angle = raw_angle[i];
        motor(i)->measure.speed_aps = raw_speed[i];
    }
}
static void run(void) { DartLaunchTask(); DJIMotorControl(); DartDiagnosticsSample(); }
static void tick_rc(void) { ++now_ms; feedback(); DartCmdTask(); run(); }
static void tick_direct(void)
{
    ++now_ms;
    feedback();
    command.issued_ms = now_ms;
    command.enable_epoch = DartCmdEnableEpoch();
    pending = 1;
    run();
}
static void zero_output(void)
{ for (unsigned i = 0; i < 4; ++i) assert(sent[i] == 0); assert(!servo_on && !feed_on); }
static void follow_targets(void)
{
    for (unsigned i = 0; i < 4; ++i)
        if (motor(i)->stop_flag == MOTOR_ENABLED && motor(i)->motor_settings.outer_loop_type == ANGLE_LOOP)
            raw_angle[i] += (motor(i)->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                ? -1.0f : 1.0f) * (motor(i)->motor_controller.pid_ref -
                    *motor(i)->motor_controller.other_angle_feedback_ptr);
}
static void test_encoder(void)
{
    encoder(0, 7000); assert(motor(0)->measure.total_round == 0);
    encoder(0, 8000); encoder(0, 500); assert(motor(0)->measure.total_round == 1);
    encoder(0, 8000); assert(motor(0)->measure.total_round == 0);
    can[0].rx_len = 3; can[0].can_module_callback(&can[0]);
    assert(motor(0)->measure.ecd == 8000);
    encoder(0, 0); motor(0)->measure.total_round = 0;
}
static void direct_remote(void)
{
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,
        .motion_mode=DART_REMOTE_SPEED, .motor_12_speed=500, .motor_3_step_input=0,
        .servo_enable=1, .servo_angle_deg=DART_SERVO_HIGH_ANGLE_DEG};
    tick_direct(); // center arms motor 3 after enabling or a prior step
    command.motor_3_step_input = -DART_MOTOR_REMOTE_FULL_SCALE;
}
#if DART_CONTROL_MODE == 0
static void arm_manual(void)
{
    memset(&remote[0].rc, 0, sizeof(remote[0].rc));
    remote[0].rc.switch_right = 2;
    remote[0].rc.switch_left = 1;
    tick_rc(); zero_output();
    remote[0].rc.switch_right = 3;
    tick_rc(); assert(command.enable);
}
static void test_vision_yaw(void)
{
    online = 1;memset(&remote[0], 0, sizeof(remote[0]));DartVisionInit();
    arm_manual();
    assert(command.enable && !command.yaw_vision);
    float target = dart_yaw.estimated_angle_deg + .07f;
    uint8_t bytes[DV_YAW_SIZE];DVEncodeYaw(target, bytes);
    DartVisionReceive(bytes,sizeof(bytes));tick_rc();assert(!dart_vision.accepted);
    // Enter upper position directly: no dial arming; stale manual packets are flushed.
    DartVisionReceive(bytes,sizeof(bytes));remote[0].rc.switch_right=1;tick_rc();
    assert(command.yaw_vision && dart_vision.selected && !dart_vision.accepted);
    DartVisionReceive(bytes,sizeof(bytes));tick_rc();
    assert(dart_vision.accepted==1 && fabsf(dart_yaw.target_angle_deg-target)<.001f);
    for(unsigned i=0;i<100;++i){follow_targets();DartVisionReceive(bytes,sizeof(bytes));tick_rc();}
    assert(fabsf(dart_yaw.target_angle_deg-target)<.001f);
    // Joystick and dial cannot steal the upper-position host mode.
    remote[0].rc.rocker_r_=100;
    for(int dial=-660;dial<=660;dial+=660){remote[0].rc.dial=dial;tick_rc();
        assert(command.yaw_vision && command.yaw_rate_dps==0 && dart_vision.selected);}
    // Fresh targets are required after switching back from middle manual mode.
    remote[0].rc.switch_right=3;DartVisionReceive(bytes,sizeof(bytes));tick_rc();
    assert(!command.yaw_vision && !dart_vision.selected && command.yaw_rate_dps<0);
    uint32_t accepted=dart_vision.accepted;
    DartVisionReceive(bytes,sizeof(bytes));tick_rc();assert(dart_vision.accepted==accepted);
    remote[0].rc.rocker_r_=0;remote[0].rc.switch_right=1;tick_rc();
    assert(command.yaw_vision && !dart_vision.link_online);
    // Lower, illegal switch values and remote offline stop all actuators.
    remote[0].rc.switch_right=2;tick_rc();zero_output();assert(!command.yaw_vision);
    remote[0].rc.switch_right=0;tick_rc();zero_output();
    remote[0].rc.switch_right=1;tick_rc();zero_output();
    arm_manual();
    remote[0].rc.switch_right=1;tick_rc();assert(command.yaw_vision);
    online=0;tick_rc();zero_output();assert(!command.yaw_vision);
    online=1;tick_rc();zero_output();
    arm_manual(); remote[0].rc.switch_right=1; tick_rc();
    assert(command.yaw_vision && !dart_vision.link_online);
    DartVisionReceive(bytes,sizeof(bytes));tick_rc();assert(dart_vision.link_online);
    // Keep encoder feedback alive across the host timeout: hold measured angle.
    for(unsigned i=0;i<DART_VISION_LINK_TIMEOUT_MS+1;++i)tick_rc();
    assert(!dart_vision.link_online && fabsf(dart_yaw.target_angle_deg-dart_yaw.estimated_angle_deg)<.001f);
    remote[0].rc.switch_right=2;tick_rc();zero_output();
    puts("PASS visual absolute yaw: upper host, middle remote, lower stop, no dial/stick override, fresh target on entry, timeout, RC loss");
}
static void test_mode(void)
{
    remote[0].rc.switch_right = 3; remote[0].rc.switch_left = 1;
    remote[0].rc.rocker_r1 = 100; remote[0].rc.rocker_l_ = -20;
    DartCmdTask(); run(); zero_output();
    online = 1; DartCmdTask(); run(); // motors without feedback stay stopped
    assert(sent[1] == 0 && sent[2] == 0 && sent[3] == 0);
    tick_rc(); zero_output();
    arm_manual();
    remote[0].rc.rocker_r1 = 100; tick_rc();
    online = 0; tick_rc(); zero_output();
    online = 1; tick_rc(); zero_output();
    remote[0].rc.switch_right = 2; tick_rc();
    remote[0].rc.switch_right = 3; tick_rc(); zero_output();
    arm_manual();
    remote[0].rc.rocker_r1 = 100; remote[0].rc.rocker_l_ = -20; tick_rc();
    assert(sent[0] == -(int)(100 * DART_REMOTE_SPEED_SCALE * 8));
    assert(sent[1] == -sent[0] && sent[2] == 0);
    assert(command.motor_12_speed == 100 * DART_REMOTE_SPEED_SCALE);
    assert(command.motor_3_step_input == -20);
    assert(motor(2)->motor_settings.outer_loop_type == ANGLE_LOOP);
    assert(dart_launch_state.motor_3_step_armed);
    remote[0].rc.rocker_l_ = -660; tick_rc();
    assert(sent[2] < 0 && fabsf(dart_launch_state.motor_3_target_mm + DART_MOTOR_3_STEP_MM) < 1e-5f);
    float first_target = motor(2)->motor_controller.pid_ref;
    uint32_t count = dart_launch_state.motor_3_step_count;
    for (unsigned i = 0; i < 50; ++i) tick_rc();
    assert(dart_launch_state.motor_3_step_count == count);
    assert(motor(2)->motor_controller.pid_ref == first_target);
    // Reversing across center without a sampled centered command cannot add a step.
    remote[0].rc.rocker_l_ = 660; tick_rc();
    assert(motor(2)->motor_controller.pid_ref == first_target);
    remote[0].rc.rocker_l_ = 0; tick_rc();
    remote[0].rc.rocker_l_ = 660; tick_rc();
    assert(fabsf(dart_launch_state.motor_3_target_mm) < 1e-5f);
    assert(dart_launch_state.motor_3_step_count == count + 1);
    remote[0].rc.rocker_l1 = -330; tick_rc();
    assert(servo_on && ServoDegrees() == DART_SERVO_READY_ANGLE_DEG);
    remote[0].rc.rocker_l1 = 330; tick_rc();
    assert(ServoDegrees() == DART_SERVO_READY_ANGLE_DEG);
    remote[0].rc.rocker_l1 = 0; tick_rc();
    remote[0].rc.rocker_l1 = 330; tick_rc();
    assert(servo_on && ServoDegrees() == DART_SERVO_FIRE_ANGLE_DEG);
    remote[0].rc.dial = -660; tick_rc();
    assert(feed_on && feed_angle[0] == DART_FEED_SERVO_1_DOWN_ANGLE_DEG &&
                      feed_angle[1] == DART_FEED_SERVO_2_DOWN_ANGLE_DEG);
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    remote[0].rc.dial = 0; tick_rc();
    assert(feed_on && feed_angle[0] == DART_FEED_SERVO_1_DOWN_ANGLE_DEG);
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG); // 回中仍保持扣紧
    remote[0].rc.dial = 660; tick_rc();
    assert(feed_on && feed_angle[0] == DART_FEED_SERVO_1_UP_ANGLE_DEG &&
                      feed_angle[1] == DART_FEED_SERVO_2_UP_ANGLE_DEG);
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG); // 开始上升仍扣紧
    remote[0].rc.dial = 0; remote[0].rc.switch_left = 2; tick_rc();
    assert(feed_on && !servo_on); // 平台拨轮独立于发射舵机左拨杆
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG); // 回中继续计时
    for (unsigned i = 0; i < DART_FEED_UP_WAIT_MS - 2; ++i) {
        tick_rc();
        assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    }
    tick_rc();
    assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    tick_rc();
    assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG); // 到顶后保持释放
    // 执行任务偶尔延迟，但命令仍新鲜：已释放后不能重新扣紧。
    for (unsigned gap = 0; gap < 3; ++gap) {
        for (unsigned i = 0; i <= DART_COMMAND_TIMEOUT_MS; ++i) { ++now_ms; feedback(); }
        tick_rc();
        assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
        for (unsigned i = 0; i <= DART_FEED_UP_WAIT_MS; ++i) {
            tick_rc();
            assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
        }
    }
    // 上升途中反向下降取消释放计时；再次上升必须等完整时间。
    remote[0].rc.dial = -660; tick_rc();
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    remote[0].rc.dial = 660; tick_rc();
    for (unsigned i = 0; i < DART_FEED_UP_WAIT_MS / 2; ++i) tick_rc();
    remote[0].rc.dial = -660; tick_rc();
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    remote[0].rc.dial = 660; tick_rc();
    for (unsigned i = 0; i < DART_FEED_UP_WAIT_MS - 1; ++i) {
        tick_rc(); assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    }
    tick_rc(); assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    // 禁能后重新使能，即使上升目标未变也重新等待。
    arm_manual();
    assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    for (unsigned i = 0; i < DART_FEED_UP_WAIT_MS - 1; ++i) {
        tick_rc(); assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    }
    tick_rc(); assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    remote[0].rc.dial = 0;
    remote[0].rc.switch_left = 1;
    remote[0].rc.rocker_r1 = -100; tick_rc();
    assert(sent[0] == (int)(100 * DART_REMOTE_SPEED_SCALE * 8) && sent[1] == -sent[0]);
    remote[0].rc.rocker_r_ = 660;
    for (unsigned i = 0; i < 100; ++i) { follow_targets(); tick_rc(); }
    assert(command.yaw_rate_dps == -DART_YAW_MAX_RATE_DPS && sent[3] < 0);
    remote[0].rc.rocker_r_ = 0; tick_rc(); float held = dart_yaw.target_angle_deg;
    for (unsigned i = 0; i < 100; ++i) { follow_targets(); tick_rc(); }
    assert(fabsf(dart_yaw.target_angle_deg - held) < 1e-6f);
    remote[0].rc.rocker_r_ = -660;
    for (unsigned i = 0; i < 200; ++i) { follow_targets(); tick_rc(); }
    assert(command.yaw_rate_dps == DART_YAW_MAX_RATE_DPS && sent[3] > 0);
    assert(dart_yaw.target_angle_deg > held);
    remote[0].rc.rocker_r_ = DART_MOTOR_REMOTE_DEADBAND;
    tick_rc(); held = dart_yaw.target_angle_deg;
    for (unsigned i = 0; i < 100; ++i) { follow_targets(); tick_rc(); }
    assert(command.yaw_rate_dps == 0 && dart_yaw.target_angle_deg == held);
    remote[0].rc.rocker_r1 = 0; remote[0].rc.rocker_l_ = 0;
    raw_speed[0] = 60; raw_speed[1] = -60; raw_speed[2] = 60; tick_rc();
    assert(sent[0] == -480 && sent[1] == 480 && sent[2] == -600);
    memset(raw_speed, 0, sizeof(raw_speed));
    remote[0].rc.switch_right = 1; tick_rc();
    assert(command.enable && command.yaw_vision && servo_on);
    remote[0].rc.switch_right = 2; tick_rc(); zero_output();
    puts("PASS manual: 1/2 speed, motor 3 single displacement per center/deflect, held-stick and reversal rejection, servo endpoints, yaw, braking, stops");
}
#else
static void auto_follow_until(DartAutoState state)
{
    for (unsigned i = 0; i < 25000 && dart_auto.state != state; ++i) {
        follow_targets(); tick_rc(); assert(dart_auto.state != DART_AUTO_FAULT);
    }
    assert(dart_auto.state == state);
}
static void test_mode(void)
{
    online = 1; remote[0].rc.switch_right = 1;
    raw_angle[0] = 1200; raw_angle[1] = -2400;
    raw_angle[2] = 300; raw_angle[3] = 500; // 原始初值非零，验证相对增量和保持轴。
    remote[0].rc.switch_left = 1;
    remote[0].rc.rocker_l1 = 660; // 提前拨住释放，不能在回程结束后自动发射。
    tick_rc(); zero_output(); assert(command.auto_cycle_id == 0);
    assert(DART_SERVO_FIRE_ANGLE_DEG == 30 && DART_SERVO_READY_ANGLE_DEG == 55);
    dart_auto_config.prepare_ms = 5; dart_auto_config.settle_ms = 3;
    dart_auto_config.feed_down_ms = 7; dart_auto_config.feed_up_ms = 8;
    dart_auto_config.cock_ms = 6;
    dart_auto_config.release_ms = 5; dart_auto_config.stage_timeout_ms = 20000;
    dart_auto_config.motor_tolerance_deg = 1;
    // With the shorter test settling time, raise correction allowance to exercise the total cap.
    dart_auto_config.correction_max_speed_dps = 4000;
    remote[0].rc.switch_right = 3; tick_rc(); zero_output();
    remote[0].rc.switch_right = 1; tick_rc();
    assert(command.auto_cycle_id == 1 && dart_auto.state == DART_AUTO_PREPARE);
    assert(servo_on && ServoDegrees() == DART_SERVO_FIRE_ANGLE_DEG);
    assert(feed_on && feed_angle[0] == DART_FEED_SERVO_1_DOWN_ANGLE_DEG &&
                      feed_angle[1] == DART_FEED_SERVO_2_DOWN_ANGLE_DEG);
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    auto_follow_until(DART_AUTO_FEED_UP);
    assert(feed_on && feed_angle[0] == DART_FEED_SERVO_1_UP_ANGLE_DEG &&
                      feed_angle[1] == DART_FEED_SERVO_2_UP_ANGLE_DEG);
    assert(feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    auto_follow_until(DART_AUTO_LOAD);
    assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    assert(sent[0] == 0 && sent[1] == 0 && sent[2] == 0 && sent[3] == 0);
    assert(motor(0)->motor_controller.pid_ref == 0 && motor(1)->motor_controller.pid_ref == 0);
    // Verify actual speed PID input, including reversal and feedforward/correction sum.
    for (unsigned t = 0; t < 700; ++t) {
        follow_targets(); tick_rc();
        assert(dart_auto.state == DART_AUTO_LOAD);
        assert(motor(0)->motor_controller.speed_PID.Ref > 0);
        assert(motor(1)->motor_controller.speed_PID.Ref < 0);
        assert(fabsf(motor(0)->motor_controller.speed_PID.Ref) <= DART_AUTO_MOTOR_12_MAX_SPEED_DPS + .01f);
        assert(fabsf(motor(1)->motor_controller.speed_PID.Ref) <= DART_AUTO_MOTOR_12_MAX_SPEED_DPS + .01f);
        assert(ServoDegrees() == DART_SERVO_FIRE_ANGLE_DEG);
    }
    assert(motor(0)->motor_controller.speed_PID.Ref > 11000);
    // Both axes lag equally during cruise: position correction must share the total speed budget.
    follow_targets();
    raw_angle[0] -= 1000;
    raw_angle[1] += 1000;
    tick_rc();
    assert(dart_auto.state == DART_AUTO_LOAD);
    assert(fabsf(motor(0)->motor_controller.speed_PID.Ref - DART_AUTO_MOTOR_12_MAX_SPEED_DPS) < .01f);
    assert(fabsf(motor(1)->motor_controller.speed_PID.Ref + DART_AUTO_MOTOR_12_MAX_SPEED_DPS) < .01f);
    assert(ServoDegrees() == DART_SERVO_FIRE_ANGLE_DEG);
    auto_follow_until(DART_AUTO_COCK);
    assert(ServoDegrees() == DART_SERVO_READY_ANGLE_DEG);
    assert(raw_angle[0] == 1200 + 52125 && raw_angle[1] == -2400 - 52125);
    assert(raw_angle[2] == 300 && raw_angle[3] == 500);
    auto_follow_until(DART_AUTO_RETURN_HOME);
    assert(motor(0)->motor_controller.pid_ref == -52125 && motor(1)->motor_controller.pid_ref == -52125);
    for (unsigned t = 0; t < 700; ++t) {
        follow_targets(); tick_rc();
        assert(dart_auto.state == DART_AUTO_RETURN_HOME);
        assert(motor(0)->motor_controller.speed_PID.Ref < 0);
        assert(motor(1)->motor_controller.speed_PID.Ref > 0);
        assert(fabsf(motor(0)->motor_controller.speed_PID.Ref) <= DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS + .01f);
        assert(ServoDegrees() == DART_SERVO_READY_ANGLE_DEG);
    }
    // 弹簧在回程把双机拉到轨迹前方 200°：必须立刻撤去前馈并下发反向刹车速度给定。
    follow_targets();
    raw_angle[0] -= 200.0f;
    raw_angle[1] += 200.0f;
    tick_rc();
    assert(dart_auto.state == DART_AUTO_RETURN_HOME);
    assert(motor(0)->motor_controller.speed_PID.Ref > 0);
    assert(motor(1)->motor_controller.speed_PID.Ref < 0);
    auto_follow_until(DART_AUTO_WAIT_RELEASE);
    assert(dart_auto.last_move_ms >= DART_AUTO_MOVE_MS && dart_auto.last_move_ms <= DART_AUTO_MOVE_MS + 2);
    assert(dart_auto.last_return_ms >= DART_AUTO_RETURN_MS && dart_auto.last_return_ms <= DART_AUTO_RETURN_MS + 2);
    for (unsigned i = 0; i < 30; ++i) tick_rc();
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE && !dart_auto.release_started);
    assert(ServoDegrees() == DART_SERVO_READY_ANGLE_DEG && raw_angle[0] == 1200 && raw_angle[1] == -2400);
    // 左中/下档均不接受摇杆释放；必须左上档重新拨出。
    remote[0].rc.switch_left = 3;
    remote[0].rc.rocker_l1 = 0; tick_rc();
    remote[0].rc.rocker_l1 = 660; tick_rc();
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE);
    remote[0].rc.switch_left = 2; tick_rc();
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE);
    remote[0].rc.switch_left = 1; tick_rc();
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE && !dart_auto.release_started);
    remote[0].rc.rocker_l1 = 0; tick_rc();
    remote[0].rc.rocker_l1 = -660; tick_rc();
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE && ServoDegrees() == DART_SERVO_READY_ANGLE_DEG);
    remote[0].rc.rocker_l1 = 0; tick_rc();
    remote[0].rc.rocker_l1 = 660; tick_rc();
    assert(dart_auto.state == DART_AUTO_RELEASE && ServoDegrees() == DART_SERVO_FIRE_ANGLE_DEG);
    auto_follow_until(DART_AUTO_PREPARE);
    assert(dart_auto.completed_cycles == 1 && command.auto_cycle_id == 1);
    auto_follow_until(DART_AUTO_WAIT_RELEASE);
    for (unsigned i = 0; i < 30; ++i) tick_rc();
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE && dart_auto.completed_cycles == 1);
    remote[0].rc.rocker_l1 = 0; tick_rc();
    remote[0].rc.rocker_l1 = 660; tick_rc();
    auto_follow_until(DART_AUTO_PREPARE);
    assert(dart_auto.completed_cycles == 2 && command.auto_cycle_id == 1);
    remote[0].rc.switch_right = 2; tick_rc(); zero_output();
    remote[0].rc.switch_right = 1; tick_rc();
    assert(command.auto_cycle_id == 2 && dart_auto.state == DART_AUTO_PREPARE);
    remote[0].rc.switch_right = 3; tick_rc(); zero_output();
    online = 0; tick_rc(); online = 1; remote[0].rc.switch_right = 1; tick_rc();
    assert(command.auto_cycle_id == 2); zero_output();
    puts("PASS automatic: raw +52125/-52125, cock then home, fresh manual release, repeated cycles, early/held-stick rejection, cancel");
}
#endif
static void reset_reference(void)
{
    memset(raw_angle, 0, sizeof(raw_angle)); memset(raw_speed, 0, sizeof(raw_speed));
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_DISABLED,.motion_mode=DART_REMOTE_SPEED,
                                      .switch_down=1};
    dart_launch_state.zero_request = 1; dart_yaw.zero_request = 1;
    tick_direct(); zero_output(); assert(dart_launch_state.zero_valid_mask == 7 && dart_yaw.zero_valid);
}

#if DART_CONTROL_MODE == 1
static void follow_direct_until(DartAutoState state)
{
    for (unsigned tick = 0; tick < 13000 && dart_auto.state != state; ++tick) {
        follow_targets();
        tick_direct();
        assert(!dart_auto.fault);
    }
    assert(dart_auto.state == state);
}

static void test_return_drive(void)
{
    // 独立进程使用生产 PID、前馈及时间参数，避免下面通用测试的 Ki=0 覆盖。
    online = 1;
    reset_reference();
    command = (DartLaunch_Ctrl_Cmd_s){.enable = DART_LAUNCH_ENABLED,
        .motion_mode = DART_AUTO_SEQUENCE, .auto_cycle_id = 1};
    follow_direct_until(DART_AUTO_COCK);
    for (unsigned i = 0; i < 2; ++i) {
        PIDInstance *speed = &motor(i)->motor_controller.speed_PID;
        assert(speed->Kp == 8 && speed->Ki == 2 && speed->IntegralLimit == 6000);
        speed->Iout = i ? -1600 : 1600;
    }
    tick_direct();
    assert(sent[0] == 1600 && sent[1] == -1600);
    raw_speed[0] = -31;
    tick_direct();
    assert(dart_auto.state == DART_AUTO_COCK && sent[0] > 1600 && sent[1] == -1600);
    raw_speed[0] = 0;
    follow_direct_until(DART_AUTO_RETURN_HOME);
    assert(motor(0)->return_gains_active && motor(1)->return_gains_active);
    assert(sent[0] > 0 && sent[1] < 0);
    publish_next_tick = 1;
    tick_direct();
    assert(dart_launch_state.command_valid && dart_launch_state.command_age_ms == 0);
    assert(dart_auto.state == DART_AUTO_RETURN_HOME && !dart_return.stop_reason);
    // 起步期远低于 15000 上限，但超过本拍速度目标，顺向积分不能继续推。
    for (unsigned i = 0; i < 2; ++i) {
        raw_speed[i] = i ? 160 : -160;
        motor(i)->motor_controller.speed_PID.Iout = i ? 6000 : -6000;
    }
    tick_direct();
    assert(sent[0] > 700 && sent[1] < -700);
    raw_speed[0] = raw_speed[1] = 0;
    while (dart_auto.motion_elapsed_ms < 1000) {
        follow_targets(); tick_direct(); assert(!dart_auto.fault);
    }
    interrupt_publish = 1;
    follow_targets(); tick_direct();
    assert(!interrupt_publish);
    interrupt_pid = 1;
    DJIMotorControl();
    assert(!interrupt_pid && motor(0)->motor_controller.speed_PID.Ref < -12000 &&
           motor(1)->motor_controller.speed_PID.Ref > 12000);
    DJIMotorControl();
    assert(motor(0)->motor_controller.speed_PID.Ref > 0 && motor(1)->motor_controller.speed_PID.Ref < 0);

    // 两台还落后 600 度，速度已超过合成目标。覆盖正反方向、顺向与反向积分。
    for (int bias = -1500; bias <= 6000; bias += 1500) {
        for (unsigned i = 0; i < 2; ++i) {
            int sign = i ? 1 : -1;
            raw_angle[i] = sign * (dart_auto.trajectory_angle_deg[i] - 600);
            raw_speed[i] = sign * 15100;
            motor(i)->motor_controller.speed_PID.Iout = sign * bias;
            motor(i)->motor_controller.speed_PID.Last_Err = sign * 6000;
        }
        tick_direct();
        assert(sent[0] == (bias < 0 ? 2300 : 800) && sent[1] == -sent[0]);
    }
    for (unsigned tick = 0; tick < 5; ++tick) {
        raw_angle[0] = -(dart_auto.trajectory_angle_deg[0] + 100);
        raw_angle[1] = -raw_angle[0];
        tick_direct();
        assert(sent[0] == 14000 && sent[1] == -14000);
    }
    assert(dart_return.brake_saturation_ms[0] >= 3 && dart_return.brake_saturation_ms[1] >= 3);
    assert(dart_return.max_lead_deg[0] > 100 && dart_return.peak_speed_dps[1] == 15100);
    assert(dart_return.peak_speed_at_ms[1] > 1000 && dart_return.peak_speed_at_ms[1] < 1010);

    // 直接走 CAN 解码。两方向都在 16 ms 内走了约 194 度，不能沿最短路径续算。
    for (unsigned i = 0; i < 2; ++i) {
        uint16_t rpm = i ? 2020 : (uint16_t)-2020;
        can[i].rx_buff[2] = rpm >> 8;
        can[i].rx_buff[3] = rpm;
        encoder(i, 0);
    }
    now_ms += 16;
    for (unsigned i = 0; i < 2; ++i) {
        uint32_t epoch = motor(i)->feedback_epoch;
        encoder(i, i ? 4413 : 3779);
        assert(motor(i)->encoder_ambiguous && motor(i)->feedback_epoch == epoch + 1);
        DJIMotorControl();
        assert(sent[0] == 0 && sent[1] == 0);
    }
    DartLaunchTask();
    assert(dart_auto.fault == DART_AUTO_FAULT_NOT_READY && dart_return.stop_stage == DART_AUTO_RETURN_HOME);
    assert(dart_return.stop_reason == DART_STOP_FEEDBACK && dart_return.ambiguous_encoder_mask == 3);
    assert(dart_return.max_feedback_gap_ms[0] == 16 && dart_return.max_feedback_gap_ms[1] == 16);
    assert((dart_launch_state.reference_lost_mask & 3) == 3);
    tick_direct(); zero_output();
    assert(!motor(0)->return_gains_active && !motor(1)->return_gains_active);
    assert(dart_return.stop_reason == DART_STOP_FEEDBACK);
    puts("PASS return: loaded hold, overspeed PI, paired snapshots in both preemption directions, braking saturation and half-turn ambiguity");
}
#endif
static void test_motor3_step_lifecycle(void)
{
    reset_reference();
    online = 1;
    uint32_t count = dart_launch_state.motor_3_step_count;
    const float deg_per_mm = (3591.0f / 187.0f) * 180.0f; // 2 mm/turn, stock gearbox.
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,
        .motion_mode=DART_REMOTE_SPEED, .motor_3_step_input=660};
    tick_direct();
    assert(dart_launch_state.motor_3_step_active && !dart_launch_state.motor_3_step_armed);
    assert(dart_launch_state.motor_3_step_count == count && sent[2] == 0);
    command.motor_3_step_input=DART_MOTOR_3_STEP_CENTER; tick_direct();
    assert(dart_launch_state.motor_3_step_armed);
    command.motor_3_step_input=DART_MOTOR_3_STEP_TRIGGER-1; tick_direct();
    assert(dart_launch_state.motor_3_step_count == count);
    command.motor_3_step_input=DART_MOTOR_3_STEP_TRIGGER; tick_direct();
    assert(dart_launch_state.motor_3_step_count == count+1 && sent[2] > 0);
    assert(fabsf(motor(2)->motor_controller.pid_ref - DART_MOTOR_3_STEP_MM*deg_per_mm) < .01f);
    assert(motor(2)->motor_controller.angle_PID.MaxOut ==
           fminf(DART_MOTOR_3_MOVE_SPEED_DPS, DART_MOTOR_3_ANGLE_MAX_SPEED_DPS));
    // A second step cannot accumulate while the first remains pending.
    command.motor_3_step_input=0; tick_direct();
    assert(sent[2] > 0);
    command.motor_3_step_input=660; tick_direct();
    assert(fabsf(dart_launch_state.motor_3_target_mm - DART_MOTOR_3_STEP_MM) < 1e-5f);
    assert(dart_launch_state.motor_3_limit_active && dart_launch_state.motor_3_blocked_steps);
    assert(dart_launch_state.motor_3_step_count == count + 1);
    float target = motor(2)->motor_controller.pid_ref;
    for (unsigned i=0;i<100;++i) tick_direct();
    assert(motor(2)->motor_controller.pid_ref == target);
    follow_targets(); tick_direct();
    assert(fabsf(dart_launch_state.motor_3_position_mm - DART_MOTOR_3_STEP_MM) < 1e-5f);
    assert(sent[2] == 0 && motor(2)->stop_flag == MOTOR_ENABLED);
    raw_angle[2]-=100; tick_direct(); // Position loop restores a disturbed slider.
    assert(sent[2] > 0 && motor(2)->motor_controller.pid_ref == target);

    // Disable midway: re-enable holds actual position, never resumes the old target.
    command.enable=DART_LAUNCH_DISABLED; tick_direct();
    assert(!dart_launch_state.motor_3_step_active && sent[2] == 0);
    raw_angle[2]=0.25f*deg_per_mm;
    command.enable=DART_LAUNCH_ENABLED; tick_direct();
    assert(fabsf(dart_launch_state.motor_3_target_mm-.25f) < 1e-5f);
    assert(sent[2] == 0 && !dart_launch_state.motor_3_step_armed);
    command.motor_3_step_input=0; tick_direct();
    command.motor_3_step_input=-660; tick_direct();
    assert(fabsf(dart_launch_state.motor_3_target_mm-(.25f-DART_MOTOR_3_STEP_MM)) < 1e-5f);
    assert(sent[2] < 0);

    // Stale commands cancel the target; a held stick on fresh input cannot retrigger.
    for (unsigned i=0;i<DART_COMMAND_TIMEOUT_MS+1;++i) { ++now_ms;feedback(); }
    run();
    assert(sent[2] == 0 && !dart_launch_state.motor_3_step_active);
    count=dart_launch_state.motor_3_step_count;
    tick_direct();
    assert(dart_launch_state.motor_3_step_count == count && sent[2] == 0);
    command.motor_3_step_input=0;tick_direct();
    command.motor_3_step_input=-660;tick_direct();assert(sent[2]<0);
    // Motor 3 reconnect invalidates its reference and cancels the step.
    motor(2)->last_feedback_ms=now_ms-DJI_FEEDBACK_TIMEOUT_MS-1U;
    encoder(2,0);tick_direct();
    assert(sent[2] == 0 && (dart_launch_state.reference_lost_mask & 4U));
    assert(!dart_launch_state.motor_3_step_active);
    reset_reference();
    command.enable=DART_LAUNCH_ENABLED;command.motor_3_step_input=660;tick_direct();
    assert(sent[2] == 0 && !dart_launch_state.motor_3_step_armed);
    command.motor_3_step_input=0;tick_direct();
    command.motor_3_step_input=660;tick_direct();assert(sent[2]>0);
    online=0;run();assert(sent[2]==0 && !dart_launch_state.motor_3_step_active);online=1;
    puts("PASS motor 3: neutral arming, bounded steps, hold, speed cap, cancel/re-enable, stale RC, reconnect and re-zero");
}
static void test_positions_and_feedforward(void)
{
    reset_reference();
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,.motion_mode=DART_MOVE_TO_TARGET,
        .motor_12_target_angle_deg=720,.motor_3_target_angle_deg=-720,
        .motor_12_speed_limit_dps=600,.motor_3_speed_limit_dps=300};
    tick_direct(); assert(sent[0] == -4800 && sent[1] == 4800 && sent[2] == -3000);
    raw_angle[0]=100; raw_angle[1]=-100; raw_angle[2]=-100;
    DartCmdReturnHome(&command); tick_direct();
    assert(sent[0]<0 && sent[1]>0 && sent[2]>0);
    for (unsigned i=0;i<2;++i) motor(i)->motor_settings.feedforward_flag=CURRENT_FEEDFORWARD;
    for (int sign=-1;sign<=1;++sign) {
        float a=sign*1200.0f;
        raw_angle[0]=(DART_MOTOR_1_REVERSE == MOTOR_DIRECTION_REVERSE ? -a : a);
        raw_angle[1]=(DART_MOTOR_2_REVERSE == MOTOR_DIRECTION_REVERSE ? -a : a);
        command.motion_mode=DART_MOVE_TO_TARGET;command.motor_12_target_angle_deg=a;
        tick_direct();
        assert(motor(0)->motor_controller.speed_PID.Output==0);
        assert(fabsf(sent[0]+DART_MOTOR_1_ANGLE_CURRENT_FF_K*a)<=1);
        assert(fabsf(sent[1]-DART_MOTOR_2_ANGLE_CURRENT_FF_K*a)<=1);
    }
    direct_remote(); command.motor_12_speed=100000;
    raw_angle[0]=2000;raw_angle[1]=-2000;tick_direct();
    assert(sent[0]==-DART_MOTOR_1_SPEED_MAX_OUT && sent[1]==DART_MOTOR_2_SPEED_MAX_OUT);
    command.motor_12_speed=NAN;command.motor_3_step_input=DART_MOTOR_REMOTE_FULL_SCALE+1;tick_direct();
    assert(sent[0]==0 && sent[1]==0 && sent[2]==0);
    for (unsigned i=0;i<2;++i) motor(i)->motor_settings.feedforward_flag=FEEDFORWARD_NONE;
    puts("PASS position/return: actual PID directions, independent speed caps, positive/negative feedforward and current clamps");
}
static void test_failures(void)
{
    reset_reference(); direct_remote(); tick_direct(); assert(sent[2]!=0);
    // 一路速度环计算失败，必须整对抑制，3 号独立工作。
    float kp = motor(0)->motor_controller.speed_PID.Kp;
    motor(0)->motor_controller.speed_PID.Kp = NAN;
    DJIMotorControl();
    assert(!motor(0)->frame_ready && motor(1)->frame_ready);
    assert(!g_dji_motor_debug[1].control_ready && sent[0] == 0 && sent[1] == 0 && sent[2]);
    motor(0)->motor_controller.speed_PID.Kp = kp;
    reset_reference(); direct_remote(); tick_direct();
    // A reconnect may precede the next launch task while its command is still fresh.
    // The driver must not run the old reference against a new multi-turn epoch.
    uint32_t epoch = motor(0)->feedback_epoch;
    motor(0)->last_feedback_ms = now_ms - DJI_FEEDBACK_TIMEOUT_MS - 1u;
    encoder(0, 0);
    assert(motor(0)->feedback_epoch == epoch + 1u);
    DJIMotorControl(); assert(sent[0] == 0);
    assert(!DJIMotorSetRefForEpoch(motor(0), 500, epoch));
    assert(motor(0)->stop_flag == MOTOR_STOP);
    reset_reference(); direct_remote(); tick_direct();
    inject_during_pid = 0;
    DJIMotorControl(); assert(inject_during_pid == -1 && sent[0] == 0);
    reset_reference(); direct_remote(); tick_direct();
    command.enable=(Dart_Launch_State_e)99; tick_direct(); zero_output();
    direct_remote();command.motion_mode=(Dart_Motion_Mode_e)99;tick_direct();zero_output();
    direct_remote();tick_direct();
    for(unsigned i=0;i<DART_COMMAND_TIMEOUT_MS+1;++i) { ++now_ms;feedback();run(); }
    zero_output();assert(!dart_launch_state.command_valid);
    // Even with a stalled execution task, the driver itself stops stale references.
    direct_remote();tick_direct();now_ms+=DART_COMMAND_TIMEOUT_MS+1;feedback();DJIMotorControl();
    for(unsigned i=0;i<4;++i)assert(sent[i]==0);
    // Re-establish zero after deliberately skipping all CAN frames above.
    reset_reference();direct_remote();tick_direct();
    motor(0)->daemon->temp_count=0;run();assert(sent[0]==0&&sent[1]==0&&sent[2]!=0);
    tick_direct();assert(sent[0]==0&&sent[1]==0);assert(dart_launch_state.reference_lost_mask&1);
    reset_reference();direct_remote();tick_direct();assert(sent[0]<0&&sent[1]>0);
    motor(3)->daemon->temp_count=0;run();assert(!dart_yaw.zero_valid&&sent[3]==0);
    tick_direct();assert(!dart_yaw.zero_valid&&sent[3]==0);
    reset_reference();assert(dart_yaw.zero_valid);
    direct_remote();tick_direct();online=0;run();zero_output();online=1;
    puts("PASS robustness: illegal commands, command age, independent driver watchdog, coupled 1/2 stop, reconnect zero lock, explicit re-zero, RC stop, sensor independence");
}
static void test_release_reconnect_window(void)
{
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
        unsigned axis = scenario == 0 ? 0 : 3;
        reset_reference();
        DartAutoInit();
        for (unsigned i = 0; i < 2; ++i) dart_auto_config.motor_travel_deg[i] = 0;
        dart_auto_config.move_ms = 12;
        dart_auto_config.return_ms = 12;
        dart_auto_config.ramp_ms = 3;
        dart_auto_config.motion_grace_ms = 100;
        dart_auto_config.cock_ms = 3;
        dart_auto_config.prepare_ms = 3;
        dart_auto_config.feed_down_ms = 3;
        dart_auto_config.feed_up_ms = 3;
        dart_auto_config.settle_ms = 2;
        dart_auto_config.release_ms = 4;
        dart_auto_config.stage_timeout_ms = 1000;
        command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,
            .motion_mode=DART_AUTO_SEQUENCE, .auto_cycle_id=100+scenario};
        for (unsigned i = 0; i < 100 && dart_auto.state != DART_AUTO_WAIT_RELEASE; ++i)
            tick_direct();
        assert(dart_auto.state == DART_AUTO_WAIT_RELEASE && !dart_auto.release_started);
        ++command.auto_release_id; // 此次执行本会输出释放角，在最终PWM校验前注入重连。
        if (scenario == 2) {
            remote[0].rc.switch_right = 1;
            DartLaunch_Ctrl_Cmd_s saved = command;
            DartCmdTask();
            command = saved;
            cancel_before_pwm = 1;
        } else inject_after_last_command = (int)axis;
        tick_direct();
        assert(!cancel_before_pwm && inject_after_last_command == -1);
        if (scenario == 2) assert(dart_return.stop_reason == DART_STOP_CANCEL);
        assert(dart_auto.state == DART_AUTO_FAULT && !servo_on);
        zero_output();
    }
    puts("PASS reconnect windows: stale driver epoch, reconnect during PID, launch/yaw reconnect immediately before servo release");
}

static void test_feed_manual_timing(void)
{
    online = 1;
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,
        .motion_mode=DART_REMOTE_SPEED, .feed_enable=1};
    command.feed_angle_deg[0] = DART_FEED_SERVO_1_DOWN_ANGLE_DEG;
    command.feed_angle_deg[1] = DART_FEED_SERVO_2_DOWN_ANGLE_DEG;
    tick_direct();
    assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    command.feed_raised = 1;
    command.feed_angle_deg[0] = DART_FEED_SERVO_1_UP_ANGLE_DEG;
    command.feed_angle_deg[1] = DART_FEED_SERVO_2_UP_ANGLE_DEG;
    tick_direct();
    for (unsigned i = 0; i < DART_FEED_UP_WAIT_MS / 2; ++i) tick_direct();
    // 等待途中执行间断必须重新等满，不能提前释放。
    for (unsigned i = 0; i <= DART_COMMAND_TIMEOUT_MS; ++i) { ++now_ms; feedback(); }
    tick_direct();
    for (unsigned i = 0; i < DART_FEED_UP_WAIT_MS - 1; ++i) {
        tick_direct(); assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    }
    tick_direct(); assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    // 即使计数器回绕，完成后的释放状态也保持；发布新鲜命令。
    now_ms = UINT32_MAX; tick_direct();
    assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    tick_direct(); assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    // 真正命令过期仍关闭PWM，重新使能必须重新等待。
    now_ms += DART_COMMAND_TIMEOUT_MS + 1u; run(); assert(!feed_on);
    tick_direct(); assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    for (unsigned i = 0; i < DART_FEED_UP_WAIT_MS; ++i) tick_direct();
    assert(feed_angle[2] == DART_FEED_SERVO_3_RELEASE_ANGLE_DEG);
    // 输出失败也清除释放状态，恢复输出不能立即释放。
    fail_feed_start = 1; tick_direct(); assert(!feed_on);
    fail_feed_start = 0; tick_direct(); zero_output();
    command.enable = DART_LAUNCH_DISABLED; tick_direct();
    command.enable = DART_LAUNCH_ENABLED; tick_direct();
    assert(feed_on && feed_angle[2] == DART_FEED_SERVO_3_LOCK_ANGLE_DEG);
    command.feed_enable = 0; tick_direct(); assert(!feed_on);
    puts("PASS feed manual timing: rising gap restarts wait, released state survives gaps/wrap, stale command and PWM failure still reset");
}

static void test_feed_output_failure(void)
{
    reset_reference();
    DartAutoInit();
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,
        .motion_mode=DART_AUTO_SEQUENCE, .auto_cycle_id=200};
    fail_feed_start = 1;
    tick_direct();
    assert(dart_auto.state == DART_AUTO_FAULT && !dart_auto.release_started);
    zero_output();
    fail_feed_start = 0;
    tick_direct();
    assert(dart_auto.state == DART_AUTO_FAULT); // 输出恢复也不能补发当前周期
    zero_output();
    reset_reference();
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,
        .motion_mode=DART_AUTO_SEQUENCE, .auto_cycle_id=201};
    fail_servo_start = 1; tick_direct(); zero_output();
    assert(dart_auto.fault == DART_AUTO_FAULT_OUTPUT && htim1.pulse == 0);
    assert(dart_return.stop_reason == DART_STOP_OUTPUT && dart_return.stop_fault == DART_AUTO_FAULT_OUTPUT);
    fail_servo_start = 0; tick_direct(); zero_output();
    assert(dart_auto.recovery_required && dart_auto.completed_cycles == 0);
    puts("PASS feed PWM failure: paired platform stop, all launch outputs stopped, cycle stays faulted");
}

static void test_recovery(void)
{
    reset_reference();
    command = (DartLaunch_Ctrl_Cmd_s){.enable = DART_LAUNCH_ENABLED,
        .motion_mode = DART_AUTO_SEQUENCE, .auto_cycle_id = 210};
    for (unsigned i = 0; i < 2500 && dart_auto.state != DART_AUTO_LOAD; ++i)
        tick_direct();
    assert(dart_auto.state == DART_AUTO_LOAD);
    command.enable = DART_LAUNCH_DISABLED;
    command.switch_down = 1;
    raw_angle[0] = 1200;
    raw_angle[1] = -1200;
    tick_direct(); zero_output();
    assert(dart_auto.recovery_required && dart_return.stop_stage == DART_AUTO_LOAD);
    dart_launch_state.zero_request = 1;
    tick_direct(); zero_output();
    assert(dart_auto.recovery_required && !dart_launch_state.zero_request);
    raw_angle[0] = 0;
    raw_angle[1] = -DART_AUTO_MOTOR_TOLERANCE_DEG - 1;
    dart_launch_state.zero_request = 1;
    tick_direct(); assert(dart_auto.recovery_required);
    raw_angle[1] = 0;
    raw_speed[2] = DART_AUTO_MOTOR_STOP_SPEED_DPS + 1;
    dart_launch_state.zero_request = 1;
    tick_direct(); assert(dart_auto.recovery_required);
    raw_speed[2] = 0;
    command.switch_down = 0;
    dart_launch_state.zero_request = 1;
    tick_direct(); assert(dart_auto.recovery_required);
    command.switch_down = 1;
    tick_direct(); assert(dart_auto.recovery_required); // 拒绝的请求不可延后生效
    dart_launch_state.zero_request = 1;
    tick_direct(); zero_output();
    assert(!dart_auto.recovery_required && !dart_auto.fault && dart_auto.state == DART_AUTO_IDLE);
    command.enable = DART_LAUNCH_ENABLED;
    command.switch_down = 0;
    tick_direct(); zero_output();
    assert(dart_auto.state == DART_AUTO_IDLE);
    ++command.auto_cycle_id;
    tick_direct(); assert(dart_auto.state == DART_AUTO_PREPARE && servo_on && feed_on);
    puts("PASS recovery: half travel, near endpoint, motion, wrong switch, zero confirmation and fresh cycle");
}
static void test_diagnostics(void)
{
    dart_fault_snapshot.clear_request = 1;
    reset_reference();
    assert(!dart_fault_snapshot.valid);
    direct_remote();
    for (unsigned i = 0; i < DART_TRACE_CAPACITY; ++i) tick_direct();
    fail_tx = 1; tick_direct(); fail_tx = 0;
    assert(dart_fault_snapshot.valid && dart_fault_snapshot.reason == DART_STOP_CAN_TX);
    assert(dart_fault_snapshot.can_consecutive_fail == 1 && dart_fault_snapshot.sample.time_ms == now_ms);
    uint32_t fault_time = now_ms;
    dart_fault_snapshot.clear_request = 1;
    for (unsigned i = 0; i < DART_TRACE_AFTER_FAULT + 3; ++i) tick_direct();
    assert(dart_trace.frozen && dart_trace.count == DART_TRACE_CAPACITY);
    assert(dart_trace.samples[dart_fault_snapshot.trace_index].time_ms == fault_time);
    assert(dart_fault_snapshot.sample.time_ms == fault_time);
    dart_fault_snapshot.clear_request = 1;
    reset_reference();
    assert(!dart_fault_snapshot.valid && !dart_trace.frozen);
    puts("PASS diagnostics: first CAN event, pre/post samples, freeze and disabled-only clear");
}

int main(int argc, char **argv)
{
    DartVisionInit();DartCmdInit();DartLaunchInit();assert(can_count==4);
    for(unsigned i=0;i<4;++i) {
        assert(can[i].rx_id==0x201+i);
        assert(motor(i)->motor_settings.close_loop_type==(ANGLE_LOOP|SPEED_LOOP));
        assert(motor(i)->command_timeout_ms==DART_COMMAND_TIMEOUT_MS);
    }
#if DART_CONTROL_MODE == 1
    if (argc == 2 && strcmp(argv[1], "return") == 0) {
        test_return_drive();
        return 0;
    }
#else
    (void)argc; (void)argv;
#endif
    for(unsigned i=0;i<2;++i)motor(i)->motor_settings.feedforward_flag=SPEED_FEEDFORWARD;
    for(unsigned i=0;i<3;++i)motor(i)->motor_controller.angle_PID.Kp=5;
    motor(0)->motor_controller.speed_PID.Kp=motor(1)->motor_controller.speed_PID.Kp=8;
    motor(0)->motor_controller.speed_PID.Ki=motor(1)->motor_controller.speed_PID.Ki=0;
    motor(2)->motor_controller.speed_PID.Kp=10;
    test_encoder();test_mode();
#if DART_CONTROL_MODE == 0
    test_vision_yaw();
#endif
    test_motor3_step_lifecycle();test_positions_and_feedforward();test_failures();
    test_release_reconnect_window();
    test_feed_manual_timing();test_feed_output_failure();
    test_recovery();
    test_diagnostics();
    PIDInstance pid;PID_Init_Config_s conf={.Kp=2,.MaxOut=10,.DeadBand=.01f};
    PIDInit(&pid,&conf);assert(fabsf(PIDCalculate(&pid,0,.25f)-.5f)<1e-6f);
    puts("PASS PID fractional errors retain precision");
    return 0;
}
