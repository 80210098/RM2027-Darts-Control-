#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "robot_def.h"
#include "dji_motor.h"
#include "dart_cmd.h"
#include "dart_launch.h"
#include "dart_auto.h"
#include "dart_yaw.h"
#include "dart_vision.h"
#include "remote_control.h"
#include "message_center.h"

CAN_HandleTypeDef hcan1, hcan2;
int huart3;
static RC_ctrl_t remote[2];
static uint8_t online, pending, servo_on;
static uint16_t servo_angle;
static uint32_t now_ms;
static CANInstance can[4];
static unsigned can_count;
static int16_t sent[4];
static float raw_angle[4], raw_speed[4];
static DartLaunch_Ctrl_Cmd_s command;
static Publisher_t publisher;
static Subscriber_t subscriber;
static int inject_after_last_command = -1;
static int inject_during_pid = -1;
static DJIMotorInstance *motor(unsigned i);
static void encoder(unsigned i, unsigned ecd);
uint32_t HAL_GetTick(void) { return now_ms; }
float DWT_GetDeltaT(uint32_t *count)
{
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
{ (void)sub; if (!pending) return 0; memcpy(data, &command, sizeof(command)); pending = 0; return 1; }
void DartServoInit(void) {}
void DartServoUpdate(uint8_t enable, uint16_t angle) { servo_on = enable; servo_angle = angle; }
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
uint8_t CANTransmit(CANInstance *c, float timeout)
{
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
static void run(void) { DartLaunchTask(); DJIMotorControl(); }
static void tick_rc(void) { ++now_ms; feedback(); DartCmdTask(); run(); }
static void tick_direct(void)
{ ++now_ms; feedback(); command.issued_ms = now_ms; pending = 1; run(); }
static void zero_output(void)
{ for (unsigned i = 0; i < 4; ++i) assert(sent[i] == 0); assert(!servo_on); }
static void follow_targets(void)
{
    for (unsigned i = 0; i < 4; ++i)
        if (motor(i)->stop_flag == MOTOR_ENABLED && motor(i)->motor_settings.outer_loop_type == ANGLE_LOOP)
            raw_angle[i] = (motor(i)->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE
                ? -1.0f : 1.0f) * motor(i)->motor_controller.pid_ref;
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
#if DART_REMOTE_CONTROL_MODE
static void vision_send(DVFrame packet)
{
    uint8_t bytes[DV_PACKET_SIZE];
    DVEncode(&packet, bytes);
    DartVisionReceive(bytes, sizeof(bytes));
}
static void test_vision_yaw(void)
{
    online = 1;
    memset(&remote[0], 0, sizeof(remote[0]));
    remote[0].rc.switch_right = 3;
    tick_rc();
    remote[0].rc.dial = 660;
    remote[0].rc.switch_right = 1;
    tick_rc();
    assert(!command.yaw_vision); // Holding the dial at power-on/re-enable does not select vision.
    remote[0].rc.dial = 0; tick_rc();
    remote[0].rc.dial = 660; tick_rc();
    assert(command.yaw_vision && dart_vision.selected);
    DVFrame packet = {.type=DV_HELLO, .session=98765, .sequence=1};
    vision_send(packet); tick_rc();
    for (unsigned i=0; i<DART_VISION_SETTLE_MS+5; ++i) { follow_targets(); tick_rc(); }
    assert(dart_vision.capture_ready);
    float base = dart_yaw.estimated_angle_deg;
    packet = (DVFrame){.type=DV_OBSERVATION, .session=98765, .sequence=2,
        .ticket=dart_vision.ticket, .tick=dart_vision.ticket_tick,
        .yaw=100, .flags=DV_TARGET_VALID, .auxiliary=60};
    vision_send(packet); tick_rc();
    assert(dart_vision.accepted == 1);
    assert(fabsf(dart_yaw.target_angle_deg - base - .07f) < .001f);
    float goal = dart_yaw.target_angle_deg;
    for (unsigned i=0; i<100; ++i) { follow_targets(); tick_rc(); }
    assert(dart_yaw.target_angle_deg == goal); // One frame must not accumulate at 1 kHz.
    remote[0].rc.rocker_r_ = 100; tick_rc();
    assert(!command.yaw_vision && !dart_vision.selected && command.yaw_rate_dps < 0);
    remote[0].rc.rocker_r_ = 0; tick_rc();
    assert(!command.yaw_vision); // Held positive dial cannot immediately re-enter vision.
    remote[0].rc.dial = 0; tick_rc();
    remote[0].rc.dial = 660; tick_rc();assert(command.yaw_vision);
    remote[0].rc.dial = 0; tick_rc();
    remote[0].rc.dial = -660; tick_rc();assert(!command.yaw_vision);
    remote[0].rc.dial = 0; tick_rc();
    remote[0].rc.dial = 660; tick_rc();assert(command.yaw_vision);
    online = 0; tick_rc();zero_output();assert(!command.yaw_vision);
    online = 1; tick_rc();assert(!command.yaw_vision);
    remote[0].rc.switch_right = 3; tick_rc();zero_output();
    remote[0].rc.dial = 0;
    puts("PASS visual yaw: neutral-armed dial, one-shot relative correction, manual takeover, negative-dial return, RC loss reset");
}
static void test_mode(void)
{
    remote[0].rc.switch_right = 1; remote[0].rc.switch_left = 1;
    remote[0].rc.rocker_r1 = 100; remote[0].rc.rocker_l_ = -20;
    DartCmdTask(); run(); zero_output();
    online = 1; DartCmdTask(); run(); // motors without feedback stay stopped
    assert(sent[1] == 0 && sent[2] == 0 && sent[3] == 0);
    tick_rc();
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
    assert(servo_on && servo_angle == DART_SERVO_LOW_ANGLE_DEG);
    remote[0].rc.rocker_l1 = 330; tick_rc();
    assert(servo_on && servo_angle == DART_SERVO_HIGH_ANGLE_DEG);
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
    remote[0].rc.switch_right = 3; tick_rc(); zero_output();
    remote[0].rc.switch_right = 2; tick_rc(); zero_output();
    puts("PASS manual: 1/2 speed, motor 3 single displacement per center/deflect, held-stick and reversal rejection, servo endpoints, yaw, braking, stops");
}
#else
static void test_mode(void)
{
    online = 1; remote[0].rc.switch_right = 1;
    tick_rc(); zero_output(); assert(command.auto_cycle_id == 0);
    dart_auto_config.motor_target_deg[0] = dart_auto_config.motor_target_deg[1] = 120;
    dart_auto_config.motor_target_deg[2] = 60;
    dart_auto_config.yaw_target_deg = .1f;
    dart_auto_config.prepare_ms = 5; dart_auto_config.settle_ms = 3;
    dart_auto_config.release_ms = 5; dart_auto_config.stage_timeout_ms = 5000;
    dart_auto_config.motor_tolerance_deg = 1;
    dart_auto_config.yaw_tolerance_deg = .001f;
    remote[0].rc.switch_right = 3; tick_rc(); zero_output();
    remote[0].rc.switch_right = 1; tick_rc();
    assert(command.auto_cycle_id == 1 && dart_auto.state == DART_AUTO_PREPARE);
    assert(servo_on && servo_angle == DART_SERVO_HIGH_ANGLE_DEG);
    for (unsigned i = 0; i < 10 && dart_auto.state != DART_AUTO_LOAD; ++i) tick_rc();
    assert(dart_auto.state == DART_AUTO_LOAD);
    assert(sent[0] < 0 && sent[1] > 0 && sent[2] == 0);
    assert(motor(2)->motor_controller.pid_ref == 0);
    for (unsigned i = 0; i < 10 && dart_auto.state != DART_AUTO_AIM; ++i) { follow_targets(); tick_rc(); }
    assert(dart_auto.state == DART_AUTO_AIM);
    assert(motor(2)->motor_controller.pid_ref == 60 && servo_angle == DART_SERVO_HIGH_ANGLE_DEG);
    for (unsigned i = 0; i < 4000 && dart_auto.state != DART_AUTO_DONE; ++i) {
        follow_targets(); tick_rc();
        assert(dart_auto.state != DART_AUTO_FAULT);
        if (servo_angle == DART_SERVO_LOW_ANGLE_DEG) {
            assert(fabsf(dart_yaw.estimated_angle_deg - .1f) <= .0011f);
            assert(dart_auto.state == DART_AUTO_RELEASE || dart_auto.state == DART_AUTO_DONE);
        }
    }
    assert(dart_auto.state == DART_AUTO_DONE && servo_on && servo_angle == DART_SERVO_LOW_ANGLE_DEG);
    for (unsigned i = 0; i < 50; ++i) tick_rc();
    assert(command.auto_cycle_id == 1 && dart_auto.state == DART_AUTO_DONE);
    remote[0].rc.switch_right = 2; tick_rc(); zero_output();
    remote[0].rc.switch_right = 1; tick_rc();
    assert(command.auto_cycle_id == 2 && dart_auto.state == DART_AUTO_PREPARE);
    remote[0].rc.switch_right = 3; tick_rc(); zero_output();
    online = 0; tick_rc(); online = 1; remote[0].rc.switch_right = 1; tick_rc();
    assert(command.auto_cycle_id == 2); zero_output();
    puts("PASS automatic: startup/reconnect arming, 1/2 then simultaneous 3/yaw, settled release 52->33, single shot, cancel");
}
#endif
static void reset_reference(void)
{
    memset(raw_angle, 0, sizeof(raw_angle)); memset(raw_speed, 0, sizeof(raw_speed));
    command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_DISABLED,.motion_mode=DART_REMOTE_SPEED};
    dart_launch_state.zero_request = 1; dart_yaw.zero_request = 1;
    tick_direct(); zero_output(); assert(dart_launch_state.zero_valid_mask == 7 && dart_yaw.zero_valid);
}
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
    // Center does not cancel an unfinished move, and the next pulse adds to its target.
    command.motor_3_step_input=0; tick_direct();
    assert(sent[2] > 0);
    command.motor_3_step_input=660; tick_direct();
    assert(fabsf(dart_launch_state.motor_3_target_mm - 2*DART_MOTOR_3_STEP_MM) < 1e-5f);
    float target = motor(2)->motor_controller.pid_ref;
    for (unsigned i=0;i<100;++i) tick_direct();
    assert(motor(2)->motor_controller.pid_ref == target);
    follow_targets(); tick_direct();
    assert(fabsf(dart_launch_state.motor_3_position_mm - 2*DART_MOTOR_3_STEP_MM) < 1e-5f);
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
    puts("PASS motor 3 lifecycle: neutral arming, thresholds, mm/gear conversion, target accumulation, hold, speed cap, cancel/re-enable, stale RC, reconnect and re-zero");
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
    for (unsigned axis = 0; axis <= 3; axis += 3) {
        reset_reference();
        DartAutoInit();
        for (unsigned i = 0; i < 3; ++i) dart_auto_config.motor_target_deg[i] = 0;
        dart_auto_config.yaw_target_deg = 0;
        dart_auto_config.prepare_ms = 3;
        dart_auto_config.settle_ms = 2;
        dart_auto_config.release_ms = 4;
        dart_auto_config.stage_timeout_ms = 1000;
        command = (DartLaunch_Ctrl_Cmd_s){.enable=DART_LAUNCH_ENABLED,
            .motion_mode=DART_AUTO_SEQUENCE, .auto_cycle_id=100+axis};
        for (unsigned i = 0; i < 50 && dart_auto.state != DART_AUTO_RELEASE; ++i)
            tick_direct();
        assert(dart_auto.state == DART_AUTO_RELEASE && !dart_auto.release_started);
        tick_direct(); tick_direct(); // Stable for 1 ms; next cycle would release.
        inject_after_last_command = (int)axis;
        tick_direct();
        assert(inject_after_last_command == -1);
        assert(dart_auto.state == DART_AUTO_FAULT && !servo_on);
        zero_output();
    }
    puts("PASS reconnect windows: stale driver epoch, reconnect during PID, launch/yaw reconnect immediately before servo release");
}
int main(void)
{
    DartVisionInit();DartCmdInit();DartLaunchInit();assert(can_count==4);
    for(unsigned i=0;i<4;++i) {
        assert(can[i].rx_id==0x201+i);
        assert(motor(i)->motor_settings.close_loop_type==(ANGLE_LOOP|SPEED_LOOP));
        assert(motor(i)->command_timeout_ms==DART_COMMAND_TIMEOUT_MS);
    }
    for(unsigned i=0;i<2;++i)motor(i)->motor_settings.feedforward_flag=FEEDFORWARD_NONE;
    for(unsigned i=0;i<3;++i)motor(i)->motor_controller.angle_PID.Kp=5;
    motor(0)->motor_controller.speed_PID.Kp=motor(1)->motor_controller.speed_PID.Kp=8;
    motor(0)->motor_controller.speed_PID.Ki=motor(1)->motor_controller.speed_PID.Ki=0;
    motor(2)->motor_controller.speed_PID.Kp=10;
    test_encoder();test_mode();
#if DART_REMOTE_CONTROL_MODE
    test_vision_yaw();
#endif
    test_motor3_step_lifecycle();test_positions_and_feedforward();test_failures();
    test_release_reconnect_window();
    PIDInstance pid;PID_Init_Config_s conf={.Kp=2,.MaxOut=10,.DeadBand=.01f};
    PIDInit(&pid,&conf);assert(fabsf(PIDCalculate(&pid,0,.25f)-.5f)<1e-6f);
    puts("PASS PID fractional errors retain precision");
    return 0;
}
