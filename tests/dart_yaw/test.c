#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "robot_def.h"
#include "dart_yaw.h"
#include "dji_motor.h"

CAN_HandleTypeDef hcan1, hcan2;
static DJIMotorInstance fake;
static DaemonInstance fake_daemon;
static Motor_Init_Config_s captured;
static float physical_zero;

DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    captured = *config;
    memset(&fake, 0, sizeof(fake));
    memset(&fake_daemon, 0, sizeof(fake_daemon));
    fake.daemon = &fake_daemon;
    fake.motor_settings = config->controller_setting_init_config;
    fake.motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    return &fake;
}
void DJIMotorStop(DJIMotorInstance *m) { m->stop_flag = MOTOR_STOP; }
void DJIMotorEnable(DJIMotorInstance *m) { m->stop_flag = MOTOR_ENABLED; }
void DJIMotorSetRef(DJIMotorInstance *m, float ref) { m->motor_controller.pid_ref = ref; }
uint8_t DJIMotorSetRefForEpoch(DJIMotorInstance *m, float ref, uint32_t epoch)
{
    if (!DJIMotorFeedbackReady(m) || m->feedback_epoch != epoch) return 0;
    DJIMotorSetRef(m, ref);
    return 1;
}
void DJIMotorOuterLoop(DJIMotorInstance *m, Closeloop_Type_e type) { m->motor_settings.outer_loop_type = type; }
uint8_t DaemonIsOnline(DaemonInstance *d) { return d->temp_count > 0; }
uint8_t DJIMotorFeedbackReady(DJIMotorInstance *m)
{ return m->feedback_received && DaemonIsOnline(m->daemon); }

static float Direction(void)
{ return DART_MOTOR_4_REVERSE == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f; }
static void SetFeedbackAngle(float yaw_deg)
{ fake.measure.total_angle = physical_zero + Direction() * DartYawAngleToMotorDeg(yaw_deg); }
static void TrackReference(void)
{ fake.measure.total_angle = physical_zero + Direction() * fake.motor_controller.pid_ref; }
static void Start(void)
{
    DartYawInit();
    physical_zero = 1234.0f;
    fake.measure.total_angle = physical_zero;
    fake.feedback_received = 1;
    fake.daemon->temp_count = 10;
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    assert(dart_yaw.zero_valid);
    assert(fake.stop_flag == MOTOR_ENABLED);
}

static void TestGeometry(void)
{
    float expected = DART_YAW_PIVOT_DISTANCE_MM * tanf(1.0f * 0.01745329251994329577f) *
                     360.0f * DART_YAW_MOTOR_REDUCTION_RATIO * DART_YAW_EXTERNAL_RATIO /
                     DART_YAW_SCREW_LEAD_MM;
    assert(fabsf(DartYawAngleToMotorDeg(1.0f) - expected) < 0.01f);
    assert(fabsf(DartYawAngleToMotorDeg(-1.0f) + expected) < 0.01f);
    for (int i = -30; i <= 30; ++i)
    {
        float angle = (float)i * 0.1f;
        assert(fabsf(DartYawMotorDegToAngle(DartYawAngleToMotorDeg(angle)) - angle) < 0.00001f);
    }
    assert(isnan(DartYawAngleToMotorDeg(NAN)));
    assert(isnan(DartYawAngleToMotorDeg(90)));
    assert(isnan(DartYawMotorDegToAngle(INFINITY)));
}

static void TestStartupAndZero(void)
{
    DartYawInit();
    assert(captured.can_init_config.tx_id == 4);
    assert(captured.can_init_config.can_handle == &hcan1);
    assert(captured.controller_setting_init_config.close_loop_type == (ANGLE_LOOP | SPEED_LOOP));
    assert(captured.controller_setting_init_config.angle_feedback_source == OTHER_FEED);
    assert(captured.controller_setting_init_config.motor_reverse_flag == DART_MOTOR_4_REVERSE);
    assert(captured.controller_setting_init_config.current_command_limit == DART_MOTOR_4_SPEED_MAX_OUT);
    DartYawUpdate(1, 1, 0, 0.1f, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && !dart_yaw.zero_valid);
    assert(dart_yaw.state == DART_YAW_WAIT_FEEDBACK);
    Start();
    SetFeedbackAngle(0.5f);
    DartYawUpdate(0, 1, 0, 0, 0.001f);
    assert(fabsf(dart_yaw.estimated_angle_deg - 0.5f) < 0.00001f);
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    assert(fabsf(dart_yaw.reference_angle_deg - 0.5f) < 0.00001f);
    assert(fabsf(dart_yaw.target_angle_deg - 0.5f) < 0.00001f); // Enable does not chase an old remote target.
    DartYawRequestZero();
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && dart_yaw.fault == DART_YAW_ERROR_COMMAND);
    assert(dart_yaw.zero_request == 0);
    DartYawRequestZero();
    fake.measure.speed_aps = 100;
    DartYawUpdate(0, 1, 0, 0, 0.001f);
    assert(dart_yaw.fault == DART_YAW_ERROR_COMMAND);
    fake.measure.speed_aps = 0;
    DartYawRequestZero();
    DartYawUpdate(0, 1, 0, 0, 0.001f);
    assert(dart_yaw.zero_valid && dart_yaw.estimated_angle_deg == 0);
    assert(fake.stop_flag == MOTOR_STOP);
}

static void TestRemoteAndLimits(void)
{
    Start();
    float prev_target = 0;
    // Large stick rate is clamped; fake plant follows commands exactly to inspect trajectory.
    for (unsigned i = 0; i < 70000; ++i)
    {
        DartYawUpdate(1, 1, 0, 999.0f, 0.001f);
        float target = fake.motor_controller.pid_ref;
        assert(fabsf(target - prev_target) <= DART_MOTOR_4_ANGLE_MAX_SPEED_DPS * 0.001f + 0.03f);
        assert(fabsf(dart_yaw.reference_rate_dps) <= DART_YAW_MAX_RATE_DPS + 0.00001f);
        assert(dart_yaw.reference_angle_deg <= dart_yaw.effective_max_angle_deg + 0.00001f);
        assert(dart_yaw.screw_position_mm <= DART_YAW_MAX_TRAVEL_MM + 0.00001f);
        assert(fake.motor_controller.angle_PID.MaxOut == DART_MOTOR_4_ANGLE_MAX_SPEED_DPS);
        prev_target = target;
        TrackReference();
    }
    assert(fabsf(dart_yaw.reference_angle_deg - dart_yaw.effective_max_angle_deg) < 0.001f);
    float held = dart_yaw.target_angle_deg;
    for (unsigned i = 0; i < 3000; ++i)
    {
        DartYawUpdate(1, 1, NAN, 0, 0.001f); // target field unused in remote mode.
        TrackReference();
    }
    assert(dart_yaw.target_angle_deg == held);
    for (unsigned i = 0; i < 130000; ++i)
    {
        DartYawUpdate(1, 1, 0, -999, 0.001f);
        TrackReference();
    }
    assert(fabsf(dart_yaw.reference_angle_deg - dart_yaw.effective_min_angle_deg) < 0.001f);
    assert(dart_yaw.screw_position_mm >= DART_YAW_MIN_TRAVEL_MM - 0.0001f);
    // Feedback outside configured travel must stop even if the command asks to move back.
    SetFeedbackAngle(dart_yaw.effective_min_angle_deg - 0.01f);
    DartYawUpdate(1, 1, 0, 1, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && dart_yaw.fault == DART_YAW_ERROR_TRAVEL);
    SetFeedbackAngle(0);
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP); // Travel error requires an explicit disable.
    DartYawUpdate(0, 1, 0, 0, 0.001f);
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_ENABLED);
}

static void TestAutoAndStall(void)
{
    Start();
    for (unsigned i = 0; i < 20000; ++i)
        DartYawUpdate(1, 0, 999, NAN, 0.001f); // Stalled feedback, no TrackReference.
    assert(dart_yaw.reference_angle_deg <= DART_YAW_MAX_LEAD_DEG + 0.00001f);
    assert(dart_yaw.target_angle_deg == dart_yaw.effective_max_angle_deg);
    DartYawUpdate(0, 0, 0, 0, 0.001f);
    DartYawUpdate(1, 0, -0.5f, 0, 0.001f);
    assert(fabsf(dart_yaw.reference_angle_deg) < 0.00001f); // Re-enable reseeds planner from feedback.
    for (unsigned i = 0; i < 15000; ++i)
    {
        DartYawUpdate(1, 0, -0.5f, 0, 0.001f);
        TrackReference();
    }
    assert(fabsf(dart_yaw.estimated_angle_deg + 0.5f) < 0.0001f);
    assert(fake.motor_controller.pid_ref < 0);
    assert(*fake.motor_controller.other_angle_feedback_ptr < 0); // Feedback and target share logical sign.
    SetFeedbackAngle(0.0f); // Unexpected displacement invalidates the planned following distance.
    DartYawUpdate(1, 0, -0.5f, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && dart_yaw.fault == DART_YAW_ERROR_TRACKING);
}

static void TestLossAndInvalid(void)
{
    Start();
    fake.daemon->temp_count = 0;
    DartYawUpdate(1, 1, 0, 0.1f, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && !dart_yaw.zero_valid);
    fake.daemon->temp_count = 10;
    ++fake.feedback_epoch;
    DartYawUpdate(1, 1, 0, 0.1f, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && dart_yaw.fault == DART_YAW_ERROR_ZERO_REQUIRED);
    DartYawRequestZero();
    DartYawUpdate(0, 1, 0, 0, 0.001f);
    assert(dart_yaw.zero_valid);
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    ++fake.feedback_epoch; // Loss and reconnect both happened between application updates.
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    assert(!dart_yaw.zero_valid && fake.stop_flag == MOTOR_STOP);
    Start();
    DartYawUpdate(1, 0, NAN, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && dart_yaw.fault == DART_YAW_ERROR_COMMAND);
    DartYawUpdate(1, 1, 0, INFINITY, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP);
    DartYawUpdate(1, 1, 0, 0, 1);
    assert(fake.stop_flag == MOTOR_STOP);
    DartYawUpdate(2, 1, 0, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP);
    DartYawUpdate(1, 2, 0, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP);
    fake.measure.total_angle = NAN;
    DartYawUpdate(1, 1, 0, 0, 0.001f);
    assert(fake.stop_flag == MOTOR_STOP && !dart_yaw.zero_valid);
}

int main(void)
{
    TestGeometry();
    TestStartupAndZero();
    TestRemoteAndLimits();
    TestAutoAndStall();
    TestLossAndInvalid();
    puts("PASS yaw: geometry, normal/reverse logical feedback, startup/zero, remote hold, automatic targets, trajectory speed, angle/travel/lead limits, stop/re-enable, offline/epoch re-zero, invalid input");
}
