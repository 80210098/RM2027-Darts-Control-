#include "dart_auto.h"
#include "robot_def.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static DartAutoConfig defaults;
static DartAutoFeedback feedback;
static DartAutoOutput output;
static uint32_t now, cycle;

static void Tick(uint32_t delta)
{
    now += delta;
    DartAutoUpdate(1, cycle, &feedback, now, &output);
}

// Ideal encoder tracking with one task of latency; not a physical motor model.
static void Track(void)
{
    for (unsigned i = 0; i < 3; ++i) {
        feedback.motor_angle_deg[i] = output.motor_target_deg[i];
        feedback.motor_speed_dps[i] = i < 2 ? output.motor_speed_ff_dps[i] : 0;
    }
    feedback.yaw_angle_deg = output.yaw_target_deg;
    feedback.yaw_speed_dps = 0;
}

static void FollowFor(uint32_t ms)
{
    for (uint32_t i = 0; i < ms; ++i) { Track(); Tick(1); }
}

static void AdvanceTo(DartAutoState state)
{
    for (unsigned i = 0; i < 25000 && dart_auto.state != state; ++i) {
        Track(); Tick(1); assert(dart_auto.state != DART_AUTO_FAULT);
    }
    assert(dart_auto.state == state);
}

static void Reset(uint32_t start)
{
    dart_auto_config = defaults; DartAutoInit();
    memset(&feedback, 0, sizeof(feedback)); memset(&output, 0, sizeof(output));
    feedback.ready = 1;
    feedback.motor_angle_deg[0] = 40;
    feedback.motor_angle_deg[1] = -40;
    feedback.motor_angle_deg[2] = 20;
    feedback.yaw_angle_deg = -.5f;
    now = start; cycle = 1;
}

static void Start(void)
{
    Tick(0);
    assert(dart_auto.state == DART_AUTO_PREPARE && output.enable);
    assert(output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
    assert(output.motor_target_deg[0] == 40 && output.motor_target_deg[1] == -40);
    assert(output.motor_target_deg[2] == 20 && output.yaw_target_deg == -.5f);
    assert(dart_auto.load_target_deg[0] == 40 - 52125);
    assert(dart_auto.load_target_deg[1] == -40 - 52125);
    for (unsigned i = 0; i < 3; ++i)
        assert(output.feed_angle_deg[i] == defaults.feed_down_angle_deg[i]);
}

static void Load(void)
{
    Start();
    uint32_t down = defaults.feed_down_ms > defaults.prepare_ms ? defaults.feed_down_ms : defaults.prepare_ms;
    FollowFor(down - 1); assert(dart_auto.state == DART_AUTO_PREPARE);
    FollowFor(1); assert(dart_auto.state == DART_AUTO_FEED_UP);
    assert(output.feed_angle_deg[0] == defaults.feed_up_angle_deg[0]);
    assert(output.feed_angle_deg[1] == defaults.feed_up_angle_deg[1]);
    assert(output.feed_angle_deg[2] == defaults.feed_down_angle_deg[2]);
    FollowFor(defaults.feed_up_ms - 1);
    assert(dart_auto.state == DART_AUTO_FEED_UP && output.motor_target_deg[0] == 40);
    FollowFor(1);
    assert(dart_auto.state == DART_AUTO_LOAD && output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
    assert(output.motor_target_deg[0] == 40 && output.motor_speed_ff_dps[0] == 0);
    assert(output.feed_angle_deg[2] == defaults.feed_up_angle_deg[2]);
}

static void WaitRelease(void)
{
    Load(); AdvanceTo(DART_AUTO_COCK);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
    assert(dart_auto.last_move_ms >= defaults.move_ms && dart_auto.last_move_ms <= defaults.move_ms + 2);
    FollowFor(defaults.cock_ms - 1); assert(dart_auto.state == DART_AUTO_COCK);
    FollowFor(1); assert(dart_auto.state == DART_AUTO_RETURN_HOME);
    AdvanceTo(DART_AUTO_WAIT_RELEASE);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG && !dart_auto.release_started);
    assert(dart_auto.last_return_ms >= defaults.return_ms && dart_auto.last_return_ms <= defaults.return_ms + 2);
    assert(output.motor_target_deg[0] == 40 && output.motor_target_deg[1] == -40);
    assert(output.motor_target_deg[2] == 20 && output.yaw_target_deg == -.5f);
}

static void Release(void)
{
    WaitRelease(); ++feedback.manual_release_id; FollowFor(1);
    assert(dart_auto.state == DART_AUTO_RELEASE && output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
    assert(dart_auto.release_started);
}

static void TestTrajectory(uint32_t start)
{
    Reset(start); Load();
    float previous_position = output.motor_target_deg[0];
    float previous_velocity = 0;
    float peak = 0;
    uint32_t duration = defaults.move_ms - defaults.settle_ms;
    for (uint32_t t = 1; t <= duration; ++t) {
        FollowFor(1);
        assert(dart_auto.state == DART_AUTO_LOAD);
        assert(output.motor_target_deg[0] <= previous_position + .01f);
        assert(output.motor_target_deg[0] >= dart_auto.load_target_deg[0]);
        assert(output.motor_target_deg[0] <= 40);
        float v = fabsf(output.motor_speed_ff_dps[0]);
        assert(fabsf(v - previous_velocity) <= defaults.brake_decel_dps2 * .001f + .1f);
        assert(v <= output.motor_speed_limit_dps[0] + .01f);
        assert(v <= DART_AUTO_MOTOR_12_MAX_SPEED_DPS);
        assert(fabsf(output.motor_target_deg[0] - output.motor_target_deg[1] - 80) < .01f);
        assert(output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
        if (v > peak) peak = v;
        previous_position = output.motor_target_deg[0]; previous_velocity = v;
    }
    assert(fabsf(peak - 12122.093f) < .1f);
    assert(output.motor_target_deg[0] == dart_auto.load_target_deg[0]);
    assert(output.motor_speed_ff_dps[0] == 0);
    FollowFor(defaults.settle_ms - 1); assert(dart_auto.state == DART_AUTO_LOAD);
    AdvanceTo(DART_AUTO_COCK); assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
    assert(dart_auto.last_move_ms >= 5000 && dart_auto.last_move_ms <= 5002);
}

static void TestCycles(uint32_t start)
{
    Reset(start); Release();
    FollowFor(defaults.release_ms - 1); assert(dart_auto.state == DART_AUTO_RELEASE);
    feedback.motor_angle_deg[0] += defaults.motor_tolerance_deg / 2;
    Tick(1);
    assert(dart_auto.state == DART_AUTO_PREPARE && dart_auto.completed_cycles == 1);
    assert(output.motor_target_deg[0] == 40 && dart_auto.load_target_deg[0] == 40 - 52125);
    assert(!dart_auto.release_started && dart_auto.cycle_id == 1);
    AdvanceTo(DART_AUTO_WAIT_RELEASE);
    FollowFor(defaults.stage_timeout_ms + 1);
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE && !dart_auto.release_started);
    ++feedback.manual_release_id; FollowFor(1); FollowFor(defaults.release_ms);
    assert(dart_auto.completed_cycles == 2 && dart_auto.state == DART_AUTO_PREPARE);
    Reset(0); feedback.manual_release_id = UINT32_MAX; WaitRelease();
    feedback.manual_release_id = 0; FollowFor(1);
    assert(dart_auto.state == DART_AUTO_RELEASE);
    Reset(0); Load(); ++feedback.manual_release_id;
    AdvanceTo(DART_AUTO_WAIT_RELEASE); FollowFor(100);
    assert(dart_auto.state == DART_AUTO_WAIT_RELEASE && !dart_auto.release_started);
}

static void TestMotionGuards(void)
{
    Reset(0); Load();
    // Spring-induced lag: tracking error is diagnostic only; total speed remains bounded.
    for (unsigned i = 0; i < 2000 && dart_auto.state != DART_AUTO_FAULT; ++i) Tick(1);
    assert(dart_auto.state == DART_AUTO_LOAD && output.enable);
    assert(fabsf(dart_auto.tracking_error_deg[0]) > 1200);
    assert(fabsf(output.motor_speed_ff_dps[0]) <= DART_AUTO_MOTOR_12_MAX_SPEED_DPS);
    AdvanceTo(DART_AUTO_COCK);

    Reset(0); Load();
    for (unsigned i = 0; i < 2000 && dart_auto.state != DART_AUTO_FAULT; ++i) {
        feedback.motor_angle_deg[0] = output.motor_target_deg[0];
        feedback.motor_speed_dps[0] = output.motor_speed_ff_dps[0];
        Tick(1);
    }
    assert(dart_auto.state == DART_AUTO_LOAD && output.enable);
    assert(dart_auto.sync_error_deg > 720);
    AdvanceTo(DART_AUTO_COCK);

    Reset(0); Load(); Tick(DART_COMMAND_TIMEOUT_MS + 1);
    assert(dart_auto.fault == DART_AUTO_FAULT_SCHEDULER_GAP && !output.enable);
    for (unsigned end = 0; end < 2; ++end) {
        Reset(0); Load();
        feedback.motor_angle_deg[0] = end ? dart_auto.load_target_deg[0] - defaults.position_overrun_deg - 1 :
                                         dart_auto.home_angle_deg[0] + defaults.position_overrun_deg + 1;
        Tick(1); assert(dart_auto.fault == DART_AUTO_FAULT_TRAVEL_LIMIT && !output.enable);
    }

    Reset(0); Load(); FollowFor(defaults.move_ms - defaults.settle_ms);
    // Inside endpoint but 100 deg short, no longer tracking the ideal plant.
    for (unsigned i = 0; i < 2; ++i) {
        feedback.motor_angle_deg[i] = dart_auto.load_target_deg[i] + 100;
        feedback.motor_speed_dps[i] = 0;
    }
    for (unsigned i = 0; i < defaults.settle_ms + defaults.motion_grace_ms; ++i) Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_MOTION_TIMEOUT && !output.enable);

    Reset(0); Load(); FollowFor(defaults.move_ms - defaults.settle_ms);
    Track(); feedback.motor_speed_dps[0] = defaults.motor_stop_speed_dps + 1;
    for (unsigned i = 0; i < defaults.settle_ms + 10; ++i) Tick(1);
    assert(dart_auto.state == DART_AUTO_LOAD && output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
    AdvanceTo(DART_AUTO_COCK); // Still requires fresh, continuous low-speed settling.

    // 弹簧顺向拉动导致回程超前于规划轨迹时，必须衰减直至撤去前馈，避免继续顺向推速。
    Reset(0); Load(); AdvanceTo(DART_AUTO_RETURN_HOME);
    FollowFor(1500);
    float nominal_ff = output.motor_speed_ff_dps[0];
    assert(fabsf(nominal_ff - 12122.1f) < 1.0f && nominal_ff <= DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS);
    // 以即将计算的本拍轨迹为基准，扣除 1 ms 的参考位移。
    float next_target = output.motor_target_deg[0] + nominal_ff * .001f;
    feedback.motor_angle_deg[0] = next_target + 25.0f;
    Tick(1);
    assert(fabsf(output.motor_speed_ff_dps[0] / nominal_ff - .5f) < .001f);
    assert(fabsf(dart_return.max_lead_deg[0] - 25.0f) < .02f);
    feedback.motor_angle_deg[0] = output.motor_target_deg[0] + 100.0f;
    Tick(1);
    assert(output.motor_speed_ff_dps[0] == 0.0f);
}

static void TestCockAndReturn(void)
{
    Reset(UINT32_MAX - 7000u); Load(); AdvanceTo(DART_AUTO_COCK);
    FollowFor(defaults.cock_ms - 1);
    feedback.motor_speed_dps[0] = defaults.motor_stop_speed_dps + 1;
    Tick(1);
    assert(output.enable && dart_auto.state == DART_AUTO_COCK && !dart_auto.fault);
    assert(dart_return.cock_unsteady_samples == 1 && output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
    FollowFor(defaults.settle_ms);
    assert(dart_auto.state == DART_AUTO_COCK);
    FollowFor(1);
    assert(dart_auto.state == DART_AUTO_RETURN_HOME);
    FollowFor(1000);
    feedback.motor_angle_deg[0] = dart_auto.home_angle_deg[0] + 8; // 一个采样跨越整个容差带
    feedback.motor_speed_dps[0] = 15500;
    Tick(1);
    assert(dart_return.first_arrival_ms[0] == 1001 && !dart_return.first_arrival_ms[1]);
    assert(dart_return.peak_speed_dps[0] == 15500 && dart_auto.last_return_ms == 0);
    for (unsigned ms = 1002; ms <= defaults.return_ms; ++ms) {
        Track();
        feedback.motor_angle_deg[0] = dart_auto.home_angle_deg[0];
        feedback.motor_speed_dps[0] = 0;
        Tick(1);
    }
    assert(dart_return.first_arrival_ms[0] == 1001 && dart_return.first_arrival_ms[1] > 4800);
    assert(dart_auto.last_return_ms == 5000 && dart_auto.state == DART_AUTO_WAIT_RELEASE);
    feedback.motor_speed_dps[1] = 31;
    ++feedback.manual_release_id;
    Tick(1);
    assert(!output.enable && !dart_auto.release_started && dart_return.stop_stage == DART_AUTO_WAIT_RELEASE);

    Reset(0); Load(); AdvanceTo(DART_AUTO_COCK);
    feedback.motor_speed_dps[1] = -31;
    for (unsigned i = 0; i < defaults.settle_ms; ++i) Tick(1);
    assert(!output.enable && dart_return.stop_fault == DART_AUTO_FAULT_POSITION_LOST);
    assert(dart_return.stop_stage == DART_AUTO_COCK && dart_return.stop_stage_ms == defaults.settle_ms);
    DartAutoUpdate(0, cycle, NULL, now, &output);
    assert(dart_return.stop_reason == DART_STOP_AUTO_FAULT && dart_return.stop_stage == DART_AUTO_COCK);

    for (unsigned axis = 0; axis < 3; ++axis) {
        Reset(0); Load(); AdvanceTo(DART_AUTO_COCK);
        if (axis < 2) feedback.motor_angle_deg[axis] += 6;
        else feedback.motor_speed_dps[2] = 31;
        Tick(1);
        assert(!output.enable && dart_auto.fault == DART_AUTO_FAULT_POSITION_LOST);
    }
}

static void TestStopsAndFaults(void)
{
    Reset(0); WaitRelease();
    DartAutoUpdate(0, cycle, NULL, ++now, &output);
    ++cycle; Tick(1);
    assert(!output.enable && dart_auto.recovery_required && !dart_auto.release_started);
    assert(dart_auto.fault == DART_AUTO_FAULT_RECOVERY_REQUIRED);

    Reset(0); Load(); FollowFor(2450);
    float original_home = dart_auto.home_angle_deg[0];
    float original_goal = dart_auto.load_target_deg[0];
    DartAutoUpdate(0, cycle, NULL, ++now, &output);
    ++cycle; Tick(1);
    assert(!output.enable && dart_auto.recovery_required);
    assert(dart_auto.home_angle_deg[0] == original_home && dart_auto.load_target_deg[0] == original_goal);

    for (DartAutoState state = DART_AUTO_PREPARE; state <= DART_AUTO_RELEASE; ++state) {
        Reset(UINT32_MAX - 10); Start();
        if (state == DART_AUTO_RELEASE) {
            AdvanceTo(DART_AUTO_WAIT_RELEASE); ++feedback.manual_release_id; FollowFor(1);
        } else AdvanceTo(state);
        ++feedback.manual_release_id;
        Tick(DART_COMMAND_TIMEOUT_MS + 1);
        assert(!output.enable && dart_auto.fault == DART_AUTO_FAULT_SCHEDULER_GAP);
    }
    for (DartAutoState state = DART_AUTO_PREPARE; state <= DART_AUTO_RELEASE; ++state) {
        for (unsigned disconnect = 0; disconnect < 2; ++disconnect) {
            Reset(0); Start();
            if (state == DART_AUTO_RELEASE) {
                AdvanceTo(DART_AUTO_WAIT_RELEASE); ++feedback.manual_release_id; FollowFor(1);
            } else AdvanceTo(state);
            if (disconnect) {
                feedback.ready = 0; Tick(1);
                assert(dart_auto.fault == DART_AUTO_FAULT_NOT_READY);
            } else DartAutoUpdate(0, cycle, &feedback, now, &output);
            assert(!output.enable && output.motor_speed_ff_dps[0] == 0);
            feedback.ready = 1; Tick(1); assert(!output.enable);
        }
    }
    Reset(0); Start(); feedback.motor_speed_dps[2] = NAN; Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_FEEDBACK && !output.enable);
    Reset(0); Start(); feedback.yaw_angle_deg = INFINITY; Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_FEEDBACK && !output.enable);
    Reset(0); WaitRelease(); feedback.motor_angle_deg[1] += defaults.motor_tolerance_deg * 2;
    ++feedback.manual_release_id; Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_POSITION_LOST && !output.enable);
    Reset(0); Start(); ++cycle; Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_CYCLE_CHANGED && !output.enable);
    Reset(0); cycle = 0; Tick(0); assert(!output.enable);
    Reset(0); DartAutoUpdate(0, cycle, &feedback, now, &output); Tick(1); assert(!output.enable);
    Reset(0); Start(); DartAutoAbort(); Tick(1); assert(!output.enable);
    Reset(0); Start(); Tick(defaults.stage_timeout_ms);
    assert(dart_auto.fault == DART_AUTO_FAULT_TIMEOUT && !output.enable);
}

static void TestConfig(void)
{
    Reset(0); Release(); dart_auto_config.motor_travel_deg[0] = 1000; dart_auto_config.cock_ms = 1234;
    assert(dart_auto.active_config.cock_ms == defaults.cock_ms);
    FollowFor(defaults.release_ms);
    assert(dart_auto.active_config.cock_ms == 1234 && dart_auto.load_target_deg[0] == 40 - 1000);
    for (unsigned invalid = 0; invalid < 19; ++invalid) {
        Reset(0);
        if (invalid == 0) dart_auto_config.feed_down_ms = 0;
        if (invalid == 1) dart_auto_config.feed_up_ms = defaults.stage_timeout_ms;
        if (invalid == 2) dart_auto_config.feed_down_angle_deg[0] = DART_FEED_SERVO_1_MAX_ANGLE_DEG + 1;
        if (invalid == 3) dart_auto_config.feed_up_angle_deg[1] = DART_FEED_SERVO_2_MAX_ANGLE_DEG + 1;
        if (invalid == 4) dart_auto_config.feed_down_ms = UINT32_MAX;
        if (invalid == 5) dart_auto_config.feed_down_angle_deg[2] = DART_FEED_SERVO_3_MAX_ANGLE_DEG + 1;
        if (invalid == 6) dart_auto_config.feed_up_angle_deg[2] = DART_FEED_SERVO_3_MAX_ANGLE_DEG + 1;
        if (invalid == 7) dart_auto_config.motor_12_return_speed_dps = -1;
        if (invalid == 8) dart_auto_config.motor_travel_deg[0] = NAN;
        if (invalid == 9) dart_auto_config.stage_timeout_ms = UINT32_MAX;
        if (invalid == 10) dart_auto_config.motor_travel_deg[0] = DART_AUTO_MAX_TRAVEL_DEG + 1;
        if (invalid == 11) dart_auto_config.move_ms = 1000; // Cannot meet time/speed/decel constraints.
        if (invalid == 12) dart_auto_config.ramp_ms = 3000;
        if (invalid == 13) dart_auto_config.brake_decel_dps2 = 100;
        if (invalid == 14) dart_auto_config.motor_speed_limit_dps[0] = 1800;
        if (invalid == 15) dart_auto_config.position_overrun_deg = 0;
        if (invalid == 16) dart_auto_config.motion_grace_ms = 0;
        if (invalid == 17) dart_auto_config.motor_12_return_speed_dps = 7000;
        if (invalid == 18) dart_auto_config.motor_12_return_speed_dps = DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS + 1;
        Tick(0); assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_CONFIG && !output.enable);
    }
}

int main(void)
{
    defaults = dart_auto_config;
    assert(defaults.return_ms == 5000 && defaults.motor_12_return_speed_dps == 15000);
    assert(DART_SERVO_FIRE_ANGLE_DEG == 30 && DART_SERVO_READY_ANGLE_DEG == 55);
    TestTrajectory(0); TestTrajectory(UINT32_MAX - 200);
    TestCycles(0); TestCycles(UINT32_MAX - 200);
    TestMotionGuards(); TestCockAndReturn(); TestStopsAndFaults(); TestConfig();
    puts("dart_auto: 5s trapezoid, bounded position/speed, endpoint settling, bidirectional cycles, wrap, load lag/skew without collision faults, overrun/gap/deadline guards, config and stop passed (ideal encoder model)");
}
