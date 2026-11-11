#include "dart_auto.h"
#include "robot_def.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static DartAutoConfig defaults;
static DartAutoFeedback feedback;
static DartAutoOutput output;
static uint32_t now;
static uint32_t cycle;

static void Tick(uint32_t delta)
{
    now += delta;
    DartAutoUpdate(1, cycle, &feedback, now, &output);
}

static void Track(void)
{
    for (unsigned i = 0; i < 3; ++i) {
        feedback.motor_angle_deg[i] = output.motor_target_deg[i];
        feedback.motor_speed_dps[i] = 0;
    }
    feedback.yaw_angle_deg = output.yaw_target_deg;
    feedback.yaw_speed_dps = 0;
}

static void Reset(uint32_t start)
{
    dart_auto_config = defaults;
    DartAutoInit();
    memset(&feedback, 0, sizeof(feedback));
    memset(&output, 0, sizeof(output));
    feedback.ready = 1;
    feedback.motor_angle_deg[0] = 40;
    feedback.motor_angle_deg[1] = -40;
    feedback.motor_angle_deg[2] = 20;
    feedback.yaw_angle_deg = -0.5f;
    now = start;
    cycle = 1;
}

static void Start(void)
{
    Tick(0);
    assert(dart_auto.state == DART_AUTO_PREPARE);
    assert(output.enable);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
    assert(output.motor_target_deg[0] == 40);
    assert(output.motor_target_deg[1] == -40);
    assert(output.motor_target_deg[2] == 20);
    assert(output.yaw_target_deg == -0.5f);
}

static void Load(void)
{
    Start();
    Tick(1);
    Tick(DART_AUTO_PREPARE_MS - 2);
    assert(dart_auto.state == DART_AUTO_PREPARE);
    Tick(1);
    assert(dart_auto.state == DART_AUTO_LOAD);
    assert(output.motor_target_deg[0] == defaults.motor_target_deg[0]);
    assert(output.motor_target_deg[1] == defaults.motor_target_deg[1]);
    assert(output.motor_target_deg[2] == 20);
    assert(output.yaw_target_deg == -0.5f);
}

static void Aim(void)
{
    Load();
    Track();
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS - 1);
    assert(dart_auto.state == DART_AUTO_LOAD);
    Tick(1);
    assert(dart_auto.state == DART_AUTO_AIM);
    assert(output.motor_target_deg[2] == defaults.motor_target_deg[2]);
    assert(output.yaw_target_deg == defaults.yaw_target_deg);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
}

static void Release(void)
{
    Aim();
    Track();
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS);
    assert(dart_auto.state == DART_AUTO_RELEASE);
    assert(!dart_auto.release_started);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
}

static void FullCycle(uint32_t start)
{
    Reset(start);
    Release();
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS - 1);
    assert(!dart_auto.release_started);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
    Tick(1);
    assert(dart_auto.release_started);
    assert(output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
    Tick(DART_AUTO_RELEASE_MS - 1);
    assert(dart_auto.state == DART_AUTO_RELEASE);
    Tick(1);
    assert(dart_auto.state == DART_AUTO_DONE);
    assert(output.enable);
    assert(output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
    Tick(DART_AUTO_STAGE_TIMEOUT_MS);
    assert(dart_auto.state == DART_AUTO_DONE);
    assert(output.servo_angle_deg == DART_SERVO_FIRE_ANGLE_DEG);
    DartAutoUpdate(0, cycle, &feedback, now, &output);
    assert(!output.enable);
    Tick(1);
    assert(!output.enable); // 旧 cycle 即便恢复使能也不再驱动
    assert(dart_auto.state == DART_AUTO_DONE);
    ++cycle;
    Tick(1);
    assert(dart_auto.state == DART_AUTO_PREPARE);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);
}

static void TestSettling(void)
{
    Reset(0);
    Load();
    Track();
    feedback.motor_speed_dps[0] = defaults.motor_stop_speed_dps + 1;
    Tick(200);
    assert(dart_auto.state == DART_AUTO_LOAD); // 角度到位但速度未降下不能进入下一步
    feedback.motor_speed_dps[0] = 0;
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS - 1);
    feedback.motor_angle_deg[1] += defaults.motor_tolerance_deg * 2;
    Tick(1);
    assert(dart_auto.state == DART_AUTO_LOAD);
    Track();
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS - 1);
    assert(dart_auto.state == DART_AUTO_LOAD); // 不连续的到位时间不能相加
    Tick(1);
    assert(dart_auto.state == DART_AUTO_AIM);
    Track();
    feedback.yaw_speed_dps = defaults.yaw_stop_speed_dps * 2;
    Tick(200);
    assert(dart_auto.state == DART_AUTO_AIM);
    feedback.yaw_speed_dps = 0;
    feedback.motor_angle_deg[0] += defaults.motor_tolerance_deg * 2;
    Tick(200);
    assert(dart_auto.state == DART_AUTO_AIM); // 3/yaw 到位也要验证 1/2 仍然保持
    Track();
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS);
    assert(dart_auto.state == DART_AUTO_RELEASE);
}

static void TestFaultsAndTrigger(void)
{
    Reset(0);
    feedback.ready = 0;
    Tick(0);
    assert(dart_auto.state == DART_AUTO_FAULT);
    assert(dart_auto.fault == DART_AUTO_FAULT_NOT_READY && !output.enable);
    feedback.ready = 1;
    Tick(500);
    assert(dart_auto.state == DART_AUTO_FAULT); // 恢复通信不能补发

    Reset(0);
    Start();
    feedback.motor_speed_dps[2] = NAN;
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_FEEDBACK && !output.enable);

    Reset(0);
    Aim();
    feedback.yaw_angle_deg = INFINITY;
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_FEEDBACK && !output.enable);

    Reset(0);
    Load();
    Tick(DART_AUTO_STAGE_TIMEOUT_MS);
    assert(dart_auto.fault == DART_AUTO_FAULT_TIMEOUT && !output.enable);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);

    Reset(0);
    Release();
    feedback.motor_angle_deg[1] += defaults.motor_tolerance_deg * 2;
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_POSITION_LOST && !output.enable);
    assert(!dart_auto.release_started);

    Reset(0);
    Release();
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS);
    assert(dart_auto.release_started);
    feedback.yaw_speed_dps = defaults.yaw_stop_speed_dps * 2;
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_POSITION_LOST && !output.enable);

    Reset(0);
    Load();
    feedback.ready = 0;
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_NOT_READY && !output.enable);

    Reset(0);
    Start();
    ++cycle;
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_CYCLE_CHANGED && !output.enable);

    Reset(0);
    cycle = 0;
    Tick(0);
    assert(dart_auto.state == DART_AUTO_IDLE && !output.enable);

    Reset(0);
    DartAutoUpdate(0, cycle, &feedback, now, &output);
    Tick(1);
    assert(dart_auto.state == DART_AUTO_IDLE && !output.enable); // disabled 消耗收到的 cycle

    Reset(0);
    Start();
    DartAutoAbort();
    Tick(1);
    assert(dart_auto.state == DART_AUTO_IDLE && !output.enable);
}

static void TestStageTimeouts(void)
{
    Reset(0);
    Start();
    Tick(DART_AUTO_STAGE_TIMEOUT_MS);
    assert(dart_auto.fault == DART_AUTO_FAULT_TIMEOUT && !output.enable);

    Reset(0);
    Aim();
    Tick(DART_AUTO_STAGE_TIMEOUT_MS);
    assert(dart_auto.fault == DART_AUTO_FAULT_TIMEOUT && !output.enable);
    assert(output.servo_angle_deg == DART_SERVO_READY_ANGLE_DEG);

    Reset(0);
    Release();
    Tick(DART_AUTO_STAGE_TIMEOUT_MS);
    assert(dart_auto.fault == DART_AUTO_FAULT_TIMEOUT && !output.enable);
    assert(!dart_auto.release_started); // 任务卡顿后不能跳过检查补发舵机动作

    Reset(0);
    Release();
    Tick(1);
    Tick(DART_AUTO_SETTLE_MS);
    Tick(DART_AUTO_RELEASE_MS);
    assert(dart_auto.state == DART_AUTO_DONE);
    ++cycle; // 完成后也必须先停机，再允许新周期
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_CYCLE_CHANGED && !output.enable);
}

static void TestConfigSnapshot(void)
{
    Reset(0);
    Start();
    dart_auto_config.motor_target_deg[0] = 10;
    dart_auto_config.yaw_target_deg = NAN;
    dart_auto_config.motor_speed_limit_dps[1] = 0;
    Tick(1);
    Tick(DART_AUTO_PREPARE_MS);
    assert(dart_auto.state == DART_AUTO_LOAD);
    assert(output.motor_target_deg[0] == defaults.motor_target_deg[0]);
    assert(output.motor_speed_limit_dps[1] == defaults.motor_speed_limit_dps[1]);
    assert(dart_auto.active_config.yaw_target_deg == defaults.yaw_target_deg);
    DartAutoUpdate(0, cycle, &feedback, now, &output);
    ++cycle;
    Tick(1);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_CONFIG && !output.enable);

    Reset(0);
    dart_auto_config.yaw_target_deg = DART_YAW_MAX_ANGLE_DEG + 1.0f;
    Tick(0);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_CONFIG && !output.enable);

    Reset(0);
    dart_auto_config.stage_timeout_ms = 0;
    Tick(0);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_CONFIG && !output.enable);

    Reset(0);
    dart_auto_config.motor_target_deg[2] = NAN;
    Tick(0);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_CONFIG && !output.enable);

    Reset(0);
    dart_auto_config.motor_speed_limit_dps[1] = -1;
    Tick(0);
    assert(dart_auto.fault == DART_AUTO_FAULT_INVALID_CONFIG && !output.enable);
}

int main(void)
{
    defaults = dart_auto_config;
    assert(DART_SERVO_READY_ANGLE_DEG == DART_SERVO_HIGH_ANGLE_DEG);
    assert(DART_SERVO_FIRE_ANGLE_DEG == DART_SERVO_LOW_ANGLE_DEG);
    assert(DART_SERVO_FIRE_ANGLE_DEG < DART_SERVO_READY_ANGLE_DEG);
    FullCycle(0);
    FullCycle(UINT32_MAX - 200u);
    TestSettling();
    TestFaultsAndTrigger();
    TestStageTimeouts();
    TestConfigSnapshot();
    puts("dart_auto: sequence, settling, trigger, feedback, faults, snapshot and timer wrap passed");
    return 0;
}
