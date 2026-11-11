#include "dart_auto.h"
#include "robot_def.h"

#include <math.h>
#include <string.h>

volatile DartAutoConfig dart_auto_config = {
    .motor_target_deg = {DART_MOTOR_12_TARGET_ANGLE_DEG,
                         DART_MOTOR_12_TARGET_ANGLE_DEG,
                         DART_MOTOR_3_TARGET_ANGLE_DEG},
    .motor_speed_limit_dps = {DART_MOTOR_12_MOVE_SPEED_DPS,
                              DART_MOTOR_12_MOVE_SPEED_DPS,
                              DART_MOTOR_3_MOVE_SPEED_DPS},
    .yaw_target_deg = DART_AUTO_YAW_TARGET_DEG,
    .motor_tolerance_deg = DART_AUTO_MOTOR_TOLERANCE_DEG,
    .motor_stop_speed_dps = DART_AUTO_MOTOR_STOP_SPEED_DPS,
    .yaw_tolerance_deg = DART_AUTO_YAW_TOLERANCE_DEG,
    .yaw_stop_speed_dps = DART_AUTO_YAW_STOP_SPEED_DPS,
    .prepare_ms = DART_AUTO_PREPARE_MS,
    .settle_ms = DART_AUTO_SETTLE_MS,
    .release_ms = DART_AUTO_RELEASE_MS,
    .stage_timeout_ms = DART_AUTO_STAGE_TIMEOUT_MS,
};

volatile DartAutoStatus dart_auto;

static struct {
    DartAutoState state;
    DartAutoFault fault;
    uint32_t cycle_id;
    uint32_t cycle_started_ms;
    uint32_t stage_started_ms;
    uint32_t stable_started_ms;
    uint32_t release_started_ms;
    uint8_t stable;
    uint8_t release_started;
    uint8_t restart_armed;
    DartAutoConfig config;
    DartAutoOutput output;
} context;

static uint8_t Active(void)
{
    return context.state >= DART_AUTO_PREPARE && context.state <= DART_AUTO_RELEASE;
}

static uint8_t PositiveFinite(float value)
{
    return isfinite(value) && value > 0.0f;
}

static uint8_t ValidConfig(const DartAutoConfig *config)
{
    for (unsigned i = 0; i < 3; ++i) {
        if (!isfinite(config->motor_target_deg[i]) ||
            !PositiveFinite(config->motor_speed_limit_dps[i]))
            return 0;
    }
    // 自动目标必须能实际到达；不能把超界目标下发后依赖执行层静默夹紧。
    if (!isfinite(config->yaw_target_deg) || fabsf(config->yaw_target_deg) >= 89.0f ||
        config->yaw_target_deg < DART_YAW_MIN_ANGLE_DEG ||
        config->yaw_target_deg > DART_YAW_MAX_ANGLE_DEG ||
        !PositiveFinite(DART_YAW_PIVOT_DISTANCE_MM) ||
        !PositiveFinite(config->motor_tolerance_deg) ||
        !PositiveFinite(config->motor_stop_speed_dps) ||
        !PositiveFinite(config->yaw_tolerance_deg) ||
        !PositiveFinite(config->yaw_stop_speed_dps))
        return 0;
    float travel_mm = DART_YAW_PIVOT_DISTANCE_MM * tanf(config->yaw_target_deg * 0.01745329252f);
    if (!isfinite(travel_mm) || travel_mm < DART_YAW_MIN_TRAVEL_MM || travel_mm > DART_YAW_MAX_TRAVEL_MM)
        return 0;
    // 用无符号差值处理时间回绕；单阶段时间限定在半周期内。
    return config->prepare_ms > 0 && config->settle_ms > 0 && config->release_ms > 0 &&
           config->stage_timeout_ms < UINT32_MAX / 2u &&
           config->stage_timeout_ms > config->prepare_ms &&
           config->stage_timeout_ms > config->settle_ms &&
           config->release_ms < config->stage_timeout_ms - config->settle_ms;
}

static DartAutoFault CheckFeedback(const DartAutoFeedback *feedback)
{
    if (feedback == NULL || !feedback->ready)
        return DART_AUTO_FAULT_NOT_READY;
    for (unsigned i = 0; i < 3; ++i) {
        if (!isfinite(feedback->motor_angle_deg[i]) || !isfinite(feedback->motor_speed_dps[i]))
            return DART_AUTO_FAULT_INVALID_FEEDBACK;
    }
    if (!isfinite(feedback->yaw_angle_deg) || !isfinite(feedback->yaw_speed_dps))
        return DART_AUTO_FAULT_INVALID_FEEDBACK;
    return DART_AUTO_FAULT_NONE;
}

static uint8_t AtTarget(const DartAutoFeedback *feedback)
{
    for (unsigned i = 0; i < 3; ++i) {
        if (fabsf(feedback->motor_angle_deg[i] - context.output.motor_target_deg[i]) >
                context.config.motor_tolerance_deg ||
            fabsf(feedback->motor_speed_dps[i]) > context.config.motor_stop_speed_dps)
            return 0;
    }
    return fabsf(feedback->yaw_angle_deg - context.output.yaw_target_deg) <=
               context.config.yaw_tolerance_deg &&
           fabsf(feedback->yaw_speed_dps) <= context.config.yaw_stop_speed_dps;
}

static void SetState(DartAutoState state, uint32_t now_ms)
{
    context.state = state;
    context.stage_started_ms = now_ms;
    context.stable = 0;
}

static void Fault(DartAutoFault fault, uint32_t now_ms)
{
    context.fault = fault;
    context.output.enable = 0;
    SetState(DART_AUTO_FAULT, now_ms);
}

static uint8_t Settled(uint8_t at_target, uint32_t now_ms)
{
    if (!at_target) {
        context.stable = 0;
        return 0;
    }
    if (!context.stable) {
        context.stable = 1;
        context.stable_started_ms = now_ms;
    }
    return (uint32_t)(now_ms - context.stable_started_ms) >= context.config.settle_ms;
}

static void Publish(uint32_t now_ms, DartAutoOutput *output)
{
    static const uint8_t progress[] = {0, 10, 30, 60, 85, 100, 0};
    dart_auto.state = context.state;
    dart_auto.fault = context.fault;
    dart_auto.cycle_id = context.cycle_id;
    dart_auto.elapsed_ms = context.cycle_id ? (uint32_t)(now_ms - context.cycle_started_ms) : 0;
    dart_auto.stage_elapsed_ms = context.cycle_id ? (uint32_t)(now_ms - context.stage_started_ms) : 0;
    dart_auto.stable_elapsed_ms = context.stable ? (uint32_t)(now_ms - context.stable_started_ms) : 0;
    dart_auto.progress_percent = progress[context.state];
    dart_auto.release_started = context.release_started;
    dart_auto.active_config = context.config;
    if (output != NULL)
        *output = context.output;
}

void DartAutoInit(void)
{
    memset(&context, 0, sizeof(context));
    context.restart_armed = 1;
    context.output.servo_angle_deg = DART_SERVO_READY_ANGLE_DEG;
    Publish(0, NULL);
}

void DartAutoAbort(void)
{
    context.output.enable = 0;
    context.stable = 0;
    if (context.state != DART_AUTO_FAULT && context.state != DART_AUTO_DONE)
        context.state = DART_AUTO_IDLE;
    dart_auto.state = context.state;
    dart_auto.stable_elapsed_ms = 0;
}

void DartAutoUpdate(uint8_t enabled, uint32_t cycle_id,
                    const DartAutoFeedback *feedback, uint32_t now_ms,
                    DartAutoOutput *output)
{
    if (!enabled) {
        DartAutoAbort();
        context.restart_armed = 1;
        if (context.cycle_id != cycle_id) {
            context.cycle_id = cycle_id;
            context.cycle_started_ms = now_ms;
            context.stage_started_ms = now_ms;
        }
        Publish(now_ms, output);
        return;
    }
    if (cycle_id == 0) {
        DartAutoAbort();
        Publish(now_ms, output);
        return;
    }
    if (context.cycle_id != cycle_id && !context.restart_armed) {
        // 正常发射必须先停机再给新 cycle，不能在运动中重新复位舵机。
        context.cycle_id = cycle_id;
        Fault(DART_AUTO_FAULT_CYCLE_CHANGED, now_ms);
        Publish(now_ms, output);
        return;
    }
    if (context.cycle_id != cycle_id) {
        context.cycle_id = cycle_id; // 在验证前消耗触发，故障也不能自动重试。
        context.restart_armed = 0;
        context.cycle_started_ms = now_ms;
        context.stage_started_ms = now_ms;
        context.fault = DART_AUTO_FAULT_NONE;
        context.release_started = 0;
        context.config = dart_auto_config;
        context.output.enable = 0;
        if (!ValidConfig(&context.config)) {
            Fault(DART_AUTO_FAULT_INVALID_CONFIG, now_ms);
        } else {
            DartAutoFault fault = CheckFeedback(feedback);
            if (fault != DART_AUTO_FAULT_NONE) {
                Fault(fault, now_ms);
            } else {
                for (unsigned i = 0; i < 3; ++i) {
                    context.output.motor_target_deg[i] = feedback->motor_angle_deg[i];
                    context.output.motor_speed_limit_dps[i] = context.config.motor_speed_limit_dps[i];
                }
                context.output.yaw_target_deg = feedback->yaw_angle_deg;
                context.output.servo_angle_deg = DART_SERVO_READY_ANGLE_DEG;
                context.output.enable = 1;
                SetState(DART_AUTO_PREPARE, now_ms);
            }
        }
        Publish(now_ms, output);
        return;
    }
    if (Active() || (context.state == DART_AUTO_DONE && context.output.enable)) {
        DartAutoFault fault = CheckFeedback(feedback);
        if (fault != DART_AUTO_FAULT_NONE) {
            Fault(fault, now_ms);
        } else if (Active() &&
                   (uint32_t)(now_ms - context.stage_started_ms) >= context.config.stage_timeout_ms) {
            Fault(DART_AUTO_FAULT_TIMEOUT, now_ms);
        } else {
            uint8_t at_target = AtTarget(feedback);
            switch (context.state) {
            case DART_AUTO_PREPARE:
                if (Settled(at_target, now_ms) &&
                    (uint32_t)(now_ms - context.stage_started_ms) >= context.config.prepare_ms) {
                    context.output.motor_target_deg[0] = context.config.motor_target_deg[0];
                    context.output.motor_target_deg[1] = context.config.motor_target_deg[1];
                    SetState(DART_AUTO_LOAD, now_ms);
                }
                break;
            case DART_AUTO_LOAD:
                if (Settled(at_target, now_ms)) {
                    context.output.motor_target_deg[2] = context.config.motor_target_deg[2];
                    context.output.yaw_target_deg = context.config.yaw_target_deg;
                    SetState(DART_AUTO_AIM, now_ms);
                }
                break;
            case DART_AUTO_AIM:
                if (Settled(at_target, now_ms))
                    SetState(DART_AUTO_RELEASE, now_ms);
                break;
            case DART_AUTO_RELEASE:
                if (!at_target) {
                    Fault(DART_AUTO_FAULT_POSITION_LOST, now_ms);
                } else if (!context.release_started) {
                    // 再稳定保持准备角一段时间，之后才输出释放角。
                    if (Settled(1, now_ms)) {
                        context.release_started = 1;
                        context.release_started_ms = now_ms;
                        context.output.servo_angle_deg = DART_SERVO_FIRE_ANGLE_DEG;
                    }
                } else if ((uint32_t)(now_ms - context.release_started_ms) >= context.config.release_ms) {
                    SetState(DART_AUTO_DONE, now_ms);
                }
                break;
            default:
                break;
            }
        }
    }
    Publish(now_ms, output);
}
