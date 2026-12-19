#include "dart_auto.h"
#include "robot_def.h"

#include <math.h>
#include <string.h>

volatile DartAutoConfig dart_auto_config = {
    .motor_travel_deg = {DART_AUTO_MOTOR_1_TRAVEL_DEG, DART_AUTO_MOTOR_2_TRAVEL_DEG},
    .motor_speed_limit_dps = {DART_AUTO_MOTOR_12_MAX_SPEED_DPS,
                             DART_AUTO_MOTOR_12_MAX_SPEED_DPS, DART_MOTOR_3_MOVE_SPEED_DPS},
    .motor_12_return_speed_dps = DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS,
    .correction_max_speed_dps = DART_AUTO_CORRECTION_MAX_SPEED_DPS,
    .brake_decel_dps2 = DART_AUTO_BRAKE_DECEL_DPS2,
    .position_overrun_deg = DART_AUTO_POSITION_OVERRUN_DEG,
    .move_ms = DART_AUTO_MOVE_MS,
    .return_ms = DART_AUTO_RETURN_MS,
    .ramp_ms = DART_AUTO_RAMP_MS,
    .motion_grace_ms = DART_AUTO_MOTION_GRACE_MS,
    .motor_tolerance_deg = DART_AUTO_MOTOR_TOLERANCE_DEG,
    .motor_stop_speed_dps = DART_AUTO_MOTOR_STOP_SPEED_DPS,
    .yaw_tolerance_deg = DART_AUTO_YAW_TOLERANCE_DEG,
    .yaw_stop_speed_dps = DART_AUTO_YAW_STOP_SPEED_DPS,
    .prepare_ms = DART_AUTO_PREPARE_MS,
    .cock_ms = DART_AUTO_COCK_MS,
    .feed_down_angle_deg = {DART_FEED_SERVO_1_DOWN_ANGLE_DEG, DART_FEED_SERVO_2_DOWN_ANGLE_DEG,
                            DART_FEED_SERVO_3_LOCK_ANGLE_DEG},
    .feed_up_angle_deg = {DART_FEED_SERVO_1_UP_ANGLE_DEG, DART_FEED_SERVO_2_UP_ANGLE_DEG,
                          DART_FEED_SERVO_3_RELEASE_ANGLE_DEG},
    .feed_down_ms = DART_FEED_DOWN_WAIT_MS,
    .feed_up_ms = DART_FEED_UP_WAIT_MS,
    .settle_ms = DART_AUTO_SETTLE_MS,
    .release_ms = DART_AUTO_RELEASE_MS,
    .stage_timeout_ms = DART_AUTO_STAGE_TIMEOUT_MS,
};

volatile DartAutoStatus dart_auto;
volatile DartReturnDebug dart_return;
_Static_assert(DART_AUTO_FF_FADE_LEAD_DEG > 0.0f, "Invalid feedforward fade distance");

static struct {
    DartAutoState state;
    DartAutoFault fault;
    uint32_t cycle_id;
    uint32_t cycle_started_ms;
    uint32_t stage_started_ms;
    uint32_t stable_started_ms;
    uint32_t cock_last_stopped_ms;
    uint32_t manual_release_id;
    uint32_t completed_cycles;
    float home_angle_deg[3];
    float home_yaw_deg;
    float load_target_deg[2];
    float motion_start_deg[2];
    float motion_goal_deg[2];
    float tracking_error_deg[2];
    float sync_error_deg;
    uint32_t motion_started_ms;
    uint32_t last_update_ms;
    uint32_t motion_elapsed_ms;
    uint32_t last_move_ms;
    uint32_t last_return_ms;
    uint8_t stable;
    uint8_t release_started;
    uint8_t restart_armed;
    uint8_t home_valid;
    uint8_t recovery_required;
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
    if (config->feed_down_angle_deg[0] > DART_FEED_SERVO_1_MAX_ANGLE_DEG ||
        config->feed_up_angle_deg[0] > DART_FEED_SERVO_1_MAX_ANGLE_DEG ||
        config->feed_down_angle_deg[1] > DART_FEED_SERVO_2_MAX_ANGLE_DEG ||
        config->feed_up_angle_deg[1] > DART_FEED_SERVO_2_MAX_ANGLE_DEG ||
        config->feed_down_angle_deg[2] > DART_FEED_SERVO_3_MAX_ANGLE_DEG ||
        config->feed_up_angle_deg[2] > DART_FEED_SERVO_3_MAX_ANGLE_DEG)
        return 0;
    for (unsigned i = 0; i < 2; ++i)
        if (!isfinite(config->motor_travel_deg[i]) ||
            fabsf(config->motor_travel_deg[i]) > DART_AUTO_MAX_TRAVEL_DEG ||
            config->motor_speed_limit_dps[i] > DART_AUTO_MOTOR_12_MAX_SPEED_DPS) return 0;
    for (unsigned i = 0; i < 3; ++i)
        if (!PositiveFinite(config->motor_speed_limit_dps[i])) return 0;
    if (!PositiveFinite(config->correction_max_speed_dps) ||
        !PositiveFinite(config->brake_decel_dps2) ||
        !PositiveFinite(config->position_overrun_deg) ||
        config->position_overrun_deg < config->motor_tolerance_deg ||
        config->motor_12_return_speed_dps > DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS ||
        !PositiveFinite(config->motor_12_return_speed_dps) ||
        !PositiveFinite(config->motor_tolerance_deg) ||
        !PositiveFinite(config->motor_stop_speed_dps) ||
        !PositiveFinite(config->yaw_tolerance_deg) ||
        !PositiveFinite(config->yaw_stop_speed_dps))
        return 0;
    if (config->ramp_ms == 0 || config->move_ms <= config->settle_ms ||
        config->return_ms <= config->settle_ms ||
        config->motion_grace_ms == 0 || config->motion_grace_ms >= config->stage_timeout_ms)
        return 0;
    const uint32_t times[2] = {config->move_ms, config->return_ms};
    for (unsigned phase = 0; phase < 2; ++phase) {
        uint32_t duration = times[phase] - config->settle_ms;
        if (duration >= config->stage_timeout_ms - config->motion_grace_ms ||
            config->ramp_ms > duration / 2u) return 0;
        float ramp_s = config->ramp_ms * 0.001f;
        float cruise_denominator_s = (duration - config->ramp_ms) * 0.001f;
        for (unsigned i = 0; i < 2; ++i) {
            float peak = fabsf(config->motor_travel_deg[i]) / cruise_denominator_s;
            float limit = phase ? config->motor_12_return_speed_dps : config->motor_speed_limit_dps[i];
            // 预留位置修正余量；不可静默截速而仍按配置时间推进阶段。
            if (!isfinite(peak) || peak >= limit || peak / ramp_s > config->brake_decel_dps2)
                return 0;
        }
    }
    // 用无符号差值处理时间回绕；单阶段时间限定在半周期内。
    return config->prepare_ms > 0 && config->cock_ms > 0 &&
           config->settle_ms > 0 && config->release_ms > 0 &&
           config->feed_down_ms > 0 && config->feed_up_ms > 0 &&
           config->stage_timeout_ms < UINT32_MAX / 2u &&
           config->stage_timeout_ms > config->prepare_ms &&
           config->stage_timeout_ms > config->cock_ms &&
           config->stage_timeout_ms > config->feed_down_ms &&
           config->stage_timeout_ms > config->feed_up_ms &&
           config->stage_timeout_ms > config->settle_ms &&
           config->stage_timeout_ms > config->release_ms;
}

static DartAutoFault CheckFeedback(const DartAutoFeedback *feedback)
{
    if (feedback == NULL || !feedback->ready)
        return DART_AUTO_FAULT_NOT_READY;
    for (unsigned i = 0; i < 3; ++i)
        if (!isfinite(feedback->motor_angle_deg[i]) || !isfinite(feedback->motor_speed_dps[i]))
            return DART_AUTO_FAULT_INVALID_FEEDBACK;
    if (!isfinite(feedback->yaw_angle_deg) || !isfinite(feedback->yaw_speed_dps))
        return DART_AUTO_FAULT_INVALID_FEEDBACK;
    return DART_AUTO_FAULT_NONE;
}

// 单独判断 1/2 速度，扣回时仅允许这两路的短时速度扰动。
static uint8_t PositionHeld(const DartAutoFeedback *feedback)
{
    for (unsigned i = 0; i < 3; ++i)
        if (fabsf(feedback->motor_angle_deg[i] -
                   ((context.state == DART_AUTO_LOAD || context.state == DART_AUTO_RETURN_HOME) && i < 2 ?
                    context.motion_goal_deg[i] : context.output.motor_target_deg[i])) >
                context.config.motor_tolerance_deg ||
            (i == 2 && fabsf(feedback->motor_speed_dps[i]) > context.config.motor_stop_speed_dps))
            return 0;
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

void DartAutoRecordStop(DartStopReason reason, uint32_t now_ms)
{
    if (!Active() || dart_return.stop_reason != DART_STOP_NONE) return;
    dart_return.stop_stage = context.state;
    dart_return.stop_stage_ms = now_ms - context.stage_started_ms;
    dart_return.stop_fault = context.fault;
    dart_return.stop_reason = reason;
}

static void Fault(DartAutoFault fault, uint32_t now_ms)
{
    context.recovery_required = 1;
    context.fault = fault;
    DartAutoRecordStop(fault == DART_AUTO_FAULT_NOT_READY || fault == DART_AUTO_FAULT_INVALID_FEEDBACK ?
                       DART_STOP_FEEDBACK : DART_STOP_AUTO_FAULT, now_ms);
    if (Active()) dart_return.stop_fault = fault;
    context.output.enable = 0;
    memset(context.output.motor_speed_ff_dps, 0, sizeof(context.output.motor_speed_ff_dps));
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

// 两台共享同一时间进度，位置与速度参考均不跨越起终点。
static void StartMotion(const DartAutoFeedback *feedback, const float goal[2], uint32_t now_ms)
{
    context.motion_started_ms = now_ms;
    context.motion_elapsed_ms = 0;
    for (unsigned i = 0; i < 2; ++i) {
        context.motion_start_deg[i] = feedback->motor_angle_deg[i];
        context.motion_goal_deg[i] = goal[i];
        if (context.state == DART_AUTO_COCK) {
            float travel = goal[i] - context.motion_start_deg[i];
            context.output.return_direction[i] = (travel > 0) - (travel < 0);
        }
        context.output.motor_target_deg[i] = feedback->motor_angle_deg[i];
        context.output.motor_speed_ff_dps[i] = 0;
    }
}

static DartAutoFault TravelGuard(const DartAutoFeedback *feedback)
{
    float progress[2] = {0};
    float distance[2];
    for (unsigned i = 0; i < 2; ++i) {
        float low = fminf(context.home_angle_deg[i], context.load_target_deg[i]);
        float high = fmaxf(context.home_angle_deg[i], context.load_target_deg[i]);
        float actual = feedback->motor_angle_deg[i];
        if (actual < low - context.config.position_overrun_deg ||
            actual > high + context.config.position_overrun_deg)
            return DART_AUTO_FAULT_TRAVEL_LIMIT;
        distance[i] = context.load_target_deg[i] - context.home_angle_deg[i];
        if (fabsf(distance[i]) > context.config.motor_tolerance_deg)
            progress[i] = (actual - context.home_angle_deg[i]) / distance[i];
    }
    context.sync_error_deg = 0;
    if (fabsf(distance[0]) > context.config.motor_tolerance_deg &&
        fabsf(distance[1]) > context.config.motor_tolerance_deg) {
        context.sync_error_deg = fabsf(progress[0] - progress[1]) *
                                 fminf(fabsf(distance[0]), fabsf(distance[1]));
        // 弹簧负载可能造成暂时不同步，仅记录，不以此判定碰撞停机。
    }
    return DART_AUTO_FAULT_NONE;
}

static uint32_t MotionDuration(void)
{
    return (context.state == DART_AUTO_LOAD ? context.config.move_ms : context.config.return_ms) -
            context.config.settle_ms;
}

static void ObserveReturn(const DartAutoFeedback *feedback, uint32_t now_ms)
{
    for (unsigned i = 0; i < 2; ++i) {
        float speed = fabsf(feedback->motor_speed_dps[i]);
        if (speed > dart_return.peak_speed_dps[i]) {
            dart_return.peak_speed_dps[i] = speed;
            dart_return.peak_speed_at_ms[i] = now_ms - context.motion_started_ms;
        }
        float remaining = context.motion_goal_deg[i] - feedback->motor_angle_deg[i];
        if (!dart_return.first_arrival_ms[i] &&
            remaining * context.output.return_direction[i] <= context.config.motor_tolerance_deg)
            dart_return.first_arrival_ms[i] = now_ms - context.motion_started_ms;
    }
}

static DartAutoFault UpdateMotion(const DartAutoFeedback *feedback, uint32_t now_ms)
{
    uint32_t elapsed = now_ms - context.motion_started_ms;
    uint32_t duration = MotionDuration();
    context.motion_elapsed_ms = elapsed;
    if (elapsed >= duration + context.config.settle_ms + context.config.motion_grace_ms)
        return DART_AUTO_FAULT_MOTION_TIMEOUT;
    float total_s = duration * 0.001f;
    float ramp_s = context.config.ramp_ms * 0.001f;
    float t = fminf(elapsed * 0.001f, total_s);
    float u, rate;
    float peak_rate = 1.0f / (total_s - ramp_s);
    if (elapsed >= duration) {
        u = 1.0f; rate = 0;
    } else if (t < ramp_s) {
        rate = peak_rate * t / ramp_s;
        u = 0.5f * rate * t;
    } else if (t <= total_s - ramp_s) {
        rate = peak_rate;
        u = peak_rate * (t - 0.5f * ramp_s);
    } else {
        float remaining_s = total_s - t;
        rate = peak_rate * remaining_s / ramp_s;
        u = 1.0f - 0.5f * rate * remaining_s;
    }
    for (unsigned i = 0; i < 2; ++i) {
        float travel = context.motion_goal_deg[i] - context.motion_start_deg[i];
        float target = context.motion_start_deg[i] + travel * fmaxf(0, fminf(u, 1));
        float ff = travel * rate;
        float error = target - feedback->motor_angle_deg[i];
        context.tracking_error_deg[i] = error;
        if (context.state == DART_AUTO_RETURN_HOME) {
            float lead = -error * context.output.return_direction[i];
            if (lead > dart_return.max_lead_deg[i]) dart_return.max_lead_deg[i] = lead;
        }
        // 保留位置闭环修正；跟踪误差只发布到Ozone，不触发碰撞/堵转停机。
        float remaining = context.motion_goal_deg[i] - feedback->motor_angle_deg[i];
        float limit = context.state == DART_AUTO_LOAD ? context.config.motor_speed_limit_dps[i] :
                                                      context.config.motor_12_return_speed_dps;
        // 按实际剩余距离降低总速度上限；模型制动能力仍须机械实测确认。
        float braking_limit = sqrtf(2.0f * context.config.brake_decel_dps2 * fabsf(remaining));
        limit = fminf(limit, fmaxf(context.config.motor_stop_speed_dps, braking_limit));
        // 已到达/越过终点时撤去向外的前馈，只允许位置环朝终点修正。
        if (travel == 0 || remaining * travel <= 0) {
            ff = 0;
            target = context.motion_goal_deg[i];
        } else if (error * travel < 0.0f) {
            /* 弹簧等顺向负载把机构拉到规划轨迹前方（超前）：
             * 在 50 转子度内将速度前馈衰减至 0，避免继续顺向推速，
             * 让角度环与速度环全力反向制动拉住机构。 */
            float lead = fabsf(error);
            float scale = 1.0f - lead / DART_AUTO_FF_FADE_LEAD_DEG;
            ff = scale > 0.0f ? ff * scale : 0.0f;
        }
        context.output.motor_speed_ff_dps[i] = fmaxf(-limit, fminf(ff, limit));
        context.output.motor_target_deg[i] = target;
        context.output.motor_speed_limit_dps[i] = limit;
    }
    return DART_AUTO_FAULT_NONE;
}

static void BeginCycle(uint32_t now_ms)
{
    context.config = dart_auto_config;
    context.output.enable = 0;
    if (!ValidConfig(&context.config)) {
        Fault(DART_AUTO_FAULT_INVALID_CONFIG, now_ms);
        return;
    }
    // total_angle 为原始反馈；位置环使用经过 NORMAL/REVERSE 补偿的逻辑角度。
    const float direction[2] = {
        DART_MOTOR_1_REVERSE == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f,
        DART_MOTOR_2_REVERSE == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f,
    };
    for (unsigned i = 0; i < 2; ++i) {
        context.load_target_deg[i] = context.home_angle_deg[i] +
                                     direction[i] * context.config.motor_travel_deg[i];
        if (!isfinite(context.load_target_deg[i])) {
            Fault(DART_AUTO_FAULT_INVALID_CONFIG, now_ms);
            return;
        }
        float travel = context.home_angle_deg[i] - context.load_target_deg[i];
        context.output.return_direction[i] = (travel > 0) - (travel < 0);
    }
    context.cycle_started_ms = now_ms;
    dart_return = (DartReturnDebug){0};
    context.release_started = 0;
    context.motion_elapsed_ms = 0;
    context.sync_error_deg = 0;
    context.output.motor_correction_speed_limit_dps = context.config.correction_max_speed_dps;
    memset(context.output.motor_speed_ff_dps, 0, sizeof(context.output.motor_speed_ff_dps));
    memset(context.tracking_error_deg, 0, sizeof(context.tracking_error_deg));
    for (unsigned i = 0; i < 3; ++i) {
        context.output.motor_target_deg[i] = context.home_angle_deg[i];
        context.output.motor_speed_limit_dps[i] = context.config.motor_speed_limit_dps[i];
        context.output.feed_angle_deg[i] = context.config.feed_down_angle_deg[i];
    }
    context.output.yaw_target_deg = context.home_yaw_deg;
    context.output.servo_angle_deg = DART_SERVO_FIRE_ANGLE_DEG;
    context.output.enable = 1;
    SetState(DART_AUTO_PREPARE, now_ms);
}

static void Publish(uint32_t now_ms, DartAutoOutput *output)
{
    static const uint8_t progress[] = {
        [DART_AUTO_IDLE] = 0,
        [DART_AUTO_PREPARE] = 10,
        [DART_AUTO_FEED_UP] = 20,
        [DART_AUTO_LOAD] = 40,
        [DART_AUTO_COCK] = 55,
        [DART_AUTO_RETURN_HOME] = 70,
        [DART_AUTO_WAIT_RELEASE] = 85,
        [DART_AUTO_RELEASE] = 95,
        [DART_AUTO_FAULT] = 0,
    };
    dart_auto.state = context.state;
    dart_auto.fault = context.fault;
    dart_auto.cycle_id = context.cycle_id;
    dart_auto.elapsed_ms = context.cycle_id ? (uint32_t)(now_ms - context.cycle_started_ms) : 0;
    dart_auto.stage_elapsed_ms = context.cycle_id ? (uint32_t)(now_ms - context.stage_started_ms) : 0;
    dart_auto.stable_elapsed_ms = context.stable ? (uint32_t)(now_ms - context.stable_started_ms) : 0;
    dart_auto.progress_percent = progress[context.state];
    dart_auto.release_started = context.release_started;
    dart_auto.recovery_required = context.recovery_required;
    dart_auto.completed_cycles = context.completed_cycles;
    for (unsigned i = 0; i < 2; ++i) {
        dart_auto.home_angle_deg[i] = context.home_angle_deg[i];
        dart_auto.load_target_deg[i] = context.load_target_deg[i];
    }
    dart_auto.sync_error_deg = context.sync_error_deg;
    dart_auto.motion_elapsed_ms = context.motion_elapsed_ms;
    dart_auto.last_move_ms = context.last_move_ms;
    dart_auto.last_return_ms = context.last_return_ms;
    for (unsigned i = 0; i < 2; ++i) {
        dart_auto.trajectory_angle_deg[i] = context.output.motor_target_deg[i];
        dart_auto.trajectory_speed_dps[i] = context.output.motor_speed_ff_dps[i];
        dart_auto.tracking_error_deg[i] = context.tracking_error_deg[i];
    }
    dart_auto.active_config = context.config;
    context.output.state = context.state;
    if (output != NULL) *output = context.output;
}

void DartAutoInit(void)
{
    memset(&context, 0, sizeof(context));
    dart_return = (DartReturnDebug){0};
    context.restart_armed = 1;
    context.output.servo_angle_deg = DART_SERVO_FIRE_ANGLE_DEG;
    context.output.feed_angle_deg[0] = DART_FEED_SERVO_1_UP_ANGLE_DEG;
    context.output.feed_angle_deg[1] = DART_FEED_SERVO_2_UP_ANGLE_DEG;
    context.output.feed_angle_deg[2] = DART_FEED_SERVO_3_RELEASE_ANGLE_DEG;
    Publish(0, NULL);
}

void DartAutoAbort(void)
{
    if (context.state >= DART_AUTO_LOAD && context.state <= DART_AUTO_RELEASE) {
        context.recovery_required = 1;
        context.state = DART_AUTO_FAULT;
        context.fault = DART_AUTO_FAULT_RECOVERY_REQUIRED;
        dart_return.stop_fault = context.fault;
    }
    context.output.enable = 0;
    memset(context.output.motor_speed_ff_dps, 0, sizeof(context.output.motor_speed_ff_dps));
    context.stable = 0;
    if (context.state != DART_AUTO_FAULT) context.state = DART_AUTO_IDLE;
    dart_auto.state = context.state;
    dart_auto.fault = context.fault;
    dart_auto.recovery_required = context.recovery_required;
    dart_auto.stable_elapsed_ms = 0;
}

// 执行层仅在禁能、人工请求、反馈有效且静止时调用。保留已消耗的启动号。
void DartAutoConfirmHome(void)
{
    if (Active()) return;
    context.recovery_required = 0;
    context.home_valid = 1;
    context.home_angle_deg[0] = context.home_angle_deg[1] = 0;
    context.fault = DART_AUTO_FAULT_NONE;
    context.state = DART_AUTO_IDLE;
    context.release_started = 0;
    context.restart_armed = 1;
    dart_auto.state = DART_AUTO_IDLE;
    dart_auto.fault = DART_AUTO_FAULT_NONE;
    dart_auto.recovery_required = dart_auto.release_started = 0;
    dart_auto.home_angle_deg[0] = dart_auto.home_angle_deg[1] = 0;
}

void DartAutoFailOutput(uint32_t now_ms, DartAutoOutput *output)
{
    Fault(DART_AUTO_FAULT_OUTPUT, now_ms);
    Publish(now_ms, output);
}

void DartAutoUpdate(uint8_t enabled, uint32_t cycle_id,
                    const DartAutoFeedback *feedback, uint32_t now_ms,
                    DartAutoOutput *output)
{
    if (!enabled || cycle_id == 0) DartAutoRecordStop(DART_STOP_CANCEL, now_ms);
    if (!enabled) {
        DartAutoAbort();
        context.restart_armed = 1;
        if (cycle_id && context.cycle_id != cycle_id) {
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
        context.cycle_id = cycle_id;
        Fault(DART_AUTO_FAULT_CYCLE_CHANGED, now_ms);
        Publish(now_ms, output);
        return;
    }
    if (context.cycle_id != cycle_id) {
        context.cycle_id = cycle_id; // 在验证前消耗触发，故障也不能自动重试。
        context.restart_armed = 0;
        if (context.recovery_required) {
            // 保留最初故障码，反复拨上档只消耗启动沿。
            Publish(now_ms, output);
            return;
        }
        dart_return = (DartReturnDebug){0};
        context.cycle_started_ms = now_ms;
        context.stage_started_ms = now_ms;
        context.fault = DART_AUTO_FAULT_NONE;
        context.completed_cycles = 0;
        context.last_move_ms = context.last_return_ms = 0;
        context.release_started = 0;
        DartAutoFault fault = CheckFeedback(feedback);
        if (fault == DART_AUTO_FAULT_NONE) {
            for (unsigned i = 0; i < 2; ++i) {
                if (fabsf(feedback->motor_speed_dps[i]) > DART_AUTO_MOTOR_STOP_SPEED_DPS ||
                    (context.home_valid && fabsf(feedback->motor_angle_deg[i] - context.home_angle_deg[i]) >
                                           DART_AUTO_MOTOR_TOLERANCE_DEG))
                    fault = DART_AUTO_FAULT_RECOVERY_REQUIRED;
            }
        }
        if (fault != DART_AUTO_FAULT_NONE) {
            Fault(fault, now_ms);
        } else {
            if (!context.home_valid) {
                memcpy(context.home_angle_deg, feedback->motor_angle_deg, sizeof(context.home_angle_deg));
                context.home_valid = 1;
            }
            context.home_angle_deg[2] = feedback->motor_angle_deg[2];
            context.home_yaw_deg = feedback->yaw_angle_deg;
            context.last_update_ms = now_ms;
            BeginCycle(now_ms);
        }
        Publish(now_ms, output);
        return;
    }
    if (Active()) {
        uint32_t gap_ms = now_ms - context.last_update_ms;
        context.last_update_ms = now_ms;
        DartAutoFault fault = CheckFeedback(feedback);
        if (fault != DART_AUTO_FAULT_NONE) {
            Fault(fault, now_ms);
        } else if (context.state != DART_AUTO_WAIT_RELEASE &&
                   (uint32_t)(now_ms - context.stage_started_ms) >= context.config.stage_timeout_ms) {
            Fault(DART_AUTO_FAULT_TIMEOUT, now_ms);
        } else if (gap_ms > DART_COMMAND_TIMEOUT_MS) {
            Fault(DART_AUTO_FAULT_SCHEDULER_GAP, now_ms);
        } else {
            if (context.state == DART_AUTO_RETURN_HOME) ObserveReturn(feedback, now_ms);
            fault = TravelGuard(feedback);
            if (fault == DART_AUTO_FAULT_NONE &&
                (context.state == DART_AUTO_LOAD || context.state == DART_AUTO_RETURN_HOME))
                fault = UpdateMotion(feedback, now_ms);
            if (fault != DART_AUTO_FAULT_NONE) {
                Fault(fault, now_ms);
                Publish(now_ms, output);
                return;
            }
            uint8_t held = PositionHeld(feedback);
            uint8_t at_target = held &&
                fabsf(feedback->motor_speed_dps[0]) <= context.config.motor_stop_speed_dps &&
                fabsf(feedback->motor_speed_dps[1]) <= context.config.motor_stop_speed_dps;
            switch (context.state) {
            case DART_AUTO_PREPARE:
                if (Settled(at_target, now_ms) &&
                    (uint32_t)(now_ms - context.stage_started_ms) >= context.config.prepare_ms &&
                    (uint32_t)(now_ms - context.stage_started_ms) >= context.config.feed_down_ms) {
                    context.output.feed_angle_deg[0] = context.config.feed_up_angle_deg[0];
                    context.output.feed_angle_deg[1] = context.config.feed_up_angle_deg[1];
                    SetState(DART_AUTO_FEED_UP, now_ms);
                }
                break;
            case DART_AUTO_FEED_UP:
                if (Settled(at_target, now_ms) &&
                    (uint32_t)(now_ms - context.stage_started_ms) >= context.config.feed_up_ms) {
                    context.output.feed_angle_deg[2] = context.config.feed_up_angle_deg[2];
                    StartMotion(feedback, context.load_target_deg, now_ms);
                    SetState(DART_AUTO_LOAD, now_ms);
                }
                break;
            case DART_AUTO_LOAD:
                if (Settled(at_target && context.motion_elapsed_ms >= MotionDuration(), now_ms)) {
                    context.last_move_ms = now_ms - context.motion_started_ms;
                    context.output.servo_angle_deg = DART_SERVO_READY_ANGLE_DEG;
                    SetState(DART_AUTO_COCK, now_ms);
                    context.cock_last_stopped_ms = now_ms;
                    context.stable = 1; // 沿用下行末段已通过的连续稳定时间
                }
                break;
            case DART_AUTO_COCK:
                if (!held || now_ms - context.stage_started_ms >=
                             context.config.cock_ms + context.config.motion_grace_ms) {
                    Fault(DART_AUTO_FAULT_POSITION_LOST, now_ms);
                    break;
                }
                if (at_target) {
                    context.cock_last_stopped_ms = now_ms;
                } else {
                    ++dart_return.cock_unsteady_samples;
                    if (now_ms - context.cock_last_stopped_ms >= context.config.settle_ms) {
                        Fault(DART_AUTO_FAULT_POSITION_LOST, now_ms);
                        break;
                    }
                }
                if (Settled(at_target, now_ms) && now_ms - context.stage_started_ms >= context.config.cock_ms) {
                    StartMotion(feedback, context.home_angle_deg, now_ms);
                    SetState(DART_AUTO_RETURN_HOME, now_ms);
                }
                break;
            case DART_AUTO_RETURN_HOME:
                if (Settled(at_target && context.motion_elapsed_ms >= MotionDuration(), now_ms)) {
                    context.last_return_ms = now_ms - context.motion_started_ms;
                    // 丢弃准备/下行/回程期间的释放操作，防止提前拨住导致回程后立即发射。
                    context.manual_release_id = feedback->manual_release_id;
                    SetState(DART_AUTO_WAIT_RELEASE, now_ms);
                }
                break;
            case DART_AUTO_WAIT_RELEASE:
                // 人工等待不设阶段超时，但一直验证通信、位置和低速条件。
                if (!at_target) {
                    Fault(DART_AUTO_FAULT_POSITION_LOST, now_ms);
                } else if (feedback->manual_release_id != context.manual_release_id) {
                    context.output.servo_angle_deg = DART_SERVO_FIRE_ANGLE_DEG;
                    context.release_started = 1;
                    SetState(DART_AUTO_RELEASE, now_ms);
                }
                break;
            case DART_AUTO_RELEASE:
                if (!at_target) {
                    Fault(DART_AUTO_FAULT_POSITION_LOST, now_ms);
                } else if ((uint32_t)(now_ms - context.stage_started_ms) >= context.config.release_ms) {
                    ++context.completed_cycles;
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
                    // 蓝牙遥控为“按 1 自动上弹 -> 按 2 发射”单发流程：释放后停回 IDLE，不自动连发上弹。
                    context.output.enable = 0;
                    memset(context.output.motor_speed_ff_dps, 0, sizeof(context.output.motor_speed_ff_dps));
                    context.restart_armed = 1;
                    SetState(DART_AUTO_IDLE, now_ms);
#else
                    // 同一启动号内循环；回程误差不用于重设下一轮初值。
                    BeginCycle(now_ms);
#endif
                }
                break;
            default:
                break;
            }
        }
    }
    Publish(now_ms, output);
}
