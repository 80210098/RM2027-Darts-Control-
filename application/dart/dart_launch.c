#include "dart_launch.h"

#include "dart_auto.h"
#include "dart_cmd.h"
#include "dart_diagnostics.h"
#include "dart_yaw.h"
#include "dart_vision.h"
#include "remote_control.h"
#include "dart_servo.h"
#include "dart_feed.h"
#include "dji_motor.h"
#include "message_center.h"
#include "robot_def.h"
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
#include "bt_rc.h"
#endif
#include <math.h>
#include <string.h>

static DJIMotorInstance *dart_motor_1;
static DJIMotorInstance *dart_motor_2;
static DJIMotorInstance *dart_motor_3;
static Subscriber_t *dart_cmd_sub;
static DartLaunch_Ctrl_Cmd_s dart_cmd;
static uint8_t command_received;
static uint32_t last_update_ms;
static uint32_t primed_cycle_id;
static DartAutoOutput auto_output;
static enum {
    FEED_MANUAL_IDLE,
    FEED_MANUAL_RISING,
    FEED_MANUAL_RELEASED,
} manual_feed_state;
static uint32_t manual_feed_up_started_ms;
static uint32_t manual_feed_last_ms;
_Static_assert(DART_FEED_UP_WAIT_MS > 0 && DART_FEED_UP_WAIT_MS < UINT32_MAX / 2u,
               "Feed up wait must be positive and less than half the timer range");
volatile DartLaunchDebug dart_launch_state;

// 逻辑角度：首次有效使能位置为零，正方向与电机配置一致。
// 使用独立角度反馈，保证反装的电机也形成负反馈。
static float motor_angle_deg[3];
static float motor_zero_angle_deg[3];
static uint8_t motor_zero_valid[3];
static uint8_t motor_reference_lost[3];
static uint32_t motor_zero_epoch[3];
static DJIMotorInstance *motors[3];
// 已补偿电机方向的原始电流前馈；Ozone 可直接观察 [0] / [1]。
static float motor_12_current_ff[2];
static float motor_12_speed_ff[2];
static const DJISpeedGains return_gains[2] = {
    {DART_MOTOR_1_RETURN_SPEED_KP, DART_MOTOR_1_RETURN_SPEED_KI,
     DART_MOTOR_1_RETURN_SPEED_KD, DART_MOTOR_1_RETURN_SPEED_INTEGRAL_LIMIT},
    {DART_MOTOR_2_RETURN_SPEED_KP, DART_MOTOR_2_RETURN_SPEED_KI,
     DART_MOTOR_2_RETURN_SPEED_KD, DART_MOTOR_2_RETURN_SPEED_INTEGRAL_LIMIT},
};
static float motor_3_step_target_deg;
static uint8_t motor_3_step_active;
static uint8_t motor_3_step_armed;
_Static_assert(DART_MOTOR_3_MIN_TRAVEL_MM <= 0 && DART_MOTOR_3_MAX_TRAVEL_MM >= 0 &&
               DART_MOTOR_3_MIN_TRAVEL_MM < DART_MOTOR_3_MAX_TRAVEL_MM &&
               DART_MOTOR_3_MAX_LEAD_MM >= DART_MOTOR_3_STEP_MM,
               "Check motor 3 travel bounds and maximum lead");

#if DART_MOTOR_3_STEP_CENTER < 0 || DART_MOTOR_3_STEP_TRIGGER <= DART_MOTOR_3_STEP_CENTER || \
    DART_MOTOR_3_STEP_TRIGGER > DART_MOTOR_REMOTE_FULL_SCALE
#error "Invalid motor 3 step joystick thresholds"
#endif

static const Motor_Controller_Init_s dart_motor_1_pid = {
    .speed_PID = {
        .Kp = DART_MOTOR_1_SPEED_KP,
        .Ki = DART_MOTOR_1_SPEED_KI,
        .Kd = DART_MOTOR_1_SPEED_KD,
        .IntegralLimit = DART_MOTOR_1_SPEED_INTEGRAL_LIMIT,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = DART_MOTOR_1_SPEED_MAX_OUT,
    },
    .angle_PID = {
        .Kp = DART_MOTOR_1_ANGLE_KP,
        .Ki = DART_MOTOR_1_ANGLE_KI,
        .Kd = DART_MOTOR_1_ANGLE_KD,
        .IntegralLimit = DART_MOTOR_1_ANGLE_INTEGRAL_LIMIT,
        .DeadBand = DART_MOTOR_1_ANGLE_DEADBAND_DEG,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = DART_MOTOR_1_ANGLE_MAX_SPEED_DPS,
    },
};

static const Motor_Controller_Init_s dart_motor_2_pid = {
    .speed_PID = {
        .Kp = DART_MOTOR_2_SPEED_KP,
        .Ki = DART_MOTOR_2_SPEED_KI,
        .Kd = DART_MOTOR_2_SPEED_KD,
        .IntegralLimit = DART_MOTOR_2_SPEED_INTEGRAL_LIMIT,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = DART_MOTOR_2_SPEED_MAX_OUT,
    },
    .angle_PID = {
        .Kp = DART_MOTOR_2_ANGLE_KP,
        .Ki = DART_MOTOR_2_ANGLE_KI,
        .Kd = DART_MOTOR_2_ANGLE_KD,
        .IntegralLimit = DART_MOTOR_2_ANGLE_INTEGRAL_LIMIT,
        .DeadBand = DART_MOTOR_2_ANGLE_DEADBAND_DEG,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = DART_MOTOR_2_ANGLE_MAX_SPEED_DPS,
    },
};

static const Motor_Controller_Init_s dart_motor_3_pid = {
    .speed_PID = {
        .Kp = DART_MOTOR_3_SPEED_KP,
        .Ki = DART_MOTOR_3_SPEED_KI,
        .Kd = DART_MOTOR_3_SPEED_KD,
        .IntegralLimit = DART_MOTOR_3_SPEED_INTEGRAL_LIMIT,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = DART_MOTOR_3_SPEED_MAX_OUT,
    },
    .angle_PID = {
        .Kp = DART_MOTOR_3_ANGLE_KP,
        .Ki = DART_MOTOR_3_ANGLE_KI,
        .Kd = DART_MOTOR_3_ANGLE_KD,
        .IntegralLimit = DART_MOTOR_3_ANGLE_INTEGRAL_LIMIT,
        .DeadBand = DART_MOTOR_3_ANGLE_DEADBAND_DEG,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
        .MaxOut = DART_MOTOR_3_ANGLE_MAX_SPEED_DPS,
    },
};

static DJIMotorInstance *DartMotorInit(uint8_t can_id, Motor_Reverse_Flag_e reverse_flag,
                                     const Motor_Controller_Init_s *pid_config, uint8_t index)
{
    Motor_Init_Config_s config = {
        .can_init_config = {
            .can_handle = &DART_CAN_HANDLE,
            .tx_id = can_id,
        },
        .controller_param_init_config = *pid_config,
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = DART_REMOTE_CONTROL_MODE && index < 2 ? SPEED_LOOP : ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = reverse_flag,
        },
        .motor_type = M3508,
    };

    config.controller_param_init_config.other_angle_feedback_ptr = &motor_angle_deg[index];
    if (index < 2)
    {
        config.controller_setting_init_config.feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD;
        config.controller_setting_init_config.current_command_limit = pid_config->speed_PID.MaxOut;
        config.controller_param_init_config.current_feedforward_ptr = &motor_12_current_ff[index];
        config.controller_param_init_config.speed_feedforward_ptr = &motor_12_speed_ff[index];
    }
    DJIMotorInstance *motor = DJIMotorInit(&config);
    motor->command_timeout_ms = DART_COMMAND_TIMEOUT_MS;
    motor->check_half_turn = !DART_REMOTE_CONTROL_MODE && index < 2;
    return motor;
}

static void DartMotorStop(DJIMotorInstance *motor, uint8_t index)
{
    if (index < 2) {
        motor_12_current_ff[index] = 0.0f;
        motor_12_speed_ff[index] = 0.0f;
    }
    DJIMotorStop(motor);
}

// 共用首次使能零点；遥控模式也更新实际角度，用于位置相关的负载补偿。
static uint8_t DartMotorUpdateAngle(DJIMotorInstance *motor, uint8_t index, uint8_t establish_zero)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint32_t epoch = motor->feedback_epoch;
    float raw_angle = motor->measure.total_angle;
    float raw_speed = motor->measure.speed_aps;
    uint8_t online = DJIMotorFeedbackReady(motor);
    __set_PRIMASK(irq_state);
    if (motor_zero_valid[index] && (!online || epoch != motor_zero_epoch[index]))
    {
        motor_zero_valid[index] = 0;
        motor_reference_lost[index] = 1;
    }
    if (!online || !isfinite(raw_angle) || !isfinite(raw_speed) || motor_reference_lost[index])
        return 0;
    if (!motor_zero_valid[index])
    {
        if (!establish_zero || fabsf(raw_speed) > DART_AUTO_MOTOR_STOP_SPEED_DPS)
            return 0;
        motor_zero_angle_deg[index] = raw_angle;
        motor_zero_epoch[index] = epoch;
        motor_zero_valid[index] = 1;
        motor->encoder_ambiguous = 0;
    }
    float direction = motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
    motor_angle_deg[index] = direction * (raw_angle - motor_zero_angle_deg[index]);
    dart_launch_state.motor_angle_deg[index] = motor_angle_deg[index];
    dart_launch_state.motor_speed_dps[index] = direction * raw_speed;
    if (!isfinite(motor_angle_deg[index]))
        return 0;
    if (index < 2)
    {
        float k = index == 0 ? DART_MOTOR_1_ANGLE_CURRENT_FF_K : DART_MOTOR_2_ANGLE_CURRENT_FF_K;
        float current = direction * k * motor_angle_deg[index];
        if (!isfinite(current))
            return 0;
        float limit = motor->motor_settings.current_command_limit;
        motor_12_current_ff[index] = fmaxf(-limit, fminf(current, limit));
    }
    return 1;
}

// 速度上限为正数；零速、非法指令或无有效反馈时零电流停机。
static uint8_t DartMotorMoveTo(DJIMotorInstance *motor, uint8_t index,
                            float target_angle_deg, float speed_limit_dps,
                            float max_speed_dps, uint8_t establish_zero)
{
    if (!DJIMotorFeedbackReady(motor) ||
        !isfinite(target_angle_deg) || !isfinite(speed_limit_dps) ||
        !isfinite(max_speed_dps) || max_speed_dps <= 0.0f ||
        speed_limit_dps <= 0.0f || !DartMotorUpdateAngle(motor, index, establish_zero))
    {
        DartMotorStop(motor, index);
        return 0;
    }

    if (index == 2) {
        float degrees_per_mm = DART_MOTOR_3_MOTOR_REDUCTION_RATIO * 360.0f / DART_MOTOR_3_SCREW_LEAD_MM;
        if (target_angle_deg < DART_MOTOR_3_MIN_TRAVEL_MM * degrees_per_mm ||
            target_angle_deg > DART_MOTOR_3_MAX_TRAVEL_MM * degrees_per_mm) {
            DartMotorStop(motor, index);
            return 0;
        }
    }
    // 角度 PID 的输出就是速度目标；接近目标时自然低于此上限。
    DJIMotorOuterLoop(motor, ANGLE_LOOP);
    motor->motor_controller.angle_PID.MaxOut = fminf(speed_limit_dps, max_speed_dps);
    if (!DJIMotorSetRefForEpoch(motor, target_angle_deg, motor_zero_epoch[index]))
        return 0;
    DJIMotorEnable(motor);
    return 1;
}

// 先按本拍同一份反馈计算两路完整目标，再在最终联锁校验通过后一起提交。
static uint8_t PrepareTrajectory(DJIMotorTrajectory pair[2])
{
    uint8_t returning = auto_output.state == DART_AUTO_RETURN_HOME;
    float ceiling = returning ? DART_AUTO_MOTOR_12_RETURN_MAX_SPEED_DPS : DART_AUTO_MOTOR_12_MAX_SPEED_DPS;
    float correction = auto_output.motor_correction_speed_limit_dps;
    if (!isfinite(correction) || correction <= 0) return 0;
    for (unsigned i = 0; i < 2; ++i) {
        float target = auto_output.motor_target_deg[i];
        float limit = auto_output.motor_speed_limit_dps[i];
        float ff = auto_output.motor_speed_ff_dps[i];
        if (!isfinite(target) || !isfinite(limit) || limit <= 0 || !isfinite(ff)) return 0;
        limit = fminf(limit, ceiling);
        ff = fmaxf(-limit, fminf(ff, limit));
        float sign = motors[i]->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
        pair[i] = (DJIMotorTrajectory){
            .peer = motors[1 - i],
            .epoch = motor_zero_epoch[i],
            .issued_ms = dart_cmd.issued_ms,
            .reference = target,
            .outer_loop = ANGLE_LOOP,
            .angle_deg = motor_angle_deg[i],
            .correction_limit_dps = fminf(correction, limit - fabsf(ff)),
            .speed_ff_dps = sign * ff,
            .current_ff = motor_12_current_ff[i],
            .brake_direction = returning || auto_output.state == DART_AUTO_COCK ?
                               sign * auto_output.return_direction[i] : 0,
            .return_gains = returning ? &return_gains[i] : NULL,
        };
    }
    return 1;
}

// 调用方已经关闭中断并检查双机 epoch、指令时效、反馈及 PWM。
static void CommitTrajectory(const DJIMotorTrajectory pair[2], uint8_t starting_return)
{
    for (unsigned i = 0; i < 2; ++i) {
        DJIMotorInstance *motor = motors[i];
        if (starting_return) {
            motor->max_feedback_gap_ms = 0;
            motor->brake_saturation_ms = 0;
            motor->brake_saturated = 0;
        }
        motor->trajectory = pair[i];
        motor_12_speed_ff[i] = pair[i].speed_ff_dps;
        motor->motor_controller.pid_ref = pair[i].reference;
        motor->last_command_ms = pair[i].issued_ms;
        motor->command_feedback_epoch = pair[i].epoch;
        DJIMotorOuterLoop(motor, pair[i].outer_loop);
        DJIMotorEnable(motor);
    }
}

// CMD 任务优先级更高，可能在执行任务取到命令后、PWM 提交前发布下档。
static uint8_t CommandCurrent(uint32_t now)
{
    return dart_cmd.enable_epoch == DartCmdEnableEpoch() && DartControlSourceIsOnline() &&
           now - dart_cmd.issued_ms <= DART_COMMAND_TIMEOUT_MS;
}

// 手动速度与内部位置接口也共用双机快照，避免在一帧中混用两次目标。
static void ApplyMotorPair(uint8_t ready)
{
    uint8_t speed = dart_cmd.motion_mode == DART_REMOTE_SPEED;
    float limit = speed ? DART_REMOTE_SPEED_SCALE * DART_MOTOR_REMOTE_FULL_SCALE :
                           dart_cmd.motor_12_speed_limit_dps;
    float ref = speed ? dart_cmd.motor_12_speed : dart_cmd.motor_12_target_angle_deg;
    if (dart_cmd.motion_mode == DART_RETURN_HOME) ref = 0;
    ready = ready && isfinite(ref) && isfinite(limit) && limit > 0;
    if (speed) ref = fmaxf(-limit, fminf(limit, ref));
    DJIMotorTrajectory pair[2];
    for (unsigned i = 0; i < 2; ++i) {
        float ceiling = i ? DART_MOTOR_2_ANGLE_MAX_SPEED_DPS : DART_MOTOR_1_ANGLE_MAX_SPEED_DPS;
        pair[i] = (DJIMotorTrajectory){
            .peer = motors[1 - i], .epoch = motor_zero_epoch[i], .issued_ms = dart_cmd.issued_ms,
            .reference = ref, .outer_loop = speed ? SPEED_LOOP : ANGLE_LOOP,
            .angle_deg = motor_angle_deg[i], .correction_limit_dps = fminf(limit, ceiling),
            .current_ff = motor_12_current_ff[i],
        };
    }
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < 2; ++i)
        ready &= DJIMotorFeedbackReady(motors[i]) && motors[i]->feedback_epoch == pair[i].epoch;
    if (ready && CommandCurrent(HAL_GetTick()))
        CommitTrajectory(pair, 0);
    else {
        DartMotorStop(motors[0], 0);
        DartMotorStop(motors[1], 1);
    }
    __set_PRIMASK(irq_state);
}

static void DartMotor3ResetStep(void)
{
    motor_3_step_active = 0;
    motor_3_step_armed = 0;
    dart_launch_state.motor_3_step_active = 0;
    dart_launch_state.motor_3_step_armed = 0;
    dart_launch_state.motor_3_limit_active = 0;
}

static void DartMotor3RunStep(uint8_t ready)
{
    const float lead = DART_MOTOR_3_SCREW_LEAD_MM;
    const float ratio = DART_MOTOR_3_MOTOR_REDUCTION_RATIO;
    const float step_mm = DART_MOTOR_3_STEP_MM;
    const int16_t input = dart_cmd.motor_3_step_input;
    if (!ready || !isfinite(lead) || lead <= 0.0f ||
        !isfinite(ratio) || ratio <= 0.0f || !isfinite(step_mm) || step_mm <= 0.0f ||
        input < -DART_MOTOR_REMOTE_FULL_SCALE || input > DART_MOTOR_REMOTE_FULL_SCALE)
        goto stop;
    const float degrees_per_mm = ratio * 360.0f / lead;
    const float step_deg = step_mm * degrees_per_mm;
    if (!isfinite(degrees_per_mm) || degrees_per_mm <= 0.0f ||
        !isfinite(step_deg) || step_deg <= 0.0f)
        goto stop;
    if (!motor_3_step_active)
    {
        // 不恢复禁能前的旧目标；重新使能从实际位置开始，并先等摇杆回中。
        motor_3_step_target_deg = motor_angle_deg[2];
        motor_3_step_active = 1;
        motor_3_step_armed = 0;
    }
    if (input >= -DART_MOTOR_3_STEP_CENTER && input <= DART_MOTOR_3_STEP_CENTER)
        motor_3_step_armed = 1;
    else if (motor_3_step_armed &&
             (input >= DART_MOTOR_3_STEP_TRIGGER || input <= -DART_MOTOR_3_STEP_TRIGGER))
    {
        const float target = motor_3_step_target_deg + (input > 0 ? step_deg : -step_deg);
        if (!isfinite(target) || target == motor_3_step_target_deg)
            goto stop;
        motor_3_step_armed = 0;
        // 拒绝整步，不排队。靠近端点时仍可反向退出。
        if (target < DART_MOTOR_3_MIN_TRAVEL_MM * degrees_per_mm ||
            target > DART_MOTOR_3_MAX_TRAVEL_MM * degrees_per_mm ||
            fabsf(target - motor_angle_deg[2]) > DART_MOTOR_3_MAX_LEAD_MM * degrees_per_mm +
                                               DART_MOTOR_3_ANGLE_DEADBAND_DEG) {
            ++dart_launch_state.motor_3_blocked_steps;
            dart_launch_state.motor_3_limit_active = 1;
        } else {
            dart_launch_state.motor_3_limit_active = 0;
            motor_3_step_target_deg = target;
            ++dart_launch_state.motor_3_step_count;
        }
    }
    if (!DartMotorMoveTo(dart_motor_3, 2, motor_3_step_target_deg,
                        DART_MOTOR_3_MOVE_SPEED_DPS, DART_MOTOR_3_ANGLE_MAX_SPEED_DPS, 0))
        goto stop;
    dart_launch_state.motor_3_target_mm = motor_3_step_target_deg / degrees_per_mm;
    dart_launch_state.motor_3_step_active = motor_3_step_active;
    dart_launch_state.motor_3_step_armed = motor_3_step_armed;
    return;
stop:
    DartMotor3ResetStep();
    DartMotorStop(dart_motor_3, 2);
}

void DartLaunchInit(void)
{
    DartServoInit();
    DartFeedInit();
    manual_feed_state = FEED_MANUAL_IDLE;
    dart_motor_1 = DartMotorInit(DART_MOTOR_1_CAN_ID, DART_MOTOR_1_REVERSE, &dart_motor_1_pid, 0);
    dart_motor_2 = DartMotorInit(DART_MOTOR_2_CAN_ID, DART_MOTOR_2_REVERSE, &dart_motor_2_pid, 1);
    dart_motor_3 = DartMotorInit(DART_MOTOR_3_CAN_ID, DART_MOTOR_3_REVERSE, &dart_motor_3_pid, 2);
    motors[0] = dart_motor_1; motors[1] = dart_motor_2; motors[2] = dart_motor_3;
    DartYawInit();
    DartAutoInit();
    memset(&auto_output, 0, sizeof(auto_output));
    memset(&dart_cmd, 0, sizeof(dart_cmd));
    memset((void *)&dart_launch_state, 0, sizeof(dart_launch_state));
    DartMotor3ResetStep();
    command_received = 0;
    last_update_ms = HAL_GetTick();
    dart_cmd_sub = SubRegister(DART_LAUNCH_CMD_TOPIC, sizeof(DartLaunch_Ctrl_Cmd_s));
}

static void StopLaunchMotors(void)
{
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < 3; ++i)
        DartMotorStop(motors[i], i);
    __set_PRIMASK(irq_state);
}

static DartStopReason CommandStopReason(uint32_t now)
{
#if DART_CTRL_SRC == DART_CTRL_SRC_BLUETOOTH
    if (bt_rc.estop_active) return DART_STOP_ESTOP;
#endif
    if (!DartControlSourceIsOnline()) return DART_STOP_SOURCE_OFFLINE;
    if (now - dart_cmd.issued_ms > DART_COMMAND_TIMEOUT_MS) return DART_STOP_COMMAND_EXPIRED;
    return DART_STOP_CANCEL;
}

static void ObserveReturnDrive(void)
{
    if (!auto_output.enable) return;
    for (unsigned i = 0; i < 2; ++i) {
        if (motors[i]->encoder_ambiguous) dart_return.ambiguous_encoder_mask |= 1u << i;
        if (auto_output.state == DART_AUTO_RETURN_HOME) {
            dart_return.max_feedback_gap_ms[i] = motors[i]->max_feedback_gap_ms;
            dart_return.brake_saturation_ms[i] = motors[i]->brake_saturation_ms;
        }
    }
}

static void UpdateZeroRequest(uint8_t disabled)
{
    if (!dart_launch_state.zero_request) return;
    dart_launch_state.zero_request = 0; // 只在本次处理，不延后重设运动中的零位
    if (!disabled || !dart_cmd.switch_down) return;
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t confirmed = CommandCurrent(HAL_GetTick());
    for (unsigned i = 0; i < 3; ++i) {
        DJIMotorInstance *motor = motors[i];
        confirmed &= DJIMotorFeedbackReady(motor) && isfinite(motor->measure.total_angle) &&
                     isfinite(motor->measure.speed_aps) &&
                     fabsf(motor->measure.speed_aps) <= DART_AUTO_MOTOR_STOP_SPEED_DPS;
        // 原参考仍可信时，禁止在半程把当前位置强制改成新的顶部。
        if (i < 2 && dart_auto.recovery_required && motor_zero_valid[i] &&
            motor->feedback_epoch == motor_zero_epoch[i] &&
            fabsf(motor->measure.total_angle - motor_zero_angle_deg[i]) > DART_AUTO_MOTOR_TOLERANCE_DEG)
            confirmed = 0;
    }
    if (confirmed) {
        for (unsigned i = 0; i < 3; ++i) {
            motor_zero_valid[i] = 0;
            motor_reference_lost[i] = 0;
            (void)DartMotorUpdateAngle(motors[i], i, 1);
        }
        DartAutoConfirmHome();
        dart_launch_state.zero_valid_mask = 7;
        dart_launch_state.reference_lost_mask = 0;
        dart_launch_state.motor_3_position_mm = 0;
    }
    __set_PRIMASK(irq_state);
}

static void DartLaunchStep(void)
{
    // CMD 优先级更高，先取消息再计时，避免跨 tick 的新时间戳被无符号减法判为超时。
    if (SubGetMessage(dart_cmd_sub, &dart_cmd)) command_received = 1;
    uint32_t now = HAL_GetTick();
    float dt = (float)(uint32_t)(now - last_update_ms) * 0.001f;
    last_update_ms = now;
    if (dt == 0.0f) dt = 0.001f;
    uint8_t valid = command_received && CommandCurrent(now) &&
        (dart_cmd.enable == DART_LAUNCH_DISABLED || dart_cmd.enable == DART_LAUNCH_ENABLED) &&
        (dart_cmd.motion_mode == DART_REMOTE_SPEED || dart_cmd.motion_mode == DART_AUTO_SEQUENCE ||
         dart_cmd.motion_mode == DART_MOVE_TO_TARGET || dart_cmd.motion_mode == DART_RETURN_HOME);
    uint8_t enabled = valid && dart_cmd.enable == DART_LAUNCH_ENABLED;
    uint8_t vision_selected = dart_cmd.motion_mode == DART_REMOTE_SPEED && dart_cmd.yaw_vision == 1;
    DartVisionFeedback vision_feedback = {
        .angle_deg = dart_yaw.estimated_angle_deg,
        .rate_dps = dart_yaw.estimated_rate_dps,
        .min_deg = dart_yaw.effective_min_angle_deg,
        .max_deg = dart_yaw.effective_max_angle_deg,
        .epoch = dart_yaw.feedback_epoch,
        .fault = (uint16_t)dart_yaw.fault,
        .ready = DartYawReferenceReady(),
    };
    float vision_target = DartVisionStep(enabled, vision_selected, &vision_feedback, now);
    dart_launch_state.command_valid = valid;
    dart_launch_state.command_age_ms = now - dart_cmd.issued_ms;
    if (enabled) UpdateZeroRequest(0);

    uint8_t ready[3];
    dart_launch_state.zero_valid_mask = 0;
    dart_launch_state.reference_lost_mask = 0;
    for (unsigned i = 0; i < 3; ++i)
    {
        ready[i] = DartMotorUpdateAngle(motors[i], i,
                    enabled && dart_cmd.motion_mode != DART_RETURN_HOME);
        if (motor_zero_valid[i]) dart_launch_state.zero_valid_mask |= 1u << i;
        if (motor_reference_lost[i]) dart_launch_state.reference_lost_mask |= 1u << i;
    }
    if (ready[2])
        dart_launch_state.motor_3_position_mm = motor_angle_deg[2] /
            (DART_MOTOR_3_MOTOR_REDUCTION_RATIO * 360.0f / DART_MOTOR_3_SCREW_LEAD_MM);
    if (!enabled || dart_cmd.motion_mode != DART_REMOTE_SPEED)
        DartMotor3ResetStep();
    ObserveReturnDrive();
    if (!enabled)
    {
        DartAutoRecordStop(CommandStopReason(now), now);
        manual_feed_state = FEED_MANUAL_IDLE;
        StopLaunchMotors();
        DartServoUpdate(0, DART_SERVO_READY_ANGLE_DEG);
        DartFeedUpdate(0, 0, 0, 0);
        DartYawUpdate(0, 0, 0, 0, dt);
        DartAutoUpdate(0, dart_cmd.auto_cycle_id, NULL, now, &auto_output);
        if (valid) dart_launch_state.output_fault = 0;
        UpdateZeroRequest(valid);
        return;
    }

    if (dart_cmd.motion_mode == DART_AUTO_SEQUENCE)
    {
        manual_feed_state = FEED_MANUAL_IDLE;
        // 新一发先保持当前位置并建立首次相对零点，之后沿上一周期状态机目标运行。
        if (dart_cmd.auto_cycle_id && dart_cmd.auto_cycle_id != primed_cycle_id)
        {
            primed_cycle_id = dart_cmd.auto_cycle_id;
            DartYawUpdate(1, 1, 0, 0, dt);
        }
        else
            DartYawUpdate(auto_output.enable, 0, auto_output.yaw_target_deg, 0, dt);
        DartAutoFeedback feedback = {
            .manual_release_id = dart_cmd.auto_release_id,
            .yaw_angle_deg = dart_yaw.estimated_angle_deg,
            .yaw_speed_dps = dart_yaw.estimated_rate_dps,
            .ready = ready[0] && ready[1] && ready[2] && dart_yaw.online &&
                     dart_yaw.zero_valid && dart_yaw.fault == DART_YAW_ERROR_NONE,
        };
        for (unsigned i = 0; i < 3; ++i)
        {
            feedback.motor_angle_deg[i] = dart_launch_state.motor_angle_deg[i];
            feedback.motor_speed_dps[i] = dart_launch_state.motor_speed_dps[i];
        }
        DartAutoState previous = auto_output.state;
        DartAutoUpdate(1, dart_cmd.auto_cycle_id, &feedback, now, &auto_output);
        if (!auto_output.enable)
        {
            StopLaunchMotors();
            DartYawStop();
            DartServoUpdate(0, DART_SERVO_READY_ANGLE_DEG);
            DartFeedUpdate(0, 0, 0, 0);
            return;
        }
        DJIMotorTrajectory pair[2];
        uint8_t applied = PrepareTrajectory(pair);
        applied &= DartMotorMoveTo(motors[2], 2, auto_output.motor_target_deg[2],
                                  auto_output.motor_speed_limit_dps[2], DART_MOTOR_3_ANGLE_MAX_SPEED_DPS, 0);
        // 从状态机判定到实际释放之间也可能发生反馈重连、失联或指令过期。
        // 最终校验、PWM 更新和双机提交共用短临界区。轨迹与 PID 在区外计算。
        uint32_t irq_state = __get_PRIMASK();
        __disable_irq();
        uint32_t commit_ms = HAL_GetTick();
        uint8_t command_ok = CommandCurrent(commit_ms);
        uint8_t feedback_ok = DartYawReferenceReady();
        for (unsigned i = 0; i < 3; ++i)
            feedback_ok &= DJIMotorFeedbackReady(motors[i]) &&
                           motors[i]->feedback_epoch == motor_zero_epoch[i];
        applied &= command_ok && feedback_ok;
        applied &= DartFeedUpdate(applied, auto_output.feed_angle_deg[0], auto_output.feed_angle_deg[1],
                                  auto_output.feed_angle_deg[2]);
        applied &= DartServoUpdate(applied, auto_output.servo_angle_deg);
        if (applied)
            CommitTrajectory(pair, previous != DART_AUTO_RETURN_HOME && auto_output.state == DART_AUTO_RETURN_HOME);
        else {
            StopLaunchMotors();
            DartServoUpdate(0, 0);
            DartFeedUpdate(0, 0, 0, 0);
        }
        __set_PRIMASK(irq_state);
        if (!applied)
        {
            DartStopReason reason = feedback_ok ? DART_STOP_OUTPUT : DART_STOP_FEEDBACK;
            if (!command_ok) reason = CommandStopReason(commit_ms);
            DartAutoRecordStop(reason, commit_ms);
            ObserveReturnDrive();
            DartYawStop();
            if (!command_ok) {
                DartAutoUpdate(0, dart_cmd.auto_cycle_id, NULL, commit_ms, &auto_output);
            } else if (reason == DART_STOP_OUTPUT) {
                dart_launch_state.output_fault = 1;
                DartAutoFailOutput(commit_ms, &auto_output);
            } else {
                feedback.ready = 0;
                DartAutoUpdate(1, dart_cmd.auto_cycle_id, &feedback, commit_ms, &auto_output);
            }
        }
        return;
    }
    DartAutoRecordStop(DART_STOP_CANCEL, now);
    DartAutoAbort();
    if (dart_launch_state.output_fault) return;
    ApplyMotorPair(ready[0] && ready[1]);
    if (dart_cmd.motion_mode == DART_REMOTE_SPEED)
    {
        DartMotor3RunStep(ready[2]);
        if (vision_selected)
            DartYawUpdate(1, 0, vision_target, 0, dt);
        else
            DartYawUpdate(1, 1, 0, dart_cmd.yaw_rate_dps, dt);
    }
    else
    {
        // 保留供程序调用的位置/回原位接口；不再由自动模式的中档触发。
        uint8_t home = dart_cmd.motion_mode == DART_RETURN_HOME;
        DartMotorMoveTo(dart_motor_3, 2, home ? 0 : dart_cmd.motor_3_target_angle_deg,
                       dart_cmd.motor_3_speed_limit_dps, DART_MOTOR_3_ANGLE_MAX_SPEED_DPS, !home);
        DartYawUpdate(1, 0, home ? 0 : dart_cmd.yaw_target_deg, 0, dt);
    }
    // 仅允许保留的两个端点；命令校验在任何 PWM 输出之前完成。
    uint8_t servo_valid = dart_cmd.servo_angle_deg == DART_SERVO_HIGH_ANGLE_DEG ||
                          dart_cmd.servo_angle_deg == DART_SERVO_LOW_ANGLE_DEG;
    // 供镖控制独立于左拨杆；最终检查指令新鲜度，过期/失联关闭三路。
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t fresh = CommandCurrent(HAL_GetTick());
    uint8_t output_ok = DartServoUpdate(fresh && dart_cmd.servo_enable == 1 && servo_valid,
                                        dart_cmd.servo_angle_deg);
    uint8_t feed_enabled = output_ok && fresh && dart_cmd.feed_enable == 1;
    uint32_t feed_now = HAL_GetTick();
    uint16_t feed_angle_3 = dart_cmd.feed_angle_deg[2];
    if (dart_cmd.motion_mode == DART_REMOTE_SPEED) {
        // 上升等待只触发一次释放。释放后保持，不因任务调度间隔重新扣紧。
        // 等待途中执行间断仍重新计时；下降、禁能或PWM失败清除状态。
        uint8_t raised = feed_enabled && dart_cmd.feed_raised == 1;
        if (!raised) {
            manual_feed_state = FEED_MANUAL_IDLE;
        } else if (manual_feed_state == FEED_MANUAL_IDLE ||
                   (manual_feed_state == FEED_MANUAL_RISING &&
                    (uint32_t)(feed_now - manual_feed_last_ms) > DART_COMMAND_TIMEOUT_MS)) {
            manual_feed_up_started_ms = feed_now;
            manual_feed_state = FEED_MANUAL_RISING;
        }
        if (manual_feed_state == FEED_MANUAL_RISING &&
            (uint32_t)(feed_now - manual_feed_up_started_ms) >= DART_FEED_UP_WAIT_MS)
            manual_feed_state = FEED_MANUAL_RELEASED;
        manual_feed_last_ms = feed_now;
        feed_angle_3 = manual_feed_state == FEED_MANUAL_RELEASED ?
            DART_FEED_SERVO_3_RELEASE_ANGLE_DEG : DART_FEED_SERVO_3_LOCK_ANGLE_DEG;
    } else {
        manual_feed_state = FEED_MANUAL_IDLE;
    }
    output_ok &= DartFeedUpdate(feed_enabled, dart_cmd.feed_angle_deg[0], dart_cmd.feed_angle_deg[1],
                                feed_angle_3);
    if (!output_ok || !fresh) {
        dart_launch_state.output_fault = !output_ok;
        manual_feed_state = FEED_MANUAL_IDLE;
        DartServoUpdate(0, 0);
        DartFeedUpdate(0, 0, 0, 0);
        StopLaunchMotors();
        DartMotor3ResetStep();
        DartYawStop();
    }
    __set_PRIMASK(irq_state);
}

void DartLaunchTask(void)
{
    uint32_t previous_ms = last_update_ms;
    DartAutoState previous_stage = dart_auto.state;
    DartLaunchStep();
    uint8_t enabled = dart_launch_state.command_valid && dart_cmd.enable == DART_LAUNCH_ENABLED;
    DartStopReason reason = DART_STOP_NONE;
    if (!dart_launch_state.command_valid) {
        reason = CommandStopReason(last_update_ms);
    } else if (enabled && dart_launch_state.output_fault) {
        reason = DART_STOP_OUTPUT;
    } else if (dart_auto.state == DART_AUTO_FAULT && previous_stage != DART_AUTO_FAULT) {
        reason = dart_return.stop_reason ? dart_return.stop_reason : DART_STOP_AUTO_FAULT;
    } else if (enabled && (dart_launch_state.reference_lost_mask & 3u)) {
        reason = DART_STOP_FEEDBACK;
    }
    DartDiagnosticsReport(enabled, reason, last_update_ms - previous_ms);
}
