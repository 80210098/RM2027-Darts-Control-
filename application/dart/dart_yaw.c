#include "dart_yaw.h"

#include "dji_motor.h"
#include "robot_def.h"
#include <math.h>
#include <string.h>

#define YAW_DEG_TO_RAD 0.01745329251994329577f
#define YAW_RAD_TO_DEG 57.29577951308232088f

volatile DartYawDebug dart_yaw;
static DJIMotorInstance *yaw_motor;
static float motor_feedback_deg;
static float motor_zero_deg;
static float reference_deg;
static float goal_deg;
static float reference_rate_dps;
static float min_angle_deg;
static float max_angle_deg;
static float rate_limit_dps;
static uint32_t observed_epoch;
static uint8_t zero_valid;
static uint8_t zero_ever_established;
static uint8_t active;
static uint8_t last_remote_mode;
static uint8_t config_valid;
static DartYawError motion_fault_latched;

static float Clamp(float value, float lower, float upper)
{
    return fmaxf(lower, fminf(value, upper));
}

static float MotorDegPerMM(void)
{
    return 360.0f * DART_YAW_MOTOR_REDUCTION_RATIO * DART_YAW_EXTERNAL_RATIO /
           DART_YAW_SCREW_LEAD_MM;
}

static uint8_t GeometryValid(void)
{
    return isfinite(DART_YAW_PIVOT_DISTANCE_MM) && DART_YAW_PIVOT_DISTANCE_MM > 0.0f &&
           isfinite(DART_YAW_SCREW_LEAD_MM) && DART_YAW_SCREW_LEAD_MM > 0.0f &&
           isfinite(DART_YAW_MOTOR_REDUCTION_RATIO) && DART_YAW_MOTOR_REDUCTION_RATIO > 0.0f &&
           isfinite(DART_YAW_EXTERNAL_RATIO) && DART_YAW_EXTERNAL_RATIO > 0.0f &&
           isfinite(MotorDegPerMM()) && MotorDegPerMM() > 0.0f;
}

float DartYawAngleToMotorDeg(float yaw_deg)
{
    if (!GeometryValid() || !isfinite(yaw_deg) || fabsf(yaw_deg) >= 90.0f)
        return NAN;
    return DART_YAW_PIVOT_DISTANCE_MM * tanf(yaw_deg * YAW_DEG_TO_RAD) * MotorDegPerMM();
}

float DartYawMotorDegToAngle(float motor_deg)
{
    if (!GeometryValid() || !isfinite(motor_deg))
        return NAN;
    return atanf(motor_deg / MotorDegPerMM() / DART_YAW_PIVOT_DISTANCE_MM) * YAW_RAD_TO_DEG;
}

static uint8_t ValidateConfig(void)
{
    if (!GeometryValid() ||
        !isfinite(DART_YAW_MIN_ANGLE_DEG) || !isfinite(DART_YAW_MAX_ANGLE_DEG) ||
        DART_YAW_MIN_ANGLE_DEG >= 0.0f || DART_YAW_MAX_ANGLE_DEG <= 0.0f ||
        DART_YAW_MIN_ANGLE_DEG <= -80.0f || DART_YAW_MAX_ANGLE_DEG >= 80.0f ||
        !isfinite(DART_YAW_MIN_TRAVEL_MM) || !isfinite(DART_YAW_MAX_TRAVEL_MM) ||
        DART_YAW_MIN_TRAVEL_MM >= 0.0f || DART_YAW_MAX_TRAVEL_MM <= 0.0f ||
        !isfinite(DART_YAW_MAX_RATE_DPS) || DART_YAW_MAX_RATE_DPS <= 0.0f ||
        !isfinite(DART_YAW_MAX_ACCEL_DPSS) || DART_YAW_MAX_ACCEL_DPSS <= 0.0f ||
        !isfinite(DART_YAW_MAX_LEAD_DEG) || DART_YAW_MAX_LEAD_DEG <= 0.0f ||
        !isfinite(DART_YAW_MAX_UPDATE_DT_S) || DART_YAW_MAX_UPDATE_DT_S <= 0.0f ||
        !isfinite(DART_YAW_ZERO_MAX_MOTOR_SPEED_DPS) || DART_YAW_ZERO_MAX_MOTOR_SPEED_DPS < 0.0f ||
        !isfinite(DART_MOTOR_4_ANGLE_KP) || DART_MOTOR_4_ANGLE_KP <= 0.0f ||
        !isfinite(DART_MOTOR_4_ANGLE_KI) || DART_MOTOR_4_ANGLE_KI < 0.0f ||
        !isfinite(DART_MOTOR_4_ANGLE_KD) || DART_MOTOR_4_ANGLE_KD < 0.0f ||
        !isfinite(DART_MOTOR_4_ANGLE_INTEGRAL_LIMIT) || DART_MOTOR_4_ANGLE_INTEGRAL_LIMIT < 0.0f ||
        !isfinite(DART_MOTOR_4_ANGLE_DEADBAND_DEG) || DART_MOTOR_4_ANGLE_DEADBAND_DEG < 0.0f ||
        !isfinite(DART_MOTOR_4_ANGLE_MAX_SPEED_DPS) || DART_MOTOR_4_ANGLE_MAX_SPEED_DPS <= 0.0f ||
        !isfinite(DART_MOTOR_4_SPEED_KP) || DART_MOTOR_4_SPEED_KP <= 0.0f ||
        !isfinite(DART_MOTOR_4_SPEED_KI) || DART_MOTOR_4_SPEED_KI < 0.0f ||
        !isfinite(DART_MOTOR_4_SPEED_KD) || DART_MOTOR_4_SPEED_KD < 0.0f ||
        !isfinite(DART_MOTOR_4_SPEED_INTEGRAL_LIMIT) || DART_MOTOR_4_SPEED_INTEGRAL_LIMIT < 0.0f ||
        !isfinite(DART_MOTOR_4_SPEED_MAX_OUT) || DART_MOTOR_4_SPEED_MAX_OUT <= 0.0f ||
        DART_MOTOR_4_SPEED_MAX_OUT > 16384.0f)
        return 0;

    min_angle_deg = fmaxf(DART_YAW_MIN_ANGLE_DEG,
        atanf(DART_YAW_MIN_TRAVEL_MM / DART_YAW_PIVOT_DISTANCE_MM) * YAW_RAD_TO_DEG);
    max_angle_deg = fminf(DART_YAW_MAX_ANGLE_DEG,
        atanf(DART_YAW_MAX_TRAVEL_MM / DART_YAW_PIVOT_DISTANCE_MM) * YAW_RAD_TO_DEG);
    // 使用全行程内最大的 d(转子角度)/d(yaw)，保证非线性换算后的参考速度也不超限。
    float extreme_rad = fmaxf(fabsf(min_angle_deg), fabsf(max_angle_deg)) * YAW_DEG_TO_RAD;
    float cosine = cosf(extreme_rad);
    float motor_deg_per_yaw_deg = MotorDegPerMM() * DART_YAW_PIVOT_DISTANCE_MM *
                                 YAW_DEG_TO_RAD / (cosine * cosine);
    rate_limit_dps = fminf(DART_YAW_MAX_RATE_DPS,
                          DART_MOTOR_4_ANGLE_MAX_SPEED_DPS / motor_deg_per_yaw_deg);
    return isfinite(rate_limit_dps) && rate_limit_dps > 0.0f && min_angle_deg < max_angle_deg;
}

void DartYawStop(void)
{
    if (yaw_motor)
        DJIMotorStop(yaw_motor);
    active = 0;
    reference_rate_dps = 0.0f;
    dart_yaw.reference_rate_dps = 0.0f;
    dart_yaw.state = DART_YAW_DISABLED;
}

static void StopWithError(DartYawError fault)
{
    DartYawStop();
    if (fault == DART_YAW_ERROR_TRAVEL || fault == DART_YAW_ERROR_TRACKING)
        motion_fault_latched = fault;
    dart_yaw.fault = fault;
    dart_yaw.state = DART_YAW_FAULT;
}

void DartYawRequestZero(void)
{
    dart_yaw.zero_request = 1;
}

uint8_t DartYawReferenceReady(void)
{
    return yaw_motor && config_valid && zero_valid &&
           dart_yaw.fault == DART_YAW_ERROR_NONE &&
           DJIMotorFeedbackReady(yaw_motor) && yaw_motor->feedback_epoch == observed_epoch;
}

void DartYawInit(void)
{
    Motor_Init_Config_s config = {
        .can_init_config = {.can_handle = &DART_CAN_HANDLE, .tx_id = DART_MOTOR_4_CAN_ID},
        .motor_type = M3508,
        .controller_param_init_config = {
            .other_angle_feedback_ptr = &motor_feedback_deg,
            .angle_PID = {
                .Kp = DART_MOTOR_4_ANGLE_KP,
                .Ki = DART_MOTOR_4_ANGLE_KI,
                .Kd = DART_MOTOR_4_ANGLE_KD,
                .IntegralLimit = DART_MOTOR_4_ANGLE_INTEGRAL_LIMIT,
                .DeadBand = DART_MOTOR_4_ANGLE_DEADBAND_DEG,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = DART_MOTOR_4_ANGLE_MAX_SPEED_DPS,
            },
            .speed_PID = {
                .Kp = DART_MOTOR_4_SPEED_KP,
                .Ki = DART_MOTOR_4_SPEED_KI,
                .Kd = DART_MOTOR_4_SPEED_KD,
                .IntegralLimit = DART_MOTOR_4_SPEED_INTEGRAL_LIMIT,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = DART_MOTOR_4_SPEED_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .motor_reverse_flag = DART_MOTOR_4_REVERSE,
            .current_command_limit = DART_MOTOR_4_SPEED_MAX_OUT,
        },
    };
    memset((void *)&dart_yaw, 0, sizeof(dart_yaw));
    motor_feedback_deg = motor_zero_deg = reference_deg = goal_deg = reference_rate_dps = 0.0f;
    observed_epoch = 0;
    zero_valid = zero_ever_established = active = last_remote_mode = 0;
    motion_fault_latched = DART_YAW_ERROR_NONE;
    config_valid = ValidateConfig();
    yaw_motor = DJIMotorInit(&config);
    yaw_motor->command_timeout_ms = DART_COMMAND_TIMEOUT_MS;
    DartYawStop();
    dart_yaw.estimated_angle_deg = NAN;
    dart_yaw.estimated_rate_dps = NAN;
    dart_yaw.screw_position_mm = NAN;
    dart_yaw.effective_min_angle_deg = min_angle_deg;
    dart_yaw.effective_max_angle_deg = max_angle_deg;
    if (!config_valid)
        StopWithError(DART_YAW_ERROR_CONFIG);
}

static void EstablishZero(float raw_angle)
{
    motor_zero_deg = raw_angle;
    motor_feedback_deg = reference_deg = goal_deg = reference_rate_dps = 0.0f;
    zero_valid = zero_ever_established = 1;
    active = 0;
    dart_yaw.zero_valid = 1;
    dart_yaw.motor_angle_deg = 0.0f;
    dart_yaw.motor_target_deg = 0.0f;
    dart_yaw.target_angle_deg = 0.0f;
    dart_yaw.reference_angle_deg = 0.0f;
    dart_yaw.estimated_angle_deg = 0.0f;
    dart_yaw.estimated_rate_dps = 0.0f;
    dart_yaw.screw_position_mm = 0.0f;
    dart_yaw.fault = DART_YAW_ERROR_NONE;
}

static void InvalidateZero(void)
{
    zero_valid = 0;
    dart_yaw.zero_valid = 0;
    dart_yaw.estimated_angle_deg = NAN;
    dart_yaw.estimated_rate_dps = NAN;
    dart_yaw.screw_position_mm = NAN;
    dart_yaw.motor_angle_deg = NAN;
}

void DartYawUpdate(uint8_t enable, uint8_t remote_mode,
                   float target_deg, float rate_dps, float dt_s)
{
    uint8_t zero_request = dart_yaw.zero_request;
    dart_yaw.zero_request = 0; // 请求在本周期处理；移动时拒绝，不延后偷偷重设零点。
    if (!yaw_motor || !config_valid)
    {
        StopWithError(DART_YAW_ERROR_CONFIG);
        return;
    }
    uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint32_t epoch = yaw_motor->feedback_epoch;
    uint8_t online = DJIMotorFeedbackReady(yaw_motor);
    float raw_angle = yaw_motor->measure.total_angle;
    float raw_speed = yaw_motor->measure.speed_aps;
    __set_PRIMASK(irq_state);
    dart_yaw.online = online;
    dart_yaw.feedback_epoch = epoch;
    if (epoch != observed_epoch)
    {
        observed_epoch = epoch;
        InvalidateZero();
    }
    if (!online || !isfinite(raw_angle) || !isfinite(raw_speed) ||
        epoch != yaw_motor->feedback_epoch)
    {
        InvalidateZero();
        StopWithError(DART_YAW_ERROR_FEEDBACK);
        if (!zero_ever_established)
            dart_yaw.state = DART_YAW_WAIT_FEEDBACK;
        return;
    }
    if (enable > 1 || remote_mode > 1)
    {
        StopWithError(DART_YAW_ERROR_COMMAND);
        return;
    }
    if (zero_request)
    {
        if (enable || fabsf(raw_speed) > DART_YAW_ZERO_MAX_MOTOR_SPEED_DPS)
        {
            StopWithError(DART_YAW_ERROR_COMMAND);
            return;
        }
        EstablishZero(raw_angle);
    }
    if (!zero_valid && !zero_ever_established && enable &&
        fabsf(raw_speed) <= DART_YAW_ZERO_MAX_MOTOR_SPEED_DPS)
        EstablishZero(raw_angle);

    if (!zero_valid)
    {
        StopWithError(DART_YAW_ERROR_ZERO_REQUIRED);
        return;
    }

    float direction = DART_MOTOR_4_REVERSE == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
    motor_feedback_deg = direction * (raw_angle - motor_zero_deg);
    float estimated_angle = DartYawMotorDegToAngle(motor_feedback_deg);
    dart_yaw.motor_angle_deg = motor_feedback_deg;
    dart_yaw.estimated_angle_deg = estimated_angle;
    dart_yaw.screw_position_mm = motor_feedback_deg / MotorDegPerMM();
    float tangent = dart_yaw.screw_position_mm / DART_YAW_PIVOT_DISTANCE_MM;
    dart_yaw.estimated_rate_dps = direction * raw_speed / MotorDegPerMM() /
        DART_YAW_PIVOT_DISTANCE_MM / (1.0f + tangent * tangent) * YAW_RAD_TO_DEG;
    if (!isfinite(estimated_angle))
    {
        InvalidateZero();
        StopWithError(DART_YAW_ERROR_FEEDBACK);
        return;
    }
    if (!enable)
    {
        DartYawStop();
        motion_fault_latched = DART_YAW_ERROR_NONE;
        dart_yaw.fault = DART_YAW_ERROR_NONE;
        return;
    }
    if (motion_fault_latched != DART_YAW_ERROR_NONE)
    {
        StopWithError(motion_fault_latched);
        return;
    }
    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > DART_YAW_MAX_UPDATE_DT_S ||
        (remote_mode ? !isfinite(rate_dps) : !isfinite(target_deg)))
    {
        StopWithError(DART_YAW_ERROR_COMMAND);
        return;
    }
    // 软件限位不能代替硬限位开关；一旦实测越界，停机后人工检查并复位位置。
    if (estimated_angle < min_angle_deg - 0.0001f || estimated_angle > max_angle_deg + 0.0001f)
    {
        StopWithError(DART_YAW_ERROR_TRAVEL);
        return;
    }
    if (!active || last_remote_mode != remote_mode)
    {
        reference_deg = goal_deg = estimated_angle;
        reference_rate_dps = 0.0f;
    }
    active = 1;
    last_remote_mode = remote_mode;

    if (remote_mode)
        goal_deg += Clamp(rate_dps, -rate_limit_dps, rate_limit_dps) * dt_s;
    else
        goal_deg = target_deg;
    goal_deg = Clamp(goal_deg, min_angle_deg, max_angle_deg);
    // 卡住时不积累一个远处目标；自动模式保留外部目标，下周期重新向它规划。
    float local_goal = Clamp(goal_deg, estimated_angle - DART_YAW_MAX_LEAD_DEG,
                            estimated_angle + DART_YAW_MAX_LEAD_DEG);
    if (remote_mode)
        goal_deg = local_goal;
    float error = local_goal - reference_deg;
    float braking_rate = sqrtf(2.0f * DART_YAW_MAX_ACCEL_DPSS * fabsf(error));
    float wanted_rate = copysignf(fminf(rate_limit_dps, braking_rate), error);
    reference_rate_dps += Clamp(wanted_rate - reference_rate_dps,
                               -DART_YAW_MAX_ACCEL_DPSS * dt_s,
                                DART_YAW_MAX_ACCEL_DPSS * dt_s);
    float delta = reference_rate_dps * dt_s;
    if ((error >= 0.0f && delta >= error) || (error <= 0.0f && delta <= error))
    {
        reference_deg = local_goal;
        reference_rate_dps = 0.0f;
    }
    else
        reference_deg += delta;
    float constrained_ref = Clamp(reference_deg, min_angle_deg, max_angle_deg);
    if (constrained_ref != reference_deg)
        reference_rate_dps = 0.0f;
    reference_deg = constrained_ref;
    if (fabsf(reference_deg - estimated_angle) > DART_YAW_MAX_LEAD_DEG + 0.0001f)
    {
        // 反馈突变/反向运动时，不允许规划位置继续远离实际位置；解除使能后再恢复。
        StopWithError(DART_YAW_ERROR_TRACKING);
        return;
    }

    float motor_target = DartYawAngleToMotorDeg(reference_deg);
    if (!isfinite(motor_target))
    {
        StopWithError(DART_YAW_ERROR_COMMAND);
        return;
    }
    DJIMotorOuterLoop(yaw_motor, ANGLE_LOOP);
    yaw_motor->motor_controller.angle_PID.MaxOut = DART_MOTOR_4_ANGLE_MAX_SPEED_DPS;
    if (!DJIMotorSetRefForEpoch(yaw_motor, motor_target, observed_epoch))
    {
        InvalidateZero();
        StopWithError(DART_YAW_ERROR_FEEDBACK);
        return;
    }
    DJIMotorEnable(yaw_motor);
    dart_yaw.target_angle_deg = goal_deg;
    dart_yaw.reference_angle_deg = reference_deg;
    dart_yaw.reference_rate_dps = reference_rate_dps;
    dart_yaw.motor_target_deg = motor_target;
    dart_yaw.fault = DART_YAW_ERROR_NONE;
    dart_yaw.state = fabsf(goal_deg - estimated_angle) < 0.001f && fabsf(raw_speed) < 30.0f
        ? DART_YAW_READY : DART_YAW_MOVING;
}
