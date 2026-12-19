#include "dart_feed.h"

#include "robot_def.h"
#include "tim.h"

_Static_assert(DART_FEED_SERVO_1_MAX_ANGLE_DEG > 0 &&
               DART_FEED_SERVO_1_MAX_ANGLE_DEG <= UINT16_MAX &&
               DART_FEED_SERVO_2_MAX_ANGLE_DEG > 0 &&
               DART_FEED_SERVO_2_MAX_ANGLE_DEG <= UINT16_MAX &&
               DART_FEED_SERVO_3_MAX_ANGLE_DEG > 0 &&
               DART_FEED_SERVO_3_MAX_ANGLE_DEG <= UINT16_MAX,
               "Invalid feed servo travel");
_Static_assert(DART_FEED_SERVO_1_PULSE_MIN_US > 0 &&
               DART_FEED_SERVO_1_PULSE_MIN_US < DART_FEED_SERVO_1_PULSE_MAX_US &&
               DART_FEED_SERVO_1_PULSE_MAX_US < 20000 &&
               DART_FEED_SERVO_2_PULSE_MIN_US > 0 &&
               DART_FEED_SERVO_2_PULSE_MIN_US < DART_FEED_SERVO_2_PULSE_MAX_US &&
               DART_FEED_SERVO_2_PULSE_MAX_US < 20000 &&
               DART_FEED_SERVO_3_PULSE_MIN_US > 0 &&
               DART_FEED_SERVO_3_PULSE_MIN_US < DART_FEED_SERVO_3_PULSE_MAX_US &&
               DART_FEED_SERVO_3_PULSE_MAX_US < 20000,
               "Feed pulse limits must satisfy 0 < min < max < 20000 us");
_Static_assert(DART_FEED_SERVO_1_DOWN_ANGLE_DEG <= DART_FEED_SERVO_1_MAX_ANGLE_DEG &&
               DART_FEED_SERVO_1_UP_ANGLE_DEG <= DART_FEED_SERVO_1_MAX_ANGLE_DEG &&
               DART_FEED_SERVO_2_DOWN_ANGLE_DEG <= DART_FEED_SERVO_2_MAX_ANGLE_DEG &&
               DART_FEED_SERVO_2_UP_ANGLE_DEG <= DART_FEED_SERVO_2_MAX_ANGLE_DEG &&
               DART_FEED_SERVO_3_LOCK_ANGLE_DEG <= DART_FEED_SERVO_3_MAX_ANGLE_DEG &&
               DART_FEED_SERVO_3_RELEASE_ANGLE_DEG <= DART_FEED_SERVO_3_MAX_ANGLE_DEG,
               "Feed endpoint exceeds servo travel");

static uint8_t pwm_started[3];
volatile DartFeedDebug dart_feed_state;

static void Stop(void)
{
    if (pwm_started[0] || pwm_started[1] || pwm_started[2])
        ++dart_feed_state.stop_count;
    __HAL_TIM_SET_COMPARE(&DART_FEED_SERVO_1_TIM_HANDLE, DART_FEED_SERVO_1_TIM_CHANNEL, 0u);
    __HAL_TIM_SET_COMPARE(&DART_FEED_SERVO_2_TIM_HANDLE, DART_FEED_SERVO_2_TIM_CHANNEL, 0u);
    __HAL_TIM_SET_COMPARE(&DART_FEED_SERVO_3_TIM_HANDLE, DART_FEED_SERVO_3_TIM_CHANNEL, 0u);
    HAL_TIM_PWM_Stop(&DART_FEED_SERVO_1_TIM_HANDLE, DART_FEED_SERVO_1_TIM_CHANNEL);
    HAL_TIM_PWM_Stop(&DART_FEED_SERVO_2_TIM_HANDLE, DART_FEED_SERVO_2_TIM_CHANNEL);
    HAL_TIM_PWM_Stop(&DART_FEED_SERVO_3_TIM_HANDLE, DART_FEED_SERVO_3_TIM_CHANNEL);
    pwm_started[0] = pwm_started[1] = pwm_started[2] = 0;
    dart_feed_state.enabled = 0;
    for (unsigned i = 0; i < 3; ++i)
        dart_feed_state.pulse_us[i] = 0;
}

void DartFeedInit(void)
{
    Stop();
    dart_feed_state = (DartFeedDebug){0};
}

uint8_t DartFeedUpdate(uint8_t enable, uint16_t angle_1_deg, uint16_t angle_2_deg,
                       uint16_t angle_3_deg)
{
    if (!enable) {
        Stop();
        return 1;
    }
    if (angle_1_deg > DART_FEED_SERVO_1_MAX_ANGLE_DEG ||
        angle_2_deg > DART_FEED_SERVO_2_MAX_ANGLE_DEG ||
        angle_3_deg > DART_FEED_SERVO_3_MAX_ANGLE_DEG) {
        ++dart_feed_state.fault_count;
        Stop();
        return 0;
    }
    // TIM1/TIM8 均已在启动时配置成1 MHz、20 ms；不修改共享周期或发射舵机通道。
    uint32_t pulse_1 = DART_FEED_SERVO_1_PULSE_MIN_US +
        (DART_FEED_SERVO_1_PULSE_MAX_US - DART_FEED_SERVO_1_PULSE_MIN_US) *
        (uint32_t)angle_1_deg / DART_FEED_SERVO_1_MAX_ANGLE_DEG;
    uint32_t pulse_2 = DART_FEED_SERVO_2_PULSE_MIN_US +
        (DART_FEED_SERVO_2_PULSE_MAX_US - DART_FEED_SERVO_2_PULSE_MIN_US) *
        (uint32_t)angle_2_deg / DART_FEED_SERVO_2_MAX_ANGLE_DEG;
    uint32_t pulse_3 = DART_FEED_SERVO_3_PULSE_MIN_US +
        (DART_FEED_SERVO_3_PULSE_MAX_US - DART_FEED_SERVO_3_PULSE_MIN_US) *
        (uint32_t)angle_3_deg / DART_FEED_SERVO_3_MAX_ANGLE_DEG;
    __HAL_TIM_SET_COMPARE(&DART_FEED_SERVO_3_TIM_HANDLE, DART_FEED_SERVO_3_TIM_CHANNEL, pulse_3);
    __HAL_TIM_SET_COMPARE(&DART_FEED_SERVO_1_TIM_HANDLE, DART_FEED_SERVO_1_TIM_CHANNEL, pulse_1);
    __HAL_TIM_SET_COMPARE(&DART_FEED_SERVO_2_TIM_HANDLE, DART_FEED_SERVO_2_TIM_CHANNEL, pulse_2);
    if (!pwm_started[2]) {
        if (HAL_TIM_PWM_Start(&DART_FEED_SERVO_3_TIM_HANDLE, DART_FEED_SERVO_3_TIM_CHANNEL) != HAL_OK)
            goto failed;
        pwm_started[2] = 1;
    }
    if (!pwm_started[0]) {
        if (HAL_TIM_PWM_Start(&DART_FEED_SERVO_1_TIM_HANDLE, DART_FEED_SERVO_1_TIM_CHANNEL) != HAL_OK)
            goto failed;
        pwm_started[0] = 1;
    }
    if (!pwm_started[1]) {
        if (HAL_TIM_PWM_Start(&DART_FEED_SERVO_2_TIM_HANDLE, DART_FEED_SERVO_2_TIM_CHANNEL) != HAL_OK)
            goto failed;
        pwm_started[1] = 1;
    }
    const uint16_t angles[3] = {angle_1_deg, angle_2_deg, angle_3_deg};
    const uint32_t pulses[3] = {pulse_1, pulse_2, pulse_3};
    for (unsigned i = 0; i < 3; ++i) {
        if (!dart_feed_state.enabled || dart_feed_state.angle_deg[i] != angles[i])
            ++dart_feed_state.angle_change_count[i];
        dart_feed_state.angle_deg[i] = angles[i];
        dart_feed_state.pulse_us[i] = pulses[i];
    }
    if (!dart_feed_state.enabled)
        ++dart_feed_state.start_count;
    dart_feed_state.enabled = 1;
    return 1;
failed:
    ++dart_feed_state.fault_count;
    Stop();
    return 0;
}
