#include "dart_servo.h"

#include "robot_def.h"
#include "tim.h"

#if DART_SERVO_MAX_ANGLE_DEG == 0
#error "DART_SERVO_MAX_ANGLE_DEG must be greater than zero"
#endif
#if DART_SERVO_PULSE_MIN_US == 0 || DART_SERVO_PULSE_MIN_US >= DART_SERVO_PULSE_MAX_US || DART_SERVO_PULSE_MAX_US >= 20000
#error "Servo pulse limits must satisfy 0 < min < max < 20000 us"
#endif
#if DART_SERVO_INITIAL_ANGLE_DEG != DART_SERVO_READY_ANGLE_DEG && \
    DART_SERVO_INITIAL_ANGLE_DEG != DART_SERVO_FIRE_ANGLE_DEG
#error "Servo initial angle must be a configured endpoint"
#endif

static uint8_t servo_pwm_started;

void DartServoInit(void)
{
    __HAL_TIM_SET_COMPARE(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL, 0u);
    HAL_TIM_PWM_Stop(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL);
    servo_pwm_started = 0;
}

uint8_t DartServoUpdate(uint8_t enable, uint16_t angle_deg)
{
    if (!enable || angle_deg > DART_SERVO_MAX_ANGLE_DEG)
    {
        __HAL_TIM_SET_COMPARE(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL, 0u);
        if (servo_pwm_started && HAL_TIM_PWM_Stop(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL) != HAL_OK)
            return 0;
        servo_pwm_started = 0;
        return !enable;
    }

    uint32_t pulse_us = DART_SERVO_PULSE_MIN_US +
        (DART_SERVO_PULSE_MAX_US - DART_SERVO_PULSE_MIN_US) * (uint32_t)angle_deg /
        DART_SERVO_MAX_ANGLE_DEG;

    // TIM1 每个计数为 1 us；不改共享定时器的频率和其他通道。
    __HAL_TIM_SET_COMPARE(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL, pulse_us);
    if (!servo_pwm_started)
    {
        if (HAL_TIM_PWM_Start(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL) == HAL_OK)
            servo_pwm_started = 1;
        else {
            __HAL_TIM_SET_COMPARE(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL, 0u);
            HAL_TIM_PWM_Stop(&DART_SERVO_TIM_HANDLE, DART_SERVO_TIM_CHANNEL);
        }
    }
    return servo_pwm_started;
}
