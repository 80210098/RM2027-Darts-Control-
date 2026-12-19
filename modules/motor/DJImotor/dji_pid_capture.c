#include "dji_pid_capture.h"
#if DART_PID_CAPTURE_ENABLE
#include <stddef.h>

_Static_assert(sizeof(DJIPIDSample) == 8, "Capture record layout changed");
_Static_assert(offsetof(DJIPIDCapture, samples) == 80, "Capture header layout changed");
_Static_assert(offsetof(DJIPIDReferenceCapture, samples) == 64, "Reference header layout changed");
_Static_assert(DART_PID_CAPTURE_CAPACITY >= 400, "Capture too short");
_Static_assert(sizeof(DJIPIDCapture) <= 65536u, "Capture exceeds CCMRAM");

#ifndef DJI_CAPTURE_STORAGE
#define DJI_CAPTURE_STORAGE __attribute__((section(".pid_capture_bss"), aligned(4)))
#endif
volatile DJIPIDCapture g_pid_capture DJI_CAPTURE_STORAGE;
volatile DJIPIDReferenceCapture g_pid_capture_reference;
volatile uint32_t g_pid_capture_request;
volatile uint32_t g_pid_capture_bus = DART_PID_CAPTURE_DEFAULT_BUS;
volatile uint32_t g_pid_capture_motor_id = DART_PID_CAPTURE_DEFAULT_MOTOR_ID;
volatile uint32_t g_pid_capture_bytes = sizeof(DJIPIDCapture);
static DJIMotorInstance *selected;
static DJIPIDSample pending;
static uint32_t last_cycles, elapsed_cycles;
static uint32_t pending_flags, pending_sequence, last_sequence, last_change_us, pending_us;
static uint8_t pending_valid;
static float pending_reference;
static uint8_t reference_valid;

void DJIPIDCaptureBegin(DJIMotorInstance *motor, uint8_t ready)
{
    uint32_t request = g_pid_capture_request;
    if (request == 2u) {
        g_pid_capture.state = 2u;
        g_pid_capture_reference.state = 2u;
        pending_valid = 0;
        g_pid_capture_request = 0;
    } else if (request == 1u) {
        g_pid_capture_bytes = sizeof(DJIPIDCapture);
        g_pid_capture.state = 0;
        g_pid_capture.magic = 0x4D333538u;
        g_pid_capture.version = 3u;
        g_pid_capture.header_bytes = 80u;
        g_pid_capture.record_bytes = sizeof(DJIPIDSample);
        g_pid_capture.capacity = DART_PID_CAPTURE_CAPACITY;
        g_pid_capture.count = 0;
        g_pid_capture.clock_hz = SystemCoreClock;
        g_pid_capture.can_bus = g_pid_capture_bus;
        g_pid_capture.motor_id = g_pid_capture_motor_id;
        g_pid_capture.feedback_epoch = 0;
        g_pid_capture.speed_pid_improve = 0;
        g_pid_capture.feedforward_flags = 0;
        g_pid_capture.error_flags = 0;
        g_pid_capture.repeated_feedback_count = 0;
        g_pid_capture.max_feedback_hold_us = 0;
        g_pid_capture.capture_id_low = DWT->CYCCNT;
        g_pid_capture.capture_id_high = HAL_GetTick();
        g_pid_capture.reference_address = (uint32_t)(uintptr_t)&g_pid_capture_reference;
        g_pid_capture.reference_bytes = sizeof(DJIPIDReferenceCapture);
        g_pid_capture_reference.magic = 0x50494452u;
        g_pid_capture_reference.version = 1u;
        g_pid_capture_reference.header_bytes = 64u;
        g_pid_capture_reference.record_bytes = sizeof(float);
        g_pid_capture_reference.capacity = DART_PID_CAPTURE_CAPACITY;
        g_pid_capture_reference.count = 0;
        g_pid_capture_reference.state = 1u;
        g_pid_capture_reference.capture_id_low = g_pid_capture.capture_id_low;
        g_pid_capture_reference.capture_id_high = g_pid_capture.capture_id_high;
        g_pid_capture_reference.can_bus = g_pid_capture.can_bus;
        g_pid_capture_reference.motor_id = g_pid_capture.motor_id;
        g_pid_capture_reference.speed_kp = 0;
        g_pid_capture_reference.speed_ki = 0;
        g_pid_capture_reference.speed_kd = 0;
        g_pid_capture_reference.reserved[0] = g_pid_capture_reference.reserved[1] = 0;
        selected = NULL;
        pending_valid = 0;
        elapsed_cycles = 0;
        last_sequence = last_change_us = 0;
        g_pid_capture.state = 1u;
        g_pid_capture_request = 0;
    }
    if (g_pid_capture.state != 1u || motor->motor_type != M3508)
        return;
    uint32_t bus = motor->motor_can_instance->can_handle == &hcan1 ? 1u : 2u;
    if (bus != g_pid_capture.can_bus || motor->motor_can_instance->tx_id != g_pid_capture.motor_id)
        return;
    if (selected == NULL) {
        selected = motor;
        g_pid_capture.feedback_epoch = motor->feedback_epoch;
        g_pid_capture.speed_pid_improve = motor->motor_controller.speed_PID.Improve;
        g_pid_capture.feedforward_flags = motor->motor_settings.feedforward_flag;
        g_pid_capture_reference.speed_kp = motor->motor_controller.speed_PID.Kp;
        g_pid_capture_reference.speed_ki = motor->motor_controller.speed_PID.Ki;
        g_pid_capture_reference.speed_kd = motor->motor_controller.speed_PID.Kd;
    }
    /* Snapshot only a few words with IRQs masked; no CAN/formatting in this section. */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t cycles = DWT->CYCCNT;
    pending.y = motor->measure.speed_aps;
    pending_sequence = motor->feedback_sequence;
    uint8_t same_epoch = motor->feedback_epoch == g_pid_capture.feedback_epoch;
    __set_PRIMASK(primask);
    if (g_pid_capture.count != 0u) {
        uint32_t delta = cycles - last_cycles; /* handles CYCCNT wrap */
        if (delta > SystemCoreClock / 20u || UINT32_MAX - elapsed_cycles < delta)
            g_pid_capture.error_flags |= 16u; /* gap >=50ms or total timestamp overflow */
        elapsed_cycles += delta;
    }
    last_cycles = cycles;
    pending_us = (uint32_t)((uint64_t)elapsed_cycles * 1000000u / SystemCoreClock);
    pending.time_us_low = (uint16_t)pending_us;
    pending_flags = ready && same_epoch ? 2u : 0u;
    pending_valid = 1;
    reference_valid = 0;
}

void DJIPIDCaptureReference(DJIMotorInstance *motor, float reference, float measure)
{
    if (pending_valid && motor == selected && g_pid_capture.state == 1u) {
        pending_reference = reference;
        pending.y = measure; /* exact feedback used for this speed PID calculation */
        reference_valid = isfinite(reference) && isfinite(measure);
    }
}

void DJIPIDCaptureSent(uint8_t sender_group, const uint8_t *frame, uint8_t queued)
{
    if (!pending_valid || selected == NULL || sender_group != selected->sender_group ||
        g_pid_capture.state != 1u)
        return;
    uint32_t n = g_pid_capture.count;
    if (n >= DART_PID_CAPTURE_CAPACITY) {
        g_pid_capture.state = 2u;
        pending_valid = 0;
        return;
    }
    uint8_t offset = 2u * selected->message_num;
    pending.u = (int16_t)((uint16_t)frame[offset] << 8 | frame[offset + 1u]);
    if (queued)
        pending_flags |= 1u; /* HAL accepted into a mailbox; not proof of physical delivery */
    if (selected->control_active && DJIMotorFeedbackReady(selected) &&
        selected->feedback_epoch == g_pid_capture.feedback_epoch &&
        selected->stop_flag == MOTOR_ENABLED &&
        (!selected->command_timeout_ms ||
         HAL_GetTick() - selected->last_command_ms <= selected->command_timeout_ms) &&
        selected->command_feedback_epoch == selected->feedback_epoch)
        pending_flags |= 4u;
    g_pid_capture.error_flags |= 7u & ~pending_flags;
    if (!reference_valid)
        g_pid_capture.error_flags |= 32u;
    if (!pending_sequence)
        g_pid_capture.error_flags |= 8u;
    if (n == 0u || pending_sequence != last_sequence)
        last_change_us = pending_us;
    else
        g_pid_capture.repeated_feedback_count++;
    uint32_t hold_us = pending_us - last_change_us;
    if (hold_us > g_pid_capture.max_feedback_hold_us)
        g_pid_capture.max_feedback_hold_us = hold_us;
    last_sequence = pending_sequence;
    g_pid_capture.samples[n] = pending;
    g_pid_capture_reference.samples[n] = pending_reference;
    __DMB();
    g_pid_capture_reference.count = n + 1u;
    g_pid_capture.count = n + 1u;
    pending_valid = 0;
    if (n + 1u == DART_PID_CAPTURE_CAPACITY) {
        g_pid_capture.state = 2u;
        g_pid_capture_reference.state = 2u;
    }
}
#endif
