#ifndef DJI_PID_CAPTURE_H
#define DJI_PID_CAPTURE_H
#include "dji_motor.h"
#include "robot_def.h"

#if DART_PID_CAPTURE_ENABLE

/* Little-endian binary format, exported as one block from Ozone. */
typedef struct {
    uint16_t time_us_low; /* low 16 bits of actual relative MCU microseconds */
    int16_t u;           /* exact signed CAN command, no quantization */
    float y;
} DJIPIDSample;
typedef struct {
    uint32_t magic, version, header_bytes, record_bytes;
    uint32_t capacity, count, state, clock_hz; /* state: 0 idle, 1 recording, 2 frozen */
    uint32_t can_bus, motor_id, feedback_epoch, speed_pid_improve;
    uint32_t feedforward_flags;
    uint32_t error_flags; /* OR of missing ready/queued bits; bit3: no feedback */
    uint32_t repeated_feedback_count, max_feedback_hold_us;
    uint32_t capture_id_low, capture_id_high, reference_address, reference_bytes;
    DJIPIDSample samples[DART_PID_CAPTURE_CAPACITY];
} DJIPIDCapture;

typedef struct {
    uint32_t magic, version, header_bytes, record_bytes;
    uint32_t capacity, count, state, capture_id_low;
    uint32_t capture_id_high, can_bus, motor_id;
    float speed_kp, speed_ki, speed_kd;
    uint32_t reserved[2];
    float samples[DART_PID_CAPTURE_CAPACITY];
} DJIPIDReferenceCapture;

extern volatile DJIPIDCapture g_pid_capture;
extern volatile uint32_t g_pid_capture_request; /* 1 start/restart, 2 freeze; never enables motor */
extern volatile uint32_t g_pid_capture_bus;
extern volatile uint32_t g_pid_capture_motor_id;
extern volatile uint32_t g_pid_capture_bytes;
extern volatile DJIPIDReferenceCapture g_pid_capture_reference;

void DJIPIDCaptureBegin(DJIMotorInstance *motor, uint8_t ready);
void DJIPIDCaptureSent(uint8_t sender_group, const uint8_t *frame, uint8_t queued);
void DJIPIDCaptureReference(DJIMotorInstance *motor, float reference, float measure);
#else
static inline void DJIPIDCaptureBegin(DJIMotorInstance *motor, uint8_t ready)
{ (void)motor; (void)ready; }
static inline void DJIPIDCaptureSent(uint8_t group, const uint8_t *frame, uint8_t queued)
{ (void)group; (void)frame; (void)queued; }
static inline void DJIPIDCaptureReference(DJIMotorInstance *motor, float reference, float measure)
{ (void)motor; (void)reference; (void)measure; }
#endif
#endif
