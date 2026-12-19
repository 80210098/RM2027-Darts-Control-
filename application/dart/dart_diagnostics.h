#pragma once

#include "dart_auto.h"

#define DART_TRACE_CAPACITY 64u
#define DART_TRACE_AFTER_FAULT 16u

typedef struct {
    float speed_ref_dps;
    float speed_dps;
    float integral;
    int16_t current_command_raw;
    int16_t current_feedback_raw;
    uint32_t last_feedback_ms;
    uint8_t feedback_ready;
    uint8_t control_ready;
} DartDriveSample;

typedef struct {
    uint32_t time_ms;
    DartAutoState stage;
    DartDriveSample motor[2];
    uint32_t can_fail_count;
} DartTraceSample;

typedef struct {
    uint8_t valid;
    uint8_t clear_request; // 禁能时写 1，清除记录，控制联锁独立处理
    uint8_t mode;
    DartStopReason reason;
    DartAutoFault fault;
    uint32_t last_input_ms;
    uint32_t max_launch_gap_ms;
    uint32_t max_motor_gap_ms;
    uint32_t can_consecutive_fail;
    uint32_t can_last_success_ms;
    uint32_t trace_index;
    DartTraceSample sample;
} DartFaultSnapshot;

typedef struct {
    uint32_t next;
    uint32_t count;
    uint8_t frozen;
    DartTraceSample samples[DART_TRACE_CAPACITY];
} DartTrace;

extern volatile DartFaultSnapshot dart_fault_snapshot;
extern volatile DartTrace dart_trace;

void DartDiagnosticsReport(uint8_t enabled, DartStopReason reason, uint32_t gap_ms);
void DartDiagnosticsSample(void);
