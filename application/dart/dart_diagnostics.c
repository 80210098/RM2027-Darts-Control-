#include "dart_diagnostics.h"
#include "dart_cmd.h"
#include "dji_motor.h"
#include "main.h"

volatile DartFaultSnapshot dart_fault_snapshot;
volatile DartTrace dart_trace;

// 执行任务只发布阶段和首个事件。电机任务在本拍 CAN 提交后独占写入曲线。
typedef struct {
    uint8_t enabled;
    DartAutoState stage;
    DartAutoFault fault;
    DartStopReason event;
    uint32_t max_gap_ms;
} LaunchStatus;

static volatile LaunchStatus launch;

void DartDiagnosticsReport(uint8_t enabled, DartStopReason reason, uint32_t gap_ms)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (!launch.enabled && enabled) launch.max_gap_ms = 0;
    if (launch.enabled && gap_ms > launch.max_gap_ms) launch.max_gap_ms = gap_ms;
    if (launch.event == DART_STOP_NONE) {
        if (reason != DART_STOP_NONE && (launch.enabled || enabled)) {
            launch.event = reason;
            // 已退到 FAULT/IDLE 时保留上一拍所处的阶段。
            if (dart_auto.state == DART_AUTO_FAULT && dart_return.stop_reason != DART_STOP_NONE)
                launch.stage = dart_return.stop_stage;
        } else {
            launch.stage = dart_auto.state;
        }
        launch.fault = dart_auto.fault;
    }
    launch.enabled = enabled;
    __set_PRIMASK(irq);
}

void DartDiagnosticsSample(void)
{
    static uint32_t previous_ms, max_gap_ms, remaining;
    static uint8_t previously_enabled;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    LaunchStatus status = launch;
    launch.event = DART_STOP_NONE;
    __set_PRIMASK(irq);

    uint32_t now = HAL_GetTick();
    uint32_t gap_ms = previously_enabled ? now - previous_ms : 0;
    if (!previously_enabled) max_gap_ms = 0;
    if (gap_ms > max_gap_ms) max_gap_ms = gap_ms;
    previous_ms = now;
    previously_enabled = status.enabled;
    if (dart_fault_snapshot.clear_request) {
        dart_fault_snapshot.clear_request = 0;
        if (!status.enabled) {
            dart_fault_snapshot = (DartFaultSnapshot){0};
            dart_trace.next = dart_trace.count = dart_trace.frozen = 0;
            remaining = 0;
            return;
        }
    }
    if (dart_trace.frozen) return;
    const volatile DJICanTxDebug *tx = &g_dji_can_tx[1]; // CAN1, 0x200
    DartTraceSample sample = {.time_ms = now, .stage = status.stage, .can_fail_count = tx->fail_count};
    for (unsigned i = 0; i < 2; ++i) {
        const volatile DJIMotorDebug *motor = &g_dji_motor_debug[i];
        sample.motor[i] = (DartDriveSample){
            .speed_ref_dps = motor->speed_ref_dps, .speed_dps = motor->speed_dps,
            .integral = motor->speed_integral, .current_command_raw = motor->current_command_raw,
            .current_feedback_raw = motor->current_feedback_raw, .last_feedback_ms = motor->last_feedback_ms,
            .feedback_ready = motor->feedback_ready, .control_ready = motor->control_ready,
        };
    }
    uint32_t index = dart_trace.next;
    dart_trace.samples[index] = sample;
    dart_trace.next = (index + 1u) % DART_TRACE_CAPACITY;
    if (dart_trace.count < DART_TRACE_CAPACITY) ++dart_trace.count;
    if (dart_fault_snapshot.valid) {
        if (--remaining == 0) dart_trace.frozen = 1;
        return;
    }
    if (status.enabled && status.event == DART_STOP_NONE) {
        if (tx->consecutive_fail) status.event = DART_STOP_CAN_TX;
        else if (gap_ms > DART_COMMAND_TIMEOUT_MS || status.max_gap_ms > DART_COMMAND_TIMEOUT_MS)
            status.event = DART_STOP_TASK_GAP;
    }
    if (status.event == DART_STOP_NONE) return;
    dart_fault_snapshot = (DartFaultSnapshot){
        .mode = DART_CONTROL_MODE, .reason = status.event, .fault = status.fault,
        .last_input_ms = dart_last_input_ms, .max_launch_gap_ms = status.max_gap_ms,
        .max_motor_gap_ms = max_gap_ms, .can_consecutive_fail = tx->consecutive_fail,
        .can_last_success_ms = tx->last_success_ms, .trace_index = index, .sample = sample,
    };
    remaining = DART_TRACE_AFTER_FAULT;
    dart_fault_snapshot.valid = 1;
}
