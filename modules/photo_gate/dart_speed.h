#ifndef DART_SPEED_H
#define DART_SPEED_H

#include <stdint.h>

#define DART_GATE1_EDGE 0x01U
#define DART_GATE2_EDGE 0x02U

typedef enum {
    DART_STATE_STARTUP = 0,
    DART_STATE_WAIT_CLEAR = 1,
    DART_STATE_ARMED = 2,
    DART_STATE_WAIT_GATE2 = 3
} DartState;

typedef enum {
    DART_ERROR_NONE = 0,
    DART_ERROR_TIMEOUT = 1,
    DART_ERROR_GATE2_FIRST = 2,
    DART_ERROR_TOO_FAST = 3,
    DART_ERROR_GATE1_RETRIGGER = 4,
    DART_ERROR_AMBIGUOUS_EDGES = 5,
    DART_ERROR_INVALID_DISTANCE = 6
} DartError;

extern volatile float g_dart_gate_distance_mm;
extern volatile float g_dart_result_distance_mm;
extern volatile float g_dart_speed_mps;
extern volatile float g_dart_speed_kmh;
extern volatile uint32_t g_dart_start_time_us;
extern volatile uint32_t g_dart_end_time_us;
extern volatile uint32_t g_dart_flight_time_us;
extern volatile uint32_t g_dart_last_attempt_time_us;
extern volatile uint32_t g_dart_measurement_count;
extern volatile uint32_t g_dart_rejected_count;
extern volatile uint32_t g_dart_timeout_count;
extern volatile uint32_t g_dart_order_error_count;
extern volatile uint32_t g_dart_retrigger_count;
extern volatile uint32_t g_dart_ambiguous_count;
extern volatile uint32_t g_dart_gate1_level;
extern volatile uint32_t g_dart_gate2_level;
extern volatile uint32_t g_dart_gate1_edge_count;
extern volatile uint32_t g_dart_gate2_edge_count;
extern volatile uint32_t g_dart_gate1_trigger_count;
extern volatile uint32_t g_dart_gate2_trigger_count;
extern volatile uint32_t g_dart_state;
extern volatile uint32_t g_dart_ready;
extern volatile uint32_t g_dart_result_valid;
extern volatile uint32_t g_dart_last_error;
extern volatile uint32_t g_dart_result_pending;
extern volatile uint32_t g_dart_timer_us;

/* All entry points must be serialized by the hardware adapter. D mode: 0 = blocked. */
void DartSpeed_Init(uint32_t now_us, uint8_t gate1_level, uint8_t gate2_level);
void DartSpeed_Enable(uint32_t now_us, uint8_t gate1_level, uint8_t gate2_level);
void DartSpeed_OnEdges(uint32_t now_us, uint8_t edges,
                       uint8_t gate1_level, uint8_t gate2_level);
void DartSpeed_Process(uint32_t now_us, uint8_t gate1_level, uint8_t gate2_level);

#endif
