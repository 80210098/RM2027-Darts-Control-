#include "dart_speed.h"

#include "dart_config.h"
#include <math.h>

_Static_assert(DART_MIN_FLIGHT_TIME_US > 0U, "Minimum time must be positive");
_Static_assert(DART_MAX_FLIGHT_TIME_US > DART_MIN_FLIGHT_TIME_US, "Invalid time window");
_Static_assert(DART_MAX_FLIGHT_TIME_US < 0x80000000U, "Timeout must fit wrap-safe interval");
_Static_assert(DART_CLEAR_STABLE_TIME_US > 0U, "A stable clear interval is required");

volatile float g_dart_gate_distance_mm = DART_GATE_DISTANCE_MM;
volatile float g_dart_result_distance_mm = 0.0f;
volatile float g_dart_speed_mps = 0.0f;
volatile float g_dart_speed_kmh = 0.0f;
volatile uint32_t g_dart_start_time_us;
volatile uint32_t g_dart_end_time_us;
volatile uint32_t g_dart_flight_time_us;
volatile uint32_t g_dart_last_attempt_time_us;
volatile uint32_t g_dart_measurement_count;
volatile uint32_t g_dart_rejected_count;
volatile uint32_t g_dart_timeout_count;
volatile uint32_t g_dart_order_error_count;
volatile uint32_t g_dart_retrigger_count;
volatile uint32_t g_dart_ambiguous_count;
volatile uint32_t g_dart_gate1_level;
volatile uint32_t g_dart_gate2_level;
volatile uint32_t g_dart_gate1_edge_count;
volatile uint32_t g_dart_gate2_edge_count;
volatile uint32_t g_dart_gate1_trigger_count;
volatile uint32_t g_dart_gate2_trigger_count;
volatile uint32_t g_dart_state;
volatile uint32_t g_dart_ready;
volatile uint32_t g_dart_result_valid;
volatile uint32_t g_dart_last_error;
volatile uint32_t g_dart_result_pending;
volatile uint32_t g_dart_timer_us;

static uint32_t clear_since_us;
static uint8_t clear_interval_active;
static uint32_t pending_elapsed_us;
static float shot_distance_mm;

static void SetLevels(uint32_t now_us, uint8_t level1, uint8_t level2)
{
    g_dart_timer_us = now_us;
    g_dart_gate1_level = (level1 != 0U) ? 1U : 0U;
    g_dart_gate2_level = (level2 != 0U) ? 1U : 0U;
}

static uint8_t BothClear(void)
{
    return (g_dart_gate1_level != 0U) && (g_dart_gate2_level != 0U);
}

static void SetState(DartState state)
{
    g_dart_state = (uint32_t)state;
    g_dart_ready = (state == DART_STATE_ARMED) ? 1U : 0U;
}

static void ResetClearInterval(uint32_t now_us)
{
    clear_since_us = now_us;
    clear_interval_active = BothClear();
}

static void WaitForClear(uint32_t now_us)
{
    SetState(DART_STATE_WAIT_CLEAR);
    ResetClearInterval(now_us);
}

static void Reject(DartError error, uint32_t now_us)
{
    g_dart_rejected_count++;
    g_dart_result_valid = 0U;
    g_dart_last_error = (uint32_t)error;
    switch (error)
    {
        case DART_ERROR_TIMEOUT: g_dart_timeout_count++; break;
        case DART_ERROR_GATE2_FIRST: g_dart_order_error_count++; break;
        case DART_ERROR_GATE1_RETRIGGER: g_dart_retrigger_count++; break;
        case DART_ERROR_AMBIGUOUS_EDGES: g_dart_ambiguous_count++; break;
        default: break;
    }
    WaitForClear(now_us);
}

void DartSpeed_Init(uint32_t now_us, uint8_t gate1_level, uint8_t gate2_level)
{
    g_dart_gate_distance_mm = DART_GATE_DISTANCE_MM;
    g_dart_result_distance_mm = 0.0f;
    g_dart_speed_mps = 0.0f;
    g_dart_speed_kmh = 0.0f;
    g_dart_start_time_us = 0U;
    g_dart_end_time_us = 0U;
    g_dart_flight_time_us = 0U;
    g_dart_last_attempt_time_us = 0U;
    g_dart_measurement_count = 0U;
    g_dart_rejected_count = 0U;
    g_dart_timeout_count = 0U;
    g_dart_order_error_count = 0U;
    g_dart_retrigger_count = 0U;
    g_dart_ambiguous_count = 0U;
    g_dart_gate1_edge_count = 0U;
    g_dart_gate2_edge_count = 0U;
    g_dart_gate1_trigger_count = 0U;
    g_dart_gate2_trigger_count = 0U;
    g_dart_result_valid = 0U;
    g_dart_last_error = DART_ERROR_NONE;
    g_dart_result_pending = 0U;
    pending_elapsed_us = 0U;
    shot_distance_mm = 0.0f;
    clear_interval_active = 0U;
    clear_since_us = now_us;
    SetLevels(now_us, gate1_level, gate2_level);
    SetState(DART_STATE_STARTUP);
}

void DartSpeed_Enable(uint32_t now_us, uint8_t gate1_level, uint8_t gate2_level)
{
    if (g_dart_state != DART_STATE_STARTUP)
    {
        return;
    }
    SetLevels(now_us, gate1_level, gate2_level);
    WaitForClear(now_us);
}

void DartSpeed_OnEdges(uint32_t now_us, uint8_t edges,
                       uint8_t gate1_level, uint8_t gate2_level)
{
    const uint8_t relevant = edges & (DART_GATE1_EDGE | DART_GATE2_EDGE);
    const uint8_t gate1_falling = ((relevant & DART_GATE1_EDGE) != 0U) && (gate1_level == 0U);
    const uint8_t gate2_falling = ((relevant & DART_GATE2_EDGE) != 0U) && (gate2_level == 0U);
    uint32_t elapsed_us;

    SetLevels(now_us, gate1_level, gate2_level);
    if ((relevant & DART_GATE1_EDGE) != 0U)
    {
        g_dart_gate1_edge_count++;
        if (gate1_falling) { g_dart_gate1_trigger_count++; }
    }
    if ((relevant & DART_GATE2_EDGE) != 0U)
    {
        g_dart_gate2_edge_count++;
        if (gate2_falling) { g_dart_gate2_trigger_count++; }
    }
    if ((relevant == 0U) || (g_dart_state == DART_STATE_STARTUP))
    {
        return;
    }
    if (g_dart_state == DART_STATE_WAIT_CLEAR)
    {
        ResetClearInterval(now_us);
        return;
    }
    if ((g_dart_state == DART_STATE_WAIT_GATE2) &&
        ((uint32_t)(now_us - g_dart_start_time_us) > DART_MAX_FLIGHT_TIME_US))
    {
        g_dart_last_attempt_time_us = now_us - g_dart_start_time_us;
        Reject(DART_ERROR_TIMEOUT, now_us);
        return;
    }
    /* Shared EXTI flags contain no arrival order; do not invent two timestamps. */
    if (relevant == (DART_GATE1_EDGE | DART_GATE2_EDGE))
    {
        Reject(DART_ERROR_AMBIGUOUS_EDGES, now_us);
        return;
    }
    if (g_dart_state == DART_STATE_ARMED)
    {
        if (gate2_falling)
        {
            g_dart_last_attempt_time_us = 0U;
            Reject(DART_ERROR_GATE2_FIRST, now_us);
        }
        else if (gate1_falling)
        {
            g_dart_start_time_us = now_us;
            g_dart_end_time_us = 0U;
            g_dart_last_attempt_time_us = 0U;
            g_dart_result_valid = 0U;
            g_dart_last_error = DART_ERROR_NONE;
            shot_distance_mm = g_dart_gate_distance_mm;
            SetState(DART_STATE_WAIT_GATE2);
        }
        return;
    }
    if (g_dart_state != DART_STATE_WAIT_GATE2)
    {
        return;
    }
    if (gate1_falling)
    {
        g_dart_last_attempt_time_us = now_us - g_dart_start_time_us;
        Reject(DART_ERROR_GATE1_RETRIGGER, now_us);
        return;
    }
    if (!gate2_falling)
    {
        /* Gate 1 can already be clear before a shorter dart reaches gate 2. */
        return;
    }
    g_dart_end_time_us = now_us;
    elapsed_us = now_us - g_dart_start_time_us;
    g_dart_last_attempt_time_us = elapsed_us;
    if (elapsed_us < DART_MIN_FLIGHT_TIME_US)
    {
        Reject(DART_ERROR_TOO_FAST, now_us);
        return;
    }
    pending_elapsed_us = elapsed_us;
    g_dart_result_pending = 1U;
    WaitForClear(now_us);
}

void DartSpeed_Process(uint32_t now_us, uint8_t gate1_level, uint8_t gate2_level)
{
    float speed_mps;
    float speed_kmh;
    SetLevels(now_us, gate1_level, gate2_level);

    /* No new shot is armed until this single pending result has been consumed. */
    if (g_dart_result_pending != 0U)
    {
        g_dart_result_pending = 0U;
        speed_mps = (shot_distance_mm * 1000.0f) / (float)pending_elapsed_us;
        speed_kmh = speed_mps * 3.6f;
        if (!(shot_distance_mm > 0.0f) || !isfinite(shot_distance_mm) ||
            !(speed_mps > 0.0f) || !isfinite(speed_mps) || !isfinite(speed_kmh))
        {
            Reject(DART_ERROR_INVALID_DISTANCE, now_us);
            return;
        }
        g_dart_flight_time_us = pending_elapsed_us;
        g_dart_result_distance_mm = shot_distance_mm;
        g_dart_speed_mps = speed_mps;
        g_dart_speed_kmh = speed_kmh;
        g_dart_measurement_count++;
        g_dart_result_valid = 1U;
        g_dart_last_error = DART_ERROR_NONE;
    }
    if (g_dart_state == DART_STATE_WAIT_GATE2)
    {
        if ((uint32_t)(now_us - g_dart_start_time_us) > DART_MAX_FLIGHT_TIME_US)
        {
            g_dart_last_attempt_time_us = now_us - g_dart_start_time_us;
            Reject(DART_ERROR_TIMEOUT, now_us);
        }
        return;
    }
    if (g_dart_state != DART_STATE_WAIT_CLEAR)
    {
        return;
    }
    if (!BothClear())
    {
        clear_interval_active = 0U;
        return;
    }
    if (clear_interval_active == 0U)
    {
        ResetClearInterval(now_us);
    }
    else if ((uint32_t)(now_us - clear_since_us) >= DART_CLEAR_STABLE_TIME_US)
    {
        SetState(DART_STATE_ARMED);
    }
}
