#include "dart_config.h"
#include "dart_speed.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); exit(1); \
} } while (0)

static void Near(float actual, float expected)
{
    CHECK(fabsf(actual - expected) < 0.001f);
}

static void Arm(uint32_t now_us)
{
    DartSpeed_Init(now_us, 1U, 1U);
    DartSpeed_Enable(now_us, 1U, 1U);
    CHECK(g_dart_ready == 0U);
    DartSpeed_Process(now_us + DART_CLEAR_STABLE_TIME_US, 1U, 1U);
    CHECK(g_dart_state == DART_STATE_ARMED);
    CHECK(g_dart_ready == 1U);
}

static void Complete(uint32_t start_us, uint32_t elapsed_us)
{
    DartSpeed_OnEdges(start_us, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(start_us + elapsed_us / 2U, DART_GATE1_EDGE, 1U, 1U);
    DartSpeed_OnEdges(start_us + elapsed_us, DART_GATE2_EDGE, 1U, 0U);
    CHECK(g_dart_result_pending == 1U);
    DartSpeed_Process(start_us + elapsed_us + 1U, 1U, 0U);
}

static void TestStartupIgnoresEdges(void)
{
    DartSpeed_Init(0U, 1U, 1U);
    DartSpeed_OnEdges(100U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(200U, DART_GATE2_EDGE, 0U, 0U);
    CHECK(g_dart_state == DART_STATE_STARTUP);
    CHECK(g_dart_gate1_edge_count == 1U);
    CHECK(g_dart_gate2_edge_count == 1U);
    CHECK(g_dart_measurement_count == 0U);
    CHECK(g_dart_rejected_count == 0U);
}

static void TestBlockedAtBoot(void)
{
    DartSpeed_Init(0U, 0U, 1U);
    DartSpeed_Enable(100U, 0U, 1U);
    DartSpeed_Process(1000000U, 0U, 1U);
    CHECK(g_dart_ready == 0U);
    DartSpeed_OnEdges(1000100U, DART_GATE1_EDGE, 1U, 1U);
    DartSpeed_Process(1000100U + DART_CLEAR_STABLE_TIME_US, 1U, 1U);
    CHECK(g_dart_ready == 1U);
    CHECK(g_dart_measurement_count == 0U);
}

static void TestStableClearAndBounce(void)
{
    DartSpeed_Init(0U, 1U, 1U);
    DartSpeed_Enable(0U, 1U, 1U);
    DartSpeed_Process(DART_CLEAR_STABLE_TIME_US - 1U, 1U, 1U);
    CHECK(g_dart_ready == 0U);
    DartSpeed_OnEdges(1999U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(2100U, DART_GATE1_EDGE, 1U, 1U);
    DartSpeed_Process(2100U + DART_CLEAR_STABLE_TIME_US - 1U, 1U, 1U);
    CHECK(g_dart_ready == 0U);
    DartSpeed_Process(2100U + DART_CLEAR_STABLE_TIME_US, 1U, 1U);
    CHECK(g_dart_ready == 1U);
}

static void TestShortDartClearGap(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(18333U, DART_GATE1_EDGE, 1U, 1U);
    DartSpeed_Process(19000U, 1U, 1U);
    CHECK(g_dart_state == DART_STATE_WAIT_GATE2);
    CHECK(g_dart_start_time_us == 10000U);
    DartSpeed_OnEdges(20000U, DART_GATE2_EDGE, 1U, 0U);
    CHECK(g_dart_measurement_count == 0U);
    DartSpeed_Process(20001U, 1U, 0U);
    CHECK(g_dart_flight_time_us == 10000U);
    CHECK(g_dart_measurement_count == 1U);
    CHECK(g_dart_result_valid == 1U);
    Near(g_dart_speed_mps, 30.0f);
    Near(g_dart_speed_kmh, 108.0f);
    CHECK(g_dart_ready == 0U);
    DartSpeed_OnEdges(28333U, DART_GATE2_EDGE, 1U, 1U);
    DartSpeed_Process(30333U, 1U, 1U);
    CHECK(g_dart_ready == 1U);
    CHECK(g_dart_gate1_edge_count == 2U);
    CHECK(g_dart_gate2_edge_count == 2U);
}

static void TestOverlappingBlockage(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(20000U, DART_GATE2_EDGE, 0U, 0U);
    DartSpeed_Process(20001U, 0U, 0U);
    Near(g_dart_speed_mps, 30.0f);
    DartSpeed_Process(100000U, 0U, 1U);
    CHECK(g_dart_ready == 0U);
}

static void TestTimeoutWithoutSecondGate(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(20000U, DART_GATE1_EDGE, 1U, 1U);
    DartSpeed_Process(10000U + DART_MAX_FLIGHT_TIME_US + 1U, 1U, 1U);
    CHECK(g_dart_timeout_count == 1U);
    CHECK(g_dart_rejected_count == 1U);
    CHECK(g_dart_last_error == DART_ERROR_TIMEOUT);
    CHECK(g_dart_state == DART_STATE_WAIT_CLEAR);
    CHECK(g_dart_measurement_count == 0U);
}

static void TestLateEdgeAlsoChecksTimeout(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(10000U + DART_MAX_FLIGHT_TIME_US + 1U, DART_GATE2_EDGE, 1U, 0U);
    DartSpeed_Process(10000U + DART_MAX_FLIGHT_TIME_US + 2U, 1U, 0U);
    CHECK(g_dart_timeout_count == 1U);
    CHECK(g_dart_measurement_count == 0U);
}

static void TestGate2First(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE2_EDGE, 1U, 0U);
    CHECK(g_dart_order_error_count == 1U);
    CHECK(g_dart_last_error == DART_ERROR_GATE2_FIRST);
    DartSpeed_OnEdges(20000U, DART_GATE1_EDGE, 0U, 0U);
    CHECK(g_dart_measurement_count == 0U);
    CHECK(g_dart_rejected_count == 1U);
}

static void TestGate1Retrigger(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(12000U, DART_GATE1_EDGE, 1U, 1U);
    DartSpeed_OnEdges(14000U, DART_GATE1_EDGE, 0U, 1U);
    CHECK(g_dart_start_time_us == 10000U);
    CHECK(g_dart_retrigger_count == 1U);
    CHECK(g_dart_last_error == DART_ERROR_GATE1_RETRIGGER);
    DartSpeed_OnEdges(20000U, DART_GATE2_EDGE, 0U, 0U);
    CHECK(g_dart_result_pending == 0U);
}

static void TestAmbiguousInterruptFlags(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE | DART_GATE2_EDGE, 0U, 0U);
    CHECK(g_dart_ambiguous_count == 1U);
    CHECK(g_dart_last_error == DART_ERROR_AMBIGUOUS_EDGES);
    CHECK(g_dart_measurement_count == 0U);
    CHECK(g_dart_gate1_edge_count == 1U);
    CHECK(g_dart_gate2_edge_count == 1U);
}

static void TestMinimumTimeBoundary(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(10000U + DART_MIN_FLIGHT_TIME_US - 1U, DART_GATE2_EDGE, 0U, 0U);
    CHECK(g_dart_last_error == DART_ERROR_TOO_FAST);
    CHECK(g_dart_measurement_count == 0U);
    Arm(0U);
    Complete(10000U, DART_MIN_FLIGHT_TIME_US);
    CHECK(g_dart_measurement_count == 1U);
    Near(g_dart_speed_mps, 600.0f);
}

static void TestMaximumTimeBoundary(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_Process(10000U + DART_MAX_FLIGHT_TIME_US, 0U, 1U);
    CHECK(g_dart_state == DART_STATE_WAIT_GATE2);
    DartSpeed_OnEdges(10000U + DART_MAX_FLIGHT_TIME_US, DART_GATE2_EDGE, 0U, 0U);
    DartSpeed_Process(10001U + DART_MAX_FLIGHT_TIME_US, 0U, 0U);
    CHECK(g_dart_measurement_count == 1U);
    Near(g_dart_speed_mps, 0.6f);
}

static void TestTimerWrap(void)
{
    Arm(UINT32_MAX - 20000U);
    const uint32_t start = UINT32_MAX - 4000U;
    Complete(start, 10000U);
    CHECK(g_dart_flight_time_us == 10000U);
    CHECK(g_dart_end_time_us == start + 10000U);
    Near(g_dart_speed_mps, 30.0f);
}

static void TestConsecutiveShots(void)
{
    Arm(0U);
    for (uint32_t shot = 0U; shot < 100U; ++shot)
    {
        const uint32_t start = 10000U + shot * 30000U;
        CHECK(g_dart_ready == 1U);
        Complete(start, 10000U);
        DartSpeed_OnEdges(start + 18000U, DART_GATE2_EDGE, 1U, 1U);
        DartSpeed_Process(start + 20000U, 1U, 1U);
        CHECK(g_dart_measurement_count == shot + 1U);
    }
    CHECK(g_dart_rejected_count == 0U);
    CHECK(g_dart_gate1_edge_count == 200U);
    CHECK(g_dart_gate2_edge_count == 200U);
}

static void TestPendingResultCannotBeOverwritten(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(20000U, DART_GATE2_EDGE, 0U, 0U);
    DartSpeed_OnEdges(30000U, DART_GATE1_EDGE | DART_GATE2_EDGE, 1U, 1U);
    DartSpeed_OnEdges(40000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_OnEdges(45000U, DART_GATE2_EDGE, 0U, 0U);
    CHECK(g_dart_result_pending == 1U);
    DartSpeed_Process(50000U, 0U, 0U);
    CHECK(g_dart_measurement_count == 1U);
    CHECK(g_dart_flight_time_us == 10000U);
    Near(g_dart_speed_mps, 30.0f);
}

static void TestDistanceSnapshot(void)
{
    Arm(0U);
    g_dart_gate_distance_mm = 400.0f;
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    g_dart_gate_distance_mm = 600.0f;
    DartSpeed_OnEdges(20000U, DART_GATE2_EDGE, 0U, 0U);
    DartSpeed_Process(20001U, 0U, 0U);
    Near(g_dart_speed_mps, 40.0f);
    Near(g_dart_result_distance_mm, 400.0f);
}

static void TestInvalidDistance(void)
{
    const float invalid[] = {0.0f, -1.0f, NAN, INFINITY};
    for (unsigned i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
    {
        Arm(0U);
        g_dart_gate_distance_mm = invalid[i];
        Complete(10000U, 10000U);
        CHECK(g_dart_measurement_count == 0U);
        CHECK(g_dart_last_error == DART_ERROR_INVALID_DISTANCE);
        Near(g_dart_speed_mps, 0.0f);
    }
}

static void TestKeepLastGoodResult(void)
{
    Arm(0U);
    Complete(10000U, 10000U);
    DartSpeed_OnEdges(28000U, DART_GATE2_EDGE, 1U, 1U);
    DartSpeed_Process(30000U, 1U, 1U);
    DartSpeed_OnEdges(40000U, DART_GATE2_EDGE, 1U, 0U);
    CHECK(g_dart_result_valid == 0U);
    CHECK(g_dart_measurement_count == 1U);
    CHECK(g_dart_flight_time_us == 10000U);
    Near(g_dart_speed_mps, 30.0f);
}

static void TestEnableIsIdempotent(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE1_EDGE, 0U, 1U);
    DartSpeed_Enable(15000U, 1U, 1U);
    CHECK(g_dart_state == DART_STATE_WAIT_GATE2);
    CHECK(g_dart_start_time_us == 10000U);
}

static void TestSlowManualPass(void)
{
    Arm(0U);
    Complete(10000U, 300000U);
    CHECK(g_dart_flight_time_us == 300000U);
    Near(g_dart_speed_mps, 1.0f);
}

static void TestRisingEdgeCannotStartShot(void)
{
    Arm(0U);
    DartSpeed_OnEdges(10000U, DART_GATE2_EDGE, 1U, 1U);
    DartSpeed_OnEdges(20000U, DART_GATE1_EDGE, 1U, 1U);
    CHECK(g_dart_state == DART_STATE_ARMED);
    CHECK(g_dart_measurement_count == 0U);
    CHECK(g_dart_rejected_count == 0U);
}

static void TestClearIntervalWrap(void)
{
    DartSpeed_Init(UINT32_MAX - 1000U, 1U, 1U);
    DartSpeed_Enable(UINT32_MAX - 1000U, 1U, 1U);
    DartSpeed_Process(998U, 1U, 1U);
    CHECK(g_dart_ready == 0U);
    DartSpeed_Process(999U, 1U, 1U);
    CHECK(g_dart_ready == 1U);
}

int main(void)
{
    struct Test { const char *name; void (*run)(void); } tests[] = {
        {"startup edges are diagnostic only", TestStartupIgnoresEdges},
        {"blocked sensor at boot", TestBlockedAtBoot},
        {"stable clear interval and bounce", TestStableClearAndBounce},
        {"250 mm dart / 300 mm gap / 30 mps", TestShortDartClearGap},
        {"both gates can be blocked", TestOverlappingBlockage},
        {"timeout in main loop", TestTimeoutWithoutSecondGate},
        {"late second edge checks timeout", TestLateEdgeAlsoChecksTimeout},
        {"gate 2 before gate 1", TestGate2First},
        {"gate 1 retrigger does not replace t1", TestGate1Retrigger},
        {"simultaneous EXTI flags rejected", TestAmbiguousInterruptFlags},
        {"minimum elapsed time boundary", TestMinimumTimeBoundary},
        {"maximum elapsed time boundary", TestMaximumTimeBoundary},
        {"32-bit timer rollover", TestTimerWrap},
        {"100 consecutive shots", TestConsecutiveShots},
        {"pending result cannot be overwritten", TestPendingResultCannotBeOverwritten},
        {"distance snapshotted at first gate", TestDistanceSnapshot},
        {"invalid distance rejected", TestInvalidDistance},
        {"last good result survives rejection", TestKeepLastGoodResult},
        {"enable cannot restart an active shot", TestEnableIsIdempotent},
        {"300 ms manual pass", TestSlowManualPass},
        {"rising edge cannot start shot", TestRisingEdgeCannotStartShot},
        {"clear interval across timer rollover", TestClearIntervalWrap}
    };
    const unsigned count = sizeof(tests) / sizeof(tests[0]);
    for (unsigned i = 0U; i < count; ++i)
    {
        tests[i].run();
        printf("PASS %s\n", tests[i].name);
    }
    printf("All %u two-gate tests passed.\n", count);
    return 0;
}
