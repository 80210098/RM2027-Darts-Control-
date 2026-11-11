// Exercise the production board adapter with controlled GPIO, EXTI and TIM2.
#include "dart_speed_board.h"
#include "dart_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

TIM_TypeDef test_tim2;
GPIO_TypeDef test_gpioe;
EXTI_TypeDef test_exti;
static uint32_t tick, mask;
static int timer_started, irq_enabled;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return mask; }
void __disable_irq(void) { mask = 1U; }
void __set_PRIMASK(uint32_t value) { mask = value; }
void Error_Handler(void) { abort(); }
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *clock, uint32_t *latency)
{ clock->APB1CLKDivider = 4U; *latency = 5U; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return 42000000U; }
int HAL_TIM_Base_Init(TIM_HandleTypeDef *timer)
{
    assert(timer->Instance == TIM2 && timer->Init.Prescaler == 83U);
    assert(timer->Init.Period == UINT32_MAX);
    return HAL_OK;
}
int HAL_TIM_Base_Start(TIM_HandleTypeDef *timer)
{ assert(timer->Instance == TIM2); timer_started = 1; return HAL_OK; }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio)
{
    assert(port == GPIOE && gpio->Pin == DART_GATE_PINS);
    assert(gpio->Mode == GPIO_MODE_IT_RISING_FALLING && gpio->Pull == GPIO_PULLUP);
}
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t subpriority)
{ assert(irq == EXTI15_10_IRQn && priority == 5U && subpriority == 0U); }
void HAL_NVIC_EnableIRQ(int irq)
{ assert(irq == EXTI15_10_IRQn); irq_enabled = 1; }

static void Process(uint32_t now)
{
    test_tim2.CNT = now;
    uint32_t saved_mask = mask;
    DartSpeedBoard_Process();
    assert(mask == saved_mask);
}

static void Edge(uint32_t pending, uint32_t levels, uint32_t now)
{
    test_gpioe.IDR = levels;
    test_tim2.CNT = now;
    test_exti.PR |= pending;
    DartSpeedBoard_IRQHandler();
    assert((test_exti.PR & pending & DART_GATE_PINS) == 0U);
}

int main(void)
{
    tick = UINT32_MAX - 100U; // HAL tick rollover during startup.
    mask = 1U; // RobotInit calls adapter with interrupts already disabled.
    test_gpioe.IDR = 0U; // Both blocked at boot.
    test_exti.PR = DART_GATE_PINS;
    DartSpeedBoard_Init();
    assert(timer_started && irq_enabled && mask == 1U && !test_exti.PR);
    assert(g_dart_state == DART_STATE_STARTUP);
    tick += DART_SENSOR_STARTUP_MS - 1U;
    Process(549000U);
    assert(g_dart_state == DART_STATE_STARTUP);
    tick++;
    Process(550000U);
    assert(g_dart_state == DART_STATE_WAIT_CLEAR && !g_dart_ready);
    Process(1000000U);
    assert(!g_dart_ready && !g_dart_measurement_count);
    mask = 0U;
    Edge(DART_GATE_PINS, DART_GATE_PINS, 1000010U);
    Process(1000010U + DART_CLEAR_STABLE_TIME_US - 1U);
    assert(!g_dart_ready);
    Process(1000010U + DART_CLEAR_STABLE_TIME_US);
    assert(g_dart_ready && g_dart_state == DART_STATE_ARMED);

    // Real shared IRQ path, followed by task publication.
    Edge(DART_GATE1_Pin, DART_GATE2_Pin, 1010000U);
    assert(g_dart_state == DART_STATE_WAIT_GATE2 && !g_dart_ready);
    Edge(DART_GATE1_Pin, DART_GATE_PINS, 1015000U);
    Edge(DART_GATE2_Pin, DART_GATE1_Pin, 1020000U);
    assert(g_dart_result_pending && !g_dart_measurement_count);
    Process(1020001U);
    assert(g_dart_measurement_count == 1U && g_dart_result_valid);
    assert(g_dart_flight_time_us == 10000U);
    assert(fabsf(g_dart_speed_mps - 30.0f) < 0.001f);
    assert(g_dart_gate1_trigger_count == 1U && g_dart_gate2_trigger_count == 1U);
    Edge(DART_GATE2_Pin, DART_GATE_PINS, 1020100U);
    Process(1020100U + DART_CLEAR_STABLE_TIME_US);
    assert(g_dart_ready);

    // Both EXTI flags must reach the core in a single call, never as fake t1/t2.
    const uint32_t unrelated = 1U << 12;
    test_exti.PR = unrelated;
    Edge(DART_GATE_PINS, 0U, 1030000U);
    assert(g_dart_last_error == DART_ERROR_AMBIGUOUS_EDGES);
    assert(g_dart_ambiguous_count == 1U && !g_dart_result_valid);
    assert(g_dart_measurement_count == 1U && g_dart_speed_mps == 30.0f);
    assert(test_exti.PR == unrelated); // Do not clear another module's flag.
    uint32_t count = g_dart_gate1_edge_count + g_dart_gate2_edge_count;
    DartSpeedBoard_IRQHandler(); // No gate flags, no synthetic edges.
    assert(count == g_dart_gate1_edge_count + g_dart_gate2_edge_count);
    test_exti.PR = 0U;
    Edge(DART_GATE_PINS, DART_GATE_PINS, 1030100U);
    mask = 1U;
    Process(1030100U + DART_CLEAR_STABLE_TIME_US);
    assert(mask == 1U && g_dart_ready);
    assert(g_dart_timer_us == 1030100U + DART_CLEAR_STABLE_TIME_US);
    puts("PASS board adapter: TIM2 1 MHz, C2/C3 GPIO, startup tick wrap, blocked recovery, shared EXTI, publication, ambiguous edges, IRQ mask restore");
}
