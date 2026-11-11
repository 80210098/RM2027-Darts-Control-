#include "dart_speed_board.h"
#include "dart_config.h"

static TIM_HandleTypeDef photo_gate_timer;
static uint32_t startup_ms;

void DartSpeedBoard_Init(void)
{
    RCC_ClkInitTypeDef clocks;
    uint32_t latency;
    HAL_RCC_GetClockConfig(&clocks, &latency);
    uint32_t timer_hz = HAL_RCC_GetPCLK1Freq();
    if (clocks.APB1CLKDivider != RCC_HCLK_DIV1)
        timer_hz *= 2U;
    if (timer_hz < 1000000U || timer_hz % 1000000U != 0U) {
        Error_Handler();
        return;
    }
    __HAL_RCC_TIM2_CLK_ENABLE();
    photo_gate_timer.Instance = TIM2;
    photo_gate_timer.Init.Prescaler = timer_hz / 1000000U - 1U;
    photo_gate_timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    photo_gate_timer.Init.Period = UINT32_MAX;
    photo_gate_timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    photo_gate_timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&photo_gate_timer) != HAL_OK ||
        HAL_TIM_Base_Start(&photo_gate_timer) != HAL_OK) {
        Error_Handler();
        return;
    }
    __HAL_DBGMCU_FREEZE_TIM2();

    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    GPIO_InitTypeDef pin = {0};
    pin.Pin = DART_GATE_PINS;
    pin.Mode = GPIO_MODE_IT_RISING_FALLING;
    pin.Pull = GPIO_PULLUP;
    pin.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DART_GATE_GPIO_Port, &pin);
    uint32_t levels = DART_GATE_GPIO_Port->IDR;
    DartSpeed_Init(TIM2->CNT, (levels & DART_GATE1_Pin) != 0U,
                   (levels & DART_GATE2_Pin) != 0U);
    startup_ms = HAL_GetTick();
    __HAL_GPIO_EXTI_CLEAR_IT(DART_GATE_PINS);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

void DartSpeedBoard_IRQHandler(void)
{
    const uint32_t pending = EXTI->PR & DART_GATE_PINS;
    const uint32_t now_us = TIM2->CNT;
    const uint32_t levels = DART_GATE_GPIO_Port->IDR;
    uint8_t edges = 0U;
    __HAL_GPIO_EXTI_CLEAR_IT(pending);
    if ((pending & DART_GATE1_Pin) != 0U)
        edges |= DART_GATE1_EDGE;
    if ((pending & DART_GATE2_Pin) != 0U)
        edges |= DART_GATE2_EDGE;
    if (edges != 0U)
        DartSpeed_OnEdges(now_us, edges, (levels & DART_GATE1_Pin) != 0U,
                          (levels & DART_GATE2_Pin) != 0U);
}

void DartSpeedBoard_Process(void)
{
    // 与中断串行化整个核心调用，包含待处理结果和每发间距快照。
    const uint32_t saved_mask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now_us = TIM2->CNT;
    const uint32_t levels = DART_GATE_GPIO_Port->IDR;
    const uint8_t level1 = (levels & DART_GATE1_Pin) != 0U;
    const uint8_t level2 = (levels & DART_GATE2_Pin) != 0U;
    if (g_dart_state == DART_STATE_STARTUP &&
        (uint32_t)(HAL_GetTick() - startup_ms) >= DART_SENSOR_STARTUP_MS)
        DartSpeed_Enable(now_us, level1, level2);
    DartSpeed_Process(now_us, level1, level2);
    __set_PRIMASK(saved_mask);
}
