#ifndef PHOTO_GATE_TEST_MAIN_H
#define PHOTO_GATE_TEST_MAIN_H
#include <stdint.h>

typedef struct { uint32_t CNT; } TIM_TypeDef;
typedef struct { uint32_t IDR; } GPIO_TypeDef;
typedef struct { uint32_t PR; } EXTI_TypeDef;
extern TIM_TypeDef test_tim2;
extern GPIO_TypeDef test_gpioe;
extern EXTI_TypeDef test_exti;
#define TIM2 (&test_tim2)
#define GPIOE (&test_gpioe)
#define EXTI (&test_exti)
#define GPIO_PIN_11 (1u << 11)
#define GPIO_PIN_13 (1u << 13)
#define EXTI15_10_IRQn 40
#define RCC_HCLK_DIV1 1u
#define TIM_COUNTERMODE_UP 0u
#define TIM_CLOCKDIVISION_DIV1 0u
#define TIM_AUTORELOAD_PRELOAD_DISABLE 0u
#define GPIO_MODE_IT_RISING_FALLING 3u
#define GPIO_PULLUP 1u
#define GPIO_SPEED_FREQ_LOW 0u
#define HAL_OK 0
#define __HAL_RCC_TIM2_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define __HAL_RCC_SYSCFG_CLK_ENABLE() ((void)0)
#define __HAL_DBGMCU_FREEZE_TIM2() ((void)0)
#define __HAL_GPIO_EXTI_CLEAR_IT(pin) (test_exti.PR &= ~(uint32_t)(pin))
#define __HAL_TIM_GET_COUNTER(timer) ((timer)->Instance->CNT)
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t APB1CLKDivider; } RCC_ClkInitTypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed; } GPIO_InitTypeDef;
typedef struct {
    TIM_TypeDef *Instance;
    struct { uint32_t Prescaler, CounterMode, Period, ClockDivision, AutoReloadPreload; } Init;
} TIM_HandleTypeDef;

uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);
void Error_Handler(void);
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *clock, uint32_t *latency);
uint32_t HAL_RCC_GetPCLK1Freq(void);
int HAL_TIM_Base_Init(TIM_HandleTypeDef *timer);
int HAL_TIM_Base_Start(TIM_HandleTypeDef *timer);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio);
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
void HAL_GPIO_EXTI_Callback(uint16_t pin);
void HAL_NVIC_SetPriority(int irq, uint32_t priority, uint32_t subpriority);
void HAL_NVIC_EnableIRQ(int irq);
#endif
