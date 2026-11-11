#ifndef DART_SPEED_BOARD_H
#define DART_SPEED_BOARD_H

#include "main.h"
#include "dart_speed.h"

// C 板 J16：C1/PE9 为舵机，C2/PE11 为第一道，C3/PE13 为第二道。
#define DART_GATE_GPIO_Port GPIOE
#define DART_GATE1_Pin GPIO_PIN_11
#define DART_GATE2_Pin GPIO_PIN_13
#define DART_GATE_PINS (DART_GATE1_Pin | DART_GATE2_Pin)

void DartSpeedBoard_Init(void);
void DartSpeedBoard_Process(void);
// EXTI15_10 唯一入口；一次采样两路标志，不伪造同时到达的先后顺序。
void DartSpeedBoard_IRQHandler(void);

#endif
