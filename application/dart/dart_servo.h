#ifndef DART_SERVO_H
#define DART_SERVO_H

#include <stdint.h>

// 由飞镖发射模块管理，初始化时不输出脉冲。
void DartServoInit(void);
// 使能时输出目标位置脉冲；关闭时停止 PWM，不主动回转，也不保证保持力矩。
void DartServoUpdate(uint8_t enable, uint16_t angle_deg);

#endif
