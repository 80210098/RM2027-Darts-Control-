#ifndef DART_TENSION_H
#define DART_TENSION_H

#include "stdint.h"

/**
 * @brief 返回换算后的拉力值。
 *
 * 默认实现返回 0。接入实际传感器后，以强符号实现同名函数即可覆盖默认实现。
 */
float DartTensionRead(void);

/**
 * @brief 判断拉力是否达到 3 号电机的停机阈值。
 */
uint8_t DartTensionLimitReached(void);

#endif
