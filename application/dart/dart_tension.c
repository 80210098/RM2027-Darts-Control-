#include "dart_tension.h"

#include "robot_def.h"

/**
 * @brief 拉力信号默认读取实现。
 *
 * 传感器接入后，在传感器模块中实现同名函数，并返回与阈值相同单位的拉力值。
 */
__weak float DartTensionRead(void)
{
    return 0.0f;
}

uint8_t DartTensionLimitReached(void)
{
    return DartTensionRead() >= DART_TENSION_STOP_THRESHOLD;
}
