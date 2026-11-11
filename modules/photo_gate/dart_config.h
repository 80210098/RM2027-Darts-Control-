#ifndef DART_CONFIG_H
#define DART_CONFIG_H

// 两道光束平面沿运动方向的实测间距；不是飞镖长度。
#define DART_GATE_DISTANCE_MM      300.0f
#define DART_MIN_FLIGHT_TIME_US    500U
#define DART_MAX_FLIGHT_TIME_US    500000U
#define DART_CLEAR_STABLE_TIME_US  2000U
// 延续原工程的传感器上电稳定等待，不接管现有灯/蜂鸣器。
#define DART_SENSOR_STARTUP_MS     550U

#endif
