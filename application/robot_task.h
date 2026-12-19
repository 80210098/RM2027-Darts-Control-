/* 注意该文件应只用于任务初始化,只能被robot.c包含*/
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "daemon.h"
#include "bsp_log.h"
#include "motor_task.h"
#include "dart_cmd.h"
#include "dart_launch.h"
#include "dart_diagnostics.h"

//! 任务直接在cubeMX中配置,不再使用这种方式
__attribute__((noreturn)) void _RobotCMDTask(void *argument)
{
    UNUSED(argument);
    LOGINFO("[freeRTOS] Dart command task start");
    for (;;) {
        DartCmdTask();
        osDelay(1);
    }
}

__attribute__((noreturn)) void _ShootTask(void *argument)
{
    UNUSED(argument);
    LOGINFO("[freeRTOS] Dart launch task start");
    for (;;) {
        DartLaunchTask();
        osDelay(1);
    }
}

float motorControl_dt, Daemon_dt;
__attribute__((noreturn)) void motorControlTask(void *argument)
{
    static uint32_t motorControl_time;
    for (;;) {
        MotorControlTask();
        DartDiagnosticsSample();
        motorControl_dt = DWT_GetDeltaT(&motorControl_time);
        osDelay(1);
    }
}
__attribute__((noreturn)) void _DaemonTask(void *argument)
{
    static uint32_t Daemon_time;

    for (;;) {
        DaemonTask();
        Daemon_dt = DWT_GetDeltaT(&Daemon_time);
        osDelay(1);
    }
}
