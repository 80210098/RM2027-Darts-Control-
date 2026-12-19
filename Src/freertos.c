/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2023 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "hx711.h"
#include "dart_speed_board.h"
#include "dart_vision.h"
#include "ins_task.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
// Ozone 读取各任务启动以来的最小剩余栈（字节），每秒由普通优先级任务更新。
volatile struct {
    uint32_t command, launch, motor, daemon, background, ins;
    uint32_t samples;
} dart_stack_free_bytes;

osThreadId_t supercapTaskHandle;
const osThreadAttr_t supercapTask_attributes = {
  .name = "supercapTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for CMD */
osThreadId_t CMDHandle;
osThreadId_t INSTaskHandle;
const osThreadAttr_t INSTask_attributes = {
  .name = "INS",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
const osThreadAttr_t CMD_attributes = {
  .name = "CMD",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh7,
};
/* Definitions for Shoot */
osThreadId_t ShootHandle;
const osThreadAttr_t Shoot_attributes = {
  .name = "Shoot",
  .stack_size = 512 * 4, // 自动状态机和 yaw 浮点规划
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for motorControl */
osThreadId_t motorControlHandle;
const osThreadAttr_t motorControl_attributes = {
  .name = "motorControl",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Daemon */
osThreadId_t DaemonHandle;
const osThreadAttr_t Daemon_attributes = {
  .name = "Daemon",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartINSTASK(void *argument);
void _RobotCMDTask(void *argument);
void _ShootTask(void *argument);
void motorControlTask(void *argument);
void _DaemonTask(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */
/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
    /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
    /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
    /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
    /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
  INSTaskHandle = osThreadNew(StartINSTASK, NULL, &INSTask_attributes);
    /* creation of CMD */
  CMDHandle = osThreadNew(_RobotCMDTask, NULL, &CMD_attributes);  
    motorControlHandle = osThreadNew(motorControlTask, NULL, &motorControl_attributes); 
    /* creation of Shoot */
  ShootHandle = osThreadNew(_ShootTask, NULL, &Shoot_attributes);
DaemonHandle = osThreadNew(_DaemonTask, NULL, &Daemon_attributes);
  /* creation of motorControl */

  /* creation of Daemon */


  /* USER CODE BEGIN RTOS_THREADS */
    /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
    /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
    UNUSED(argument);
    uint32_t last_stack_sample = HAL_GetTick();
    for (;;) {
        DartSpeedBoard_Process();
        HX711Poll(); // 无数据立即返回，兼容模块的 10/80 SPS
        uint32_t now = HAL_GetTick();
        DartVisionUSBPoll(now);
        if (now - last_stack_sample >= 1000u) {
            last_stack_sample = now;
            dart_stack_free_bytes.command = osThreadGetStackSpace(CMDHandle);
            dart_stack_free_bytes.launch = osThreadGetStackSpace(ShootHandle);
            dart_stack_free_bytes.motor = osThreadGetStackSpace(motorControlHandle);
            dart_stack_free_bytes.daemon = osThreadGetStackSpace(DaemonHandle);
            dart_stack_free_bytes.background = osThreadGetStackSpace(defaultTaskHandle);
            dart_stack_free_bytes.ins = osThreadGetStackSpace(INSTaskHandle);
            ++dart_stack_free_bytes.samples;
        }
        osDelay(1);
    }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartINSTASK */
/**
* @brief Function implementing the instask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartINSTASK */
void StartINSTASK(void *argument)
{
  /* USER CODE BEGIN StartINSTASK */
  UNUSED(argument);
  while (INS_Init() == NULL) osDelay(1000);
  /* Infinite loop */
  for(;;)
  {
    INS_Task();
    osDelay(INS_TASK_PERIOD);
  }
  /* USER CODE END StartINSTASK */
}

/* USER CODE BEGIN Header__RobotCMDTask */
/**
* @brief Function implementing the CMD thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header__RobotCMDTask */
__weak void _RobotCMDTask(void *argument)
{
  /* USER CODE BEGIN _RobotCMDTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END _RobotCMDTask */
}

/* USER CODE BEGIN Header__GimbalTask */
/**
* @brief Function implementing the Gimbal thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header__GimbalTask */
__weak void _GimbalTask(void *argument)
{
  /* USER CODE BEGIN _GimbalTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END _GimbalTask */
}

/* USER CODE BEGIN Header__ChassisTask */
/**
* @brief Function implementing the Chassis thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header__ChassisTask */
__weak void _ChassisTask(void *argument)
{
  /* USER CODE BEGIN _ChassisTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END _ChassisTask */
}

/* USER CODE BEGIN Header__ShootTask */
/**
* @brief Function implementing the Shoot thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header__ShootTask */
__weak void _ShootTask(void *argument)
{
  /* USER CODE BEGIN _ShootTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END _ShootTask */
}

/* USER CODE BEGIN Header_motorControlTask */
/**
* @brief Function implementing the motorControl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_motorControlTask */
__weak void motorControlTask(void *argument)
{
  /* USER CODE BEGIN motorControlTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END motorControlTask */
}

/* USER CODE BEGIN Header__UITask */
/**
* @brief Function implementing the UI thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header__UITask */
__weak void _UITask(void *argument)
{
  /* USER CODE BEGIN _UITask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END _UITask */
}

/* USER CODE BEGIN Header__DaemonTask */
/**
* @brief Function implementing the Daemon thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header__DaemonTask */
__weak void _DaemonTask(void *argument)
{
  /* USER CODE BEGIN _DaemonTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END _DaemonTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
