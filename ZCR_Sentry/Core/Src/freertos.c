/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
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
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "chassis.h"
#include "my_can.h"
#include "usart.h"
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
bool app_chassis_init_ok;
const AppChassisDebug *app_chassis_debug;
volatile HAL_StatusTypeDef app_can2_monitor_status = HAL_ERROR;
const volatile MyCanMonitorDebug *volatile app_can2_monitor_debug;
volatile HAL_StatusTypeDef app_can3_monitor_status = HAL_ERROR;
const volatile MyCanMonitorDebug *volatile app_can3_monitor_debug;

/*
 * 大 yaw 到底挂在哪一路：0 表示两路监听都没看到它的反馈 ID，
 * 2 / 3 表示在 FDCAN2 / FDCAN3 上出现了 Master ID 0x11 的反馈帧。
 */
volatile uint8_t app_gimbal_bus = 0U;
volatile uint32_t app_gimbal_bus_frames = 0U;
volatile uint16_t app_can2_first_id = 0U; // FDCAN2 上第一个出现过的 ID
volatile uint32_t app_can2_frames = 0U;
volatile uint16_t app_can3_first_id = 0U; // FDCAN3 上第一个出现过的 ID
volatile uint32_t app_can3_frames = 0U;

/* 底盘总线（FDCAN1）上出现过哪些 ID，用来确认大 yaw 是否在回帧 */
const volatile MyCanMonitorDebug *volatile app_can1_monitor_debug;
volatile uint8_t app_can1_id_count = 0U;
volatile uint16_t app_can1_ids[8] = {0};

/* 云台朝向保持的关键量镜像，避免每次都要展开 app_chassis_debug 指针 */
volatile uint8_t app_spin_mode = 0U;
volatile uint8_t app_gimbal_state = 0U;
volatile uint8_t app_gimbal_fb_state = 0U;
volatile uint32_t app_gimbal_fb_age_ms = 0U;
volatile uint32_t app_gimbal_can_ecr = 0U;
volatile float app_gimbal_joint_cmd = 0.0f;
volatile float app_gimbal_joint_fb = 0.0f;
volatile float app_gimbal_heading_err = 0.0f;
/* USER CODE END Variables */
/* Definitions for chassisTask */
osThreadId_t chassisTaskHandle;
const osThreadAttr_t chassisTask_attributes = {
  .name = "chassisTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartChassisTask(void *argument);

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
  /* creation of chassisTask */
  chassisTaskHandle = osThreadNew(StartChassisTask, NULL, &chassisTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartChassisTask */
/**
  * @brief 汇总某一路监听结果，判断大 yaw 的反馈帧是否出现在该路
  *
  * @param monitor 该路监听统计，可为 NULL
  * @param bus 总线编号，写入 app_gimbal_bus
  */
static void probe_monitor(const volatile MyCanMonitorDebug *monitor, uint8_t bus)
{
  uint8_t i;

  if (monitor == NULL)
  {
    return;
  }

  if (bus == 2U)
  {
    app_can2_frames = monitor->frame_count;
    app_can2_first_id = (monitor->id_count > 0U) ? monitor->ids[0].id : 0U;
  }
  else if (bus == 3U)
  {
    app_can3_frames = monitor->frame_count;
    app_can3_first_id = (monitor->id_count > 0U) ? monitor->ids[0].id : 0U;
  }

  for (i = 0U; i < monitor->id_count && i < MY_CAN_MONITOR_MAX_IDS; ++i)
  {
    if (monitor->ids[i].id == 0x0011U)
    {
      app_gimbal_bus = bus;
      app_gimbal_bus_frames = monitor->ids[i].frame_count;
      return;
    }
  }
}

/**
  * @brief 把 FDCAN1 上出现过的 ID 抄到顶层数组，便于直接在 Watch 里看
  */
static void probe_can1(void)
{
  const volatile MyCanMonitorDebug *monitor = app_can1_monitor_debug;
  uint8_t i;

  if (monitor == NULL)
  {
    return;
  }

  app_can1_id_count = (monitor->id_count > 8U) ? 8U : monitor->id_count;
  for (i = 0U; i < app_can1_id_count; ++i)
  {
    app_can1_ids[i] = monitor->ids[i].id;
  }
}

/**
  * @brief 镜像云台保持的关键量
  */
static void mirror_chassis_debug(void)
{
  const AppChassisDebug *debug = app_chassis_debug;

  if (debug == NULL)
  {
    return;
  }

  app_spin_mode = debug->spin_mode ? 1U : 0U;
  app_gimbal_state = debug->gimbal_state;
  app_gimbal_fb_state = debug->gimbal_feedback_state;
  app_gimbal_fb_age_ms = debug->gimbal_feedback_age_ms;
  app_gimbal_can_ecr = debug->gimbal_can_ecr;
  app_gimbal_joint_cmd = debug->gimbal_joint_rate_cmd_radps;
  app_gimbal_joint_fb = debug->gimbal_joint_rate_fb_radps;
  app_gimbal_heading_err = debug->gimbal_heading_error_rad;
}

/**
  * @brief  Function implementing the chassisTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartChassisTask */
void StartChassisTask(void *argument)
{
  /* USER CODE BEGIN StartChassisTask */
  (void)argument;
  app_chassis_init_ok = AppChassis_Init(&huart5);
  app_chassis_debug = AppChassis_GetDebug();
  app_can2_monitor_debug = MyCanGetFdcan2MonitorDebug();
  app_can2_monitor_status = MyCanStartFdcan2Monitor();
  app_can3_monitor_debug = MyCanGetFdcan3MonitorDebug();
  app_can3_monitor_status = MyCanStartFdcan3Monitor();
  app_can1_monitor_debug = MyCanGetFdcan1MonitorDebug();

  for (;;)
  {
    AppChassis_Update();
    mirror_chassis_debug();
    probe_can1();
    probe_monitor(app_can2_monitor_debug, 2U);
    probe_monitor(app_can3_monitor_debug, 3U);
    osDelay(10);
  }

/* USER CODE END StartChassisTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

