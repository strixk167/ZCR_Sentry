#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#include "alg_chassis.h"
#include "dvc_i6x.h"
#include "fdcan.h"
#include "motor.h"
#include "my_can.h"
#include "pid.h"

#define APP_CHASSIS_ENABLE_MOTOR_OUTPUT 1 // 是否开启



typedef enum
{
    APP_CHASSIS_NOT_INITIALIZED,
    APP_CHASSIS_INIT_ERROR,
    APP_CHASSIS_REMOTE_OFFLINE,
    APP_CHASSIS_DISARMED,
    APP_CHASSIS_FEEDBACK_LOST,
    APP_CHASSIS_WAIT_REARM,
    APP_CHASSIS_TIMING_ERROR,
    APP_CHASSIS_ALGORITHM_ERROR,
    APP_CHASSIS_SEND_ERROR,
    APP_CHASSIS_OBSERVE_ONLY,
    APP_CHASSIS_RUNNING
} AppChassisStatus;

typedef struct
{
    AppChassisStatus status;

    bool remote_online;
    bool remote_armed;
    bool spin_mode;
    bool all_feedback_fresh;
    bool fault_latched;
    bool target_valid;

    HAL_StatusTypeDef uart_status;
    HAL_StatusTypeDef can_init_status;
    HAL_StatusTypeDef can_send_status;

    float remote_vx;
    float remote_vy;
    float remote_wz;

    float wheel_target_radps[4];
    float motor_target_rpm[4];
    float motor_feedback_rpm[4];

    int16_t motor_current_command[4];

    float motor_4310_target_radps;
    bool motor_4310_fault_latched;
    HAL_StatusTypeDef motor_4310_can_status;

} AppChassisDebug;

bool AppChassis_Init(UART_HandleTypeDef *uart);

void AppChassis_Update(void);

const AppChassisDebug *AppChassis_GetDebug(void);

#endif
