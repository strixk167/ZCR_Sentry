#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32h7xx_hal.h"

#include "alg_chassis.h"
#include "alg_gimbal.h"
#include "dvc_i6x.h"
#include "fdcan.h"
#include "motor.h"
#include "my_can.h"
#include "pid.h"

#define APP_CHASSIS_ENABLE_MOTOR_OUTPUT 1 // 是否开启

#ifndef APP_ENABLE_4310_BENCH_TEST
#define APP_ENABLE_4310_BENCH_TEST 0 // 仅在大 yaw 与总成断开后进行空载台架测试
#endif

#ifndef APP_ENABLE_GIMBAL_HEADING_HOLD
#define APP_ENABLE_GIMBAL_HEADING_HOLD 1 // 小陀螺时由大 yaw 抵消底盘自旋、保持云台朝向
#endif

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

    /* 小陀螺云台朝向保持 */
    bool gimbal_hold_active;   // 本周期是否正在闭环保持云台朝向
    bool gimbal_fault_latched; // 大 yaw 故障锁存，断使能后自动清除
    bool gimbal_available;     // 大 yaw 是否已使能并参与保持
    uint8_t gimbal_state;      // 状态机当前状态，便于调试器观察
    uint8_t gimbal_fault_reason;   // 最近一次故障或放弃保持的原因
    uint8_t gimbal_feedback_state; // 大 yaw 上报的状态字，0 表示未使能
    uint32_t gimbal_feedback_age_ms; // 距最近一帧大 yaw 反馈的时间；无反馈时为 0xFFFFFFFF
    uint32_t gimbal_can_ecr;         // FDCAN1 错误计数寄存器，发送错误计数偏高说明总线没有应答

    float gimbal_heading_target_rad;   // 锁定的云台世界朝向
    float gimbal_heading_est_rad;      // 估计的云台世界朝向
    float gimbal_heading_error_rad;    // 朝向误差
    float gimbal_world_rate_cmd_radps; // 世界系角速度指令
    float gimbal_joint_rate_cmd_radps; // 大 yaw 相对角速度指令
    float gimbal_joint_rate_fb_radps;  // 大 yaw 反馈角速度
    float gimbal_joint_position_rad;   // 大 yaw 反馈角位置
    float gimbal_chassis_yaw_est_rad;  // 底盘累计转角估计
    float gimbal_chassis_rate_radps;   // 底盘实际执行的旋转角速度

} AppChassisDebug;

bool AppChassis_Init(UART_HandleTypeDef *uart);

void AppChassis_Update(void);

const AppChassisDebug *AppChassis_GetDebug(void);

#endif
