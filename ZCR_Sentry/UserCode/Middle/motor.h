#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "main.h"
#include "fdcan.h"
#include "my_can.h"
#include "pid.h"

// 参数设置
#define ANY_MOTOR_GROUP_SIZE 4u

#define MOTOR_CHASSIS_3508_GROUP_TX_ID 0x200u
#define MOTOR_CHASSIS_3508_RX_ID_BASE 0x200u
#define MOTOR_GIMBAL_6020_RX_ID 0x1FEu

#define MOTOR_3508_CURRENT_MAX 16384
#define MOTOR_6020_VOLTAGE_MAX 25000

// DM4310 参数
#define MOTOR_4310_CAN_ID 0x05U
#define MOTOR_4310_MASTER_ID 0x11U

#define MOTOR_4310_P_MAX 3.14159f
#define MOTOR_4310_V_MAX 30.0f
#define MOTOR_4310_T_MAX 10.0f

#define MOTOR_4310_KP_MAX 500.0f
#define MOTOR_4310_KD_MAX 5.0f

// 结构体
typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    uint8_t can_id; // 调用方配置的电调编号
    uint32_t tx_id; // 调用方配置的组发送帧 ID
    PID_Speed_State_t pid;
    volatile uint16_t real_angle; // 转子机械角度原始值
    float target_rpm;     /* target rpm (written by upper layer) */
    volatile int16_t real_rpm;
    int16_t target_current; // C620 电流指令值，范围 ±16384
    volatile int16_t real_current; // C620 电流反馈原始值
    volatile uint8_t temp; // 电机温度，℃
    volatile uint32_t last_rx_ms;
    volatile bool feedback_received;
} Motor_3508_t;

typedef struct
{
    float real_position; // 实际位置，rad
    float real_velocity; // 实际速度，rad/s
    float real_torque;   // 反馈扭矩，N·m

    uint8_t state;      // 电机状态
    uint8_t mos_temp;   // MOS 温度，℃
    uint8_t motor_temp; // 电机线圈温度，℃

    uint32_t last_rx_ms;       // 最近一次收到反馈的时间
    uint8_t feedback_received; // 是否收到过有效反馈

} Motor_4310_t;

// 函数声明

// 初始化单个 3508 的反馈、目标和速度 PID，保留调用方设置的 ID
void Motor_3508_Init(Motor_3508_t *motor_3508);

void Motor_3508_ResetSpeedPID(Motor_3508_t *motor);
bool Motor_3508_ReceiveFeedback(Motor_3508_t *motor, const My_Can_rx *rx);
PID_Status Motor_3508_UpdateSpeedPID(Motor_3508_t *motor, const PID_Speed_t *param,
                                    float target_rpm, float feedback_rpm, float dt);

// 仅在该电机独占 0x200 发送组时使用，其余三个槽位发零
HAL_StatusTypeDef Motor_3508_SendSingle(const Motor_3508_t *motor);
HAL_StatusTypeDef Motor_3508_SendCurrents(const int16_t currents[ANY_MOTOR_GROUP_SIZE]);

void Motor_4310_Init(Motor_4310_t *motor_4310);

/**
 * @brief 清空驱动反馈并配置 FDCAN1 的 4310 接收滤波器
 *
 * @return HAL 滤波器配置状态
 * @note 在共享 FDCAN1 启动前调用，使用标准滤波器槽位 1
 */
HAL_StatusTypeDef Motor_4310_CanInit(void);

/**
 * @brief 发送 4310 使能指令
 *
 * @return HAL 发送入队状态
 */
HAL_StatusTypeDef Motor_4310_Enable(void);

/**
 * @brief 发送 4310 清错指令
 *
 * @return HAL 发送入队状态
 * @note 电机此前因为掉线、过压等原因停在错误状态时，必须先清错才能使能
 */
HAL_StatusTypeDef Motor_4310_ClearError(void);

/**
 * @brief 发送 4310 失能指令
 *
 * @return HAL 发送入队状态
 */
HAL_StatusTypeDef Motor_4310_Disable(void);

/**
 * @brief 发送 4310 的 MIT 控制指令
 *
 * @param position 目标位置，单位 rad
 * @param velocity 目标速度，单位 rad/s
 * @param kp 位置增益
 * @param kd 速度增益
 * @param torque 前馈扭矩，单位 N·m
 * @return HAL 发送入队状态，输入非有限值或与特殊命令冲突时返回 HAL_ERROR
 */
HAL_StatusTypeDef Motor_4310_SendMIT(float position, float velocity, float kp, float kd, float torque);

/**
 * @brief 接收并解析 4310 反馈帧
 *
 * @param header CAN 接收帧头
 * @param data 8 字节 CAN 负载
 * @note 由 FDCAN1 接收分支调用
 */
void Motor_4310_ReceiveCanRx(const FDCAN_RxHeaderTypeDef *header, const uint8_t data[8]);

/**
 * @brief 复制 4310 反馈快照
 *
 * @param feedback 接收反馈的输出对象
 * @note 调用方可根据 last_rx_ms 检查反馈是否超时
 */
void Motor_4310_GetFeedback(Motor_4310_t *feedback);

#endif
