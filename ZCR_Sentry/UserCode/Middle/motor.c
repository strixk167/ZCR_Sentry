#include "motor.h"

#include <math.h>

static volatile Motor_4310_t motor_4310_feedback;

/**
 * @brief 清空单颗 3508 的反馈、控制目标和速度 PID 状态
 *
 * @param motor_3508 待初始化的电机对象，传入 NULL 时直接返回
 * @note 保留对象中已配置的 CAN 外设、电调编号和组发送帧 ID
 */
void Motor_3508_Init(Motor_3508_t *motor_3508)
{
    if (motor_3508 == NULL)
    {
        return;
    }

    motor_3508->real_angle = 0U;
    motor_3508->real_rpm = 0;
    motor_3508->real_current = 0;
    motor_3508->temp = 0U;
    motor_3508->last_rx_ms = 0U;
    motor_3508->feedback_received = false;
    Motor_3508_ResetSpeedPID(motor_3508);
}

/**
 * @brief 复位 3508 的速度 PID，并清零目标转速和目标电流
 *
 * @param motor 待复位的电机对象，传入 NULL 时直接返回
 */
void Motor_3508_ResetSpeedPID(Motor_3508_t *motor)
{
    if (motor != NULL)
    {
        PID_Speed_Init(&motor->pid);
        motor->target_rpm = 0.0f;
        motor->target_current = 0;
    }
}

/**
 * @brief 检查电调编号是否属于当前支持的 3508 发送组
 *
 * @param id 电调编号
 * @return 编号在 1～4 时返回 true
 */
static bool valid_motor_id(uint8_t id)
{
    return id >= 1U && id <= ANY_MOTOR_GROUP_SIZE;
}

/**
 * @brief 解析与指定 3508 匹配的 CAN 反馈帧
 *
 * @param motor 接收反馈的电机对象
 * @param rx 接收帧及其来源 CAN 外设
 * @return 帧匹配并更新反馈时返回 true
 */
bool Motor_3508_ReceiveFeedback(Motor_3508_t *motor, const My_Can_rx *rx)
{
    const uint8_t *data;

    if (motor == NULL || rx == NULL || motor->hfdcan == NULL ||
        !valid_motor_id(motor->can_id) || rx->hfdcan != motor->hfdcan ||
        rx->rx_header.IdType != FDCAN_STANDARD_ID ||
        rx->rx_header.RxFrameType != FDCAN_DATA_FRAME ||
        rx->rx_header.DataLength != FDCAN_DLC_BYTES_8 ||
        rx->rx_header.Identifier != MOTOR_CHASSIS_3508_RX_ID_BASE + motor->can_id)
    {
        return false;
    }

    data = rx->can_rx;
    motor->real_angle = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
    motor->real_rpm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    motor->real_current = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    motor->temp = data[6];
    motor->last_rx_ms = HAL_GetTick();
    motor->feedback_received = true;
    return true;
}

/**
 * @brief 根据目标转速和反馈转速计算单颗 3508 的电流指令
 *
 * @param motor 保存速度 PID 状态和输出电流的电机对象
 * @param param 速度 PID 参数，传入 NULL 时使用默认参数
 * @param target_rpm 目标转速，单位 rpm
 * @param feedback_rpm 本次控制使用的反馈转速快照，单位 rpm
 * @param dt 距上一次计算的时间，单位 s
 * @return PID 计算状态，成功时可从 motor->target_current 读取电流指令
 * @note 调用方负责检查反馈是否超时
 */
PID_Status Motor_3508_UpdateSpeedPID(Motor_3508_t *motor, const PID_Speed_t *param,
                                    float target_rpm, float feedback_rpm, float dt)
{
    static const PID_Speed_t default_pid = {1.0f, 0.0f, 0.0f, MOTOR_3508_CURRENT_MAX, 1000.0f};
    float current;

    if (motor == NULL)
    {
        return PID_STATUS_INVALID_ARGUMENT;
    }

    if (!motor->feedback_received)
    {
        Motor_3508_ResetSpeedPID(motor);
        return PID_STATUS_INVALID_ARGUMENT;
    }

    if (param == NULL)
    {
        param = &default_pid;
    }
    if (param->out_max > (float)MOTOR_3508_CURRENT_MAX)
    {
        Motor_3508_ResetSpeedPID(motor);
        return PID_STATUS_INVALID_CONFIG;
    }

    current = PID_Speed_Calc(param, &motor->pid, target_rpm, feedback_rpm, dt);
    if (!isfinite(current))
    {
        Motor_3508_ResetSpeedPID(motor);
        return PID_STATUS_NUM_ERROR;
    }

    motor->target_rpm = target_rpm;
    motor->target_current = (int16_t)current;
    return motor->pid.last_status;
}

/**
 * @brief 将一帧经典 CAN 标准数据提交到发送队列
 *
 * @param hfdcan 发送使用的 FDCAN 句柄
 * @param tx_id CAN 标准帧 ID
 * @param data 8 字节发送数据
 * @return HAL 发送入队状态
 */
static HAL_StatusTypeDef send_motor_frame(FDCAN_HandleTypeDef *hfdcan, uint32_t tx_id,
                                        const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint32_t primask;
    HAL_StatusTypeDef status;

    if (hfdcan == NULL || data == NULL ||
        hfdcan->Init.Mode == FDCAN_MODE_BUS_MONITORING)
    {
        return HAL_ERROR;
    }

    header.Identifier = tx_id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    // 3508 和 4310 共用发送队列，保护 HAL 的取槽、写数据和提交操作
    primask = __get_PRIMASK();
    __disable_irq();
    status = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &header, data);
    __set_PRIMASK(primask);

    return status;
}

/**
 * @brief 按高字节在前的顺序打包四路 3508 电流
 *
 * @param hfdcan 发送使用的 FDCAN 句柄
 * @param tx_id CAN 标准帧 ID
 * @param currents 按槽位排列的四路电流指令
 * @return HAL 发送入队状态，空指针时返回 HAL_ERROR
 */
static HAL_StatusTypeDef send_3508_currents(FDCAN_HandleTypeDef *hfdcan, uint32_t tx_id,
                                          const int16_t currents[ANY_MOTOR_GROUP_SIZE])
{
    uint8_t data[8];
    uint32_t i;

    if (currents == NULL)
    {
        return HAL_ERROR;
    }

    for (i = 0U; i < ANY_MOTOR_GROUP_SIZE; ++i)
    {
        uint16_t raw = (uint16_t)currents[i];

        data[2U * i] = (uint8_t)(raw >> 8);
        data[2U * i + 1U] = (uint8_t)raw;
    }

    return send_motor_frame(hfdcan, tx_id, data);
}

/**
 * @brief 通过 FDCAN1 发送底盘 3508 的四路电流指令
 *
 * @param currents 四路电流指令，按电调 ID 1～4 排列
 * @return HAL 发送入队状态，空指针时返回 HAL_ERROR
 */
HAL_StatusTypeDef Motor_3508_SendCurrents(const int16_t currents[ANY_MOTOR_GROUP_SIZE])
{
    return send_3508_currents(&hfdcan1, MOTOR_CHASSIS_3508_GROUP_TX_ID, currents);
}

/**
 * @brief 将单颗 3508 的电流指令放入对应槽位并发送组帧
 *
 * @param motor 提供 CAN 外设、电调编号、组帧 ID 和目标电流的电机对象
 * @return HAL 发送入队状态或参数错误
 * @note 当前支持 0x200 组的电调 ID 1～4，其余槽位发零，仅用于独占整组时
 */
HAL_StatusTypeDef Motor_3508_SendSingle(const Motor_3508_t *motor)
{
    int16_t currents[ANY_MOTOR_GROUP_SIZE] = {0};

    if (motor == NULL || !valid_motor_id(motor->can_id) ||
        motor->tx_id != MOTOR_CHASSIS_3508_GROUP_TX_ID ||
        motor->target_current < -MOTOR_3508_CURRENT_MAX ||
        motor->target_current > MOTOR_3508_CURRENT_MAX)
    {
        return HAL_ERROR;
    }

    currents[motor->can_id - 1U] = motor->target_current;
    return send_3508_currents(motor->hfdcan, motor->tx_id, currents);
}

/**
 * @brief 清空 4310 的反馈数据和反馈接收标志
 *
 * @param motor_4310 指向有效的 4310 对象
 */
void Motor_4310_Init(Motor_4310_t *motor_4310)
{
    uint32_t primask;

    if (motor_4310 == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *motor_4310 = (Motor_4310_t){0};
    __set_PRIMASK(primask);
}

HAL_StatusTypeDef Motor_4310_CanInit(void)
{
    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 1U,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = MOTOR_4310_MASTER_ID,
        .FilterID2 = 0x7FFU,
    };
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    motor_4310_feedback = (Motor_4310_t){0};
    __set_PRIMASK(primask);

    return HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);
}

HAL_StatusTypeDef Motor_4310_Enable(void)
{
    const uint8_t data[8] = {
        0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU
    };

    return send_motor_frame(&hfdcan1, MOTOR_4310_CAN_ID, data);
}

HAL_StatusTypeDef Motor_4310_Disable(void)
{
    const uint8_t data[8] = {
        0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFDU
    };

    return send_motor_frame(&hfdcan1, MOTOR_4310_CAN_ID, data);
}

/**
 * @brief 发送 4310 清错指令
 *
 * @return HAL 发送入队状态
 * @note 电机停在掉线、过压等错误状态时不会响应使能，必须先清错
 */
HAL_StatusTypeDef Motor_4310_ClearError(void)
{
    const uint8_t data[8] = {
        0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFBU
    };

    return send_motor_frame(&hfdcan1, MOTOR_4310_CAN_ID, data);
}

/**
 * @brief 将物理量限幅并线性映射为 MIT 协议整数
 *
 * @param value 待编码的有限浮点值
 * @param min 映射下限
 * @param max 映射上限
 * @param bits 编码位数
 * @return 协议整数
 */
static uint16_t encode_4310(float value, float min, float max, uint8_t bits)
{
    uint32_t full_scale = (1UL << bits) - 1UL;

    if (value <= min)
    {
        return 0U;
    }
    if (value >= max)
    {
        return (uint16_t)full_scale;
    }

    return (uint16_t)((value - min) * (float)full_scale / (max - min));
}

/**
 * @brief 将 MIT 协议整数还原为物理量
 *
 * @param raw 协议整数
 * @param min 映射下限
 * @param max 映射上限
 * @param bits 编码位数
 * @return 还原后的物理量
 */
static float decode_4310(uint16_t raw, float min, float max, uint8_t bits)
{
    uint32_t full_scale = (1UL << bits) - 1UL;

    return min + (float)raw * (max - min) / (float)full_scale;
}

HAL_StatusTypeDef Motor_4310_SendMIT(float position, float velocity, float kp, float kd, float torque)
{
    uint16_t p_raw;
    uint16_t v_raw;
    uint16_t kp_raw;
    uint16_t kd_raw;
    uint16_t t_raw;
    uint8_t data[8];

    if (!isfinite(position) || !isfinite(velocity) ||
        !isfinite(kp) || !isfinite(kd) || !isfinite(torque))
    {
        return HAL_ERROR;
    }

    p_raw = encode_4310(position, -MOTOR_4310_P_MAX, MOTOR_4310_P_MAX, 16U);
    v_raw = encode_4310(velocity, -MOTOR_4310_V_MAX, MOTOR_4310_V_MAX, 12U);
    kp_raw = encode_4310(kp, 0.0f, MOTOR_4310_KP_MAX, 12U);
    kd_raw = encode_4310(kd, 0.0f, MOTOR_4310_KD_MAX, 12U);
    t_raw = encode_4310(torque, -MOTOR_4310_T_MAX, MOTOR_4310_T_MAX, 12U);

    data[0] = (uint8_t)(p_raw >> 8);
    data[1] = (uint8_t)p_raw;
    data[2] = (uint8_t)(v_raw >> 4);
    data[3] = (uint8_t)(((v_raw & 0x0FU) << 4) | (kp_raw >> 8));
    data[4] = (uint8_t)kp_raw;
    data[5] = (uint8_t)(kd_raw >> 4);
    data[6] = (uint8_t)(((kd_raw & 0x0FU) << 4) | (t_raw >> 8));
    data[7] = (uint8_t)t_raw;

    // 普通 MIT 数据不能与清错、使能、失能或保存零点指令冲突
    if (data[0] == 0xFFU && data[1] == 0xFFU && data[2] == 0xFFU &&
        data[3] == 0xFFU && data[4] == 0xFFU && data[5] == 0xFFU &&
        data[6] == 0xFFU && data[7] >= 0xFBU && data[7] <= 0xFEU)
    {
        return HAL_ERROR;
    }

    return send_motor_frame(&hfdcan1, MOTOR_4310_CAN_ID, data);
}

void Motor_4310_ReceiveCanRx(const FDCAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
    Motor_4310_t feedback = {0};
    uint16_t p_raw;
    uint16_t v_raw;
    uint16_t t_raw;

    if (header == NULL || data == NULL ||
        header->Identifier != MOTOR_4310_MASTER_ID ||
        header->IdType != FDCAN_STANDARD_ID ||
        header->RxFrameType != FDCAN_DATA_FRAME ||
        header->FDFormat != FDCAN_CLASSIC_CAN ||
        header->DataLength != FDCAN_DLC_BYTES_8 ||
        (data[0] & 0x0FU) != MOTOR_4310_CAN_ID)
    {
        return;
    }

    p_raw = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
    v_raw = (uint16_t)(((uint16_t)data[3] << 4) | (data[4] >> 4));
    t_raw = (uint16_t)(((uint16_t)(data[4] & 0x0FU) << 8) | data[5]);

    feedback.real_position = decode_4310(p_raw, -MOTOR_4310_P_MAX, MOTOR_4310_P_MAX, 16U);
    feedback.real_velocity = decode_4310(v_raw, -MOTOR_4310_V_MAX, MOTOR_4310_V_MAX, 12U);
    feedback.real_torque = decode_4310(t_raw, -MOTOR_4310_T_MAX, MOTOR_4310_T_MAX, 12U);
    feedback.state = data[0] >> 4;
    feedback.mos_temp = data[6];
    feedback.motor_temp = data[7];
    feedback.last_rx_ms = HAL_GetTick();
    feedback.feedback_received = 1U;

    motor_4310_feedback = feedback;
}

void Motor_4310_GetFeedback(Motor_4310_t *feedback)
{
    uint32_t primask;

    if (feedback == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *feedback = motor_4310_feedback;
    __set_PRIMASK(primask);
}
