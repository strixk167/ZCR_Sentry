#include "chassis.h"

#include <math.h>
#include <string.h>

#define APP_PI 3.14159265358979323846f
#define APP_COUNT ANY_MOTOR_GROUP_SIZE
#define APP_FEEDBACK_FIRST_ID (MOTOR_CHASSIS_3508_RX_ID_BASE + 1U)
#define APP_FEEDBACK_LAST_ID (MOTOR_CHASSIS_3508_RX_ID_BASE + APP_COUNT)
#define APP_4310_MAX_TARGET_RADPS 0.5f
#define APP_4310_SPEED_KD 0.1f
#define APP_4310_FEEDBACK_TIMEOUT_MS 25U

/* 小陀螺云台朝向保持 */
#define APP_GIMBAL_FEEDBACK_TIMEOUT_MS 25U // 大 yaw 反馈超时，超过即视为失去补偿能力
#define APP_GIMBAL_ENABLE_TIMEOUT_MS 200U  // 使能后等待状态回报的时间，超时只放弃保持
#define APP_GIMBAL_RESET_WAIT_MS 100U       // 失能复位与使能之间的间隔，按达妙复位流程
#define APP_GIMBAL_RETRY_MS 500U           // 放弃保持后重新尝试使能的间隔
#define APP_GIMBAL_KEEPALIVE_MS 300U       // 空闲时刷新大 yaw 通讯，避免其进入掉线错误态
#define APP_GIMBAL_HOLD_KD 2.0f            // 大 yaw 速度阻尼系数，MIT 模式内的速度环增益

#if APP_ENABLE_GIMBAL_HEADING_HOLD && APP_ENABLE_4310_BENCH_TEST
#error "大 yaw 朝向保持与 4310 空载台架测试不能同时启用，请只打开其中一个"
#endif

/**
 * @brief 管理每一个轮子的PID，数存在在alg_chassis里面
 *
 */
static const PID_Speed_t wheel_pid[APP_COUNT] =
    {
        {APP_FL_PID_KP,
         APP_FL_PID_KI,
         APP_FL_PID_KD,
         APP_FL_PID_OUT_MAX,
         APP_FL_PID_INC_MAX},
        {APP_FR_PID_KP,
         APP_FR_PID_KI,
         APP_FR_PID_KD,
         APP_FR_PID_OUT_MAX,
         APP_FR_PID_INC_MAX},
        {APP_RL_PID_KP,
         APP_RL_PID_KI,
         APP_RL_PID_KD,
         APP_RL_PID_OUT_MAX,
         APP_RL_PID_INC_MAX},
        {APP_RR_PID_KP,
         APP_RR_PID_KI,
         APP_RR_PID_KD,
         APP_RR_PID_OUT_MAX,
         APP_RR_PID_INC_MAX}};

/**
 * @brief 轮子id
 *
 */
static const uint8_t wheel_id[APP_COUNT] =
    {
        CHASSIS_FL_MOTOR_ID,
        CHASSIS_FR_MOTOR_ID,
        CHASSIS_RL_MOTOR_ID,
        CHASSIS_RR_MOTOR_ID};

static Motor_3508_t wheel_motor[APP_COUNT]; // 按电调 ID 排列

static I6X_Receiver remote_receiver; // 遥控器接收对象
static Chassis_Controller algorithm; // 底盘解算对象

static AppChassisDebug debug_state; // 调试信息对象

static bool initialized;   // 是否初始化成功
static bool fault_latched; // 是否锁存了故障
static bool disarm_zero_queued; // 拨杆关闭时，最近一次零电流是否成功入队
static bool spin_switch_ready; // 解锁后先看到小陀螺开关关闭
static bool have_time;     // 是否已经有上一周期时间

static uint32_t last_time; // 用来记录底盘任务上一次执行时的系统时间
#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_4310_BENCH_TEST
static bool motor_4310_enable_queued;
static bool motor_4310_enabled;
static uint32_t motor_4310_enable_ms;
#endif

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_GIMBAL_HEADING_HOLD
/**
 * @brief 大 yaw 视角下的云台状态
 *
 * @note IDLE 到 HOLDING 是使能握手过程；UNAVAILABLE 表示本轮小陀螺
 *       允许自旋但不保持朝向；FAULT 表示保持过程中失去反馈或发送失败，
 *       只能通过断使能清除
 */
typedef enum
{
    APP_GIMBAL_IDLE = 0,
    APP_GIMBAL_RESETTING,
    APP_GIMBAL_ENABLING,
    APP_GIMBAL_HOLDING,
    APP_GIMBAL_UNAVAILABLE,
    APP_GIMBAL_FAULT
} AppGimbalState;

static AppGimbalState gimbal_state;
static Gimbal_Hold gimbal_hold;
static uint32_t gimbal_enable_ms;
static bool gimbal_fault_latched;

/**
 * @brief 云台保持故障或放弃保持的原因，写入调试量便于定位
 */
typedef enum
{
    APP_GIMBAL_REASON_NONE = 0,     // 无异常
    APP_GIMBAL_REASON_ENABLE_SEND,  // 使能帧发送失败
    APP_GIMBAL_REASON_NO_REPLY,     // 使能后没有等到已使能的状态回报
    APP_GIMBAL_REASON_FEEDBACK_LOST,// 保持过程中反馈超时或状态异常
    APP_GIMBAL_REASON_CONTROL_SEND, // 控制帧发送失败
    APP_GIMBAL_REASON_ALGORITHM     // 朝向解算返回错误
} AppGimbalReason;
#endif

/**
 * @brief 重置PID
 *
 */
static void reset_pid(void)
{
    uint32_t i;

    for (i = 0; i < APP_COUNT; ++i)
    {
        Motor_3508_ResetSpeedPID(&wheel_motor[i]);
    }
}

/**
 * @brief 清空目标
 *
 */
static void clear_targets(void)
{
    debug_state.target_valid = false;

    memset(
        debug_state.wheel_target_radps,
        0,
        sizeof(debug_state.wheel_target_radps));

    memset(
        debug_state.motor_target_rpm,
        0,
        sizeof(debug_state.motor_target_rpm));

    memset(
        debug_state.motor_current_command,
        0,
        sizeof(debug_state.motor_current_command));
}

static bool config_valid(void)
{
    uint32_t i;
    uint32_t used = 0U;

    for (i = 0; i < APP_COUNT; ++i)
    {
        const PID_Speed_t *p = &wheel_pid[i];
        uint32_t bit;

        if (wheel_id[i] < 1U || wheel_id[i] > 4U)
        {
            return false;
        }

        bit = 1UL << (wheel_id[i] - 1U);

        if ((used & bit) != 0U)
        {
            return false;
        }

        used |= bit;

        if (!isfinite(p->kp) ||
            !isfinite(p->ki) ||
            !isfinite(p->kd) ||
            !isfinite(p->out_max) ||
            !isfinite(p->inc_max) ||
            p->out_max <= 0.0f ||
            p->out_max > (float)MOTOR_3508_CURRENT_MAX ||
            p->inc_max <= 0.0f)
        {
            return false;
        }
    }

    return used == 0x0FU;
}

static void can_rx(const My_Can_rx *rx)
{
    uint32_t index;

    if (rx == NULL || rx->hfdcan != &hfdcan1)
    {
        return;
    }

    if (rx->rx_header.Identifier == MOTOR_4310_MASTER_ID)
    {
        Motor_4310_ReceiveCanRx(&rx->rx_header, rx->can_rx);
    }
    else if (rx->rx_header.Identifier >= APP_FEEDBACK_FIRST_ID &&
             rx->rx_header.Identifier <= APP_FEEDBACK_LAST_ID)
    {
        index = rx->rx_header.Identifier - APP_FEEDBACK_FIRST_ID;
        (void)Motor_3508_ReceiveFeedback(&wheel_motor[index], rx);
    }
}

static bool get_feedback(float rpm[APP_COUNT])
{
    int16_t values[APP_COUNT];
    uint32_t times[APP_COUNT];
    bool seen[APP_COUNT];

    uint32_t now;
    uint32_t primask;
    uint32_t i;

    bool fresh = true;

    primask = __get_PRIMASK(); // 保存当前中断屏蔽状态

    __disable_irq(); // 暂时关闭可屏蔽中断

    // 读取或修改需要保护的数据

    for (i = 0; i < APP_COUNT; ++i)
    {
        values[i] = wheel_motor[i].real_rpm;
        times[i] = wheel_motor[i].last_rx_ms;
        seen[i] = wheel_motor[i].feedback_received;
    }

    __set_PRIMASK(primask); // 回恢复

    now = HAL_GetTick();

    for (i = 0; i < APP_COUNT; ++i)
    {
        rpm[i] = (float)values[i];

        if (!seen[i] ||
            (uint32_t)(now - times[i]) >
                CHASSIS_COMMAND_TIMEOUT_MS)
        {
            fresh = false;
        }
    }

    return fresh;
}

static HAL_StatusTypeDef send_zero(void)
{
    const int16_t zero[APP_COUNT] = {0};

    return Motor_3508_SendCurrents(zero);
}

/**
 * @brief 关闭大 yaw 输出并结束朝向保持
 *
 * @note 故障锁存时保留 FAULT 状态，其余情况回到 IDLE，等待下一次小陀螺
 */
static void stop_4310(void)
{
#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_4310_BENCH_TEST
    motor_4310_enable_queued = false;
    motor_4310_enabled = false;
#endif
#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_GIMBAL_HEADING_HOLD
    if (gimbal_state != APP_GIMBAL_FAULT)
    {
        gimbal_state = APP_GIMBAL_IDLE;
    }

    Gimbal_HoldStop(&gimbal_hold);

    debug_state.gimbal_state = (uint8_t)gimbal_state;
    debug_state.gimbal_hold_active = false;
    debug_state.gimbal_available = false;
    debug_state.gimbal_heading_error_rad = 0.0f;
    debug_state.gimbal_world_rate_cmd_radps = 0.0f;
    debug_state.gimbal_joint_rate_cmd_radps = 0.0f;
    debug_state.gimbal_chassis_rate_radps = 0.0f;
#endif
    debug_state.motor_4310_target_radps = 0.0f;
    debug_state.motor_4310_can_status = Motor_4310_Disable();
}

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_4310_BENCH_TEST
static void fault_4310(void)
{
    debug_state.motor_4310_fault_latched = true;
    stop_4310();
}

static void update_4310(float left_horizontal)
{
    Motor_4310_t feedback;
    uint32_t now;
    bool fresh;
    float target;

    if (debug_state.motor_4310_fault_latched)
    {
        stop_4310();
        return;
    }

    if (!motor_4310_enable_queued)
    {
        motor_4310_enable_ms = HAL_GetTick();
        debug_state.motor_4310_can_status = Motor_4310_Enable();
        if (debug_state.motor_4310_can_status != HAL_OK)
        {
            fault_4310();
            return;
        }

        motor_4310_enable_queued = true;
        return;
    }

    Motor_4310_GetFeedback(&feedback);
    now = HAL_GetTick();
    fresh = feedback.feedback_received &&
            (uint32_t)(now - feedback.last_rx_ms) < APP_4310_FEEDBACK_TIMEOUT_MS;

    if (!motor_4310_enabled)
    {
        bool reply_after_enable = fresh &&
            (uint32_t)(feedback.last_rx_ms - motor_4310_enable_ms) < 0x80000000UL;

        if (reply_after_enable && feedback.state == 1U)
        {
            motor_4310_enabled = true;
        }
        else
        {
            if ((reply_after_enable && feedback.state != 0U) ||
                (uint32_t)(now - motor_4310_enable_ms) >= APP_4310_FEEDBACK_TIMEOUT_MS)
            {
                fault_4310();
            }
            return;
        }
    }

    if (!fresh || feedback.state != 1U)
    {
        fault_4310();
        return;
    }

    target = left_horizontal * APP_4310_MAX_TARGET_RADPS;
    debug_state.motor_4310_can_status =
        Motor_4310_SendMIT(0.0f, target, 0.0f, APP_4310_SPEED_KD, 0.0f);
    if (debug_state.motor_4310_can_status != HAL_OK)
    {
        fault_4310();
        return;
    }

    debug_state.motor_4310_target_radps = target;
}
#endif

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_GIMBAL_HEADING_HOLD
/**
 * @brief 锁存云台保持故障
 *
 * @param reason 故障原因，写入调试量便于定位
 *
 * @note 故障后立即失能大 yaw，并要求重新拨动 SwC 才能再次请求小陀螺。
 *       底盘仍可平移，但不再自旋，避免云台失去补偿后继续被拖着转。
 */
static void gimbal_fault(AppGimbalReason reason)
{
    (void)Motor_4310_Disable();
    Gimbal_HoldStop(&gimbal_hold);

    gimbal_state = APP_GIMBAL_FAULT;
    gimbal_fault_latched = true;
    spin_switch_ready = false;

    debug_state.gimbal_state = (uint8_t)gimbal_state;
    debug_state.gimbal_fault_reason = (uint8_t)reason;
    debug_state.gimbal_fault_latched = true;
    debug_state.motor_4310_fault_latched = true;
    debug_state.gimbal_available = false;
    debug_state.gimbal_hold_active = false;
    debug_state.gimbal_heading_error_rad = 0.0f;
    debug_state.gimbal_world_rate_cmd_radps = 0.0f;
    debug_state.gimbal_joint_rate_cmd_radps = 0.0f;
    debug_state.motor_4310_target_radps = 0.0f;
}

/**
 * @brief 小陀螺期间驱动大 yaw 保持云台朝向
 *
 * @param spin_requested 本周期是否请求小陀螺
 * @param chassis_rate_radps 底盘本周期实际执行的旋转角速度，逆时针为正
 * @param manual_normalized 左摇杆 CH4 归一化手动量，逆时针为正
 * @param dt 控制周期，单位 s
 * @param now 当前毫秒时间
 *
 * @note 大 yaw 使能握手分两个周期完成：先发使能帧，再等状态回报为已使能，
 *       确认成功后才以当时的云台朝向作为保持目标。
 *       若大 yaw 始终没有回应，本轮小陀螺只自旋、不保持朝向，底盘仍可用，
 *       并且每隔 APP_GIMBAL_RETRY_MS 重新尝试一次使能。
 */
static void update_gimbal(bool spin_requested,
                          float chassis_rate_radps,
                          float manual_normalized,
                          float dt,
                          uint32_t now)
{
    Motor_4310_t feedback;
    Gimbal_Status status;
    bool fresh;

    // 无论是否自旋都刷新大 yaw 反馈，便于调试器判断总线上有没有这台电机
    Motor_4310_GetFeedback(&feedback);
    fresh = feedback.feedback_received &&
            (uint32_t)(now - feedback.last_rx_ms) < APP_GIMBAL_FEEDBACK_TIMEOUT_MS;

    debug_state.gimbal_joint_position_rad = feedback.real_position;
    debug_state.gimbal_joint_rate_fb_radps = feedback.real_velocity;
    debug_state.gimbal_feedback_state = feedback.state;
    debug_state.gimbal_feedback_age_ms = feedback.feedback_received
                                             ? (uint32_t)(now - feedback.last_rx_ms)
                                             : 0xFFFFFFFFU;
    // TEC 停在 255 或 BOFF 置位说明总线上没有节点应答，通常是接线或终端电阻问题
    debug_state.gimbal_can_ecr = hfdcan1.Instance->ECR;

    if (!spin_requested)
    {
        // 退出小陀螺时失能大 yaw，恢复默认的自由状态
        if (gimbal_state != APP_GIMBAL_IDLE)
        {
            stop_4310();
            gimbal_enable_ms = now;
        }
        else if ((uint32_t)(now - gimbal_enable_ms) >= APP_GIMBAL_KEEPALIVE_MS)
        {
            // 电机 CAN Timeout 到点后会自己进入掉线错误态，定期发失能帧维持链路
            debug_state.motor_4310_can_status = Motor_4310_Disable();
            gimbal_enable_ms = now;
        }
        return;
    }

    switch (gimbal_state)
    {
    case APP_GIMBAL_IDLE:
        // 按达妙复位流程先失能再使能：掉线超时后电机停在错误态，直接发使能不会生效
        (void)Motor_4310_ClearError();
        debug_state.motor_4310_can_status = Motor_4310_Disable();
        if (debug_state.motor_4310_can_status != HAL_OK)
        {
            gimbal_fault(APP_GIMBAL_REASON_ENABLE_SEND);
            return;
        }

        gimbal_enable_ms = now;
        gimbal_state = APP_GIMBAL_RESETTING;
        debug_state.gimbal_fault_reason = (uint8_t)APP_GIMBAL_REASON_NONE;
        return;

    case APP_GIMBAL_RESETTING:
        if ((uint32_t)(now - gimbal_enable_ms) < APP_GIMBAL_RESET_WAIT_MS)
        {
            return;
        }

        debug_state.motor_4310_can_status = Motor_4310_Enable();
        if (debug_state.motor_4310_can_status != HAL_OK)
        {
            gimbal_fault(APP_GIMBAL_REASON_ENABLE_SEND);
            return;
        }

        gimbal_enable_ms = now;
        gimbal_state = APP_GIMBAL_ENABLING;
        return;

    case APP_GIMBAL_ENABLING:
        // 部分 DM 固件要先收到一帧控制指令才把状态字置为已使能，
        // 这里先持续下发零速指令，既能推进握手，又等价于原地保持不动
        (void)Motor_4310_SendMIT(0.0f, 0.0f, 0.0f, APP_GIMBAL_HOLD_KD, 0.0f);

        if (fresh &&
            (uint32_t)(feedback.last_rx_ms - gimbal_enable_ms) < 0x80000000UL &&
            feedback.state == 1U)
        {
            if (Gimbal_HoldStart(&gimbal_hold, feedback.real_position) !=
                GIMBAL_STATUS_OK)
            {
                gimbal_fault(APP_GIMBAL_REASON_ALGORITHM);
                return;
            }

            gimbal_state = APP_GIMBAL_HOLDING;
            debug_state.gimbal_fault_reason = (uint8_t)APP_GIMBAL_REASON_NONE;
            debug_state.gimbal_available = true;
            debug_state.gimbal_hold_active = true;
            return;
        }

        if ((fresh &&
             feedback.state != 0U &&
             (uint32_t)(feedback.last_rx_ms - gimbal_enable_ms) < 0x80000000UL) ||
            (uint32_t)(now - gimbal_enable_ms) >= APP_GIMBAL_ENABLE_TIMEOUT_MS)
        {
            // 大 yaw 不在总线上或拒绝使能：放弃本轮保持，但保留底盘自旋能力
            stop_4310();
            gimbal_state = APP_GIMBAL_UNAVAILABLE;
            gimbal_enable_ms = now;
            debug_state.gimbal_fault_reason = (uint8_t)APP_GIMBAL_REASON_NO_REPLY;
            debug_state.gimbal_available = false;
            debug_state.gimbal_hold_active = false;
        }
        return;

    case APP_GIMBAL_HOLDING:
        if (!fresh || feedback.state != 1U)
        {
            // 保持过程中失去反馈，立即停转并锁存故障
            gimbal_fault(APP_GIMBAL_REASON_FEEDBACK_LOST);
            return;
        }

        status = Gimbal_Update(&gimbal_hold,
                               dt,
                               chassis_rate_radps,
                               feedback.real_position,
                               manual_normalized);
        if (status != GIMBAL_STATUS_OK)
        {
            gimbal_fault(APP_GIMBAL_REASON_ALGORITHM);
            return;
        }

        debug_state.motor_4310_can_status = Motor_4310_SendMIT(
            0.0f,
            gimbal_hold.joint_rate_cmd,
            0.0f,
            APP_GIMBAL_HOLD_KD,
            0.0f);

        if (debug_state.motor_4310_can_status != HAL_OK)
        {
            gimbal_fault(APP_GIMBAL_REASON_CONTROL_SEND);
            return;
        }

        debug_state.motor_4310_target_radps = gimbal_hold.joint_rate_cmd;
        debug_state.gimbal_hold_active = true;
        debug_state.gimbal_available = true;
        debug_state.gimbal_heading_target_rad = gimbal_hold.heading_target;
        debug_state.gimbal_heading_est_rad = gimbal_hold.heading_est;
        debug_state.gimbal_heading_error_rad = gimbal_hold.heading_error;
        debug_state.gimbal_world_rate_cmd_radps = gimbal_hold.world_rate_cmd;
        debug_state.gimbal_joint_rate_cmd_radps = gimbal_hold.joint_rate_cmd;
        debug_state.gimbal_chassis_yaw_est_rad = gimbal_hold.chassis_yaw_est;
        debug_state.gimbal_chassis_rate_radps = chassis_rate_radps;
        return;

    case APP_GIMBAL_UNAVAILABLE:
        // 本轮小陀螺不保持朝向；间隔一段时间重新走一次使能握手
        debug_state.gimbal_available = false;
        debug_state.gimbal_hold_active = false;

        if ((uint32_t)(now - gimbal_enable_ms) >= APP_GIMBAL_RETRY_MS)
        {
            gimbal_state = APP_GIMBAL_IDLE;
        }
        return;

    case APP_GIMBAL_FAULT:
    default:
        (void)Motor_4310_Disable();
        return;
    }
}
#endif

static void latch_fault(AppChassisStatus reason)
{
    clear_targets();
    reset_pid();

    if (algorithm.init)
    {
        (void)Chassis_SetMode(
            &algorithm,
            CHASSIS_MODE_STOP);
    }

    fault_latched = true;
    disarm_zero_queued = false;
    spin_switch_ready = false;

    debug_state.fault_latched = true;
    debug_state.status = reason;
    debug_state.can_send_status = send_zero();
    stop_4310();
}

bool AppChassis_Init(UART_HandleTypeDef *uart)
{
    uint32_t i;

    memset(&debug_state, 0, sizeof(debug_state));
    memset(&remote_receiver, 0, sizeof(remote_receiver));
    memset(&algorithm, 0, sizeof(algorithm));

    initialized = false;
    fault_latched = true;
    disarm_zero_queued = false;
    spin_switch_ready = false;
    have_time = false;
#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_4310_BENCH_TEST
    motor_4310_enable_queued = false;
    motor_4310_enabled = false;
    motor_4310_enable_ms = 0U;
#endif
#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_GIMBAL_HEADING_HOLD
    gimbal_state = APP_GIMBAL_IDLE;
    gimbal_enable_ms = 0U;
    gimbal_fault_latched = false;
#endif

    debug_state.status = APP_CHASSIS_NOT_INITIALIZED;
    debug_state.fault_latched = true;
    debug_state.uart_status = HAL_ERROR;
    debug_state.can_send_status = HAL_ERROR;
    debug_state.motor_4310_can_status = HAL_ERROR;

    for (i = 0; i < APP_COUNT; ++i)
    {
        wheel_motor[i].hfdcan = &hfdcan1;
        wheel_motor[i].can_id = (uint8_t)(i + 1U);
        wheel_motor[i].tx_id = MOTOR_CHASSIS_3508_GROUP_TX_ID;
        Motor_3508_Init(&wheel_motor[i]);
    }

    // 先注册反馈回调，再启动 CAN，保证其余初始化失败时仍可发零电流
    MyCanSetRxCallback(can_rx);
    debug_state.can_init_status = Motor_4310_CanInit();
    if (debug_state.can_init_status == HAL_OK)
    {
        // 追加全 ID 监控槽位，便于确认大 yaw 是否真的在底盘总线上回帧
        debug_state.can_init_status = MyCanConfigFdcan1Monitor();
    }
    if (debug_state.can_init_status == HAL_OK)
    {
        debug_state.can_init_status = HAL_FDCAN_ConfigGlobalFilter(
            &hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    }
    if (debug_state.can_init_status == HAL_OK)
    {
        debug_state.can_init_status = MycanInit(
            &hfdcan1, APP_FEEDBACK_FIRST_ID, APP_FEEDBACK_LAST_ID);
    }

    if (debug_state.can_init_status != HAL_OK ||
        !config_valid() ||
        Chassis_Init(&algorithm) != CHASSIS_STATUS_OK ||
        !I6X_Init(&remote_receiver))
    {
        debug_state.status = APP_CHASSIS_INIT_ERROR;
        return false;
    }

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_GIMBAL_HEADING_HOLD
    if (Gimbal_Init(&gimbal_hold) != GIMBAL_STATUS_OK)
    {
        debug_state.status = APP_CHASSIS_INIT_ERROR;
        return false;
    }
#endif

    debug_state.uart_status = I6X_AttachUART5(
        &remote_receiver,
        uart);

    if (debug_state.uart_status != HAL_OK)
    {
        debug_state.status = APP_CHASSIS_INIT_ERROR;
        return false;
    }

    initialized = true;
    debug_state.status = APP_CHASSIS_DISARMED;

    return true;
}

void AppChassis_Update(void)
{
    I6X_Control remote = {0};
    Chassis_Command command = {0};

    Chassis_Status result;

    float rpm[APP_COUNT] = {0};
    int16_t currents[APP_COUNT] = {0};

    uint32_t now = HAL_GetTick();
    uint32_t i;

    float dt;

    bool online;
    bool fresh;
    bool spin_requested;

    clear_targets();

    debug_state.remote_online = false;
    debug_state.remote_armed = false;
    debug_state.spin_mode = false;
    debug_state.all_feedback_fresh = false;

    debug_state.remote_vx = 0;
    debug_state.remote_vy = 0;
    debug_state.remote_wz = 0;

    if (!have_time)
    {
        last_time = now;
        have_time = true;

        debug_state.can_send_status = send_zero();
        stop_4310();
        return;
    }

    dt = (float)(uint32_t)(now - last_time) * 0.001f;

    last_time = now;

    if (!initialized)
    {
        latch_fault(APP_CHASSIS_NOT_INITIALIZED);
        return;
    }

    online = I6X_GetControl(&remote_receiver, &remote);

    fresh = get_feedback(rpm);

    for (i = 0; i < APP_COUNT; ++i)
    {
        debug_state.motor_feedback_rpm[i] = rpm[i];
    }

    debug_state.remote_online = online && remote.online;
    debug_state.remote_armed = online && remote.armed;
    debug_state.all_feedback_fresh = fresh;

    debug_state.remote_vx = remote.vx;
    debug_state.remote_vy = remote.vy;
    debug_state.remote_wz = remote.wz;

    if (!online || !remote.online)
    {
        latch_fault(APP_CHASSIS_REMOTE_OFFLINE);
        return;
    }

    if (!remote.armed)
    {
        reset_pid();

        (void)Chassis_SetMode(
            &algorithm,
            CHASSIS_MODE_STOP);

        fault_latched = true;
        spin_switch_ready = false;
        debug_state.fault_latched = true;
        debug_state.can_send_status = send_zero();
        disarm_zero_queued = debug_state.can_send_status == HAL_OK;
        debug_state.status = disarm_zero_queued
            ? APP_CHASSIS_DISARMED
            : APP_CHASSIS_SEND_ERROR;
        stop_4310();
#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_GIMBAL_HEADING_HOLD
        // 断使能后清除云台保持故障，重新解锁即可再次尝试
        gimbal_fault_latched = false;
        gimbal_state = APP_GIMBAL_IDLE;
        debug_state.gimbal_fault_latched = false;
        debug_state.motor_4310_fault_latched = false;
#else
        debug_state.motor_4310_fault_latched =
            debug_state.motor_4310_can_status != HAL_OK;
#endif

        return;
    }

    if (!fresh)
    {
        latch_fault(APP_CHASSIS_FEEDBACK_LOST);
        return;
    }

    if (fault_latched)
    {
        if (!disarm_zero_queued)
        {
            debug_state.status = APP_CHASSIS_WAIT_REARM;
            debug_state.fault_latched = true;
            debug_state.can_send_status = send_zero();
            stop_4310();
            return;
        }

        fault_latched = false;
        disarm_zero_queued = false;

        reset_pid();
    }

    if (!isfinite(dt) || dt < 0.001f || dt > 0.050f)
    {
        latch_fault(APP_CHASSIS_TIMING_ERROR);
        return;
    }

    if (!remote.spin)
    {
        spin_switch_ready = true;
    }
    spin_requested = spin_switch_ready && remote.spin;

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT && APP_ENABLE_GIMBAL_HEADING_HOLD
    // 云台保持故障未清除时拒绝小陀螺，避免云台失去补偿后继续被拖着转
    spin_requested = spin_requested && !gimbal_fault_latched;
#endif

    result = Chassis_SetMode(&algorithm,
        spin_requested ? CHASSIS_MODE_SPIN : CHASSIS_MODE_NORMAL);

    command.frame = CHASSIS_FRAME_BODY;
    command.reference_yaw_rad = 0.0f;

    command.velocity.vx_mps =
        remote.vx * CHASSIS_MAX_LINEAR_SPEED_MPS;

    command.velocity.vy_mps =
        remote.vy * CHASSIS_MAX_LINEAR_SPEED_MPS;

    // 普通模式只平移，小陀螺模式由底盘解算设置自旋速度
    command.velocity.wz_radps = 0.0f;

    if (result == CHASSIS_STATUS_OK)
    {
        result = Chassis_SetCommand(
            &algorithm,
            &command,
            now);
    }

    if (result == CHASSIS_STATUS_OK)
    {
        result = Chassis_Update(
            &algorithm,
            now);
    }

    if (result != CHASSIS_STATUS_OK ||
        !algorithm.output_valid)
    {
        latch_fault(APP_CHASSIS_ALGORITHM_ERROR); // 检测到底盘有错误的信心
        return;
    }

    for (i = 0; i < APP_COUNT; ++i)
    {
        uint32_t m = (uint32_t)wheel_id[i] - 1U;

        float v = algorithm.wheel_target_radps[i];

        float target =
            v *
            CHASSIS_GEAR_RATIO *
            60.0f /
            (2.0f * APP_PI);

        if (!isfinite(v) || !isfinite(target))
        {
            latch_fault(APP_CHASSIS_ALGORITHM_ERROR);
            return;
        }

        debug_state.wheel_target_radps[i] = v;
        debug_state.motor_target_rpm[m] = target;
    }

    debug_state.target_valid = true;
    debug_state.fault_latched = false;

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT

    for (i = 0; i < APP_COUNT; ++i)
    {
        uint32_t m = (uint32_t)wheel_id[i] - 1U;

        Motor_3508_t *motor = &wheel_motor[m];
        PID_Status pid_status = Motor_3508_UpdateSpeedPID(
            motor,
            &wheel_pid[i],
            debug_state.motor_target_rpm[m],
            rpm[m],
            dt);

        if (pid_status != PID_STATUS_OK)
        {
            latch_fault(APP_CHASSIS_ALGORITHM_ERROR);
            return;
        }

        currents[m] = motor->target_current;
    }

    for (i = 0; i < APP_COUNT; ++i)
    {
        debug_state.motor_current_command[i] = currents[i];
    }

    debug_state.can_send_status = Motor_3508_SendCurrents(currents);

#else

    (void)currents;

    reset_pid();

    debug_state.can_send_status = send_zero();

#endif

    if (debug_state.can_send_status != HAL_OK)
    {
        latch_fault(APP_CHASSIS_SEND_ERROR);
        return;
    }

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT

#if APP_ENABLE_4310_BENCH_TEST
    // 遥控器 CH4 仅用于独立的空载台架测试
    update_4310(remote.wz);
#endif

#if APP_ENABLE_GIMBAL_HEADING_HOLD
    // 用底盘本周期实际执行的旋转角速度做前馈，摇杆 CH4 手动偏转云台朝向
    update_gimbal(spin_requested,
                  algorithm.limited_body.wz_radps,
                  remote.wz,
                  dt,
                  now);
    debug_state.gimbal_state = (uint8_t)gimbal_state;
#endif

    debug_state.spin_mode = spin_requested;
    debug_state.status = APP_CHASSIS_RUNNING;

#else

    stop_4310();
    debug_state.status = APP_CHASSIS_OBSERVE_ONLY;

#endif
}

const AppChassisDebug *AppChassis_GetDebug(void)
{
    return &debug_state;
}
