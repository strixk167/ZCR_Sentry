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
static bool have_time;     // 是否已经有上一周期时间

static uint32_t last_time; // 用来记录底盘任务上一次执行时的系统时间
static bool motor_4310_enable_queued;
static bool motor_4310_enabled;
static uint32_t motor_4310_enable_ms;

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

static void stop_4310(void)
{
    motor_4310_enable_queued = false;
    motor_4310_enabled = false;
    debug_state.motor_4310_target_radps = 0.0f;
    debug_state.motor_4310_can_status = Motor_4310_Disable();
}

#if APP_CHASSIS_ENABLE_MOTOR_OUTPUT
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
    have_time = false;
    motor_4310_enable_queued = false;
    motor_4310_enabled = false;
    motor_4310_enable_ms = 0U;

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
    // 原小陀螺开关暂时停用
    // debug_state.spin_mode = online && remote.armed && remote.spin;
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
        debug_state.fault_latched = true;
        debug_state.can_send_status = send_zero();
        disarm_zero_queued = debug_state.can_send_status == HAL_OK;
        debug_state.status = disarm_zero_queued
            ? APP_CHASSIS_DISARMED
            : APP_CHASSIS_SEND_ERROR;
        stop_4310();
        debug_state.motor_4310_fault_latched =
            debug_state.motor_4310_can_status != HAL_OK;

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

    // 原底盘模式：remote.spin ? CHASSIS_MODE_SPIN : CHASSIS_MODE_NORMAL
    result = Chassis_SetMode(&algorithm, CHASSIS_MODE_NORMAL);

    command.frame = CHASSIS_FRAME_BODY;
    command.reference_yaw_rad = 0.0f;

    command.velocity.vx_mps =
        remote.vx * CHASSIS_MAX_LINEAR_SPEED_MPS;

    command.velocity.vy_mps =
        remote.vy * CHASSIS_MAX_LINEAR_SPEED_MPS;

    // 原底盘转向：command.velocity.wz_radps = remote.wz * CHASSIS_MAX_YAW_RATE_RADPS;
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

    // 遥控器 CH4（左摇杆横轴）改为控制 4310
    update_4310(remote.wz);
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
