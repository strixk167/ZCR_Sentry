#include "chassis.h"

#include <math.h>
#include <string.h>

#define APP_PI 3.14159265358979323846f
#define APP_COUNT 4U

/**
 * @brief 管理每一个轮子的PID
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

static PID_Speed_State_t pid_state[APP_COUNT]; // 四个轮子的PID状态

static I6X_Receiver remote_receiver; // 遥控器接收对象
static Chassis_Controller algorithm; // 底盘解算对象

static AppChassisDebug debug_state; // 调试信息对象

static volatile int16_t feedback_rpm[APP_COUNT];   // 电机反馈转速
static volatile uint32_t feedback_time[APP_COUNT]; // 电机反馈时间
static volatile uint8_t feedback_seen[APP_COUNT];  // 电机是否曾收到反馈，1收到 0没收到

static bool initialized;   // 是否初始化成功
static bool fault_latched; // 是否锁存了故障
static bool disarm_seen;   // 故障后是否看到过关闭解锁
static bool have_time;     // 是否已经有上一周期时间

static uint32_t last_time; // 用来记录底盘任务上一次执行时的系统时间

/**
 * @brief 重置PID
 *
 */
static void reset_pid(void)
{
    uint32_t i;

    for (i = 0; i < APP_COUNT; ++i)
    {
        PID_Speed_Init(&pid_state[i]);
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
            p->out_max > 16384.0f ||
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
    uint16_t raw;

    if (rx == NULL ||
        rx->rx_header.IdType != FDCAN_STANDARD_ID ||
        rx->rx_header.RxFrameType != FDCAN_DATA_FRAME ||
        rx->rx_header.DataLength != FDCAN_DLC_BYTES_8 ||
        rx->rx_header.Identifier < 0x201U ||
        rx->rx_header.Identifier > 0x204U)
    {
        return;
    }

    Motor_ReceiveCanRx(rx);

    index = rx->rx_header.Identifier - 0x201U;

    raw = ((uint16_t)rx->can_rx[2] << 8) |
          (uint16_t)rx->can_rx[3];

    feedback_rpm[index] = (int16_t)raw;
    feedback_time[index] = HAL_GetTick();
    feedback_seen[index] = 1U;
}

static bool get_feedback(float rpm[APP_COUNT])
{
    int16_t values[APP_COUNT];
    uint32_t times[APP_COUNT];
    uint8_t seen[APP_COUNT];

    uint32_t now;
    uint32_t primask;
    uint32_t i;

    bool fresh = true;

    primask = __get_PRIMASK();

    __disable_irq();

    for (i = 0; i < APP_COUNT; ++i)
    {
        values[i] = feedback_rpm[i];
        times[i] = feedback_time[i];
        seen[i] = feedback_seen[i];
    }

    __set_PRIMASK(primask);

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

static HAL_StatusTypeDef send_currents(
    const int16_t current[APP_COUNT])
{
    FDCAN_TxHeaderTypeDef header = {0};
    uint8_t data[8];
    uint32_t i;

    header.Identifier = 0x200U;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0U;

    for (i = 0; i < APP_COUNT; ++i)
    {
        uint16_t raw = (uint16_t)current[i];

        data[2U * i] = (uint8_t)(raw >> 8);
        data[2U * i + 1U] = (uint8_t)raw;
    }

    return HAL_FDCAN_AddMessageToTxFifoQ(
        &hfdcan1,
        &header,
        data);
}

static HAL_StatusTypeDef send_zero(void)
{
    const int16_t zero[APP_COUNT] = {0};

    return send_currents(zero);
}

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
    disarm_seen = false;

    debug_state.fault_latched = true;
    debug_state.status = reason;
    debug_state.can_send_status = send_zero();
}

bool AppChassis_Init(UART_HandleTypeDef *uart)
{
    uint32_t i;

    memset(&debug_state, 0, sizeof(debug_state));
    memset(&remote_receiver, 0, sizeof(remote_receiver));
    memset(&algorithm, 0, sizeof(algorithm));

    initialized = false;
    fault_latched = true;
    disarm_seen = false;
    have_time = false;

    debug_state.status = APP_CHASSIS_NOT_INITIALIZED;
    debug_state.fault_latched = true;
    debug_state.uart_status = HAL_ERROR;
    debug_state.can_send_status = HAL_ERROR;

    for (i = 0; i < APP_COUNT; ++i)
    {
        feedback_seen[i] = 0U;
        feedback_time[i] = 0U;
        feedback_rpm[i] = 0;
    }

    reset_pid();

    if (!config_valid() ||
        Chassis_Init(&algorithm) != CHASSIS_STATUS_OK ||
        !I6X_Init(&remote_receiver))
    {
        debug_state.status = APP_CHASSIS_INIT_ERROR;
        return false;
    }

    MyCanSetRxCallback(can_rx);

    debug_state.uart_status = I6X_AttachUART5(
        &remote_receiver,
        uart);

    if (debug_state.uart_status != HAL_OK)
    {
        MyCanSetRxCallback(Motor_ReceiveCanRx);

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
        return;
    }

    dt = (float)(uint32_t)(now - last_time) * 0.001f;

    last_time = now;

    if (!initialized)
    {
        latch_fault(APP_CHASSIS_NOT_INITIALIZED);
        return;
    }

    online = I6X_GetControl(
        &remote_receiver,
        now,
        &remote);

    fresh = get_feedback(rpm);

    for (i = 0; i < APP_COUNT; ++i)
    {
        debug_state.motor_feedback_rpm[i] = rpm[i];
    }

    debug_state.remote_online = online && remote.online;
    debug_state.remote_armed = online && remote.armed;
    debug_state.spin_mode = online && remote.armed && remote.spin;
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
        disarm_seen = true;

        debug_state.fault_latched = true;
        debug_state.status = APP_CHASSIS_DISARMED;
        debug_state.can_send_status = send_zero();

        return;
    }

    if (!fresh)
    {
        latch_fault(APP_CHASSIS_FEEDBACK_LOST);
        return;
    }

    if (fault_latched)
    {
        if (!disarm_seen)
        {
            debug_state.status = APP_CHASSIS_WAIT_REARM;
            debug_state.fault_latched = true;
            debug_state.can_send_status = send_zero();
            return;
        }

        fault_latched = false;
        disarm_seen = false;

        reset_pid();
    }

    if (!isfinite(dt) || dt < 0.001f || dt > 0.050f)
    {
        latch_fault(APP_CHASSIS_TIMING_ERROR);
        return;
    }

    result = Chassis_SetMode(
        &algorithm,
        remote.spin
            ? CHASSIS_MODE_SPIN
            : CHASSIS_MODE_NORMAL);

    command.frame = CHASSIS_FRAME_BODY;
    command.reference_yaw_rad = 0.0f;

    command.velocity.vx_mps =
        remote.vx * CHASSIS_MAX_LINEAR_SPEED_MPS;

    command.velocity.vy_mps =
        remote.vy * CHASSIS_MAX_LINEAR_SPEED_MPS;

    command.velocity.wz_radps =
        remote.wz * CHASSIS_MAX_YAW_RATE_RADPS;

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
        latch_fault(APP_CHASSIS_ALGORITHM_ERROR);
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

        float out = PID_Speed_Calc(
            &wheel_pid[i],
            &pid_state[i],
            debug_state.motor_target_rpm[m],
            rpm[m],
            dt);

        float limit = wheel_pid[i].out_max;

        if (!isfinite(out))
        {
            latch_fault(APP_CHASSIS_ALGORITHM_ERROR);
            return;
        }

        if (out > limit)
        {
            out = limit;
        }
        else if (out < -limit)
        {
            out = -limit;
        }

        currents[m] = (int16_t)out;
    }

    for (i = 0; i < APP_COUNT; ++i)
    {
        debug_state.motor_current_command[i] = currents[i];
    }

    debug_state.can_send_status = send_currents(currents);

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

    debug_state.status = APP_CHASSIS_RUNNING;

#else

    debug_state.status = APP_CHASSIS_OBSERVE_ONLY;

#endif
}

const AppChassisDebug *AppChassis_GetDebug(void)
{
    return &debug_state;
}
