#include "alg_gimbal.h"

//-----------内部函数----------------------

/**
 * @brief 将任意角度折叠到 ±π
 *
 * @param angle 输入角度，单位 rad
 * @return 折叠后的角度，范围 -π～π
 *
 * @note 同时用于朝向误差和关节相邻两帧转角的整圈修正
 */
static float Gimbal_WrapPi(float angle)
{
    angle = fmodf(angle + GIMBAL_PI, GIMBAL_TWO_PI);

    if (angle < 0.0f)
    {
        angle += GIMBAL_TWO_PI;
    }

    return angle - GIMBAL_PI;
}

/**
 * @brief 限幅
 *
 * @param value 输入值
 * @param limit 对称限幅值
 * @return 限制在 -limit～+limit 的数值
 */
static float Gimbal_Clamp(float value, float limit)
{
    if (value > limit)
    {
        return limit;
    }

    if (value < -limit)
    {
        return -limit;
    }

    return value;
}

/**
 * @brief 检查顶部配置宏是否可用于解算
 *
 * @return true 表示配置合法
 */
static bool Gimbal_IsConfigValid(void)
{
    if ((GIMBAL_JOINT_SIGN != 1 && GIMBAL_JOINT_SIGN != -1))
    {
        return false;
    }

    if (!isfinite(GIMBAL_HEADING_KP) || GIMBAL_HEADING_KP <= 0.0f)
    {
        return false;
    }

    if (!isfinite(GIMBAL_WORLD_RATE_MAX_RADPS) ||
        GIMBAL_WORLD_RATE_MAX_RADPS <= 0.0f ||
        !isfinite(GIMBAL_JOINT_RATE_MAX_RADPS) ||
        GIMBAL_JOINT_RATE_MAX_RADPS <= 0.0f)
    {
        return false;
    }

    if (!isfinite(GIMBAL_MANUAL_RATE_RADPS) ||
        GIMBAL_MANUAL_RATE_RADPS < 0.0f ||
        (GIMBAL_MANUAL_SIGN != 1 && GIMBAL_MANUAL_SIGN != -1) ||
        !isfinite(GIMBAL_MANUAL_DEADBAND) ||
        GIMBAL_MANUAL_DEADBAND < 0.0f ||
        GIMBAL_MANUAL_DEADBAND >= 1.0f)
    {
        return false;
    }

    if (!isfinite(GIMBAL_RATE_SLEW_RADPS2) || GIMBAL_RATE_SLEW_RADPS2 <= 0.0f)
    {
        return false;
    }

#if GIMBAL_JOINT_LIMIT_ENABLE
    if (!isfinite(GIMBAL_JOINT_LIMIT_RAD) || GIMBAL_JOINT_LIMIT_RAD <= 0.0f)
    {
        return false;
    }
#endif

    return true;
}

/**
 * @brief 清空保持过程中的积分量
 *
 * @param gimbal 已初始化对象
 */
static void Gimbal_ClearHistory(Gimbal_Hold *gimbal)
{
    gimbal->chassis_yaw_est = 0.0f;
    gimbal->joint_angle_est = 0.0f;
    gimbal->joint_rate_last = 0.0f;

    gimbal->heading_target = 0.0f;
    gimbal->heading_est = 0.0f;
    gimbal->heading_error = 0.0f;

    gimbal->manual_rate = 0.0f;
    gimbal->world_rate_cmd = 0.0f;
    gimbal->joint_rate_cmd = 0.0f;
}

/**
 * @brief 输出全部清零并标记为未保持
 *
 * @param gimbal 对象
 */
static void Gimbal_StopOutput(Gimbal_Hold *gimbal)
{
    gimbal->holding = false;

    gimbal->manual_rate = 0.0f;
    gimbal->world_rate_cmd = 0.0f;
    gimbal->joint_rate_cmd = 0.0f;
}

//-----------公共函数--------------------------

/**
 * @brief 初始化云台朝向保持对象
 *
 * @param gimbal 待初始化对象
 * @return 初始化结果
 */
Gimbal_Status Gimbal_Init(Gimbal_Hold *gimbal)
{
    if (gimbal == NULL)
    {
        return GIMBAL_STATUS_INVALID_ARGUMENT;
    }

    *gimbal = (Gimbal_Hold){0};

    if (!Gimbal_IsConfigValid())
    {
        gimbal->last_status = GIMBAL_STATUS_INVALID_CONFIG;
        return gimbal->last_status;
    }

    gimbal->init = true;
    gimbal->last_status = GIMBAL_STATUS_OK;

    return GIMBAL_STATUS_OK;
}

/**
 * @brief 锁定当前朝向并开始保持
 *
 * @param gimbal 已初始化对象
 * @param joint_position_rad 当前大 yaw 反馈角位置，单位 rad
 * @return 开始结果
 *
 * @note 世界朝向以开始保持的时刻为零点，之后只跟踪相对转角
 */
Gimbal_Status Gimbal_HoldStart(Gimbal_Hold *gimbal, float joint_position_rad)
{
    if (gimbal == NULL || !isfinite(joint_position_rad))
    {
        return GIMBAL_STATUS_INVALID_ARGUMENT;
    }

    if (!gimbal->init)
    {
        return GIMBAL_STATUS_NOT_RUNNING;
    }

    Gimbal_ClearHistory(gimbal);

    gimbal->joint_position_last = joint_position_rad;
    gimbal->joint_position_valid = true;
    gimbal->holding = true;

    gimbal->last_status = GIMBAL_STATUS_OK;

    return GIMBAL_STATUS_OK;
}

/**
 * @brief 结束保持
 *
 * @param gimbal 对象，传入 NULL 时直接返回
 */
void Gimbal_HoldStop(Gimbal_Hold *gimbal)
{
    if (gimbal == NULL || !gimbal->init)
    {
        return;
    }

    Gimbal_StopOutput(gimbal);
    gimbal->joint_position_valid = false;

    gimbal->last_status = GIMBAL_STATUS_NOT_RUNNING;
}

/**
 * @brief 周期计算大 yaw 的相对角速度指令
 *
 * @param gimbal 对象
 * @param dt_s 时间间隔，单位 s
 * @param chassis_rate_radps 底盘旋转角速度，逆时针为正，单位 rad/s
 * @param joint_position_rad 大 yaw 反馈角位置，单位 rad
 * @param manual_normalized 摇杆手动量，-1～1
 * @return 本周期运算结果
 *
 * @note
 *      底盘累计转角：yaw_chassis += chassis_rate * dt
 *      云台世界朝向：yaw_world = yaw_chassis + SIGN * yaw_joint
 *      朝向误差：    err = wrap(target - yaw_world)
 *      世界系指令：  w_world = KP * err + w_manual
 *      关节指令：    w_joint = SIGN * (w_world - chassis_rate)
 *
 *      摇杆离开死区时把手动量累加进锁定朝向，回中后新朝向即成为保持目标
 */
Gimbal_Status Gimbal_Update(Gimbal_Hold *gimbal,
                            float dt_s,
                            float chassis_rate_radps,
                            float joint_position_rad,
                            float manual_normalized)
{
    float joint_delta;
    float max_step;
    float step;

    if (gimbal == NULL)
    {
        return GIMBAL_STATUS_INVALID_ARGUMENT;
    }

    if (!gimbal->init)
    {
        return GIMBAL_STATUS_NOT_RUNNING;
    }

    if (!isfinite(dt_s) || dt_s < 0.0005f || dt_s > 0.2f)
    {
        gimbal->last_status = GIMBAL_STATUS_INVALID_ARGUMENT;
        return gimbal->last_status;
    }

    if (!gimbal->holding)
    {
        Gimbal_StopOutput(gimbal);
        gimbal->last_status = GIMBAL_STATUS_NOT_RUNNING;
        return gimbal->last_status;
    }

    if (!isfinite(chassis_rate_radps) ||
        !isfinite(joint_position_rad) ||
        !isfinite(manual_normalized))
    {
        Gimbal_StopOutput(gimbal);
        gimbal->last_status = GIMBAL_STATUS_INVALID_ARGUMENT;
        return gimbal->last_status;
    }

    if (manual_normalized > 1.0f)
    {
        manual_normalized = 1.0f;
    }
    else if (manual_normalized < -1.0f)
    {
        manual_normalized = -1.0f;
    }

    // 1. 底盘累计转角：使用底盘实际执行的角速度，避免与解算结果不一致
    gimbal->chassis_yaw_est += chassis_rate_radps * dt_s;

    // 2. 关节转角展开：相邻两帧差值不可能超过半圈，超出即按整圈修正
    if (gimbal->joint_position_valid)
    {
        joint_delta = joint_position_rad - gimbal->joint_position_last;
        gimbal->joint_angle_est += Gimbal_WrapPi(joint_delta);
    }
    else
    {
        gimbal->joint_position_valid = true;
    }

    gimbal->joint_position_last = joint_position_rad;

#if GIMBAL_JOINT_LIMIT_ENABLE
    if (fabsf(gimbal->joint_angle_est) > GIMBAL_JOINT_LIMIT_RAD)
    {
        Gimbal_StopOutput(gimbal);
        gimbal->last_status = GIMBAL_STATUS_JOINT_LIMIT;
        return gimbal->last_status;
    }
#endif

    // 3. 云台世界朝向估计
    gimbal->heading_est =
        gimbal->chassis_yaw_est + (float)GIMBAL_JOINT_SIGN * gimbal->joint_angle_est;

    // 4. 摇杆手动偏转：先把锁定朝向推到新位置，再把角速度叠加到世界系指令
    if (fabsf(manual_normalized) > GIMBAL_MANUAL_DEADBAND)
    {
        gimbal->manual_rate = manual_normalized *
                              (float)GIMBAL_MANUAL_SIGN *
                              GIMBAL_MANUAL_RATE_RADPS;
        gimbal->heading_target += gimbal->manual_rate * dt_s;
    }
    else
    {
        gimbal->manual_rate = 0.0f;
    }

    // 5. 朝向误差，折叠到 ±π 防止长时间运行后累加值过大
    gimbal->heading_error = Gimbal_WrapPi(gimbal->heading_target - gimbal->heading_est);

    if (!isfinite(gimbal->heading_est) ||
        !isfinite(gimbal->heading_error) ||
        !isfinite(gimbal->heading_target))
    {
        Gimbal_StopOutput(gimbal);
        gimbal->last_status = GIMBAL_STATUS_NUM_ERROR;
        return gimbal->last_status;
    }

    // 6. 世界系角速度指令
    gimbal->world_rate_cmd = Gimbal_Clamp(
        GIMBAL_HEADING_KP * gimbal->heading_error + gimbal->manual_rate,
        GIMBAL_WORLD_RATE_MAX_RADPS);

    // 7. 关节相对底盘角速度指令，电机坐标系
    gimbal->joint_rate_cmd = Gimbal_Clamp(
        (float)GIMBAL_JOINT_SIGN * (gimbal->world_rate_cmd - chassis_rate_radps),
        GIMBAL_JOINT_RATE_MAX_RADPS);

    // 8. 斜率限制，避免进入小陀螺瞬间的速度阶跃
    max_step = GIMBAL_RATE_SLEW_RADPS2 * dt_s;
    step = gimbal->joint_rate_cmd - gimbal->joint_rate_last;

    if (step > max_step)
    {
        step = max_step;
    }
    else if (step < -max_step)
    {
        step = -max_step;
    }

    gimbal->joint_rate_cmd = gimbal->joint_rate_last + step;
    gimbal->joint_rate_last = gimbal->joint_rate_cmd;

    if (!isfinite(gimbal->world_rate_cmd) || !isfinite(gimbal->joint_rate_cmd))
    {
        Gimbal_StopOutput(gimbal);
        gimbal->last_status = GIMBAL_STATUS_NUM_ERROR;
        return gimbal->last_status;
    }

    gimbal->last_status = GIMBAL_STATUS_OK;

    return GIMBAL_STATUS_OK;
}
