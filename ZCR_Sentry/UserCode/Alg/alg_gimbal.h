#ifndef ALG_GIMBAL_H
#define ALG_GIMBAL_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

//---------------参数配置区--------------

/**
 * @brief 大 yaw 电机正转与云台逆时针方向的对应关系，只能为 +1 或 -1
 *
 * +1 表示反馈角增大、给定正速度时，云台相对底盘逆时针转动。
 * 方向装反时朝向环会变成正反馈，必须实车低速确认后再固定该宏。
 */
#define GIMBAL_JOINT_SIGN (+1)

/**
 * @brief 朝向误差到世界系角速度指令的比例增益，单位 1/s
 *
 * 该增益直接决定保持的收敛速度，时间常数约为 1/KP。
 * 取值过大时内层速度环跟不上，会围绕目标来回摆动。
 */
#define GIMBAL_HEADING_KP 3.0f

/** @brief 世界系角速度指令上限，单位 rad/s */
#define GIMBAL_WORLD_RATE_MAX_RADPS 6.0f

/** @brief 关节相对底盘的角速度指令上限，单位 rad/s */
#define GIMBAL_JOINT_RATE_MAX_RADPS 8.0f

/** @brief 摇杆满杆时叠加的云台偏转角速度，单位 rad/s */
#define GIMBAL_MANUAL_RATE_RADPS 1.5f

/**
 * @brief 摇杆手动量与云台偏转方向的对应关系，只能为 +1 或 -1
 *
 * 只影响手动偏转方向，不影响朝向环；实车觉得推杆方向反了改这里即可。
 */
#define GIMBAL_MANUAL_SIGN (+1)

/** @brief 摇杆归一化死区，绝对值不超过该值视为回中 */
#define GIMBAL_MANUAL_DEADBAND 0.05f

/**
 * @brief 关节角速度指令的斜率限制，单位 rad/s²
 *
 * 进入小陀螺时关节需要立刻反向转动，限制斜率可以避免电流冲击。
 */
#define GIMBAL_RATE_SLEW_RADPS2 30.0f

/**
 * @brief 是否启用关节累计转角保护
 *
 * 没有滑环的云台只能在小角度内补偿，累计转角超限后必须停转。
 * 具备连续回转机构时保持 0。
 */
#ifndef GIMBAL_JOINT_LIMIT_ENABLE
#define GIMBAL_JOINT_LIMIT_ENABLE 0
#endif

/** @brief 关节累计转角保护阈值，单位 rad；仅在该保护启用时生效 */
#define GIMBAL_JOINT_LIMIT_RAD 6.28318530718f

/** @brief 圆周常量，用于角度折叠 */
#define GIMBAL_PI 3.141592653589793f
#define GIMBAL_TWO_PI 6.283185307179586f

//-----------枚举，结构体-----------------

/**
 * @brief 云台朝向保持的运算结果
 */
typedef enum
{
    GIMBAL_STATUS_OK = 0,           // 本周期计算成功
    GIMBAL_STATUS_INVALID_ARGUMENT, // 空指针、非有限输入或时间间隔无效
    GIMBAL_STATUS_INVALID_CONFIG,   // 顶部配置宏无效
    GIMBAL_STATUS_NOT_RUNNING,      // 尚未开始保持
    GIMBAL_STATUS_JOINT_LIMIT,      // 关节累计转角超出保护阈值
    GIMBAL_STATUS_NUM_ERROR         // 计算过程中出现非有限数值

} Gimbal_Status;

/**
 * @brief 云台朝向保持对象
 *
 * @note 输入
 *          底盘角速度、大 yaw 反馈角位置、摇杆手动量
 *              ↓ 累加底盘转角，展开关节转角
 *          云台世界朝向估计
 *              ↓ 与锁定朝向比较、叠加手动偏转
 *          世界系角速度指令
 *              ↓ 减去底盘角速度、限幅与斜率限制
 *          大 yaw 相对角速度指令
 *
 * @note 角度全部为弧度，逆时针为正；关节角度使用电机坐标系，
 *       电机坐标系与机械逆时针的对应关系由 GIMBAL_JOINT_SIGN 描述
 */
typedef struct
{
    bool init;    // 对象是否已成功初始化
    bool holding; // 是否处于朝向保持状态

    float chassis_yaw_est; // 底盘自开始保持以来的累计转角，单位 rad
    float joint_angle_est; // 大 yaw 自开始保持以来的累计转角，单位 rad，电机坐标系

    float joint_position_last; // 上一次反馈的关节角位置，单位 rad
    bool joint_position_valid; // 是否已经记录过反馈位置

    float joint_rate_last; // 上一周期输出的大 yaw 角速度指令，用于斜率限制

    float heading_target; // 锁定的云台世界朝向，单位 rad
    float heading_est;    // 估计的云台世界朝向，单位 rad
    float heading_error;  // 折叠到 ±π 的朝向误差，单位 rad

    float manual_rate;    // 摇杆叠加的云台角速度，单位 rad/s
    float world_rate_cmd; // 世界系角速度指令，单位 rad/s
    float joint_rate_cmd; // 大 yaw 相对角速度指令，单位 rad/s，电机坐标系

    Gimbal_Status last_status; // 最近一次运算结果
} Gimbal_Hold;

//-----------公共函数声明----------------

/**
 * @brief 初始化云台朝向保持对象
 *
 * @param gimbal 待初始化对象
 * @return Gimbal_Status 初始化结果
 *
 * @note 初始化后对象处于未保持状态，所有历史量清零
 */
Gimbal_Status Gimbal_Init(Gimbal_Hold *gimbal);

/**
 * @brief 锁定当前朝向并开始保持
 *
 * @param gimbal 已初始化对象
 * @param joint_position_rad 当前大 yaw 反馈角位置，单位 rad
 * @return Gimbal_Status 开始结果
 *
 * @note 以调用时刻的云台朝向作为保持目标，此前累计的转角和误差全部清零
 */
Gimbal_Status Gimbal_HoldStart(Gimbal_Hold *gimbal, float joint_position_rad);

/**
 * @brief 结束保持
 *
 * @param gimbal 对象；传入 NULL 时直接返回
 *
 * @note 只清除保持标志，保留朝向估计供调试观察
 */
void Gimbal_HoldStop(Gimbal_Hold *gimbal);

/**
 * @brief 周期计算大 yaw 的相对角速度指令
 *
 * @param gimbal 已初始化且已开始保持的对象
 * @param dt_s 本次计算与上次计算的时间间隔，单位 s
 * @param chassis_rate_radps 底盘实际执行的旋转角速度，逆时针为正，单位 rad/s
 * @param joint_position_rad 本次大 yaw 反馈角位置，电机坐标系，单位 rad
 * @param manual_normalized 摇杆手动量，-1～1，逆时针为正
 * @return Gimbal_Status 本周期运算结果
 *
 * @note 只有返回 GIMBAL_STATUS_OK 时，joint_rate_cmd 才能作为大 yaw 的速度目标
 */
Gimbal_Status Gimbal_Update(Gimbal_Hold *gimbal,
                            float dt_s,
                            float chassis_rate_radps,
                            float joint_position_rad,
                            float manual_normalized);

#endif
