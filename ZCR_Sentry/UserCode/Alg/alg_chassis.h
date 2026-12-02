#ifndef ALG_CHASSIS_H
#define ALG_CHASSIS_H

#include "stm32h7xx_hal.h"
#include <string.h>
#include <stdbool.h>
#include <math.h>
//---------------参数配置区--------------
/** @brief 本模块统一使用 SI 单位：m、m/s、rad/s 和 rad。 */

/** @brief 轮心正方形布局的边长，单位 m。 */
#define CHASSIS_WHEEL_CENTER_SIDE_M 0.205f

/** @brief 轮子半径，单位 m。 */
#define CHASSIS_WHEEL_RADIUS_M 0.075f

/** @brief 底盘最大平移速度，单位 m/s。 */
#define CHASSIS_MAX_LINEAR_SPEED_MPS 1.0f

/** @brief 底盘最大旋转角速度，单位 rad/s。 */
#define CHASSIS_MAX_YAW_RATE_RADPS 5.0f

/** @brief 小陀螺模式默认旋转角速度，单位 rad/s。 */
#define CHASSIS_SPIN_DEFAULT_RADPS 5.0f

/** @brief 单个轮子的最大输出轴角速度，单位 rad/s。 */
#define CHASSIS_MAX_WHEEL_SPEED_RADPS 100.0f

/** @brief 减速比 */
#define CHASSIS_GEAR_RATIO (268.0f / 17.0f)

/** @brief 底盘运动指令超时时间，单位 ms。 */
#define CHASSIS_COMMAND_TIMEOUT_MS 100U

/**
 * @brief 左前轮电机方向修正系数，只能为 +1 或 -1。
 *
 * +1 表示电机正转与轮子的理论正驱动方向一致，-1 表示相反。
 * 轮子理论正方向依次为：FL 后左、FR 前左、RL 后右、RR 前右。
 * 必须逐轮低速测试确认，不能默认四个方向相同。
 */
#define CHASSIS_FL_MOTOR_SIGN (+1)
/** @brief 右前轮电机方向修正系数。 */
#define CHASSIS_FR_MOTOR_SIGN (+1)
/** @brief 左后轮电机方向修正系数。 */
#define CHASSIS_RL_MOTOR_SIGN (+1)
/** @brief 右后轮电机方向修正系数。 */
#define CHASSIS_RR_MOTOR_SIGN (+1)

/** @brief 左前轮对应的 C620 电调编号。 */
#define CHASSIS_FL_MOTOR_ID 4U
/** PID **/
#define APP_FL_PID_KP 3.4f
#define APP_FL_PID_KI 1.0f
#define APP_FL_PID_KD 0.25f
#define APP_FL_PID_OUT_MAX 1500.0f
#define APP_FL_PID_INC_MAX 500.0f

/** @brief 右前轮对应的 C620 电调编号。 */
#define CHASSIS_FR_MOTOR_ID 3U

#define APP_FR_PID_KP 4.5f
#define APP_FR_PID_KI 1.0f
#define APP_FR_PID_KD 0.1f
#define APP_FR_PID_OUT_MAX 1500.0f
#define APP_FR_PID_INC_MAX 500.0f

/** @brief 左后轮对应的 C620 电调编号。 */
#define CHASSIS_RL_MOTOR_ID 1U

#define APP_RL_PID_KP 4.0f
#define APP_RL_PID_KI 1.0f
#define APP_RL_PID_KD 0.15f
#define APP_RL_PID_OUT_MAX 1500.0f
#define APP_RL_PID_INC_MAX 500.0f

/** @brief 右后轮对应的 C620 电调编号。 */
#define CHASSIS_RR_MOTOR_ID 2U

#define APP_RR_PID_KP 7.8755f
#define APP_RR_PID_KI 1.8f
#define APP_RR_PID_KD 0.02f
#define APP_RR_PID_OUT_MAX 1500.0f
#define APP_RR_PID_INC_MAX 500.0f


//------------数组和宏定义---------------------

/** @brief 底盘轮子数量。 */
#define CHASSIS_WHEEL_COUNT 4U

/**
 * @brief 轮子索引
 *
 * @note 轮速数组、反馈数组和电机指针数组使用相同顺序。
 */
typedef enum
{
    /** 左前轮。 */
    CHASSIS_WHEEL_FL = 0,
    /** 右前轮。 */
    CHASSIS_WHEEL_FR,
    /** 左后轮。 */
    CHASSIS_WHEEL_RL,
    /** 右后轮。 */
    CHASSIS_WHEEL_RR

} Chassis_Wheel_Index;

/**
 * @brief 底盘运行模式
 */
typedef enum
{
    /** 停止模式，轮速目标清零。 */
    CHASSIS_MODE_STOP = 0,
    /** 普通模式，使用指令中的平移速度和旋转速度。 */
    CHASSIS_MODE_NORMAL,
    /** 小陀螺模式，使用指令平移速度并叠加指定旋转角速度。 */
    CHASSIS_MODE_SPIN

} Chassis_Mode;

/**
 * @brief 平移指令所使用的坐标系，输入的指令是相对于哪个方向定义的的
 */
typedef enum
{
    /**
     * 以底盘自身坐标系定义平移速度：vx 沿车头方向，vy 沿车体左侧方向。
     */
    CHASSIS_FRAME_BODY = 0,

    /**
     * 以外部参考坐标系定义平移速度；调用方须提供参考系相对底盘的角度。
     */
    CHASSIS_FRAME_REFERENCE

} Chassis_Frame;

/**
 * @brief 模块运行结果。
 */
typedef enum
{
    /** 操作成功。 */
    CHASSIS_STATUS_OK = 0,
    /** 函数参数无效。 */
    CHASSIS_STATUS_INVALID_ARGUMENT,
    /** 底盘配置无效。 */
    CHASSIS_STATUS_INVALID_CONFIG,
    /** 底盘尚未成功初始化。 */
    CHASSIS_STATUS_NOT_INITIALIZED,
    /** 运动指令缺失或已超时。 */
    CHASSIS_STATUS_COMMAND_TIMEOUT,
    /** 计算结果包含非有限数值。 */
    CHASSIS_STATUS_NUM_ERROR

} Chassis_Status;

//-----------结构体----------------

/**
 * @brief 每个轮子的几何参数
 *
 *@note 轮子位置与有效驱动方向均定义在底盘坐标系中
 */
typedef struct
{
    /** 轮心相对底盘中心的前后位置，单位 m。 */
    float x_m;
    /** 轮心相对底盘中心的左右位置，单位 m。 */
    float y_m;

    /** 轮子理论正驱动方向在底盘 X 轴上的分量。 */
    float tx;
    /** 轮子理论正驱动方向在底盘 Y 轴上的分量。 */
    float ty;
    /** 电机实际正转与轮子理论正驱动方向的对应关系，只能为 +1 或 -1。 */
    float motor_sign;

} Chassis_Wheel_Geometry;

/**
 * @brief 底盘速度
 */
typedef struct
{
    /** 底盘 X 方向平移速度，单位 m/s。 */
    float vx_mps;
    /** 底盘 Y 方向平移速度，单位 m/s。 */
    float vy_mps;
    /** 逆时针为正的旋转角速度，单位 rad/s。 */
    float wz_radps;

} Chassis_Velocity;

/**
 * @brief 一次完整的运动指令
 */
typedef struct
{
    /** 指令速度；参考系由 frame 指定。 */
    Chassis_Velocity velocity;

    /** 平移速度所使用的坐标系。 */
    Chassis_Frame frame;

    /**
     * 参考坐标系前方相对底盘车头的偏转角，单位 rad。
     * 从车头方向逆时针转向参考方向为正；BODY 坐标系下应为 0。
     */
    float reference_yaw_rad;
} Chassis_Command;

/**
 * @brief 底盘解算对象
 *
 * @note 输入运动指令
             ↓ 坐标转换、限制平移速度和旋转速度
        requested_body
             ↓ 解算四个轮速，检查是否超出轮速上限
             ↓ 必要时四轮同比例缩小
        limited_body
 */
typedef struct
{
    /** 底盘对象是否已成功初始化。 */
    bool init;
    /** 是否保存有一条尚未超时的运动指令。 */
    bool has_command;
    /** 当前轮速目标是否有效、可交给电机执行。 */
    bool output_valid;

    /** 当前运行模式。 */
    Chassis_Mode mode;
    /** 最近一次成功提交的运动指令。 */
    Chassis_Command command;

    /** 最近一次成功提交运动指令的时刻，单位 ms。 */
    uint32_t last_command_ms;

    /** 小陀螺模式使用的旋转角速度，单位 rad/s。 */
    float spin_rate_radps;

    /** 转换到车体坐标系并经过底盘速度限制后的请求速度。 */
    Chassis_Velocity requested_body;
    /** 经过四轮统一限速后的理论可执行速度。 */
    Chassis_Velocity limited_body;

    /** 四轮目标输出轴角速度，单位 rad/s，顺序为 FL、FR、RL、RR。 */
    float wheel_target_radps[CHASSIS_WHEEL_COUNT];

    /**
     * 四轮统一限速比例，范围 0～1。
     * 1 表示未触发轮速限制；小于 1 表示四轮目标按相同比例缩小。
     */
    float wheel_scale;

    /** 最近一次操作的结果状态。 */
    Chassis_Status last_status;
} Chassis_Controller;

//-----------公共函数声明----------------

/**
 * @brief 初始化底盘解算对象
 *
 * @param chassis 底盘对象
 * @return Chassis_Status 初始化结果
 *
 * @note 初始化完成后底盘处于 CHASSIS_MODE_STOP，轮速输出无效且为零。
 */
Chassis_Status Chassis_Init(Chassis_Controller *chassis);

/**
 * @brief 设置底盘运行模式
 *
 * @param chassis 底盘对象
 * @param mode 新的运行模式
 * @return Chassis_Status 设置结果
 *
 * @note 模式发生变化时会撤销旧指令并清零已有轮速目标，调用方需要
 *       重新调用 Chassis_SetCommand() 提交当前周期的运动指令。
 */
Chassis_Status Chassis_SetMode(Chassis_Controller *chassis, Chassis_Mode mode);

/**
 * @brief 设置小陀螺模式使用的旋转角速度
 *
 * @param chassis 底盘对象
 * @param spin_radps 小陀螺旋转角速度，单位 rad/s，逆时针为正
 * @return Chassis_Status 设置结果
 *
 * @note 输入会被限制在正负 CHASSIS_MAX_YAW_RATE_RADPS 范围内。
 */
Chassis_Status Chassis_SetSpinRate(Chassis_Controller *chassis, float spin_radps);

/**
 * @brief 提交一条完整运动指令并刷新指令时间戳
 *
 * @param chassis 底盘对象
 * @param command 运动指令；函数会复制其内容，调用结束后不保存该指针
 * @param now_ms 当前系统毫秒时间，通常传入 HAL_GetTick()
 * @return Chassis_Status 提交结果
 *
 * @note 本函数只保存和校验指令，不直接计算轮速。提交成功后仍需在
 *       控制周期中调用 Chassis_Update()。
 */
Chassis_Status Chassis_SetCommand(Chassis_Controller *chassis,
                                  const Chassis_Command *command,
                                  uint32_t now_ms);

/**
 * @brief 周期执行坐标变换、速度限制和四轮逆运动学解算
 *
 * @param chassis 底盘对象
 * @param now_ms 当前系统毫秒时间，通常传入 HAL_GetTick()
 * @return Chassis_Status 本周期处理结果
 *
 * @note 只有返回 CHASSIS_STATUS_OK 且 chassis->output_valid 为 true 时，
 *       wheel_target_radps[] 才能作为电机速度环目标使用。
 */
Chassis_Status Chassis_Update(Chassis_Controller *chassis, uint32_t now_ms);

/**
 * @brief 根据四轮输出轴角速度反馈估算底盘速度
 *
 * @param wheel_feedback_radps 四轮角速度数组，单位 rad/s，顺序必须为
 *        FL、FR、RL、RR，并与 Chassis_Wheel_Index 一致
 * @param body_velocity 输出的底盘速度估计值
 * @return Chassis_Status 计算结果
 *
 * @note 传入的必须是轮子输出轴角速度，而不是 M3508 电机转子轴速度。
 */
Chassis_Status Chassis_ForwardKinematics(
    const float wheel_feedback_radps[CHASSIS_WHEEL_COUNT],
    Chassis_Velocity *body_velocity);

#endif
