#if !defined(DVC_MOTOR_H)
#define DVC_MOTOR_H

//-----------includes-------------------

#include "stm32h7xx_hal.h"
#include <string.h>
#include <math.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#include "alg_pid.h"
#include "drv_can.h"

//-----------宏定义---------------------

#define RPM_TO_RADPS (2.0f * PI / 60.0f)

#define MOTOR_TX_GROUP_SLOTS 4U // 一组电机命令的槽位数量-一帧最多有几台电机槽位
#define MOTOR_CAN_DATA_BYTES 8U // 一帧电机CAN数据的字节数量

#define GEARBOX_GATE_6020 1.0f // 6020减速比
#define TORQUE_MAX_6020 1.2f   // 6020扭矩最大值

//-----------数组----------------
/**
 * @brief 电机状态
 *
 */
typedef enum
{
    CAN_Motor_Status_DISABLE = 0,
    CAN_Motor_Status_ENABLE,
} Enum_CAN_Motor_Status;

/**
 * @brief 电机类型
 *
 */
typedef enum
{
    GM6020 = 0,
    C610_M2006,
    C620_M3508,
} Enum_Motor_Type;

/**
 * @brief 一圈编码器计数
 *
 */
typedef enum
{
    Encoder_Num_Per_Round_6020 = 8192,
    Encoder_Num_Per_Round_2006 = 8192,
    Encoder_Num_Per_Round_3508 = 8192,
} Enum_Motor_Encoder_Num_Per_Round;

/**
 * @brief 最大输出电压
 *
 */
typedef enum
{
    Output_Max_6020 = 30000,
    Output_Max_2006 = 10000,
    Output_Max_3508 = 16384,
} Enum_Motor_Output_Max;

/**
 * @brief CAN电机的ID枚举类型
 *
 */
typedef enum
{
    CAN_Motor_ID_UNDEFINED = 0,
    CAN_Motor_ID_0x201,
    CAN_Motor_ID_0x202,
    CAN_Motor_ID_0x203,
    CAN_Motor_ID_0x204,
    CAN_Motor_ID_0x205,
    CAN_Motor_ID_0x206,
    CAN_Motor_ID_0x207,
    CAN_Motor_ID_0x208,
    CAN_Motor_ID_0x209,
    CAN_Motor_ID_0x20A,
    CAN_Motor_ID_0x20B,
} Enum_CAN_Motor_ID;

/**
 * @brief CAN电机的ID分配情况
 *
 */
typedef enum
{
    CAN_Motor_ID_Status_FREE = 0,
    CAN_Motor_ID_Status_ALLOCATED,
} Enum_CAN_Motor_ID_Status;

/**
 * @brief 电机控制方式
 *
 */
typedef enum
{
    Control_Method_OPENLOOP = 0, // 开环控制
    Control_Method_TORQUE,       // 扭矩环控制
    Control_Method_OMEGA,        // 速度环控制
    Control_Method_ANGLE,        // 角度环控制
} Enum_Control_Method;

/**
 * @brief 选择要配置的控制环。
 */
typedef enum
{
    MOTOR_PID_ANGLE = 0,
    MOTOR_PID_OMEGA,
    MOTOR_PID_TORQUE,

} Motor_PID_Loop;
//-----------结构体-------------------------

/**
 * @brief 电机管理结构体
 *
 * @note 存放电机管理相关参数和变量
 */
typedef struct
{
    Enum_Motor_Type Motor_Type;

    FDCAN_HandleTypeDef *hcan;

    PID_Controller PID_Angle;
    PID_Controller PID_Omega;
    PID_Controller PID_Torque;

    // 初始化相关变量
    int32_t Encoder_Offset; // 编码器漂移。给编码器读数加一个固定修正量，让软件定义的零点和实际机械零位对齐。可为负
    uint32_t Motor_ID;      // 电调编号（1、2……），不是反馈 CAN ID（0x201 等）
    uint32_t CAN_Send_ID;
    uint32_t CAN_Receive_ID;
    float Gearbox_Rate;                                     // 减速比
    float Omega_Max;                                        // 最大速度, 需根据不同负载测量后赋值, 6020开环输出使用
    float Torque_Max;                                       // 最大扭矩, 需根据不同负载测量后赋值, 2006和3508开环输出使用
    Enum_Motor_Encoder_Num_Per_Round Encoder_Num_Per_Round; // 一圈编码器刻度
    Enum_Motor_Output_Max Output_Max;                       // 协议命令幅值上限，可设置更低的使用上限

    // 状态
    Enum_CAN_Motor_Status CAN_Motor_Status;

    // flag
    bool Has_Feedback;   // 是否至少收到过1帧有效反馈
    uint32_t Last_Rx_Ms; // 最后一帧合法反馈的接收时间

    // 接收
    uint16_t Rx_Encoder;    // 接收位置，范围 0～Encoder_Num_Per_Round-1
    int16_t Rx_Omega;       // 接收的转速，单位 rpm，有符号（电机反转时为负）
    int16_t Rx_Torque;      // 接收的实际转矩电流，有符号
    uint8_t Rx_Temperature; // 接收的温度，单位摄氏度

    // 编码器
    uint16_t Pre_Encoder;  // 上一帧位置；首帧与 Rx_Encoder 相同
    int64_t Total_Encoder; // 总编码器位置（多圈累计，有符号）
    int64_t Total_Round;   // 总圈数（有符号，可以小于 0）

    // 电机控制方式
    Enum_Control_Method Control_Method;

    // 当前
    float Now_Angle;
    float Now_Omega;
    float Now_Torque;
    uint8_t Now_Temperature;

    // 目标
    float Target_Angle;
    float Target_Omega;
    float Target_Torque;

    // 输出
    float Output;

    bool Command_Valid; // 本周期命令有效标志

    PID_Status Last_Control_Status;

} Struct_Motor_Manage_Obj;

/**
 * @brief 一条电机组命令对应的软件对象
 *
 */
typedef struct
{
    FDCAN_HandleTypeDef *Handle;
    uint16_t Command_ID; // 发送报文的控制帧ID
    Enum_Motor_Type Motor_Type;

    Struct_Motor_Manage_Obj *Motors[MOTOR_TX_GROUP_SLOTS]; // 槽位分别对应哪个电机对象

    int16_t Command_Limit; // 限制值
} Struct_Motor_Tx_Group;

/**
 * @brief 串口绘图用的统一 float 快照。
 *
 * 12 个字段可以分别作为 12 条 FLOAT 通道。
 * 从同一个控制周期采集，再交给串口任务发送。
 * 也可结合 PID_Controller.pid_state 中的诊断量进行绘图。
 */
typedef struct
{
    float target_angle;
    float measured_angle;

    float target_speed;
    float measured_speed;

    float command;
    float error;

    float p_output;
    float i_output;
    float d_output;
    float ff_output;

    float feedback_current_raw;
    float temperature;

} Motor_DebugSnapshot;

//-----------函数声明-----------------------

/**
 * @brief 初始化 GM6020 电机对象。
 *
 * 初始化成功后对象的其他字段会清零。应在启动周期任务前完成初始化，
 * 然后调用 PID_Init 配置各控制环。
 *
 * @param obj 电机管理对象
 * @param hcan 电机所在的 FDCAN 句柄
 * @param Motor_ID 电机编号，从 1 开始
 * @param Control_Method 初始控制方式
 * @param Encoder_Offset 编码器零点偏移，可为负
 * @param Omega_Max 开环速度控制时的最大速度，必须大于 0
 * @return true 初始化成功；false 参数、编号或配置无效
 */
bool GM6020_Init(Struct_Motor_Manage_Obj *obj, FDCAN_HandleTypeDef *hcan,
                 uint32_t Motor_ID, Enum_Control_Method Control_Method,
                 int32_t Encoder_Offset, float Omega_Max);

/**
 * @brief 初始化 C610/M2006 或 C620/M3508 电机对象。
 *
 * 初始化成功后对象的其他字段会清零。应在启动周期任务前完成初始化，
 * 然后调用 PID_Init 配置各控制环。
 *
 * @param obj 电机管理对象
 * @param hcan 电机所在的 FDCAN 句柄
 * @param Motor_ID 电机编号，从 1 开始
 * @param Motor_Type 电机类型，只支持 C610_M2006 或 C620_M3508
 * @param Control_Method 初始控制方式
 * @param Gearbox_Rate 减速比，必须大于 0
 * @param Torque_Max 开环扭矩控制时的最大扭矩，必须大于 0
 * @return true 初始化成功；false 参数、编号或配置无效
 */
bool Motor_C6X0_Init(Struct_Motor_Manage_Obj *obj, FDCAN_HandleTypeDef *hcan,
                     uint32_t Motor_ID, Enum_Motor_Type Motor_Type,
                     Enum_Control_Method Control_Method,
                     float Gearbox_Rate, float Torque_Max);

/**
 * @brief 解析并更新一台电机的反馈数据。
 *
 * 调用方应按总线和反馈 CAN ID 分发数据，并由应用层串行化反馈与控制读写。
 * 相邻有效反馈之间的转子位移必须小于半圈，才能正确累计多圈位置。
 *
 * @param obj 电机管理对象
 * @param Rx_Data 接收帧数据，至少包含 MOTOR_CAN_DATA_BYTES 字节
 * @param length 接收帧长度，必须等于 MOTOR_CAN_DATA_BYTES
 * @param rx_time_ms 接收时刻，单位毫秒，与状态检查使用相同的时基
 * @return true 反馈解析成功；false 参数、配置或反馈数据无效
 */
bool Motor_CAN_RxCpltCallback(Struct_Motor_Manage_Obj *obj,
                              const uint8_t *Rx_Data, uint8_t length,
                              uint32_t rx_time_ms);

/**
 * @brief 更新电机在线状态。
 *
 * 电机离线时会清零输出和命令有效标志，并复位 PID 历史。
 *
 * @param obj 电机管理对象
 * @param now_ms 当前时间，单位毫秒，须与反馈接收时间使用相同时基
 * @param timeout_ms 允许反馈保持在线的最长间隔，单位毫秒
 */
void TIM_Status_PeriodElapsedCallback(Struct_Motor_Manage_Obj *obj,
                                      uint32_t now_ms, uint32_t timeout_ms);

/**
 * @brief 执行单台电机的控制计算。
 *
 * 调用周期顺序应为更新在线状态、设置目标、执行控制计算、整组发送。
 * Command_Valid 不包含命令超时机制，上层负责调度和命令看门狗。
 *
 * @param obj 电机管理对象
 * @param enabled 是否允许执行控制计算
 * @param dt_s 控制周期，单位秒，必须大于 0
 * @return PID_Status 控制计算状态
 */
PID_Status TIM_PID_PeriodElapsedCallback(Struct_Motor_Manage_Obj *obj,
                                         bool enabled, float dt_s);

/**
 * @brief 初始化一组电机的 CAN 命令发送配置。
 *
 * 同一总线上的同一个命令 ID 只应建立一个发送组。仅在初始化成功后
 * 写入 group；成功初始化会清空组内的电机绑定。
 *
 * @param group 发送组对象
 * @param hcan 发送所用的 FDCAN 句柄
 * @param type 组内电机类型
 * @param command_id 发送报文 ID，须为该型号支持的命令 ID
 * @param command_limit 本组每台电机的命令幅值上限，不得为负或超过协议上限
 * @return true 初始化成功；false 参数或配置无效
 */
bool Motor_TxGroup_Init(Struct_Motor_Tx_Group *group, FDCAN_HandleTypeDef *hcan,
                        Enum_Motor_Type type, uint16_t command_id,
                        int16_t command_limit);

/**
 * @brief 将电机绑定到发送组中与其编号对应的槽位。
 *
 * 绑定会保存 motor 指针，因此对象必须在组使用期间保持有效且地址不变。
 * 若目标槽位已绑定到另一台电机，则绑定失败。
 *
 * @param group 已初始化的发送组
 * @param motor 已初始化且与发送组总线、类型和命令 ID 匹配的电机对象
 * @return true 绑定成功；false 参数不匹配或槽位冲突
 */
bool Motor_TxGroup_Bind(Struct_Motor_Tx_Group *group,
                        Struct_Motor_Manage_Obj *motor);

/**
 * @brief 汇总发送组内的电机命令并提交一帧 CAN 报文。
 *
 * enabled 为 false 时发送全零帧。HAL_OK 仅表示报文已交给 HAL 入队，
 * 调用方仍须处理错误返回。
 *
 * @param group 已初始化且完成电机绑定的发送组
 * @param enabled 是否发送有效电机命令
 * @return HAL_StatusTypeDef HAL 发送结果；组配置或绑定无效时返回 HAL_ERROR
 */
HAL_StatusTypeDef Motor_TxGroup_Send(const Struct_Motor_Tx_Group *group,
                                     bool enabled);

/**
 * @brief 获取当前配置的最大输出命令幅值。
 * @param obj 有效的电机管理对象
 * @return uint16_t 当前最大输出命令幅值
 */
uint16_t Get_Output_Max(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取电机当前在线状态。
 * @param obj 有效的电机管理对象
 * @return Enum_CAN_Motor_Status 当前状态
 */
Enum_CAN_Motor_Status Get_CAN_Motor_Status(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取电机当前输出轴角度。
 * @param obj 有效的电机管理对象
 * @return float 当前角度，单位 rad
 */
float Get_Now_Angle(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取电机当前输出轴角速度。
 * @param obj 有效的电机管理对象
 * @return float 当前角速度，单位 rad/s
 */
float Get_Now_Omega(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取电机反馈的原始电流值。
 * @param obj 有效的电机管理对象
 * @return float 原始电流反馈量，尚未换算为 N·m
 */
float Get_Now_Torque(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取电机当前温度。
 * @param obj 有效的电机管理对象
 * @return uint8_t 温度，单位摄氏度
 */
uint8_t Get_Now_Temperature(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取电机当前控制方式。
 * @param obj 有效的电机管理对象
 * @return Enum_Control_Method 当前控制方式
 */
Enum_Control_Method Get_Control_Method(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取目标输出轴角度。
 * @param obj 有效的电机管理对象
 * @return float 目标角度，单位 rad
 */
float Get_Target_Angle(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取目标输出轴角速度。
 * @param obj 有效的电机管理对象
 * @return float 目标角速度，单位 rad/s
 */
float Get_Target_Omega(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取目标扭矩。
 * @param obj 有效的电机管理对象
 * @return float 目标扭矩
 */
float Get_Target_Torque(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 获取最近一次计算出的电机输出命令。
 *
 * 返回值尚未经过发送组的命令限幅。
 *
 * @param obj 有效的电机管理对象
 * @return float 输出命令
 */
float Get_Output(Struct_Motor_Manage_Obj *obj);

/**
 * @brief 设置电机控制方式。
 *
 * 控制方式发生变化时清零输出和命令有效标志，并复位 PID 历史；
 * 保留目标值和 PID 配置。
 *
 * @param obj 电机管理对象
 * @param Control_Method 新的控制方式
 */
void Set_Control_Method(Struct_Motor_Manage_Obj *obj,
                         Enum_Control_Method Control_Method);

/**
 * @brief 设置目标输出轴角度。
 * @param obj 电机管理对象
 * @param Target_Angle 目标角度，单位 rad
 */
void Set_Target_Angle(Struct_Motor_Manage_Obj *obj, float Target_Angle);

/**
 * @brief 设置目标输出轴角速度。
 * @param obj 电机管理对象
 * @param Target_Omega 目标角速度，单位 rad/s
 */
void Set_Target_Omega(Struct_Motor_Manage_Obj *obj, float Target_Omega);

/**
 * @brief 设置目标扭矩。
 * @param obj 电机管理对象
 * @param Target_Torque 目标扭矩
 */
void Set_Target_Torque(Struct_Motor_Manage_Obj *obj, float Target_Torque);

/**
 * @brief 直接设置电机输出命令。
 *
 * 命令会被后续 PID 计算覆盖；只有电机在线且已收到有效反馈时才会标记为有效，
 * 最终发送仍受发送组使能和命令限幅约束。
 *
 * @param obj 电机管理对象
 * @param Output 输出命令
 */
void Set_Out(Struct_Motor_Manage_Obj *obj, float Output);

#endif // DVC_MOTOR_H
