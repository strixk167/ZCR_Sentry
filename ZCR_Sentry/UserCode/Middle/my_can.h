#ifndef __MYCAN_H__
#define __MYCAN_H__

#include "main.h"
#include "fdcan.h"
#include <stdbool.h>

typedef struct My_Can_rx My_Can_rx;
typedef void (*MyCanRxCallback_t)(const My_Can_rx *rx);

#define MY_CAN_MONITOR_MAX_IDS 16U

typedef struct
{
	uint16_t id;
	uint32_t frame_count;
	uint32_t last_rx_ms;
} MyCanMonitorId;

typedef struct
{
	uint32_t frame_count;
	uint32_t fifo_loss_events;
	uint8_t id_count;
	bool id_table_full;
	MyCanMonitorId ids[MY_CAN_MONITOR_MAX_IDS];
} MyCanMonitorDebug;

/**
 * @brief can管理结构体
 *
 */
struct My_Can_rx
{
	FDCAN_HandleTypeDef *hfdcan;
	uint8_t can_rx[8];
	FDCAN_RxHeaderTypeDef rx_header;
	MyCanRxCallback_t my_can_rx_callback; // 回调函数
};

// 函数声明
/**
 * @brief 初始化和配置标准帧接收
 *
 * @param hfdcan
 * @param first_id 精确匹配时的对应ID 范围匹配时的下限，如：0x201
 * @param last_id 精确匹配时的对应ID 范围匹配时的上限，如：0x204
 */
HAL_StatusTypeDef MycanInit(FDCAN_HandleTypeDef *hfdcan, uint16_t first_id, uint16_t last_id);

/** @brief 启动 FDCAN2 的标准帧监听，要求外设处于只监听模式。 */
HAL_StatusTypeDef MyCanStartFdcan2Monitor(void);

/** @brief 启动 FDCAN3 的标准帧监听，要求外设处于只监听模式。 */
HAL_StatusTypeDef MyCanStartFdcan3Monitor(void);

/** @brief 返回中断持续更新的 FDCAN2 统计数据，供调试器查看。 */
const volatile MyCanMonitorDebug *MyCanGetFdcan2MonitorDebug(void);

/** @brief 返回中断持续更新的 FDCAN3 统计数据，供调试器查看。 */
const volatile MyCanMonitorDebug *MyCanGetFdcan3MonitorDebug(void);

/**
 * @brief 在 FDCAN1 上追加一个接收全部标准帧的监控滤波器
 *
 * @return HAL 配置状态
 * @note 必须在 MycanInit(&hfdcan1, ...) 之前调用，用于统计底盘总线上出现过哪些 ID
 */
HAL_StatusTypeDef MyCanConfigFdcan1Monitor(void);

/** @brief 返回 FDCAN1 上出现过的标准帧 ID 统计。 */
const volatile MyCanMonitorDebug *MyCanGetFdcan1MonitorDebug(void);
/**
 * @brief 接收中断函数
 *
 * @param hfdcan
 * @param events 状态
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t events);
/**
 * @brief 传入中断函数
 *
 * @param cb
 */
void MyCanSetRxCallback(MyCanRxCallback_t cb);
/**
 * @brief 读取数据
 *
 * @return const My_Can_rx* 指向一个can管理结构体的指针（只读）
 */
const My_Can_rx *MyCanGetRx(void);
/**
 * @brief 传入中断函数
 *
 * @param cb
 */
void MyCanSetRxCallback(MyCanRxCallback_t cb);
/**
 * @brief CAN发送
 *
 * @param hfdcan
 * @param id
 * @param data
 * @param length
 */
void MyCanSend(FDCAN_HandleTypeDef *hfdcan, uint16_t id, const uint8_t *data, uint8_t length);

#endif
