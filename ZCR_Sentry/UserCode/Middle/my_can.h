#ifndef __MYCAN_H__
#define __MYCAN_H__

#include "main.h"
#include "fdcan.h"

typedef struct My_Can_rx My_Can_rx;
typedef void (*MyCanRxCallback_t)(const My_Can_rx *rx);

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
