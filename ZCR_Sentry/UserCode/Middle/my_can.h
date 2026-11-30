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
void MycanInit(FDCAN_HandleTypeDef *hfdcan, uint16_t first_id, uint16_t last_id);
const My_Can_rx *MyCanGetRx(void);
void MyCanSetRxCallback(MyCanRxCallback_t cb);
void MyCanSend(uint16_t id, uint8_t *tx_data);

#endif