#include "my_can.h"
#include <string.h>

// 变量
static My_Can_rx _my_can_rx;

// 宏定义
#define CAN_CLASSIC_MAX_DATA_BYTES 8U
#define CAN_STD_FILTER_INDEX 0U // 按照CubeMX的StdFilter=1设定，使用第一个标准器槽位
#define CAN_STD_ID_MAX 0x7FFU	// CAN标准帧ID的最大值,用于校验

// 函数
/**
 * @brief 初始化和配置标准帧接收
 *
 * @param hfdcan
 * @param first_id 精确匹配时的对应ID 范围匹配时的下限，如：0x201
 * @param last_id 精确匹配时的对应ID 范围匹配时的上限，如：0x204
 */
void MycanInit(FDCAN_HandleTypeDef *hfdcan, uint16_t first_id, uint16_t last_id)
{
	FDCAN_FilterTypeDef filter =
		{
			.IdType = FDCAN_STANDARD_ID,			 // 设置规则为标准帧
			.FilterIndex = CAN_STD_FILTER_INDEX,	 // 设置使用槽位，此处使用第一个标准器槽位
			.FilterConfig = FDCAN_FILTER_TO_RXFIFO0, // FIFO0
	};

	// 配置filterID
	filter.FilterID1 = first_id; // 精确匹配下的id/范围匹配下的范围下线，如0x201
	if (first_id == last_id)
	{
		filter.FilterType = FDCAN_FILTER_MASK; // 掩码模式，要求精确匹配
		filter.FilterID2 = CAN_STD_ID_MAX;	   // 掩码模式下，FilterID2表示哪些id位需要参与比较
	}
	else
	{
		filter.FilterType = FDCAN_FILTER_RANGE; // 范围模式
		filter.FilterID2 = last_id;				// 范围模式下，FilterID2表示接受范围的上限
	}

	HAL_FDCAN_ConfigFilter(hfdcan, &filter);
	HAL_FDCAN_Start(hfdcan);
	HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0); // 激活FIFO0新报文中断通知
}

/**
 * @brief 接收中断函数
 *
 * @param hfdcan
 * @param events 状态
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t events)
{
	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &(_my_can_rx.rx_header), _my_can_rx.can_rx);
	if (_my_can_rx.my_can_rx_callback != NULL)
	{
		_my_can_rx.my_can_rx_callback(&_my_can_rx); // 调用存的中断函数
	}
}

/**
 * @brief 传入中断函数
 *
 * @param cb
 */
void MyCanSetRxCallback(MyCanRxCallback_t cb)
{
	_my_can_rx.my_can_rx_callback = cb;
}

/**
 * @brief 读取数据
 *
 * @return const My_Can_rx* 指向一个can管理结构体的指针（只读）
 */
const My_Can_rx *MyCanGetRx(void)
{
	return &_my_can_rx;
}

/**
 * @brief CAN发送
 *
 * @param hfdcan
 * @param id
 * @param data
 * @param length
 */
void MyCanSend(FDCAN_HandleTypeDef *hfdcan, uint16_t id, const uint8_t *data, uint8_t length)
{
	FDCAN_TxHeaderTypeDef header =
		{
			.Identifier = id,						  // 设置值发送报文的ID
			.IdType = FDCAN_STANDARD_ID,			  // 选择ID格式为标准ID格式
			.TxFrameType = FDCAN_DATA_FRAME,		  // 选择帧类型为数据帧
			.DataLength = length,					  // 设置载荷长度
			.ErrorStateIndicator = FDCAN_ESI_ACTIVE,  // 设置ESI错误状态指示字段为error_active
			.BitRateSwitch = FDCAN_BRS_OFF,			  // 设置BRS数据阶段速率切换为关闭
			.FDFormat = FDCAN_CLASSIC_CAN,			  // 设置这一帧使用经典CAN格式
			.TxEventFifoControl = FDCAN_NO_TX_EVENTS, // 这帧发送完成后不往TxEventFIFO写入发送事件记录
			.MessageMarker = 0U,					  // 关闭事件记录
	}; // 配置帧头
	uint8_t payload[CAN_CLASSIC_MAX_DATA_BYTES] = {0}; // 创建一个数字组在用来存放准备发送的数据并把所有字节初始化为0
	if (length != 0U)
	{
		memcpy(payload, data, length); // 写入
	}

	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &header, payload);
}
