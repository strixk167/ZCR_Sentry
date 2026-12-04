#include "my_can.h"
#include <string.h>

// 变量
static My_Can_rx _my_can_rx;
static volatile MyCanMonitorDebug fdcan1_monitor;
static volatile MyCanMonitorDebug fdcan2_monitor;
static volatile MyCanMonitorDebug fdcan3_monitor;

// 宏定义
#define CAN_CLASSIC_MAX_DATA_BYTES 8U
#define CAN_HAL_MAX_RX_DATA_BYTES 64U // HAL 按接收 DLC 复制数据
#define CAN_STD_FILTER_INDEX 0U // 使用第一个标准滤波器槽位
#define CAN_STD_ID_MAX 0x7FFU	// CAN标准帧ID的最大值,用于校验

// 函数
/**
 * @brief 初始化和配置标准帧接收
 *
 * @param hfdcan
 * @param first_id 精确匹配时的对应ID 范围匹配时的下限，如：0x201
 * @param last_id 精确匹配时的对应ID 范围匹配时的上限，如：0x204
 */
HAL_StatusTypeDef MycanInit(FDCAN_HandleTypeDef *hfdcan, uint16_t first_id, uint16_t last_id)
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

	HAL_StatusTypeDef status = HAL_FDCAN_ConfigFilter(hfdcan, &filter);
	if (status != HAL_OK)
	{
		return status;
	}

	uint32_t notifications = FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
	if ((hfdcan == &hfdcan2 || hfdcan == &hfdcan3) &&
		hfdcan->Init.Mode == FDCAN_MODE_BUS_MONITORING)
	{
		notifications |= FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
	}

	status = HAL_FDCAN_ActivateNotification(hfdcan, notifications, 0);
	if (status != HAL_OK)
	{
		return status;
	}

	return HAL_FDCAN_Start(hfdcan);
}

/**
 * @brief 在只监听模式下启动某一路标准帧记录
 *
 * @param hfdcan 必须是已进入只监听模式的 FDCAN 句柄
 * @param monitor 该路的统计对象
 * @return HAL 启动状态
 */
static HAL_StatusTypeDef start_monitor(FDCAN_HandleTypeDef *hfdcan,
									   volatile MyCanMonitorDebug *monitor)
{
	HAL_StatusTypeDef status;

	if (hfdcan == NULL || monitor == NULL ||
		hfdcan->Init.Mode != FDCAN_MODE_BUS_MONITORING ||
		hfdcan->State != HAL_FDCAN_STATE_READY)
	{
		return HAL_ERROR;
	}

	*monitor = (MyCanMonitorDebug){0};
	status = HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
										  FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
	if (status != HAL_OK)
	{
		return status;
	}

	return MycanInit(hfdcan, 0U, CAN_STD_ID_MAX);
}

HAL_StatusTypeDef MyCanStartFdcan2Monitor(void)
{
	return start_monitor(&hfdcan2, &fdcan2_monitor);
}

HAL_StatusTypeDef MyCanStartFdcan3Monitor(void)
{
	return start_monitor(&hfdcan3, &fdcan3_monitor);
}

/**
 * @brief 在 FDCAN1 上追加一个接收全部标准帧的监控滤波器
 *
 * @return HAL 配置状态
 * @note 必须在 MycanInit(&hfdcan1, ...) 启动外设之前调用，使用滤波器槽位 2
 *       该槽位只用于统计总线上出现过哪些 ID，不影响原有的 0x201~0x204 与 0x11
 */
HAL_StatusTypeDef MyCanConfigFdcan1Monitor(void)
{
	FDCAN_FilterTypeDef filter = {
		.IdType = FDCAN_STANDARD_ID,
		.FilterIndex = 2U,
		.FilterType = FDCAN_FILTER_MASK,
		.FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
		.FilterID1 = 0U,
		.FilterID2 = 0U, // 掩码全 0，任意标准 ID 都接收
	};

	fdcan1_monitor = (MyCanMonitorDebug){0};

	return HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);
}

const volatile MyCanMonitorDebug *MyCanGetFdcan1MonitorDebug(void)
{
	return &fdcan1_monitor;
}

const volatile MyCanMonitorDebug *MyCanGetFdcan2MonitorDebug(void)
{
	return &fdcan2_monitor;
}

const volatile MyCanMonitorDebug *MyCanGetFdcan3MonitorDebug(void)
{
	return &fdcan3_monitor;
}

/**
 * @brief 记录某一路总线上出现过的标准帧 ID、接收次数和最近接收时间
 *
 * @param monitor 该路的统计对象
 * @param id 已通过帧格式检查的标准 ID
 */
static void monitor_record_id(volatile MyCanMonitorDebug *monitor, uint16_t id)
{
	uint8_t i;

	if (monitor == NULL)
	{
		return;
	}

	++monitor->frame_count;
	for (i = 0U; i < monitor->id_count; ++i)
	{
		if (monitor->ids[i].id == id)
		{
			++monitor->ids[i].frame_count;
			monitor->ids[i].last_rx_ms = HAL_GetTick();
			return;
		}
	}

	if (i == MY_CAN_MONITOR_MAX_IDS)
	{
		monitor->id_table_full = true;
		return;
	}

	monitor->ids[i].id = id;
	monitor->ids[i].frame_count = 1U;
	monitor->ids[i].last_rx_ms = HAL_GetTick();
	++monitor->id_count;
}

/**
 * @brief 接收中断函数
 *
 * @param hfdcan
 * @param events 状态
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t events)
{
	FDCAN_RxHeaderTypeDef header;
	uint8_t payload[CAN_HAL_MAX_RX_DATA_BYTES];
	uint32_t pending;

	if (hfdcan == &hfdcan2 && (events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
	{
		++fdcan2_monitor.fifo_loss_events;
	}

	if (hfdcan == &hfdcan3 && (events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
	{
		++fdcan3_monitor.fifo_loss_events;
	}

	if ((events & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)) == 0U)
	{
		return;
	}

	pending = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
	for (uint32_t i = 0U; i < pending; ++i)
	{
		if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, payload) != HAL_OK)
		{
			break;
		}

		if (header.IdType != FDCAN_STANDARD_ID ||
			header.RxFrameType != FDCAN_DATA_FRAME ||
			header.FDFormat != FDCAN_CLASSIC_CAN ||
			header.DataLength > FDCAN_DLC_BYTES_8)
		{
			continue;
		}

		if (hfdcan == &hfdcan1)
		{
			monitor_record_id(&fdcan1_monitor, (uint16_t)header.Identifier);
		}

		if (hfdcan == &hfdcan2)
		{
			monitor_record_id(&fdcan2_monitor, (uint16_t)header.Identifier);
			continue;
		}

		if (hfdcan == &hfdcan3)
		{
			monitor_record_id(&fdcan3_monitor, (uint16_t)header.Identifier);
			continue;
		}

		_my_can_rx.hfdcan = hfdcan;
		_my_can_rx.rx_header = header;
		memset(_my_can_rx.can_rx, 0, sizeof(_my_can_rx.can_rx));
		memcpy(_my_can_rx.can_rx, payload, header.DataLength);
		if (_my_can_rx.my_can_rx_callback != NULL)
		{
			_my_can_rx.my_can_rx_callback(&_my_can_rx);
		}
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
	if (hfdcan == NULL || hfdcan->Init.Mode == FDCAN_MODE_BUS_MONITORING ||
		id > CAN_STD_ID_MAX || length > CAN_CLASSIC_MAX_DATA_BYTES ||
		(length != 0U && data == NULL))
	{
		return;
	}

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
