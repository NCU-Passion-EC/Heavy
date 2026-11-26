/*******************************************************************************
                      版权所有 (C), 2020-,NCUROBOT
 *******************************************************************************
  文 件 名   : bsp_can.c
  版 本 号   : V1.0
  作    者   : 
  生成日期   : 
  最近修改   :
  功能描述   : 
  函数列表   : 
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "M2006.h"
#include "task.h"
#include "bsp_can.h"
#include "can_port.h"
#include "motor_config.h"
#include "communication.h"
#include <string.h>

/* 内部宏定义 ----------------------------------------------------------------*/
#define CAN_TX_QUEUE_SIZE 16

/* 内部自定义数据类型的变量 --------------------------------------------------*/
typedef struct
{
	uint16_t std_id;
	uint8_t data[8];
} CanTxFrame_t;

typedef struct
{
	CanTxFrame_t frame[CAN_TX_QUEUE_SIZE];
	volatile uint16_t head;
	volatile uint16_t tail;
} CanTxQueue_t;

/* 内部变量 ------------------------------------------------------------------*/
static CanTxQueue_t CAN1_Tx_Queue;
static CanTxQueue_t CAN2_Tx_Queue;
CAN_RxHeaderTypeDef  CAN1_Rx_Header;
CAN_RxHeaderTypeDef  CAN2_Rx_Header;
uint8_t CAN1_RX_Data[8];
uint8_t CAN2_RX_Data[8];

/* CAN运行态计数：调试器里观察，正常运行时 Drop/Fail 应保持不增长 */
volatile uint32_t CAN_Tx_Drop_Cnt;       //队列满被拒收的帧数
volatile uint32_t CAN_Tx_Fail_Cnt;       //HAL_CAN_AddTxMessage 失败次数
volatile uint32_t CAN_Tx_Sent_Cnt;       //成功填入硬件邮箱的帧数
volatile uint32_t CAN_Tx_Complete_Cnt;   //发送完成回调次数，正常应追平 Sent
volatile uint32_t CAN_Init_Err_Flags;    //BSP_CAN_Init 失败位：bit0~2 CAN1，bit3~5 CAN2

/* 内部函数原型声明 ----------------------------------------------------------*/
static CanTxQueue_t *BSP_CAN_Tx_Queue_Get(CAN_HandleTypeDef *hcan);
static void BSP_CAN_Tx_Kick_Locked(CanTxQueue_t *queue, CAN_HandleTypeDef *hcan);
static void BSP_CAN_Tx_Kick(CAN_HandleTypeDef *hcan);
static void BSP_CAN_Tx_Kick_FromISR(CAN_HandleTypeDef *hcan);

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		 CAN初始化函数
  * @param[out]	 none	
  * @param[in]   none
  * @retval		 none
  * @attention  将过滤器设置为“掩码模式”，并把掩码值设为0，这意味着过滤器不检查报文的任何标识符位，从而让所有报文通过。
  同时CAN1和CAN2接收到的报文都存放在FIFO0中
*/
void BSP_CAN_Init(void)    
{
	CAN_FilterTypeDef canFilter = {0};									//必须清零，否则 SlaveStartFilterBank 是栈随机值
	/*CAN过滤器配置*/	
	canFilter.FilterIdHigh=0;											//ID高16位
	canFilter.FilterIdLow=0;  											//ID高16位
	canFilter.FilterMaskIdHigh=0; 										//掩码高16位为0，不检查
	canFilter.FilterMaskIdLow=0;										//掩码低16位为0，不检查
	canFilter.FilterMode=CAN_FILTERMODE_IDMASK;  						//掩码模式
	canFilter.FilterActivation=CAN_FILTER_ENABLE;						//使能过滤器
	canFilter.FilterScale=CAN_FILTERSCALE_32BIT; 						//32位模式
	canFilter.FilterFIFOAssignment=CAN_FILTER_FIFO0; 					//指定报文存放到FIFO0
	canFilter.SlaveStartFilterBank = 14;								//CAN2从第14组开始，与FilterBank=14配套
    /*CAN1*/	
	canFilter.FilterBank = 0;                                           //为CAN1分配一个独立的过滤器组
	if(HAL_CAN_ConfigFilter(&hcan1,&canFilter) != HAL_OK)
		CAN_Init_Err_Flags |= (1U << 0);
	if(HAL_CAN_Start(&hcan1) != HAL_OK)
		CAN_Init_Err_Flags |= (1U << 1);
	//CAN1接收中断 + 发送邮箱空中断（发送完成中断需要在CubeMX里使能CAN1 TX中断）
	if(HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
		CAN_Init_Err_Flags |= (1U << 2);
	/*CAN2*/
	canFilter.FilterBank = 14;											//为CAN2分配一个独立的过滤器组
	if(HAL_CAN_ConfigFilter(&hcan2,&canFilter) != HAL_OK)
		CAN_Init_Err_Flags |= (1U << 3);
	if(HAL_CAN_Start(&hcan2) != HAL_OK)
		CAN_Init_Err_Flags |= (1U << 4);
	//CAN2接收中断 + 发送邮箱空中断（发送完成中断需要在CubeMX里使能CAN2 TX中断）
	if(HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
		CAN_Init_Err_Flags |= (1U << 5);
}

/**
  * @brief			CAN回调函数
  * @param[out]		CAN句柄指针：hcan
  * @param[in]		none
  * @retval			none
*/
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	//CAN1
	if(hcan==&hcan1)
	{
		HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN1_Rx_Header, CAN1_RX_Data);

		switch(CAN1_Rx_Header.StdId)
		{
			case PITCH_MOTOR_MASTERID://Pitch电机
				DM4310_Conversion(&Pitch_Motor ,CAN1_RX_Data);
				break;
			// 第一级摩擦轮
			case FRICTION_MOTOR_L1_MASTERID://左摩擦轮
				M3508_Conversion(&Friction_Motor_L1, CAN1_RX_Data);
				break;
			case FRICTION_MOTOR_R1_MASTERID://右摩擦轮
				M3508_Conversion(&Friction_Motor_R1, CAN1_RX_Data);
				break;
			case FRICTION_MOTOR_M1_MASTERID://右摩擦轮
				M3508_Conversion(&Friction_Motor_M1, CAN1_RX_Data);
				break;	
			// 第二级摩擦轮
			case FRICTION_MOTOR_L2_MASTERID://左摩擦轮
				M3508_Conversion(&Friction_Motor_L2, CAN1_RX_Data);
				break;
			case FRICTION_MOTOR_R2_MASTERID://右摩擦轮
				M3508_Conversion(&Friction_Motor_R2, CAN1_RX_Data);
				break;
			case FRICTION_MOTOR_M2_MASTERID://右摩擦轮
				M3508_Conversion(&Friction_Motor_M2, CAN1_RX_Data);
				break;
			default: break;
		}
	}
	//CAN2
	else if(hcan==&hcan2)
	{
		HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN2_Rx_Header, CAN2_RX_Data);
		switch(CAN2_Rx_Header.StdId)
		{
			case YAW_MOTOR_MASTERID://Yaw电机
				DM4310_Conversion(&Yaw_Motor ,CAN2_RX_Data);
				break;
			case DIAL_MOTOR_MASTERID://拨盘电机数据
				DM4310_Conversion(&Dial_Motor ,CAN2_RX_Data);
				break;
			case TRACK_MOTOR_MASTERID:
				M2006_Conversion(&Track_Motor, CAN2_RX_Data);
				break;
			case CLAMP_MOTOR_MASTERID:
				M2006_Conversion(&Clamp_Motor, CAN2_RX_Data);
				break;
			case REFEREE_DATA_ID://底盘发送的裁判系统数据
				Referee_Data_Conversion(CAN2_RX_Data);
				break;
			default: break;
		}
	}
}

/* -------------------------------- CAN发送队列 -------------------------------- */
/**
  * @brief		 根据CAN句柄获取对应的发送队列
  * @param[in]	 hcan：CAN句柄
  * @retval		 队列指针，句柄不合法时返回NULL
*/
static CanTxQueue_t *BSP_CAN_Tx_Queue_Get(CAN_HandleTypeDef *hcan)
{
	if(hcan == &hcan1) return &CAN1_Tx_Queue;
	if(hcan == &hcan2) return &CAN2_Tx_Queue;
	return NULL;
}

/**
  * @brief		 把队列里的帧尽量填进发送邮箱
  * @param[in]	 queue：发送队列
  * @param[in]	 hcan：CAN句柄
  * @retval		 none
  * @attention    调用者必须保证和发送完成中断互斥：任务侧先关中断，中断侧天然互斥
*/
static void BSP_CAN_Tx_Kick_Locked(CanTxQueue_t *queue, CAN_HandleTypeDef *hcan)
{
	uint32_t mailbox;
	while(queue->tail != queue->head)
	{
		if(HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0) break;   //邮箱满，等发送完成中断再补
		CanTxFrame_t *frame = &queue->frame[queue->tail];
		CAN_TxHeaderTypeDef header = {0};
		header.StdId = frame->std_id;
		header.IDE = CAN_ID_STD;
		header.RTR = CAN_RTR_DATA;
		header.DLC = 8;
		if(HAL_CAN_AddTxMessage(hcan, &header, frame->data, &mailbox) != HAL_OK)
		{
			CAN_Tx_Fail_Cnt++;
			break;
		}
		CAN_Tx_Sent_Cnt++;
		queue->tail = (queue->tail + 1) % CAN_TX_QUEUE_SIZE;
	}
}

/**
  * @brief		 任务上下文的发送入口
  * @param[in]	 hcan：CAN句柄
  * @retval		 none
  * @attention    短暂关中断，避免和发送完成中断同时进入HAL的加锁流程
*/
static void BSP_CAN_Tx_Kick(CAN_HandleTypeDef *hcan)
{
	CanTxQueue_t *queue = BSP_CAN_Tx_Queue_Get(hcan);
	if(queue == NULL) return;
	taskENTER_CRITICAL(); 
	BSP_CAN_Tx_Kick_Locked(queue, hcan);
	taskEXIT_CRITICAL();
}

/**
  * @brief		 发送完成中断里的入口
  * @param[in]	 hcan：CAN句柄
  * @retval		 none
  * @attention    中断上下文，不需要再关中断
*/
static void BSP_CAN_Tx_Kick_FromISR(CAN_HandleTypeDef *hcan)
{
	CanTxQueue_t *queue = BSP_CAN_Tx_Queue_Get(hcan);
	if(queue == NULL) return;
	BSP_CAN_Tx_Kick_Locked(queue, hcan);
}

/**
  * @brief		 统一总线发送接口的CAN实现（只负责入队）
  * @param[out]	 none
  * @param[in]    handle: CAN句柄 (CAN_HandleTypeDef*)
  * @param[in]    std_id: 标准帧标识符
  * @param[in]    data: 8 字节数据
  * @retval		 0 成功, 非 0 失败
  * @attention  公共仓电机协议通过本接口发送, 与具体外设解耦；
  *             入队后立即尝试发送一次，发不出去由发送完成中断继续补
*/
int RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])
{
	CAN_HandleTypeDef *hcan = (CAN_HandleTypeDef *)handle;
	CanTxQueue_t *queue = BSP_CAN_Tx_Queue_Get(hcan);
	if(queue == NULL) return -1;

	taskENTER_CRITICAL();	// 进入RTOS临界区
	uint16_t next = (queue->head + 1) % CAN_TX_QUEUE_SIZE;
	if(next == queue->tail)                     //队列满
	{
		CAN_Tx_Drop_Cnt++;
		taskEXIT_CRITICAL();
		return -1;
	}
	queue->frame[queue->head].std_id = std_id;
	memcpy(queue->frame[queue->head].data, data, 8);
	__DMB();                                    //帧数据写完再更新head
	queue->head = next;

	BSP_CAN_Tx_Kick_Locked(queue, hcan);                      //入队后立即尝试发送，缩短等待
	taskEXIT_CRITICAL();						// 尝试发送后再退出RTOS临界区
	return 0;
}

void BSP_CAN_Tx_Process(void)    //控制任务里每周期调用一次，作为中断发送的兜底
{
	BSP_CAN_Tx_Kick(&hcan1);
	BSP_CAN_Tx_Kick(&hcan2);
}

/* 发送完成中断：邮箱空出来后立刻补下一帧 */
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
	CAN_Tx_Complete_Cnt++;
	BSP_CAN_Tx_Kick_FromISR(hcan);
}
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
	CAN_Tx_Complete_Cnt++;
	BSP_CAN_Tx_Kick_FromISR(hcan);
}
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
	CAN_Tx_Complete_Cnt++;
	BSP_CAN_Tx_Kick_FromISR(hcan);
}

