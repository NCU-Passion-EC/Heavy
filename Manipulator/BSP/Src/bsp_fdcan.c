/*******************************************************************************
                      版权所有 (C), 2020-,NCUROBOT
 *******************************************************************************
  文 件 名   : bsp_fdcan.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.1.21
  最近修改   : 2026.11.4
  功能描述   : FDCAN1/2/3 的过滤器、接收中断、运行态计数及统一总线发送接口
  函数列表   : 1)BSP_FDCAN_Init: 三路FDCAN初始化
              2)HAL_FDCAN_RxFifo0Callback: FIFO0接收回调
              3)RM_Bus_Send: 统一总线发送接口
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_fdcan.h"
#include "communication.h"
#include "DM4340.h"
#include "M2006.h"
#include "can_port.h"
#include "motor_config.h"

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
FDCAN_RxHeaderTypeDef  FDCAN1_Rx_Header;
FDCAN_RxHeaderTypeDef  FDCAN2_Rx_Header;
FDCAN_RxHeaderTypeDef  FDCAN3_Rx_Header;
uint8_t FDCAN1_RX_Data[8];
uint8_t FDCAN2_RX_Data[8];
uint8_t FDCAN3_RX_Data[8];

/* FDCAN运行态计数：调试器里观察，正常运行时 Drop/Fail 应保持不增长 */
volatile uint32_t FDCAN_Tx_Drop_Cnt;       //发送被拒收的帧数(参数非法/未启动/Tx FIFO满)
volatile uint32_t FDCAN_Tx_Fail_Cnt;       //HAL_FDCAN_AddMessageToTxFifoQ 失败次数
volatile uint32_t FDCAN_Tx_Sent_Cnt;       //成功写入硬件Tx FIFO的帧数
volatile uint32_t FDCAN_Rx_Cnt;            //成功取出的接收帧数
volatile uint32_t FDCAN_Init_Err_Flags;    //BSP_FDCAN_Init 失败位：bit0~4 FDCAN1，bit5~9 FDCAN2，bit10~14 FDCAN3

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		 FDCAN初始化函数
  * @param[out]	 none	
  * @param[in]   none
  * @retval		 none
  * @attention  将过滤器设置为“掩码模式”，并把掩码值设为0，这意味着过滤器不检查报文的任何标识符位，从而让所有报文通过。
  同时FDCAN1、FDCAN2和FDCAN3接收到的报文都存放在FIFO0中；
  三路只开FIFO0接收中断（默认挂中断线0），发送由硬件Tx FIFO自动完成，不需要发送中断和软件队列；
  每一步HAL调用的失败位记录在FDCAN_Init_Err_Flags里，正常应为0
*/
void BSP_FDCAN_Init(void)    
{
	FDCAN_FilterTypeDef fdcanFilter = {0};								//必须清零，避免未赋值字段是栈随机值
	/*FDCAN过滤器配置*/	
	fdcanFilter.IdType = FDCAN_STANDARD_ID;								//标准ID
	fdcanFilter.FilterIndex = 0;											//过滤器组0
	fdcanFilter.FilterType = FDCAN_FILTER_MASK;							//掩码模式
	fdcanFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;					//匹配报文存放到FIFO0
	fdcanFilter.FilterID1 = 0;												//ID为0
	fdcanFilter.FilterID2 = 0;												//掩码为0，不检查
	fdcanFilter.RxBufferIndex = 0;											//不用专用RxBuffer
	fdcanFilter.IsCalibrationMsg = 0;										//普通报文
	/*发送FIFO顺序(TxFifoQueueMode)由CubeMX生成的fdcan.c配置，BSP不直接写寄存器*/

	/*FDCAN1：bit0~3 依次对应 过滤器/全局过滤/启动/接收中断*/	
	if(HAL_FDCAN_ConfigFilter(&hfdcan1, &fdcanFilter) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 0);
	if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
	                                FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 1);
	if(HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 2);
	if(HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 3);
	if(HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_BUS_OFF, 0) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 4);

	/*FDCAN2：bit5~9*/	
	if(HAL_FDCAN_ConfigFilter(&hfdcan2, &fdcanFilter) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 5);
	if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
	                                FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 6);
	if(HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 7);
	if(HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 8);
	if(HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_BUS_OFF, 0) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 9);

	/*FDCAN3：bi10~14*/	
	if(HAL_FDCAN_ConfigFilter(&hfdcan3, &fdcanFilter) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 10);
	if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
	                                FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 11);
	if(HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 12);
	if(HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 13);
	if(HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_BUS_OFF, 0) != HAL_OK)
		FDCAN_Init_Err_Flags |= (1U << 14);
}

/**
  * @brief			FDCAN接收回调函数
  * @param[out]		FDCAN句柄指针：hfdcan
  * @param[in]		RxFifo0ITs：FIFO0中断标志
  * @retval			none
  * @attention  一次中断把FIFO0里积压的报文全部读走，避免丢帧
*/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0)
		return;

	while(HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0)
	{
		//FDCAN1
		if(hfdcan==&hfdcan1)
		{
			if(HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN1_Rx_Header, FDCAN1_RX_Data) != HAL_OK) break;
			FDCAN_Rx_Cnt++;
			switch(FDCAN1_Rx_Header.Identifier)
			{
				case YAW_MASTERID:
					DM4340_Conversion(&Yaw_Motor, FDCAN1_RX_Data);
					break;
				case PITCH1_MASTERID:
					DM8009_Conversion(&Pitch1_Motor, FDCAN1_RX_Data);
					break;
				case PITCH2_MASTERID:
					DM4340_Conversion(&Pitch2_Motor, FDCAN1_RX_Data);
					break;
				default: break;
			} 
		}
		//FDCAN2
		else if(hfdcan==&hfdcan2)
		{
			if(HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN2_Rx_Header, FDCAN2_RX_Data) != HAL_OK) break;
			FDCAN_Rx_Cnt++;
			switch(FDCAN2_Rx_Header.Identifier)
			{
				case PITCH3_MASTERID:
					DM4310_Conversion(&Pitch3_Motor, FDCAN2_RX_Data);
					break;
				case ROLL1_MASTERID:
					DM4310_Conversion(&Roll1_Motor, FDCAN2_RX_Data);
					break;
				case ROLL2_MASTERID:
					M2006_Conversion(&Roll2_Motor, FDCAN2_RX_Data);
					break;
				case CLAMP_MASTERID:
					M2006_Conversion(&Clamp_Motor, FDCAN2_RX_Data);
				default: break;
			} 
		}
		//FDCAN3：板间通信专用，目前只有云台广播
		else if(hfdcan==&hfdcan3)
		{
			if(HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN3_Rx_Header, FDCAN3_RX_Data) != HAL_OK) break;
			FDCAN_Rx_Cnt++;
			switch(FDCAN3_Rx_Header.Identifier)
			{
				case REMOTE_DATA_ID:		//遥控数据
					Manipulator_Remote_Data_Get(FDCAN3_RX_Data);
					break;
				case CUSTOM_DATA_ID:		//6 个关节目标角
					Manipulator_Arm_Angle_Get(FDCAN3_RX_Data);
					break;
				default: break;
			} 
		}
		else break;		//未知句柄，避免死循环
	}
}

// bus-off重启总线
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U) {
        HAL_FDCAN_Stop(hfdcan);
        HAL_FDCAN_Start(hfdcan);       /* 清 INIT，自动重新上线 */
        FDCAN_Tx_Fail_Cnt++;           /* 顺便记一笔，方便排查 */
    }
}

/**
  * @brief		 统一总线发送接口的FDCAN实现
  * @param[out]	 none
  * @param[in]    handle: FDCAN句柄 (FDCAN_HandleTypeDef*)
  * @param[in]    std_id: 标准帧标识符
  * @param[in]    data: 8 字节数据
  * @retval		 0 成功, 非 0 失败
  * @attention  公共仓电机协议通过本接口发送, 与具体外设解耦；
  *             直接写入硬件Tx FIFO(16个元素)，硬件自动按序发完，不需要软件队列和发送中断
*/
int RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])
{
	FDCAN_HandleTypeDef *hfdcan = (FDCAN_HandleTypeDef *)handle;
	FDCAN_TxHeaderTypeDef tx_header = {0};								//必须清零

	if(hfdcan == NULL || data == NULL || std_id > 0x7FF)					//参数非法
	{
		FDCAN_Tx_Drop_Cnt++;
		return -1;
	}
	if(hfdcan->State != HAL_FDCAN_STATE_BUSY)								//FDCAN未启动
	{
		FDCAN_Tx_Drop_Cnt++;
		return -1;
	}
	if(HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0)							//发送FIFO已满
	{
		FDCAN_Tx_Drop_Cnt++;
		return -1;
	}

	tx_header.Identifier = std_id;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = FDCAN_DLC_BYTES_8;
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;

	if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, (uint8_t *)data) == HAL_OK)
	{
		FDCAN_Tx_Sent_Cnt++;
		return 0;
	}
	FDCAN_Tx_Fail_Cnt++;
	return -1;
}
