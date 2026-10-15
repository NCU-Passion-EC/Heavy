/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************
  文 件 名   : bsp_fdcan.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.1.21
  最近修改   : 
  功能描述   : 三路FDCAN都开了,在这里把FDCAN当成普通CAN来配置，使得两者兼容
  函数列表   :  
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_fdcan.h"
#include "can_port.h"
#include "motor_def.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
FDCAN_TxFrame_TypeDef FDCAN1_TxFrame =         //FDCAN1发送帧
{
  .hcan = &hfdcan1,
  .Header.IdType = FDCAN_STANDARD_ID, 
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
  .Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,  
  .Header.MessageMarker = 0,
};
FDCAN_TxFrame_TypeDef FDCAN2_TxFrame = {       //FDCAN2发送帧
  .hcan = &hfdcan2,
  .Header.IdType = FDCAN_STANDARD_ID, 
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
  .Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,  
  .Header.MessageMarker = 0,
};
FDCAN_TxFrame_TypeDef FDCAN3_TxFrame = {        //FDCAN3发送帧
  .hcan = &hfdcan3,
  .Header.IdType = FDCAN_STANDARD_ID, 
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
  .Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,  
  .Header.MessageMarker = 0,
};
FDCAN_RxFrame_TypeDef FDCAN1_RxFrame;          //FDCAN1接收帧
FDCAN_RxFrame_TypeDef FDCAN2_RxFrame;          //FDCAN2接收帧
FDCAN_RxFrame_TypeDef FDCAN3_RxFrame;          //FDCAN3接收帧

/* 电机反馈实例 --------------------------------------------------*/
DM8009_Pack_t Yaw_Measure, Pitch1_Measure;
DM4340_Pack_t Pitch2_Measure;
DM4310_Pack_t Roll1_Measure, Pitch3_Measure;
/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		FDCAN过滤器配置
  * @param[out] none
  * @param[in]	none
  * @retval		none
  * @attention  这里把FDCAN都当普通的CAN来配置使用。三路的FDCAN都开了，接收所有ID的报文，注意下面代码里FDCAN1和FDCAN2的接收都连到了fifo0，FDCAN3连到了fifo1
                故要注意哪个FDCAN在哪个fifo的中断回调函数里做对应的处理。
*/
void BSP_FDCAN_Init(void)
{
	//FDCAN1
    FDCAN_FilterTypeDef FDCAN1_FilterConfig;
    FDCAN1_FilterConfig.IdType = FDCAN_STANDARD_ID;
    FDCAN1_FilterConfig.FilterIndex = 0;
    FDCAN1_FilterConfig.FilterType = FDCAN_FILTER_MASK;
    FDCAN1_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    FDCAN1_FilterConfig.FilterID1 = 0x00000000; 
    FDCAN1_FilterConfig.FilterID2 = 0x00000000; 
    if(HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_FilterConfig) != HAL_OK)
    {
       Error_Handler();
    }	
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
       Error_Handler();
    }
    
    //FDCAN2
    FDCAN_FilterTypeDef FDCAN2_FilterConfig;
    FDCAN2_FilterConfig.IdType = FDCAN_STANDARD_ID;
    FDCAN2_FilterConfig.FilterIndex = 0;
    FDCAN2_FilterConfig.FilterType = FDCAN_FILTER_MASK;
    FDCAN2_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    FDCAN2_FilterConfig.FilterID1 = 0x00000000; 
    FDCAN2_FilterConfig.FilterID2 = 0x00000000; 
    if(HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN2_FilterConfig) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
       Error_Handler();
    }
	
	//FDCAN3
	FDCAN_FilterTypeDef FDCAN3_FilterConfig;
    FDCAN3_FilterConfig.IdType = FDCAN_STANDARD_ID;
    FDCAN3_FilterConfig.FilterIndex = 0;
    FDCAN3_FilterConfig.FilterType = FDCAN_FILTER_MASK;
    FDCAN3_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    FDCAN3_FilterConfig.FilterID1 = 0x00000000; 
    FDCAN3_FilterConfig.FilterID2 = 0x00000000; 
    if(HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN3_FilterConfig) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0) != HAL_OK)
    {
       Error_Handler();
    }
    if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
    {
       Error_Handler();
    }
}

 void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
 {
     if (hfdcan == &hfdcan1) {
         HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN1_RxFrame.Header, FDCAN1_RxFrame.Data);
         // 按 ID 分发处理
		switch(FDCAN1_RxFrame.Header.Identifier){}
	}
   else if(hfdcan == &hfdcan2){
       HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN2_RxFrame.Header, FDCAN2_RxFrame.Data);
       // 按 ID 分发处理
		switch(FDCAN2_RxFrame.Header.Identifier){}
   }
}


/**
  * @brief		FDCAN接收fifo1中断回调函数
  * @param[out]	fdcan句柄:  hfdcan
  * @param[in]	中断事件来源:   RxFifo0ITs
  * @retval		None
  * @attention  FDCAN3接收到新消息时会进此中断回调函数
*/	
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)//fifo1的接收中断回调函数
{ 
	if(hfdcan==&hfdcan3)
	{
		
		 HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN3_RxFrame.Header, FDCAN3_RxFrame.Data);
		 switch(FDCAN3_RxFrame.Header.Identifier)
	    {
			case YAW_MASTER_ID:
			{
				DM8009_Conversion(&Yaw_Measure, FDCAN3_RxFrame.Data);
			}break;
			case PITCH1_MASTER_ID:
			{
				DM8009_Conversion(&Pitch1_Measure,FDCAN3_RxFrame.Data);
			}break;
			case PITCH2_MASTER_ID:
			{
				DM4340_Conversion(&Pitch2_Measure,FDCAN3_RxFrame.Data);
			}break;
			case ROLL1_MASTER_ID:
			{
				DM4310_Conversion(&Roll1_Measure,FDCAN3_RxFrame.Data);
			}break;
			case PITCH3_MASTER_ID:
			{
				DM4310_Conversion(&Pitch3_Measure,FDCAN3_RxFrame.Data);
			}
	    }
	}
}

/**
  * @brief		 统一总线发送接口的FDCAN实现
  * @param[in]    handle: FDCAN句柄 (FDCAN_HandleTypeDef*)
  * @param[in]    std_id: 标准帧标识符
  * @param[in]    data: 8 字节数据
  * @retval		 0 成功, 非 0 失败
  * @attention  公共仓电机协议通过本接口发送, 与具体外设解耦; 此处FDCAN按经典CAN帧格式发送
*/
int RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])
{
	FDCAN_TxHeaderTypeDef tx_header;
	tx_header.Identifier = std_id;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.FDFormat = FDCAN_CLASSIC_CAN;
	tx_header.DataLength = FDCAN_DLC_BYTES_8;
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_OFF;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;

	return (HAL_FDCAN_AddMessageToTxFifoQ((FDCAN_HandleTypeDef *)handle,
	                                      &tx_header, (uint8_t *)data) == HAL_OK) ? 0 : -1;
}
