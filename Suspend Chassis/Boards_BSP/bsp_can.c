/*******************************************************************************
                      版权所有 (C), 2020-,NCUROBOT
 *******************************************************************************
  文 件 名   : bsp_can.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2025.1.21
  最近修改   :
  功能描述   : 
  函数列表   : 
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_can.h"
#include "can_port.h"
#include "motor_def.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/
DM4340_Pack_t Joint_Motor[NUM_OF_JOINT];
M3508_motor_measure_t Wheel_Motor[NUM_OF_Wheel];
M3508_motor_measure_t Track_Motor[NUM_OF_TRACK];

/* 内部变量 ------------------------------------------------------------------*/
CAN_RxHeaderTypeDef  CAN1_Rx_Header;
CAN_RxHeaderTypeDef  CAN2_Rx_Header;
uint8_t CAN1_RX_Data[8];
uint8_t CAN2_RX_Data[8];

/* 内部函数原型声明 ----------------------------------------------------------*/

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
	CAN_FilterTypeDef canFilter;
	/*CAN过滤器配置*/	
	canFilter.FilterIdHigh=0;											//ID高16位
	canFilter.FilterIdLow=0;  											//ID高16位
	canFilter.FilterMaskIdHigh=0; 										//掩码高16位为0，不检查
	canFilter.FilterMaskIdLow=0;										//掩码低16位为0，不检查
	canFilter.FilterMode=CAN_FILTERMODE_IDMASK;  						//掩码模式
	canFilter.FilterActivation=CAN_FILTER_ENABLE;						//使能过滤器
	canFilter.FilterScale=CAN_FILTERSCALE_32BIT; 						//32位模式
	canFilter.FilterFIFOAssignment=CAN_FILTER_FIFO0; 					//指定报文存放到FIFO0
	/* 启用发送FIFO模式：按请求顺序发送，而不是按ID优先级 */
    hcan1.Instance->MCR |= CAN_MCR_TXFP;
    hcan2.Instance->MCR |= CAN_MCR_TXFP;
    /*CAN1*/	
	canFilter.FilterBank = 0;                                           //为CAN1分配一个独立的过滤器组
	HAL_CAN_ConfigFilter(&hcan1,&canFilter);					        //配置过滤器
	HAL_CAN_Start(&hcan1);					                            //启动CAN1
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);  //CAN1 FIFO0 接收中断
	/*CAN2*/	
	canFilter.FilterBank = 14;											//为CAN2分配一个独立的过滤器组
	HAL_CAN_ConfigFilter(&hcan2,&canFilter);					        //配置过滤器
	HAL_CAN_Start(&hcan2);					                            //启动CAN2
	HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);  //CAN2 FIFO0 接收中断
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
			case LF_JOINT_MOTOR_MASTERID:
				DM4340_Conversion(&Joint_Motor[LF_JOINT_MOTOR],CAN1_RX_Data);
				break;
			case RF_JOINT_MOTOR_MASTERID:
				DM4340_Conversion(&Joint_Motor[RF_JOINT_MOTOR],CAN1_RX_Data);
				break;
			case RR_JOINT_MOTOR_MASTERID:
				DM4340_Conversion(&Joint_Motor[RR_JOINT_MOTOR],CAN1_RX_Data);
				break;
			case LR_JOINT_MOTOR_MASTERID:
				DM4340_Conversion(&Joint_Motor[LR_JOINT_MOTOR],CAN1_RX_Data);
				break;
			default:
				break;
		} 
	}
	//CAN2
	else if(hcan==&hcan2)
	{
		HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &CAN2_Rx_Header, CAN2_RX_Data);
		switch(CAN2_Rx_Header.StdId)
		{
			case Wheel_Motor_LF_ID:
				M3508_Conversion(&Wheel_Motor[LF_Wheel_MOTOR],CAN2_RX_Data);
				break;
			case Wheel_Motor_RF_ID:
				M3508_Conversion(&Wheel_Motor[RF_Wheel_MOTOR],CAN2_RX_Data);
				break;
			case Wheel_Motor_RR_ID:
				M3508_Conversion(&Wheel_Motor[RR_Wheel_MOTOR],CAN2_RX_Data);
				break;
			case Wheel_Motor_LR_ID:
				M3508_Conversion(&Wheel_Motor[LR_Wheel_MOTOR],CAN2_RX_Data);
				break;
			case TRACK_MOTOR_L_ID:
				M3508_Conversion(&Track_Motor[L_TRACK_MOTOR],CAN2_RX_Data);
				break;
			case TRACK_MOTOR_R_ID:
				M3508_Conversion(&Track_Motor[R_TRACK_MOTOR],CAN2_RX_Data);
				break;
			default:
				break;
		}
	}
}

/**
  * @brief		 统一总线发送接口的CAN实现
  * @param[out]	 none
  * @param[in]    handle: CAN句柄 (CAN_HandleTypeDef*)
  * @param[in]    std_id: 标准帧标识符
  * @param[in]    data: 8 字节数据
  * @retval		 0 成功, 非 0 失败
  * @attention  公共仓电机协议通过本接口发送, 与具体外设解耦
*/
int RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])
{
	CAN_TxHeaderTypeDef tx_header;
	uint32_t tx_mailbox;

	tx_header.StdId = std_id;
	tx_header.IDE = CAN_ID_STD;
	tx_header.RTR = CAN_RTR_DATA;
	tx_header.DLC = 8;

	return (HAL_CAN_AddTxMessage((CAN_HandleTypeDef *)handle, &tx_header,
	                             (uint8_t *)data, &tx_mailbox) == HAL_OK) ? 0 : -1;
}

