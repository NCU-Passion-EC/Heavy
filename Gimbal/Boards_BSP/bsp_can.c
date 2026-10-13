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
#include "DM4310.h" 
#include "M3508.h"
#include "chassis_comm.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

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
    /*CAN1*/	
	canFilter.FilterBank = 0;                                           //为CAN1分配一个独立的过滤器组
	HAL_CAN_ConfigFilter(&hcan1,&canFilter);					        //配置过滤器
	HAL_CAN_Start(&hcan1);					                            //启动CAN1
	HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);  //CAN1 FIFO0 接收中断
	/*CAN2*/	
	canFilter.FilterBank = 14;											//为CAN2分配一个独立的过滤器组
	HAL_CAN_ConfigFilter(&hcan2,&canFilter);					        //配置过滤器
	HAL_CAN_Start(&hcan2);					                            //启动CAN1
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
			case PITCH_MOTOR_MST_ID://Pitch电机
				 DM4310P_Conversion(&Pitch_Motor ,CAN1_RX_Data);
			break;
			case Friction_Motor_L_CAN_ID://左摩擦轮
				 Get_Moto_Measure_M3508(&Friction_Motor_L ,CAN1_RX_Data);
			break;
			case Friction_Motor_R_CAN_ID://右摩擦轮
				 Get_Moto_Measure_M3508(&Friction_Motor_R ,CAN1_RX_Data);
			break;
			case Friction_Motor_M_CAN_ID://右摩擦轮
				 Get_Moto_Measure_M3508(&Friction_Motor_M ,CAN1_RX_Data);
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
			case YAW_MOTOR_MST_ID://Yaw电机
				 DM4310P_Conversion(&Yaw_Motor ,CAN2_RX_Data);
			break;
			case REFEREE_DATA_CAN_ID://底盘发送的裁判系统数据
				 Referee_Data_Conversion(CAN2_RX_Data);
			break;
			case DIAL_MOTOR_MST_ID://拨盘电机数据
				 DM4310P_Conversion(&Dial_Motor ,CAN2_RX_Data);
			break;
			default: 
			break;
		}
	}
}



