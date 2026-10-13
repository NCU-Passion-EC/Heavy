/*******************************************************************************
                      版权所有 (C), 2021-,NCUROBOT
 *******************************************************************************
  文 件 名   : M3508.c
  版 本 号   : V1.1
  作    者   : 
  生成日期   : 2018年7月
  最近修改   : 2021.1.24
  功能描述   : 	
  函数列表   : 
					
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "M3508.h"
#include "can.h"
/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅
/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
M3508_motor_measure_t Wheel_Motor[NUM_OF_Wheel];
M3508_motor_measure_t Track_Motor[NUM_OF_TRACK];
/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		M3508电机电流控制
  * @param[out]	hcan:CAN句柄    
  * @param[in]	iq1~4:电机1~4的电流
  * @retval		none
  * @attention  注意参数都是转子而非输出轴的
*/
void M3508_Current_Control( CAN_HandleTypeDef * hcan, int16_t canid, int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4)
{
	CAN_TxHeaderTypeDef  CAN_TxHeader;
	uint8_t CAN_TX_DATA[8];
	uint32_t CAN_Tx_Malibox;
	CAN_TxHeader.StdId = canid;
	CAN_TxHeader.IDE = CAN_ID_STD;
	CAN_TxHeader.RTR = CAN_RTR_DATA;
	CAN_TxHeader.DLC = 0X08;
	
	iq1=Limit_Range(iq1,-16384,16384);
	iq2=Limit_Range(iq2,-16384,16384);
	iq3=Limit_Range(iq3,-16384,16384);
	iq4=Limit_Range(iq4,-16384,16384);
	
	CAN_TX_DATA[0] = iq1 >> 8;
	CAN_TX_DATA[1] = iq1;
	CAN_TX_DATA[2] = iq2 >> 8;
	CAN_TX_DATA[3] = iq2;
	CAN_TX_DATA[4] = iq3 >> 8;
	CAN_TX_DATA[5] = iq3;
	CAN_TX_DATA[6] = iq4 >> 8;
	CAN_TX_DATA[7] = iq4;

	/* 等待空闲邮箱，避免第4帧因邮箱满而发送失败 */
    uint32_t timeout = 1000;
    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0)
    {
        if (--timeout == 0) return;
    }
    
	HAL_CAN_AddTxMessage(hcan, &CAN_TxHeader, CAN_TX_DATA,&CAN_Tx_Malibox);	
}

/**
  * @brief		M3508电机扭矩控制
  * @param[out]	hcan:CAN句柄    
  * @param[in]	iq1~4:电机1~4的扭矩
  * @retval		none
  * @attention  注意参数都是转子而非输出轴的，采用的是原装减速箱
*/
void M3508_Torque_Control( CAN_HandleTypeDef * hcan, int16_t canid, float tq1, float tq2, float tq3, float tq4)
{
	int16_t iq1=0 , iq2=0, iq3=0, iq4=0;
	CAN_TxHeaderTypeDef  CAN_TxHeader;
	uint8_t CAN_TX_DATA[8];
	uint32_t CAN_Tx_Malibox;
	CAN_TxHeader.StdId = canid;
	CAN_TxHeader.IDE = CAN_ID_STD;
	CAN_TxHeader.RTR = CAN_RTR_DATA;
	CAN_TxHeader.DLC = 0X08;

	iq1 = (int16_t)Limit_Range(tq1 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);
	iq2 = (int16_t)Limit_Range(tq2 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);
	iq3 = (int16_t)Limit_Range(tq3 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);
	iq4 = (int16_t)Limit_Range(tq4 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);

	CAN_TX_DATA[0] = iq1 >> 8;
	CAN_TX_DATA[1] = iq1;
	CAN_TX_DATA[2] = iq2 >> 8;
	CAN_TX_DATA[3] = iq2;
	CAN_TX_DATA[4] = iq3 >> 8;
	CAN_TX_DATA[5] = iq3;
	CAN_TX_DATA[6] = iq4 >> 8;
	CAN_TX_DATA[7] = iq4;

	/* 等待空闲邮箱，避免第4帧因邮箱满而发送失败 */
    uint32_t timeout = 1000;
    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0)
    {
        if (--timeout == 0) return;
    }
    
	HAL_CAN_AddTxMessage(hcan, &CAN_TxHeader, CAN_TX_DATA, &CAN_Tx_Malibox);	
}

/**
  * @brief		获取CAN通讯的3508电机的返回值
  * @param[out]	ptr:目标数据的内存地址	
  * @param[in]	CAN_RX_date:保存的来自CAN的数据的数组	         
  * @retval		注意参数都是转子而非输出轴的		
*/
void M3508_Conversion(M3508_motor_measure_t *ptr,uint8_t CAN_RX_date[])
{
	ptr->last_angle = ptr->angle;
	ptr->angle = (uint16_t)(CAN_RX_date[0]<<8 | CAN_RX_date[1]) ;
	ptr->speed_rpm  = (int16_t)(CAN_RX_date[2]<<8 | CAN_RX_date[3]);
	ptr->real_current = (int16_t)(CAN_RX_date[4]<<8 | CAN_RX_date[5]);
	ptr->temperature = CAN_RX_date[6];
	
	if(ptr->angle - ptr->last_angle > 4096)
		ptr->round_cnt --;
	else if (ptr->angle - ptr->last_angle < -4096)
		ptr->round_cnt ++;
	ptr->total_angle = ptr->round_cnt * 8192 + ptr->angle - ptr->offset_angle;
	
	ptr->total_angle_rad=ptr->total_angle/8192.0f*2.0f*3.1415926f;
	ptr->speed_rad=ptr->speed_rpm/60.0f*2*3.1415926f;
	
	ptr->output_total_angle_rad=ptr->total_angle_rad/M3508_REDUCTION_RATIO;
	ptr->output_speed_rad=ptr->speed_rad/M3508_REDUCTION_RATIO;
	ptr->output_torque=ptr->real_current*M3508_CURRENT_MAPPING*M3508_TQRQUE_CONST_WITHBOX;
}
