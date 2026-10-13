/* 包含头文件 ----------------------------------------------------------------*/
#include "chassis_comm.h"
#include "can.h"
#include "remote_control.h"
/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
//Chassis_Rx_t Chassis_Rx;
Referee_Data_t Referee_Data;
/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/

/**
  * @brief		遥控器数据发送给底盘(CAN)
  * @param[in]  none
  * @param[out]	none
  * @retval		none
*/
void Gimbal_Remote_Data_Send(void)
{
	CAN_TxHeaderTypeDef	CAN_TxHeader;
	uint8_t CAN_TX_DATA[8];
	uint32_t CAN_Tx_Malibox;
	CAN_TxHeader.DLC = 0x08;
	CAN_TxHeader.IDE = CAN_ID_STD;
	CAN_TxHeader.RTR = CAN_RTR_DATA;
	CAN_TxHeader.StdId = GIMBAL_REMOTE_ID;
	
	CAN_TX_DATA[0] = Remote_Pack.key.v >> 8;
	CAN_TX_DATA[1] = Remote_Pack.key.v;
	CAN_TX_DATA[2] = Remote_Pack.rc.ch0 >> 8;
	CAN_TX_DATA[3] = Remote_Pack.rc.ch0;
	CAN_TX_DATA[4] = Remote_Pack.rc.ch1 >> 8;
	CAN_TX_DATA[5] = Remote_Pack.rc.ch1;
	CAN_TX_DATA[6] = Remote_Pack.rc.s1;
	CAN_TX_DATA[7] = Remote_Pack.rc.s2;

	HAL_CAN_AddTxMessage(&CHASSIS_HCAN, &CAN_TxHeader, CAN_TX_DATA, &CAN_Tx_Malibox);	
}

/**
  * @brief		云台-底盘通信（给底盘发送云台相关数据）
  * @param[out]	none	
  * @param[in]	云台模式：gimbal_mode，摩擦轮开启标志位：fri_flag, 摩擦轮速度： fri_speed，视觉识别标志位： autoaim_status					
  * @retval		none	
*/

void Gimbal_UI_Data_Send(uint8_t gimbal_mode ,uint8_t fri_flag, uint16_t fri_speed, uint8_t autoaim_recog_status ,uint8_t autoaim_fire_status,uint16_t bullet_num )
{			
	CAN_TxHeaderTypeDef  CANSend_Gimbal;
	uint8_t CAN_TX_DATA[8];
    uint32_t CAN_Tx_Malibox;
	CANSend_Gimbal.DLC = 0x08;
	CANSend_Gimbal.IDE = CAN_ID_STD;
	CANSend_Gimbal.RTR = CAN_RTR_DATA;
	CANSend_Gimbal.StdId = GIMBAL_UI_ID;

	CAN_TX_DATA[0] = gimbal_mode;
	CAN_TX_DATA[1] = fri_flag;
	CAN_TX_DATA[2] = fri_speed>>8;
	CAN_TX_DATA[3] = fri_speed;
	CAN_TX_DATA[4] = autoaim_recog_status;
	CAN_TX_DATA[5] = autoaim_fire_status;
	CAN_TX_DATA[6] = bullet_num>>8;
	CAN_TX_DATA[7] = bullet_num;

	HAL_CAN_AddTxMessage(&CHASSIS_HCAN, &CANSend_Gimbal, CAN_TX_DATA, &CAN_Tx_Malibox);
	
}	



/**
  * @brief      云台接收来自底盘的裁判系统数据
  * @param[in]  none
  * @param[out] 数据数组：Data     
  * @retval     none
*/
void Referee_Data_Conversion(uint8_t * Data)
{
	Referee_Data.shooter_initial_speed_last = Referee_Data.shooter_initial_speed;
    Referee_Data.level = Data[0];
	Referee_Data.shooter_barrel_cooling_val =(Data[1]<<8) + Data[2];
	Referee_Data.shooter_heat_limit =(Data[3]<<8) + Data[4];
	Referee_Data.shooter_heat = (Data[5]<<8) + Data[6];
	Referee_Data.shooter_initial_speed =  Data[7]/10.0f;
    
}